using NLog;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Services;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices;

/// <summary>
/// The devices the app is connected to. One operation, <see cref="SyncAsync"/>, brings that
/// list in line with what is plugged in: it is the same at startup, when a device is plugged in
/// or out, and when a connection that failed is tried again.
/// </summary>
/// <remarks>
/// Not thread-safe: it is used, and raises its events, on the thread of the constructor's
/// <c>post</c>. Two devices of the same model share an identifier, so only one of them is used.
/// </remarks>
internal sealed class DeviceRegistry : IDisposable
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();

    /// <summary>
    /// The waits before each new attempt. A device can refuse the first ones just after it is
    /// plugged in, or while another program holds it.
    /// </summary>
    internal static readonly IReadOnlyList<TimeSpan> RetryDelays =
        [TimeSpan.FromSeconds(1), TimeSpan.FromSeconds(2), TimeSpan.FromSeconds(5), TimeSpan.FromSeconds(10)];

    /// <summary>A device that no longer answers must not keep the app from closing.</summary>
    internal static readonly TimeSpan CloseTimeout = TimeSpan.FromSeconds(5);

    private sealed class Entry(DeviceSession session)
    {
        public DeviceSession Session { get; } = session;

        /// <summary>
        /// Set from any thread once the device has left the bus. It may be back by the time the
        /// bus is read, looking as if it had never left, but its connection is dead.
        /// </summary>
        public volatile bool Lost;
    }

    private sealed class Failure
    {
        public int Attempts;
        public bool Waiting;
    }

    private readonly Func<IReadOnlyList<DeviceIdentifier>> _find;
    private readonly Func<DeviceIdentifier, Task<DeviceSession?>> _connect;
    private readonly Func<CloseResetOptions?> _closeOptions;
    private readonly Func<TimeSpan, Task> _wait;
    private readonly DeviceWatcher? _watcher;
    private readonly CancellationTokenSource _disposing = new();

    private readonly List<Entry> _entries = [];
    private readonly Dictionary<DeviceIdentifier, Failure> _failures = [];
    private Task _sync = Task.CompletedTask;
    private bool _syncAgain;
    private bool _disposed;

    public IReadOnlyList<DeviceSession> Devices => _entries.Select(e => e.Session).ToList();

    public event Action<DeviceIdentifier>? Connecting;
    public event Action<DeviceSession>? Added;

    /// <summary>The exception is null when the driver found no device to connect to.</summary>
    public event Action<DeviceIdentifier, Exception?>? ConnectFailed;
    public event Action<DeviceSession>? Removed;

    /// <summary>
    /// Raised once the list matches what is plugged in, but for the failed connections, with the
    /// number of devices added.
    /// </summary>
    public event Action<int>? Synced;

    /// <summary>
    /// Awaited after <see cref="Removed"/> and before the session is disposed of, for whoever
    /// may still be writing to the device.
    /// </summary>
    public Func<DeviceSession, Task>? Release { get; set; }

    /// <param name="closeOptions">
    /// How to leave the devices on closing, or null when the user manages the lighting. In that
    /// case they are not reset on connecting either.
    /// </param>
    /// <param name="post">Runs an action on the thread the registry is used from.</param>
    public DeviceRegistry(Func<CloseResetOptions?> closeOptions, Action<Action> post)
    {
        _find = DeviceManager.FindLocalSupportedDevices;
        _connect = id => DeviceManager.ConnectDeviceAsync(id, resetDevices: closeOptions() != null);
        _closeOptions = closeOptions;
        _wait = delay => Task.Delay(delay, _disposing.Token);
        _watcher = new DeviceWatcher();
        _watcher.Changed += () => post(() => _ = SyncAsync());
    }

    /// <summary>Without a USB bus, for tests.</summary>
    internal DeviceRegistry(
        Func<IReadOnlyList<DeviceIdentifier>> find,
        Func<DeviceIdentifier, Task<DeviceSession?>> connect,
        Func<TimeSpan, Task> wait,
        Func<CloseResetOptions?> closeOptions)
    {
        _find = find;
        _connect = connect;
        _wait = wait;
        _closeOptions = closeOptions;
    }

    /// <summary>
    /// Watches the bus, then connects what is on it. In that order, so that a device plugged in
    /// meanwhile is not missed.
    /// </summary>
    public Task StartAsync()
    {
        _watcher?.Start();
        return SyncAsync();
    }

    /// <summary>
    /// Connects the devices that were plugged in and lets go of those that were unplugged. A
    /// call made while another runs makes it look at the bus once more, and shares its task.
    /// Never throws.
    /// </summary>
    /// <param name="retryFailed">Also tries at once the devices that failed to connect.</param>
    public Task SyncAsync(bool retryFailed = false)
    {
        if (retryFailed) _failures.Clear();

        _syncAgain = true;
        if (_sync.IsCompleted) _sync = RunAsync();
        return _sync;
    }

    private async Task RunAsync()
    {
        var added = 0;
        while (_syncAgain && !_disposed)
        {
            _syncAgain = false;
            try
            {
                added += await SyncOnceAsync();
            }
            catch (Exception ex)
            {
                Logger.Error(ex, "Failed to look for devices");
            }
        }

        if (!_disposed) Raise(() => Synced?.Invoke(added));
    }

    private async Task<int> SyncOnceAsync()
    {
        // Off this thread: it walks the USB bus.
        var present = (await Task.Run(_find)).Distinct().ToList();
        if (_disposed) return 0;

        // Before the arrivals, so a device plugged back in is let go of before it is connected.
        foreach (var entry in _entries.Where(e => e.Lost || !present.Contains(e.Session.DeviceId)).ToList())
        {
            await RemoveAsync(entry);
            if (_disposed) return 0;
        }

        foreach (var gone in _failures.Keys.Except(present).ToList()) _failures.Remove(gone);

        var added = 0;
        foreach (var id in present)
        {
            if (_entries.Any(e => e.Session.DeviceId.Equals(id))) continue;
            if (_failures.TryGetValue(id, out var failure) && (failure.Waiting || failure.Attempts > RetryDelays.Count)) continue;

            if (await ConnectAsync(id)) added++;
            if (_disposed) return added;
        }
        return added;
    }

    private async Task<bool> ConnectAsync(DeviceIdentifier id)
    {
        Raise(() => Connecting?.Invoke(id));

        DeviceSession? session = null;
        Exception? error = null;
        try
        {
            session = await _connect(id);
        }
        catch (Exception ex)
        {
            error = ex;
        }

        if (_disposed)
        {
            // Too late for Dispose to have closed it.
            if (session != null) CloseAndDispose(session);
            return false;
        }

        if (session == null)
        {
            Logger.Error(error, $"Failed to connect {id.Description}");
            RetryLater(id);
            Raise(() => ConnectFailed?.Invoke(id, error));
            return false;
        }

        _failures.Remove(id);
        var entry = new Entry(session);
        session.Disconnected += (_, _) => entry.Lost = true;
        _entries.Add(entry);
        Logger.Info($"Connected {session.DisplayName}");
        Raise(() => Added?.Invoke(session));
        return true;
    }

    private async void RetryLater(DeviceIdentifier id)
    {
        if (!_failures.TryGetValue(id, out var failure)) _failures[id] = failure = new Failure();

        if (failure.Attempts++ >= RetryDelays.Count)
        {
            Logger.Warn($"Giving up on {id.Description} until it is plugged in again");
            return;
        }

        failure.Waiting = true;
        try
        {
            await _wait(RetryDelays[failure.Attempts - 1]);
        }
        catch (OperationCanceledException)
        {
            return;
        }
        failure.Waiting = false;

        // Unplugged meanwhile, or already tried again on request.
        if (_disposed || !_failures.TryGetValue(id, out var current) || current != failure) return;
        _ = SyncAsync();
    }

    private async Task RemoveAsync(Entry entry)
    {
        _entries.Remove(entry);
        Logger.Info($"Disconnected {entry.Session.DisplayName}");
        Raise(() => Removed?.Invoke(entry.Session));

        try
        {
            if (Release != null) await Release(entry.Session);
        }
        catch (Exception ex)
        {
            Logger.Error(ex, $"Failed to release {entry.Session.DisplayName}");
        }

        // Off this thread: it waits for the read in progress to end.
        try { await Task.Run(entry.Session.Dispose); }
        catch (Exception ex) { Logger.Warn(ex, "Error disposing removed device"); }
    }

    /// <summary>A failing subscriber must not cost the other devices their connection.</summary>
    private static void Raise(Action raise)
    {
        try { raise(); }
        catch (Exception ex) { Logger.Error(ex, "A device event handler failed"); }
    }

    private void CloseAndDispose(DeviceSession session)
    {
        try
        {
            if (_closeOptions() is { } options) session.Close(options);
        }
        catch (Exception ex)
        {
            Logger.Warn(ex, $"Error closing {session.DisplayName}");
        }

        try { session.Dispose(); }
        catch (Exception ex) { Logger.Warn(ex, $"Error disposing {session.DisplayName}"); }
    }

    /// <summary>Stops watching, then turns the devices off and disconnects them.</summary>
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;

        _watcher?.Dispose();
        _disposing.Cancel();

        // Together and off this thread, which only waits so long for them.
        var closing = _entries.Select(e => Task.Run(() => CloseAndDispose(e.Session))).ToArray();
        if (!Task.WaitAll(closing, CloseTimeout))
            Logger.Warn("Some devices did not close in time");
        _entries.Clear();
    }
}
