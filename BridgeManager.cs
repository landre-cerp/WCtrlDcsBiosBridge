using ClassLibraryCommon;
using DCS_BIOS;
using DCS_BIOS.ControlLocator;
using NLog;
using WwDevicesDotNet;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Devices.Cdu;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Services;

namespace WCtrlDcsBiosBridge;

/// <summary>
/// Manages the DCS-BIOS bridge lifecycle
/// </summary>
public class BridgeManager : IDisposable
{
    private static readonly Logger Logger = LogManager.GetCurrentClassLogger();

    /// <summary>
    /// True while the bridge loop is active and DCS-BIOS is connected, including the
    /// phase where the bridge is waiting for a supported aircraft to be loaded.
    /// Becomes <c>false</c> only after <see cref="Stop"/> is called.
    /// Use <see cref="IsLoopActive"/> to distinguish "loop started at all" from
    /// "aircraft listeners are currently running" (see <see cref="Contexts"/>).
    /// </summary>
    public bool IsStarted { get => _isStarted; private set => _isStarted = value; }
    private volatile bool _isStarted;

    /// <summary>
    /// True for the entire bridge lifetime — from the moment <see cref="StartAsync"/> is called
    /// (the waiting phase included) until the devices are let go of. Hot-plug commands are only
    /// meaningful, and shutdown only needs to call <see cref="Stop"/>, while this is true.
    /// </summary>
    public bool IsLoopActive { get => _isLoopActive; private set => _isLoopActive = value; }
    private volatile bool _isLoopActive;

    /// <summary>
    /// How long <see cref="Stop"/> waits for the loop to finish what it is sending. A font takes
    /// a moment; a device that no longer answers must not keep the app from closing.
    /// </summary>
    private static readonly TimeSpan StopTimeout = TimeSpan.FromSeconds(5);

    private readonly Action<DcsBiosConfig>? _connectToDcsBios;
    private CancellationTokenSource? _stopping;
    private Task? _loop;

    /// <summary>
    /// Ends once the bridge no longer touches the devices, which can be after
    /// <see cref="Stop"/> has given up waiting for it.
    /// </summary>
    internal Task Loop => _loop ?? Task.CompletedTask;

    public BridgeManager()
    {
    }

    /// <summary>Replaces the connection to DCS-BIOS, for tests.</summary>
    internal BridgeManager(Action<DcsBiosConfig> connectToDcsBios) => _connectToDcsBios = connectToDcsBios;

    internal List<CduDeviceContext>? Contexts { get; private set; }

    private DCSBIOS? dcsBios;
    private FrontpanelHub? frontpanelHub;
    private AircraftListener? headlessListener;
    private bool _manageLighting;
    private CloseResetOptions _closeReset = new(true, true);
    private bool _disposed = false;

    private UserOptions _options = new();
    private bool _switchWithSeat;

    private List<DeviceSession>? _devices;

    private AircraftDescriptor? _activeDescriptor;
    private AircraftListener? _modelSource;

    
    private readonly System.Collections.Concurrent.ConcurrentQueue<Action> _deviceCommands = new();
    private readonly object _signalLock = new();
    private TaskCompletionSource<bool> _deviceSignalTcs = new(TaskCreationOptions.RunContinuationsAsynchronously);

    private readonly object _waitingScreenLock = new();
    private bool _isWaiting;
    private string? _waitingUnsupportedName;
    private string? _dcsBiosVersion;

    /// <summary>
    /// Raised every time the detected aircraft changes (including on exit → null).
    /// The string is the raw DCS-BIOS name, or <c>null</c> when the user leaves a module.
    /// </summary>
    public event Action<string?>? DetectedAircraftChanged;

    /// <summary>Raised each time the listeners of the detected aircraft are running.</summary>
    public event Action? Running;

    /// <summary>
    /// Raised whenever the DCS-BIOS exporter version reported by DCS changes.
    /// The string is the version (e.g. "0.11.4"), or <c>null</c> when not yet known.
    /// </summary>
    public event Action<string?>? DcsBiosVersionChanged;

    /// <summary>
    /// Gets the number of devices the bridge is driving (CDUs + frontpanels)
    /// </summary>
    public int ActiveDeviceCount => (Contexts?.Count ?? 0) + (frontpanelHub?.Count ?? 0);

    /// <summary>
    /// Runs the bridge until it is stopped or fails. All of it, its writes to the devices
    /// included, happens away from the calling thread: a slow USB write must not freeze the
    /// window. Its events are raised there too.
    /// </summary>
    public async Task StartAsync(IReadOnlyList<DeviceSession> devices, UserOptions userOptions, DcsBiosConfig config, CancellationToken cancellationToken = default)
    {
        if (IsLoopActive)
            throw new InvalidOperationException("Bridge is already started");

        if (devices == null || !devices.Any())
            throw new ArgumentException("No devices provided");

        if (config == null)
            throw new ArgumentNullException(nameof(config));

        using var stopping = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        _stopping = stopping;

        // From here on, so that a device plugged in or out before the loop turns is queued for it.
        IsLoopActive = true;
        var connected = devices.ToList();
        _loop = Task.Run(() => RunAsync(connected, userOptions, config, stopping.Token));
        try
        {
            await _loop;
        }
        finally
        {
            _loop = null;
            _stopping = null;
        }
    }

    private async Task RunAsync(List<DeviceSession> devices, UserOptions userOptions, DcsBiosConfig config, CancellationToken cancellationToken)
    {
        try
        {
            _options = userOptions ?? new UserOptions();
            _manageLighting = !_options.DisableLightingManagement;
            _closeReset = CloseResetOptions.From(_options);
            _devices = devices;
            var cdus = _devices.OfType<CduSession>().ToList();

            _switchWithSeat = cdus.Count <= 1;

            // Left set when an earlier run stopped while waiting: the new contexts would be
            // taken to show the screen already.
            EndWaitingState();
            Contexts = cdus.Select(cdu => new CduDeviceContext(cdu, _options, _switchWithSeat)).ToList();

            frontpanelHub = new FrontpanelHub([], _manageLighting);
            foreach (var panel in _devices.OfType<FrontpanelSession>())
                AddFrontpanel(panel);
            Logger.Info($"Created {Contexts.Count} CDU context(s); frontpanel hub has {frontpanelHub.Count} device(s)");

            if (Contexts.Count == 0 && !frontpanelHub.HasFrontpanels)
            {
                throw new InvalidOperationException("No valid devices found.");
            }

            (_connectToDcsBios ?? ConnectToDcsBios)(config);

            using var detector = new DcsBiosAircraftDetector();
            detector.StartListening();

            using var versionProvider = new DcsBiosVersionProvider();
            versionProvider.VersionChanged += OnDcsBiosVersionChanged;
            versionProvider.StartListening();
            _dcsBiosVersion = versionProvider.CurrentVersion;

            while (!cancellationToken.IsCancellationRequested)
            {
                ShowWaitingScreens(null);
                DetectedAircraftChanged?.Invoke(null);

                AircraftDescriptor? descriptor = null;
                var nameTask = detector.WaitForChangeAsync(cancellationToken);
                while (descriptor == null)
                {
                    var deviceTask = DeviceSignalTask(cancellationToken);
                    if (await Task.WhenAny(nameTask, deviceTask) == deviceTask)
                    {
                        await deviceTask;               // observe cancellation
                        DrainDeviceCommands();           // add/remove while waiting (cases B/E)
                        continue;                        // nameTask still pending
                    }

                    var name = await nameTask;
                    DetectedAircraftChanged?.Invoke(name);

                    if (name == null)
                    {
                        ShowWaitingScreens(null);
                        nameTask = detector.WaitForChangeAsync(cancellationToken);
                        continue;
                    }

                    descriptor = AircraftRegistry.FindByDcsBiosName(name);
                    Logger.Info($"DCS-BIOS: '{name}' -> {descriptor?.DisplayName ?? "unsupported"}");

                    if (descriptor == null)
                    {
                        ShowWaitingScreens(name);
                        nameTask = detector.WaitForChangeAsync(cancellationToken);
                    }
                }

                EndWaitingState();
                var changeTask = detector.WaitForChangeAsync(cancellationToken);

                var multipleCdus = Contexts.Count > 1;

                if (descriptor.HasSeatSelection && multipleCdus)
                {
                    foreach (var ctx in Contexts)
                        ctx.ShowSeatSelectionScreen(descriptor);

                    var selectionTask = Task.WhenAny(
                        Contexts.Select(c => c.SelectionTask.WaitAsync(cancellationToken)));

                    var winner = await Task.WhenAny(selectionTask, changeTask);
                    if (winner == changeTask)
                    {
                        Logger.Info("Aircraft changed during seat selection, resetting bridge.");
                        foreach (var ctx in Contexts)
                            ctx.ResetForNewCycle();
                        continue;
                    }

                    var firstDone = await selectionTask;
                    var firstChoice = await firstDone;

                    var oppositeSeat = !firstChoice.IsPilot;
                    foreach (var ctx in Contexts.Where(c => !c.IsSelectedAircraft))
                        ctx.SetAircraftSelection(new AircraftSelection(descriptor.ModuleId, oppositeSeat));
                }
                else
                {
                    foreach (var ctx in Contexts)
                        ctx.SetAircraftSelection(new AircraftSelection(descriptor.ModuleId, true));
                }

                foreach (var ctx in Contexts)
                    ctx.StartBridge();

                _activeDescriptor = descriptor;
                RefreshFrontpanelSource();

                IsStarted = true;
                Logger.Info($"Bridge running with {ActiveDeviceCount} device(s)");
                Running?.Invoke();

                while (true)
                {
                    var deviceTask = DeviceSignalTask(cancellationToken);
                    if (await Task.WhenAny(changeTask, deviceTask) == changeTask)
                    {
                        await changeTask;   // observe result / cancellation
                        break;
                    }

                    await deviceTask;        // observe cancellation
                    DrainDeviceCommands();   // add/remove while running (cases C/F)
                }
                Logger.Info("Aircraft changed, resetting bridge.");

                _activeDescriptor = null;
                StopListeners();
                foreach (var ctx in Contexts)
                    ctx.ResetForNewCycle();
            }
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            Logger.Error(ex, "Failed to start bridge");
            throw;
        }
        finally
        {
            TearDown();
            IsLoopActive = false;

            // The loop is the only one to apply device commands. Run what is left so a caller
            // awaiting a removal is released: with the contexts gone there is nothing to
            // detach, and the commands return early.
            DrainDeviceCommands();
        }
    }

    /// <summary>
    /// Renders the waiting screen on every CDU with the current DCS-BIOS version,
    /// and records the waiting state so a background version update can redraw it.
    /// The panels are only cleared on entering that state, and a screen already up is left alone.
    /// Serialized via <see cref="_waitingScreenLock"/> against the version callback.
    /// </summary>
    private void ShowWaitingScreens(string? unsupportedName)
    {
        if (Contexts == null) return;

        lock (_waitingScreenLock)
        {
            var alreadyWaiting = _isWaiting;
            if (alreadyWaiting && _waitingUnsupportedName == unsupportedName) return;

            _isWaiting = true;
            _waitingUnsupportedName = unsupportedName;
            foreach (var ctx in Contexts)
            {
                if (alreadyWaiting)
                    ctx.UpdateWaitingScreen(unsupportedName, _dcsBiosVersion);
                else
                    ctx.ShowWaitingScreen(unsupportedName, _dcsBiosVersion);
            }
        }
    }

    /// <summary>
    /// Leaves the waiting state so a late DCS-BIOS version update no longer
    /// redraws the (now superseded) waiting screen.
    /// </summary>
    private void EndWaitingState()
    {
        lock (_waitingScreenLock)
        {
            _isWaiting = false;
            _waitingUnsupportedName = null;
        }
    }

    /// <summary>
    /// Caches the latest DCS-BIOS version, forwards it to the UI, and—if a CDU is
    /// still showing the waiting screen—redraws it so the version appears live.
    /// </summary>
    private void OnDcsBiosVersionChanged(string? version)
    {
        lock (_waitingScreenLock)
        {
            _dcsBiosVersion = version;

            if (_isWaiting && Contexts != null)
            {
                foreach (var ctx in Contexts)
                    ctx.UpdateWaitingScreen(_waitingUnsupportedName, _dcsBiosVersion);
            }
        }

        DcsBiosVersionChanged?.Invoke(version);
    }

    /// <summary>
    /// Stops the bridge. Returns once it no longer touches the devices, or after
    /// <see cref="StopTimeout"/>.
    /// </summary>
    public void Stop()
    {
        if (_loop is not { } loop) return;

        _stopping?.Cancel();

        // Its outcome is for the caller of StartAsync.
        if (Task.WaitAny([loop], StopTimeout) < 0)
            Logger.Warn("The bridge did not stop in time");
    }

    /// <summary>Lets go of everything, on the loop so that nothing else is drawing.</summary>
    private void TearDown()
    {
        try
        {
            try { dcsBios?.Shutdown(); }
            catch (Exception ex) { Logger.Error(ex, "Error shutting DCS-BIOS down"); }
            dcsBios = null;

            frontpanelHub?.Dispose();
            frontpanelHub = null;

            headlessListener?.Dispose();
            headlessListener = null;

            DisposeContexts();
        }
        catch (Exception ex)
        {
            Logger.Error(ex, "Error occurred while stopping bridge");
        }

        // Last, once nothing draws on the devices any more.
        CloseDevices();

        _activeDescriptor = null;
        _modelSource = null;
        IsStarted = false;
        Logger.Info("Bridge stopped");
    }

    private void CloseDevices()
    {
        foreach (var device in _devices ?? [])
        {
            try { device.Close(_manageLighting ? _closeReset : null); }
            catch (Exception ex) { Logger.Warn(ex, $"Failed to close {device.DisplayName} on stop"); }
        }
        _devices = null;
    }

    /// <summary>
    /// Stops aircraft listeners and detaches frontpanels, but keeps the
    /// DCS-BIOS connection and device contexts alive for the next cycle.
    /// </summary>
    private void StopListeners()
    {
        frontpanelHub?.Detach();

        headlessListener?.Dispose();
        headlessListener = null;
        _modelSource = null;
    }

    /// <summary>
    /// Ensures the frontpanel hub is driven by a valid model source while an aircraft is
    /// active: a CDU listener if any CDU is running, otherwise a headless listener created
    /// for a frontpanel-only setup. No-op while waiting or when there are no frontpanels.
    /// Call after the panel or the CDU set changes.
    /// </summary>
    private void RefreshFrontpanelSource()
    {
        if (frontpanelHub == null || !frontpanelHub.HasFrontpanels || _activeDescriptor == null)
            return;

        var source = Contexts?.FirstOrDefault(c => c.Listener != null)?.Listener;
        if (source == null)
        {
            if (headlessListener == null)
            {
                headlessListener = new AircraftListenerFactory().CreateListener(
                    new AircraftSelection(_activeDescriptor.ModuleId, true), null, _options, _switchWithSeat);
                headlessListener.Start();
            }
            source = headlessListener;
        }

        var changed = !ReferenceEquals(_modelSource, source);
        _modelSource = source;

        if (changed)
            frontpanelHub.Attach(source.FlightDeck);

        // Once a CDU drives the panels, the headless listener (if any) is redundant.
        if (!ReferenceEquals(source, headlessListener) && headlessListener != null)
        {
            headlessListener.Dispose();
            headlessListener = null;
        }
    }

    /// <summary>
    /// Queues a newly connected device to join the running bridge. Thread-safe.
    /// </summary>
    public void AddDevice(DeviceSession device)
    {
        if (device == null || _disposed) return;
        _deviceCommands.Enqueue(() => ApplyAddDevice(device));
        SignalDeviceChange();
    }

    /// <summary>
    /// Queues removal of a device that was unplugged. Thread-safe.
    /// </summary>
    /// <returns>
    /// A task that completes once the bridge no longer touches the device: its listener is
    /// stopped (any render tick in flight has finished) or its panel taken off the hub. Only
    /// then may the caller dispose of the device. It also completes if the bridge stops first.
    /// </returns>
    public Task RemoveDevice(DeviceIdentifier deviceId)
    {
        if (deviceId == null || _disposed) return Task.CompletedTask;

        var applied = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        _deviceCommands.Enqueue(() =>
        {
            try { ApplyRemoveDevice(deviceId); }
            finally { applied.TrySetResult(); }
        });
        SignalDeviceChange();

        // The loop may have ended, and run its last commands, just before this one was queued.
        if (!IsLoopActive) DrainDeviceCommands();
        return applied.Task;
    }

    /// <summary>Returns a task that completes when a device command is queued.</summary>
    private Task DeviceSignalTask(CancellationToken cancellationToken)
    {
        Task task;
        lock (_signalLock) { task = _deviceSignalTcs.Task; }
        return cancellationToken.CanBeCanceled ? task.WaitAsync(cancellationToken) : task;
    }

    private void SignalDeviceChange()
    {
        lock (_signalLock) { _deviceSignalTcs.TrySetResult(true); }
    }

    /// <summary>
    /// Applies every queued device command from the detection loop, then re-arms
    /// the signal. If a command slipped in just after draining, the signal is re-raised
    /// so the next wait returns immediately and no command is lost.
    /// </summary>
    private void DrainDeviceCommands()
    {
        while (_deviceCommands.TryDequeue(out var apply))
        {
            try { apply(); }
            catch (Exception ex) { Logger.Error(ex, "Failed to apply a device hot-plug command"); }
        }

        lock (_signalLock)
        {
            if (_deviceSignalTcs.Task.IsCompleted)
                _deviceSignalTcs = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        }

        if (!_deviceCommands.IsEmpty) SignalDeviceChange();
    }

    private void ApplyAddDevice(DeviceSession device)
    {
        if (_devices == null || Contexts == null) return;
        if (_devices.Any(d => d.DeviceId.Equals(device.DeviceId)))
        {
            Logger.Warn($"Ignoring duplicate hot-plug add for {device.DisplayName}");
            return;
        }
        _devices.Add(device);

        if (device is CduSession cdu)
            AddCduContext(cdu);
        else if (device is FrontpanelSession panel)
        {
            AddFrontpanel(panel);
            RefreshFrontpanelSource();
        }

        Logger.Info($"Hot-plug add applied: {device.DisplayName}; now {ActiveDeviceCount} device(s)");
    }

    private void ApplyRemoveDevice(DeviceIdentifier deviceId)
    {
        if (_devices == null || Contexts == null) return;

        var device = _devices.FirstOrDefault(d => d.DeviceId.Equals(deviceId));
        if (device == null) return;
        _devices.Remove(device);

        if (device is CduSession cdu)
            RemoveCduContext(cdu);
        else if (device is FrontpanelSession panel)
            RemoveFrontpanel(panel);

        Logger.Info($"Hot-plug remove applied: {device.DisplayName}; now {ActiveDeviceCount} device(s)");
    }

    private void AddCduContext(CduSession cdu)
    {
        // Seat-switch mode applies only when this becomes the single CDU
        // (option (a): existing contexts keep their captured mode).
        var ctx = new CduDeviceContext(cdu, _options, switchWithSeat: Contexts!.Count == 0);

        lock (_waitingScreenLock)
            Contexts.Add(ctx);

        if (_activeDescriptor == null)
        {
            // Waiting state: show the same waiting screen the other CDUs display.
            lock (_waitingScreenLock)
                ctx.ShowWaitingScreen(_waitingUnsupportedName, _dcsBiosVersion);
            return;
        }

        // Running state: join the active aircraft.
        if (_activeDescriptor.HasSeatSelection && Contexts.Count > 1)
        {
            ctx.ShowSeatSelectionScreen(_activeDescriptor);

            // The seat is chosen on a device-input thread; go back through
            // the loop to start the listener (keeps screen rebuilds one at a time).
            ctx.SelectionTask.ContinueWith(t =>
            {
                if (t.IsCompletedSuccessfully)
                {
                    _deviceCommands.Enqueue(() => StartHotAddedContext(ctx));
                    SignalDeviceChange();
                }
            }, TaskScheduler.Default);
        }
        else
        {
            ctx.SetAircraftSelection(new AircraftSelection(_activeDescriptor.ModuleId, true));
            StartHotAddedContext(ctx);
        }
    }

    private void StartHotAddedContext(CduDeviceContext ctx)
    {
        if (_activeDescriptor == null) return;   // aircraft changed before the seat pick
        if (!Contexts!.Contains(ctx)) return;    // context was removed (device unplugged) meanwhile

        ctx.StartBridge();
        // A CDU now exists; prefer its listener over any headless frontpanel source.
        RefreshFrontpanelSource();
    }

    private void RemoveCduContext(CduSession cdu)
    {
        var ctx = Contexts!.FirstOrDefault(c => ReferenceEquals(c.Session, cdu));
        if (ctx == null) return;

        var wasSource = ctx.Listener != null && ReferenceEquals(_modelSource, ctx.Listener);

        lock (_waitingScreenLock)
            Contexts!.Remove(ctx);
        ctx.Dispose();   // disposes its listener; the USB device is closed by the owner

        if (wasSource)
        {
            _modelSource = null;       // force a re-pick (another CDU, or headless)
            RefreshFrontpanelSource();
        }
    }

    /// <summary>Hands a panel to the hub, which leaves the panels it already has alone.</summary>
    private void AddFrontpanel(FrontpanelSession panel)
    {
        if (panel.Adapter == null)
        {
            Logger.Warn($"Unknown frontpanel type, skipping: {panel.Frontpanel.GetType().Name}");
            return;
        }

        frontpanelHub!.Add(panel.Adapter);
        Logger.Info($"Added frontpanel adapter: {panel.Adapter.DisplayName}");
    }

    private void RemoveFrontpanel(FrontpanelSession panel)
    {
        if (panel.Adapter == null) return;

        frontpanelHub!.Remove(panel.Adapter);

        // An empty hub lets go of its model, so the next panel has to attach one again.
        if (!frontpanelHub.HasFrontpanels) _modelSource = null;
    }

    private void ConnectToDcsBios(DcsBiosConfig config)
    {
        DCSAircraft.Init();
        DCSAircraft.FillModulesListFromDcsBios(config.DcsBiosJsonLocation, true);
        DCSBIOSControlLocator.JSONDirectory = config.DcsBiosJsonLocation;

        dcsBios = new DCSBIOS(config.ReceiveFromIpUdp, config.SendToIpUdp,
                             config.ReceivePortUdp, config.SendPortUdp,
                             DcsBiosNotificationMode.Parse);

        if (!dcsBios.HasLastException())
        {
            if (!dcsBios.IsRunning)
            {
                dcsBios.Startup();
            }
            Logger.Info("DCS-BIOS started successfully.");
        }
        else
        {
            var exception = dcsBios.GetLastException();
            Logger.Error(exception);
            throw exception;
        }
    }

    private void DisposeContexts()
    {
        if (Contexts != null)
        {
            foreach (var ctx in Contexts)
                ctx?.Dispose();
            Contexts = null;
        }
    }

    public void Dispose()
    {
        Dispose(true);
        GC.SuppressFinalize(this);
    }

    protected virtual void Dispose(bool disposing)
    {
        if (_disposed)
            return;

        if (disposing)
        {
            if (IsLoopActive)
            {
                try
                {
                    Stop();
                }
                catch (Exception ex)
                {
                    Logger.Error(ex, "Error stopping bridge during dispose");
                }
            }
        }

        _disposed = true;
    }
}
