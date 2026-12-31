using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

/// <summary>Runs the registry against a list standing for the USB bus.</summary>
public sealed class DeviceRegistryTests : IDisposable
{
    private sealed class FakeSession(DeviceIdentifier id) : DeviceSession(id, id.Description)
    {
        public bool Closed;
        public bool Disposed;
        public ManualResetEventSlim? Stuck;

        public override event EventHandler? Disconnected;
        public void Disconnect() => Disconnected?.Invoke(this, EventArgs.Empty);

        internal override void Initialise() { }
        internal override void Close(CloseResetOptions? options) 
        {
            Stuck?.Wait();
            Closed = true;
        }
        public override void Dispose() => Disposed = true;
    }

    private static readonly DeviceIdentifier Captain = Mcdu(DeviceUser.Captain);
    private static readonly DeviceIdentifier FirstOfficer = Mcdu(DeviceUser.FirstOfficer);

    private static DeviceIdentifier Mcdu(DeviceUser user) =>
        new($"MCDU {user}", 0x4098, 0xBB36, Device.WinctrlMcdu, user, DeviceType.AirbusA320Mcdu);

    private readonly List<DeviceIdentifier> _bus = [];
    private readonly HashSet<DeviceIdentifier> _refusing = [];
    private readonly List<string> _log = [];
    private readonly List<(TimeSpan Delay, TaskCompletionSource Over)> _waits = [];
    private readonly DeviceRegistry _registry;
    private Func<DeviceIdentifier, Task<DeviceSession?>> _connect;

    public DeviceRegistryTests()
    {
        _connect = id => _refusing.Contains(id)
            ? throw new IOException("busy")
            : Task.FromResult<DeviceSession?>(new FakeSession(id));

        _registry = new DeviceRegistry(() => _bus.ToList(), id => _connect(id), Wait, () => new CloseResetOptions(true, true), post: action => action());
        _registry.Added += d => _log.Add($"+{d.DeviceId.DeviceUser}");
        _registry.Removed += d => _log.Add($"-{d.DeviceId.DeviceUser}");
        _registry.ConnectFailed += (id, _) => _log.Add($"!{id.DeviceUser}");
        _registry.Synced += added => _log.Add($"synced {added}");
    }

    private Task Wait(TimeSpan delay)
    {
        var over = new TaskCompletionSource();
        _waits.Add((delay, over));
        return over.Task;
    }

    /// <summary>Ends the last wait, and the attempt it was for.</summary>
    private Task EndWait()
    {
        _waits[^1].Over.SetResult();
        return _registry.SyncAsync();
    }

    public void Dispose() => _registry.Dispose();

    [Fact]
    public async Task StartingAndPluggingIn_TakeTheSamePath()
    {
        _bus.Add(Captain);
        await _registry.StartAsync();
        _bus.Add(FirstOfficer);
        await _registry.SyncAsync();
        await _registry.SyncAsync();

        Assert.Equal(["+Captain", "synced 1", "+FirstOfficer", "synced 1", "synced 0"], _log);
        Assert.Equal([Captain, FirstOfficer], _registry.Devices.Select(d => d.DeviceId));
    }

    /// <summary>The bridge starts on this event, and must know every CDU by then.</summary>
    [Fact]
    public async Task Synced_ComesAfterTheLastDevice()
    {
        _bus.AddRange([Captain, FirstOfficer]);

        await _registry.StartAsync();

        Assert.Equal(["+Captain", "+FirstOfficer", "synced 2"], _log);
    }

    [Fact]
    public async Task AnUnpluggedDevice_IsReleasedBeforeItIsDisposedOf()
    {
        _bus.AddRange([Captain, FirstOfficer]);
        await _registry.StartAsync();
        var session = (FakeSession)_registry.Devices[0];
        bool? disposedAtRelease = null;
        _registry.Release = d =>
        {
            disposedAtRelease = ((FakeSession)d).Disposed;
            return Task.CompletedTask;
        };

        _bus.Remove(Captain);
        await _registry.SyncAsync();

        Assert.False(disposedAtRelease);
        Assert.True(session.Disposed);
        Assert.False(session.Closed);   // it is gone, there is nothing to write to
        Assert.Equal([FirstOfficer], _registry.Devices.Select(d => d.DeviceId));
    }

    /// <summary>Unplugged and plugged back in between two looks at the bus.</summary>
    [Fact]
    public async Task AFastReplug_ReplacesTheDeadConnection()
    {
        _bus.Add(Captain);
        await _registry.StartAsync();
        var first = (FakeSession)_registry.Devices[0];
        _log.Clear();
        var synced = new TaskCompletionSource();
        _registry.Synced += _ => synced.TrySetResult();

        // Nothing else asks for a sync: the driver may notice after the bus has settled.
        first.Disconnect();
        first.Disconnect();
        await synced.Task.WaitAsync(TimeSpan.FromSeconds(10));

        Assert.Equal(["-Captain", "+Captain", "synced 1"], _log);
        Assert.True(first.Disposed);
        Assert.NotSame(first, Assert.Single(_registry.Devices));
    }

    [Fact]
    public async Task AFailedConnection_IsTriedAgainWithoutHoldingUpTheOthers()
    {
        _bus.AddRange([Captain, FirstOfficer]);
        _refusing.Add(Captain);
        await _registry.StartAsync();
        Assert.Equal(["!Captain", "+FirstOfficer", "synced 1"], _log);

        // Another change on the bus does not cut the wait short.
        await _registry.SyncAsync();
        Assert.Single(_log, "!Captain");

        _refusing.Clear();
        await EndWait();

        Assert.Contains("+Captain", _log);
        Assert.Equal(2, _registry.Devices.Count);
        Assert.Single(_waits);
    }

    [Fact]
    public async Task ADeviceThatKeepsFailing_IsLeftAloneUntilPluggedInAgainOrAskedFor()
    {
        _bus.Add(Captain);
        _refusing.Add(Captain);
        await _registry.StartAsync();
        for (var i = 0; i < DeviceRegistry.RetryDelays.Count; i++) await EndWait();

        Assert.Equal(DeviceRegistry.RetryDelays, _waits.Select(w => w.Delay));
        await _registry.SyncAsync();
        Assert.Equal(1 + DeviceRegistry.RetryDelays.Count, _log.Count(l => l == "!Captain"));

        _log.Clear();
        await _registry.SyncAsync(retryFailed: true);
        Assert.Contains("!Captain", _log);

        _bus.Clear();
        await _registry.SyncAsync();
        _bus.Add(Captain);
        _refusing.Clear();
        await _registry.SyncAsync();
        Assert.Single(_registry.Devices);
    }

    [Fact]
    public async Task TwoDevicesOfTheSameModel_AreConnectedOnce()
    {
        _bus.AddRange([Captain, Mcdu(DeviceUser.Captain)]);

        await _registry.StartAsync();

        Assert.Single(_registry.Devices);
    }

    [Fact]
    public async Task Dispose_ClosesTheDevicesEvenOneStillConnecting()
    {
        _bus.Add(Captain);
        await _registry.StartAsync();
        var connected = (FakeSession)_registry.Devices[0];

        var late = new FakeSession(FirstOfficer);
        var connecting = new TaskCompletionSource();
        var arrival = new TaskCompletionSource<DeviceSession?>();
        _connect = _ => { connecting.SetResult(); return arrival.Task; };
        _bus.Add(FirstOfficer);
        var sync = _registry.SyncAsync();
        await connecting.Task;

        var closing = Task.Run(_registry.Dispose);
        Assert.True(SpinWait.SpinUntil(() => connected.Disposed, TimeSpan.FromSeconds(10)));
        arrival.SetResult(late);
        await closing;
        await sync;

        Assert.All([connected, late], s => Assert.True(s.Closed && s.Disposed));
        Assert.DoesNotContain("+FirstOfficer", _log);
        Assert.Empty(_registry.Devices);
    }

    [Fact]
    public async Task Dispose_DoesNotWaitForeverForADeviceThatHangs()
    {
        _bus.AddRange([Captain, FirstOfficer]);
        await _registry.StartAsync();
        var hanging = (FakeSession)_registry.Devices[0];
        var other = (FakeSession)_registry.Devices[1];
        _registry.CloseTimeout = TimeSpan.FromMilliseconds(200);
        using var stuck = hanging.Stuck = new ManualResetEventSlim();

        var closing = Task.Run(_registry.Dispose);
        try
        {
            await closing.WaitAsync(TimeSpan.FromSeconds(10));
            Assert.True(other.Closed && other.Disposed);
            Assert.False(hanging.Closed);
        }
        finally { stuck.Set(); }
    }

    /// <summary>The bridge did not stop in time and may still be writing.</summary>
    [Fact]
    public async Task Dispose_LeavesTheDevicesToTheirUserUntilItIsDone()
    {
        _bus.Add(Captain);
        await _registry.StartAsync();
        var session = (FakeSession)_registry.Devices[0];
        _registry.CloseTimeout = TimeSpan.FromMilliseconds(100);
        var bridge = new TaskCompletionSource();

        _registry.Dispose(bridge.Task);
        Assert.False(session.Closed || session.Disposed);

        bridge.SetException(new IOException());
        Assert.True(SpinWait.SpinUntil(() => session.Disposed, TimeSpan.FromSeconds(10)));
        Assert.True(session.Closed);
    }

    [Fact]
    public async Task AFailingSubscriber_DoesNotCostTheOtherDevicesTheirConnection()
    {
        _bus.AddRange([Captain, FirstOfficer]);
        _registry.Added += _ => throw new InvalidOperationException();

        await _registry.StartAsync();

        Assert.Equal(2, _registry.Devices.Count);
    }
}
