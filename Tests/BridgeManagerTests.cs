using System.Reflection;
using WCtrlDcsBiosBridge.Config;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Devices.Cdu;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

/// <summary>Runs the bridge on a CDU of its own, with DCS never there.</summary>
public class BridgeManagerTests
{
    private static readonly TimeSpan Patience = TimeSpan.FromSeconds(10);

    /// <summary>A CDU that records the threads it is written to from.</summary>
    public class RecordingCdu : DeviceTesterTests.FakeCdu
    {
        public readonly HashSet<int> Threads = [];
        public readonly TaskCompletionSource Drawn = new(TaskCreationOptions.RunContinuationsAsynchronously);

        protected override object? Invoke(MethodInfo? method, object?[]? args)
        {
            lock (Threads) Threads.Add(Environment.CurrentManagedThreadId);
            var result = base.Invoke(method, args);
            if (method!.Name == nameof(ICdu.RefreshDisplay))
            {
                Drawn.TrySetResult();
            }
            return result;
        }
    }

    private static (CduSession Session, RecordingCdu Cdu) NewCdu(DeviceIdentifier? id = null)
    {
        var cdu = DispatchProxy.Create<ICdu, RecordingCdu>();
        return (new CduSession(cdu, id ?? SupportedDevices.AllSupportedDevices[0], "CDU"), (RecordingCdu)(object)cdu);
    }

    /// <summary>
    /// Blocks its thread throughout, as the window does while closing: a bridge that needed that
    /// thread for anything would never draw nor stop.
    /// </summary>
    [Fact]
    public void TheBridge_NeverNeedsTheThreadThatStartedIt()
    {
        var (session, cdu) = NewCdu();
        Exception? failure = null;

        var window = new Thread(() =>
        {
            try
            {
                SynchronizationContext.SetSynchronizationContext(new NeverRuns());
                using var bridge = new BridgeManager(_ => { });
                _ = bridge.StartAsync([session], new UserOptions(), new DcsBiosConfig());
                Assert.True(bridge.IsLoopActive);
                Assert.True(cdu.Drawn.Task.Wait(Patience), "nothing was drawn");

                bridge.Stop();

                Assert.False(bridge.IsLoopActive);
                Assert.DoesNotContain(Environment.CurrentManagedThreadId, cdu.Threads);
                Assert.Equal(0, cdu.Set(nameof(ICdu.BacklightBrightnessPercent)));   // closed
            }
            catch (Exception ex) { failure = ex; }
        });
        window.Start();
        Assert.True(window.Join(Patience + Patience));
        Assert.Null(failure);
    }

    private sealed class NeverRuns : SynchronizationContext
    {
        public override void Post(SendOrPostCallback d, object? state) { }
    }

    [Fact]
    public async Task ADevicePluggedInWhileTheBridgeStarts_JoinsIt()
    {
        var (first, _) = NewCdu();
        var (second, secondCdu) = NewCdu(SupportedDevices.AllSupportedDevices[1]);
        using var connecting = new ManualResetEventSlim();
        using var bridge = new BridgeManager(_ => connecting.Wait(Patience));

        var run = bridge.StartAsync([first], new UserOptions(), new DcsBiosConfig());
        bridge.AddDevice(second);
        connecting.Set();
        await secondCdu.Drawn.Task.WaitAsync(Patience);

        bridge.Stop();
        await Assert.ThrowsAnyAsync<OperationCanceledException>(() => run);
    }

    [Fact]
    public async Task ARemovedDevice_IsNotWrittenToOnceReleased()
    {
        var (kept, _) = NewCdu();
        var (removed, removedCdu) = NewCdu(SupportedDevices.AllSupportedDevices[1]);
        using var bridge = new BridgeManager(_ => { });
        _ = bridge.StartAsync([kept, removed], new UserOptions(), new DcsBiosConfig());
        await removedCdu.Drawn.Task.WaitAsync(Patience);

        await bridge.RemoveDevice(removed.DeviceId).WaitAsync(Patience);
        removedCdu.Calls.Clear();
        bridge.Stop();

        Assert.Empty(removedCdu.Calls);
        // The loop is over, yet nobody is left waiting.
        await bridge.RemoveDevice(kept.DeviceId).WaitAsync(Patience);
    }

    [Fact]
    public async Task AFailedStart_ClosesTheDevicesAndReachesTheCaller()
    {
        var (session, cdu) = NewCdu();
        using var bridge = new BridgeManager(_ => throw new IOException("port in use"));

        await Assert.ThrowsAsync<IOException>(() => bridge.StartAsync([session], new UserOptions(), new DcsBiosConfig()));

        Assert.False(bridge.IsLoopActive);
        Assert.Contains(nameof(ICdu.ClearFramebuffer), cdu.Calls);
    }
}
