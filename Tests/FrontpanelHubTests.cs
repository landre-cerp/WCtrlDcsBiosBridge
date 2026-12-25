using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class FrontpanelHubTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public Action? OnReset;

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state) { }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) { }
        public void Reset() => OnReset?.Invoke();
    }

    private sealed class FakeRenderer : FrontpanelRenderer
    {
        public Action? OnInvalidate;
        public int Rendered;

        public FakeRenderer() : base(new List<IFrontpanelAdapter>(), manageLighting: true) { }

        public override void Invalidate()
        {
            base.Invalidate();
            OnInvalidate?.Invoke();
        }

        public override void RenderDisplay(FlightDeckState model) { }
        public override void RenderLeds(FlightDeckState model) => Rendered++;
    }

    /// <summary>
    /// A CDU plugged in or out attaches another model while the render loop runs. A frame rendered
    /// after the invalidation and before the reset would be blanked yet remembered as shown.
    /// </summary>
    [Fact]
    public void NoFrameIsRenderedBetweenTheInvalidationAndTheReset()
    {
        var adapter = new FakeAdapter();
        var renderer = new FakeRenderer();
        using var hub = new FrontpanelHub(new[] { adapter }, new[] { renderer }, manageLighting: true);

        int? renderedAtReset = null;
        adapter.OnReset = () => renderedAtReset ??= renderer.Rendered;

        // From another thread, as the timer does: the lock lets its own thread back in.
        renderer.OnInvalidate = () =>
        {
            var tick = new Thread(hub.RenderTick);
            tick.Start();
            tick.Join();
        };

        hub.Attach(new FlightDeckState());

        Assert.Equal(0, renderedAtReset);
    }
}
