using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.FcuAndEfis;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class FcuEfisRendererTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public FcuEfisState? Last;

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state) => Last = (FcuEfisState)state;
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) { }
        public void Reset() { }
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void TheDotsShowWhatTheAutopilotModeHolds(bool heading, bool altitude)
    {
        var adapter = new FakeAdapter();
        var renderer = new FcuEfisRenderer(new[] { adapter }, manageLighting: false);

        renderer.RenderDisplay(new FlightDeckState { HeadingHold = heading, AltitudeHold = altitude });

        Assert.Equal(heading, adapter.Last!.HeadingManaged);
        Assert.Equal(altitude, adapter.Last.AltitudeManaged);
        Assert.False(adapter.Last.SpeedManaged);
    }

    [Fact]
    public void AFlightPathAngleReplacesTheVerticalSpeed()
    {
        var adapter = new FakeAdapter();
        var renderer = new FcuEfisRenderer(new[] { adapter }, manageLighting: false);
        var model = new FlightDeckState { VerticalSpeed = -1200, FlightPathAngle = -68 };

        renderer.RenderDisplay(model);
        Assert.Equal((-68, true), (adapter.Last!.VerticalSpeed, adapter.Last.VsIsFpa));

        model.FlightPathAngle = null;
        renderer.RenderDisplay(model);
        Assert.Equal((-1200, false), (adapter.Last.VerticalSpeed, adapter.Last.VsIsFpa));
    }

    [Fact]
    public void SpdMachSwitchesTheSpeedToMachAndBack()
    {
        var adapter = new FakeAdapter();
        var renderer = new FcuEfisRenderer(new[] { adapter }, manageLighting: false);
        var model = new FlightDeckState { Speed = 250, Mach = 47 };
        renderer.OnAttach(model);

        renderer.OnControl("FcuSpdMach");
        renderer.RenderDisplay(model);
        Assert.Equal((47, true), (adapter.Last!.Speed, adapter.Last.SpeedIsMach));

        renderer.OnControl("FcuSpdMach");
        renderer.RenderDisplay(model);
        Assert.Equal((250, false), (adapter.Last.Speed, adapter.Last.SpeedIsMach));
    }
}
