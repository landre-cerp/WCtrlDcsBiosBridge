using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.Pap3;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class Pap3RendererTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public readonly List<string?> Speeds = new();
        public Pap3State? Last;

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state)
        {
            Last = (Pap3State)state;
            Speeds.Add(Last.SpeedDisplay);
        }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) { }
        public void Reset() { }
    }

    private readonly FakeAdapter _adapter = new();
    private readonly Pap3Renderer _renderer;

    public Pap3RendererTests() => _renderer = new Pap3Renderer(new[] { _adapter }, manageLighting: true);

    [Fact]
    public void AnUnchangedFrameIsSentOnce()
    {
        var model = new FlightDeckState { Speed = 250 };

        _renderer.RenderDisplay(model);
        _renderer.RenderDisplay(model);

        Assert.Equal(new[] { "250" }, _adapter.Speeds);
    }

    [Theory]
    [InlineData(-68, " 68 ", false)]
    [InlineData(5, " 05 ", true)]
    [InlineData(105, "105 ", true)]
    public void AFlightPathAngleReplacesTheVerticalSpeed(int tenths, string digits, bool positive)
    {
        var model = new FlightDeckState { VerticalSpeed = -1200, FlightPathAngle = tenths };
        _renderer.RenderDisplay(model);
        Assert.Equal((digits, positive, true),
            (_adapter.Last!.VerticalSpeedDisplay, _adapter.Last.VerticalSpeedPositive, _adapter.Last.VsIsFpa));

        model.FlightPathAngle = null;
        _renderer.RenderDisplay(model);
        Assert.Equal(("1200", false, false),
            (_adapter.Last.VerticalSpeedDisplay, _adapter.Last.VerticalSpeedPositive, _adapter.Last.VsIsFpa));
    }

    [Fact]
    public void EachWindowTriggersAFrameWhenItChanges()
    {
        var model = new FlightDeckState();
        _renderer.RenderDisplay(model);

        var changes = new Action[]
        {
            () => model.Speed = 250,
            () => model.Heading = 90,
            () => model.Altitude = 12000,
            () => model.VerticalSpeed = -500,
            () => model.PltCourse = 45,
            () => model.CplCourse = 270,
        };
        foreach (var change in changes)
        {
            var before = _adapter.Speeds.Count;
            change();
            _renderer.RenderDisplay(model);
            Assert.Equal(before + 1, _adapter.Speeds.Count);
        }

        var state = _adapter.Last!;
        Assert.Equal(250, state.Speed);
        Assert.Equal(90, state.Heading);
        Assert.Equal(12000, state.Altitude);
        Assert.Equal(-500, state.VerticalSpeed);
        Assert.Equal(45, state.PltCourseValue);
        Assert.Equal(270, state.CplCourseValue);
    }

    [Fact]
    public void ChangeOverSwitchesTheSpeedToMachAndBack()
    {
        var model = new FlightDeckState { Speed = 250, Mach = 47 };
        _renderer.OnAttach(model);

        _renderer.OnControl("CO");
        _renderer.RenderDisplay(model);
        Assert.True(_adapter.Last!.SpeedIsMach);

        _renderer.OnControl("CO");
        _renderer.RenderDisplay(model);
        Assert.False(_adapter.Last.SpeedIsMach);

        Assert.Equal(new[] { "047", "250" }, _adapter.Speeds);
    }

    [Fact]
    public void PressesOnTwoPanelsAtOnceAllCount()
    {
        var model = new FlightDeckState { Speed = 250, Mach = 47 };

        Parallel.For(0, 1_000_000, _ => model.ToggleMach());
        Assert.False(model.SpeedWindow.IsMach);

        Parallel.For(0, 1_000_001, _ => model.ToggleMach());
        Assert.True(model.SpeedWindow.IsMach);
    }

    [Fact]
    public void AnotherKeyLeavesTheSpeedAlone()
    {
        var model = new FlightDeckState { Speed = 250, Mach = 47 };
        _renderer.OnAttach(model);

        _renderer.OnControl("CmdA");
        _renderer.RenderDisplay(model);

        Assert.Equal(new[] { "250" }, _adapter.Speeds);
    }

    [Fact]
    public void WithoutAMachNumberTheSpeedStaysInKnots()
    {
        var model = new FlightDeckState { Speed = 250 };
        _renderer.OnAttach(model);

        _renderer.OnControl("CO");
        _renderer.RenderDisplay(model);

        Assert.Equal(new[] { "250" }, _adapter.Speeds);
        Assert.False(_adapter.Last!.SpeedIsMach);
    }

    [Fact]
    public void AResetPanelGetsTheSameFrameAgain()
    {
        var model = new FlightDeckState { Speed = 250 };

        _renderer.RenderDisplay(model);
        _renderer.Invalidate();
        _renderer.RenderDisplay(model);

        Assert.Equal(new[] { "250", "250" }, _adapter.Speeds);
    }
}
