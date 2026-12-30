using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.Ufc2;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class Ufc2RendererTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public readonly List<(byte Panel, byte Lcd, byte Led)> Brightness = new();
        public readonly List<Ufc2State> Frames = new();
        public bool Fails;

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state)
        {
            if (Fails) throw new IOException();
            Frames.Add(Assert.IsType<Ufc2State>(state));
        }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) =>
            Brightness.Add((panelBacklight, lcdBacklight, ledBacklight));
        public void Reset() { }
    }

    private readonly FakeAdapter _panel = new();
    private readonly UpFrontControllerState _ufc = new();
    private readonly FlightDeckState _model;

    public Ufc2RendererTests() => _model = new FlightDeckState { UpFrontController = _ufc };

    private Ufc2Renderer Renderer(bool manageLighting = true) => new(new[] { _panel }, manageLighting);

    [Fact]
    public void ShowsEachFieldInItsPlace()
    {
        _ufc.ScratchpadString1 = " A";
        _ufc.ScratchpadString2 = "--";
        _ufc.ScratchpadNumber = " 305.000";
        for (var i = 0; i < UpFrontControllerState.OptionCount; i++) _ufc.Options[i] = $"OPT{i + 1}";
        _ufc.Cues[1] = _ufc.Cues[4] = true;
        _ufc.Comm1 = "12";
        _ufc.Comm2 = " G";

        Renderer().RenderDisplay(_model);

        var s = Assert.Single(_panel.Frames);
        Assert.Equal((" A", "--", " 305.000"), (s.ScratchpadString1, s.ScratchpadString2, s.ScratchpadNumber));
        Assert.Equal(new[] { "OPT1", "OPT2", "OPT3", "OPT4", "OPT5" }, new[] { s.Option1, s.Option2, s.Option3, s.Option4, s.Option5 });
        Assert.Equal(new[] { false, true, false, false, true }, new[] { s.Option1Cued, s.Option2Cued, s.Option3Cued, s.Option4Cued, s.Option5Cued });
        Assert.Equal(("12", " G"), (s.Comm1, s.Comm2));
    }

    [Fact]
    public void SendsOnlyWhatChanged()
    {
        var renderer = Renderer();
        renderer.RenderDisplay(_model);
        renderer.RenderDisplay(_model);
        Assert.Single(_panel.Frames);
        Assert.Single(_panel.Brightness);

        _ufc.Options[2] = "TCN";
        renderer.RenderDisplay(_model);
        _ufc.Cues[2] = true;
        renderer.RenderDisplay(_model);
        Assert.Equal(3, _panel.Frames.Count);

        renderer.Invalidate();
        renderer.RenderDisplay(_model);
        Assert.Equal(4, _panel.Frames.Count);
        Assert.Equal(2, _panel.Brightness.Count);
    }

    [Fact]
    public void TheCockpitKnobsDriveTheBrightness()
    {
        _ufc.Brightness = 85;
        _ufc.KeyBrightness = 10;

        Renderer().RenderDisplay(_model);

        Assert.Equal(new[] { ((byte)10, (byte)85, (byte)255) }, _panel.Brightness);
    }

    [Fact]
    public void NoBrightnessIsSentWhenLightingIsNotManaged()
    {
        _ufc.Brightness = 85;

        Renderer(manageLighting: false).RenderDisplay(_model);

        Assert.Empty(_panel.Brightness);
        Assert.Single(_panel.Frames);
    }

    [Fact]
    public void TheDisplaysAreBlankWithoutAUfc()
    {
        Renderer().RenderDisplay(new FlightDeckState());

        var s = Assert.Single(_panel.Frames);
        Assert.Equal("", s.ScratchpadNumber + s.Option1 + s.Comm1);
    }

    [Fact]
    public void DetachingBlanksEveryPanelOnceDespiteAFailure()
    {
        _ufc.Options[0] = "GRCV";
        var failing = new FakeAdapter { Fails = true };
        var renderer = new Ufc2Renderer(new[] { _panel, failing }, manageLighting: false);
        renderer.OnDetach();
        Assert.Empty(_panel.Frames);

        Assert.Throws<IOException>(() => renderer.RenderDisplay(_model));
        renderer.OnDetach();
        renderer.OnDetach();

        Assert.Equal(2, _panel.Frames.Count);
        Assert.True(string.IsNullOrEmpty(_panel.Frames[1].Option1));
    }
}
