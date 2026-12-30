using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.Icp;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class IcpRendererTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public readonly List<(byte Panel, byte Lcd, byte Led)> Brightness = new();
        public readonly List<(string[] Lines, string[] Formats)> Frames = new();
        public bool Fails;

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state)
        {
            if (Fails) throw new IOException();
            var icp = Assert.IsType<IcpState>(state);
            Frames.Add((icp.Lines.ToArray(), icp.Formats.ToArray()));
        }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) =>
            Brightness.Add((panelBacklight, lcdBacklight, ledBacklight));
        public void Reset() { }
    }

    private readonly FakeAdapter _panel = new();
    private readonly DataEntryDisplayState _ded = new();
    private readonly FlightDeckState _model;

    public IcpRendererTests() => _model = new FlightDeckState { DataEntryDisplay = _ded };

    private IcpRenderer Renderer(bool manageLighting = true) => new(new[] { _panel }, manageLighting);

    [Fact]
    public void ShowsTheLinesAndTheirFormats()
    {
        _ded.Lines[0] = "  UHF  305.00";
        _ded.Formats[0] = "  iii";
        _ded.Lines[4] = "M1 3C";

        Renderer().RenderDisplay(_model);

        var (lines, formats) = Assert.Single(_panel.Frames);
        Assert.Equal(new[] { "  UHF  305.00", "", "", "", "M1 3C" }, lines);
        Assert.Equal(new[] { "  iii", "", "", "", "" }, formats);
    }

    [Fact]
    public void SendsOnlyWhatChanged()
    {
        var renderer = Renderer();
        renderer.RenderDisplay(_model);
        renderer.RenderDisplay(_model);
        Assert.Single(_panel.Frames);
        Assert.Single(_panel.Brightness);

        _ded.Lines[2] = "STPT";
        renderer.RenderDisplay(_model);
        _ded.Formats[2] = "i";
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
        var renderer = Renderer();
        renderer.RenderDisplay(_model);
        _ded.Brightness = 85;
        _ded.KeyBrightness = 10;
        renderer.RenderDisplay(_model);

        Assert.Equal(new[] { ((byte)127, (byte)255, (byte)255), ((byte)10, (byte)85, (byte)255) }, _panel.Brightness);
    }

    [Fact]
    public void NoBrightnessIsSentWhenLightingIsNotManaged()
    {
        _ded.Brightness = 85;

        Renderer(manageLighting: false).RenderDisplay(_model);

        Assert.Empty(_panel.Brightness);
        Assert.Single(_panel.Frames);
    }

    [Fact]
    public void TheScreenIsBlankWithoutADed()
    {
        Renderer().RenderDisplay(new FlightDeckState());

        Assert.All(Assert.Single(_panel.Frames).Lines, line => Assert.Equal("", line));
    }

    [Fact]
    public void DetachingBlanksTheScreenOnce()
    {
        _ded.Lines[0] = "CNI";
        var renderer = Renderer(manageLighting: false);
        renderer.OnDetach();
        Assert.Empty(_panel.Frames);

        renderer.RenderDisplay(_model);
        renderer.OnDetach();
        renderer.OnDetach();

        Assert.Equal(2, _panel.Frames.Count);
        Assert.All(_panel.Frames[1].Lines, line => Assert.True(string.IsNullOrEmpty(line)));
    }

    [Fact]
    public void APanelThatFailsToBlankDoesNotStopTheNext()
    {
        var failing = new FakeAdapter();
        var renderer = new IcpRenderer(new[] { failing, _panel }, manageLighting: false);
        renderer.RenderDisplay(_model);
        failing.Fails = true;

        renderer.OnDetach();

        Assert.Equal(2, _panel.Frames.Count);
    }

    [Fact]
    public void DetachingBlanksAPanelReachedBeforeAFailedWrite()
    {
        _ded.Lines[0] = "CNI";
        var renderer = new IcpRenderer(new[] { _panel, new FakeAdapter { Fails = true } }, manageLighting: false);
        Assert.Throws<IOException>(() => renderer.RenderDisplay(_model));

        renderer.OnDetach();

        Assert.Equal(2, _panel.Frames.Count);
        Assert.All(_panel.Frames[1].Lines, line => Assert.True(string.IsNullOrEmpty(line)));
    }
}
