using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class Rmp32RendererTests
{
    private sealed class FakeAdapter : IFrontpanelAdapter
    {
        public readonly List<(byte Panel, byte Lcd, byte Led)> Brightness = new();

        public IFrontpanelCapabilities Capabilities => throw new NotSupportedException();
        public string DisplayName => "Fake";
        public bool IsConnected => true;
        public void UpdateDisplay(IFrontpanelState state) { }
        public void UpdateLeds(IFrontpanelLeds leds) { }
        public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight) =>
            Brightness.Add((panelBacklight, lcdBacklight, ledBacklight));
        public void Reset() { }
    }

    private static List<(byte Panel, byte Lcd, byte Led)> Render(FlightDeckState model, bool manageLighting = true)
    {
        var adapter = new FakeAdapter();
        new Rmp32Renderer(new[] { adapter }, manageLighting).RenderDisplay(model);
        return adapter.Brightness;
    }

    [Fact]
    public void TheRadiosBrightnessDrivesTheDisplaysAlone()
    {
        var model = new FlightDeckState { RadioPanel = new RadioPanelState { Brightness = 85 } };

        Assert.Equal(new[] { ((byte)127, (byte)85, (byte)255) }, Render(model));
    }

    [Fact]
    public void WithoutOneTheDisplaysKeepTheirDefault()
    {
        var model = new FlightDeckState { RadioPanel = new RadioPanelState() };

        Assert.Equal(new[] { ((byte)127, (byte)255, (byte)255) }, Render(model));
    }

    [Fact]
    public void NothingIsSentWhenLightingIsNotManaged()
    {
        var model = new FlightDeckState { RadioPanel = new RadioPanelState { Brightness = 85 } };

        Assert.Empty(Render(model, manageLighting: false));
    }
}
