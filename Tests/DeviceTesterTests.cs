using System.Reflection;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Services.Diagnostics;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.Agp32;
using WwDevicesDotNet.Winctrl.FcuAndEfis;
using WwDevicesDotNet.Winctrl.Pap3;
using WwDevicesDotNet.Winctrl.Rmp32;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class DeviceTesterTests
{
    private sealed class FakePanel : IFrontpanel
    {
        public List<string> Calls { get; } = [];
        public IFrontpanelState? Display { get; private set; }
        public IFrontpanelLeds? Leds { get; private set; }

        public DeviceIdentifier DeviceId => null!;
        public bool IsConnected { get; set; } = true;
        public IFrontpanelCapabilities Capabilities => null!;

        public event EventHandler<FrontpanelEventArgs>? ControlActivated;
        public event EventHandler<FrontpanelEventArgs>? ControlDeactivated { add { } remove { } }
        public event EventHandler? Disconnected;
        public event EventHandler<FrontpanelInputReportEventArgs>? InputReportReceived { add { } remove { } }
        public event EventHandler<InputHandlerFailedEventArgs>? InputHandlerFailed { add { } remove { } }

        public void UpdateDisplay(IFrontpanelState state) { Display = state; Calls.Add("display"); }
        public void UpdateLeds(IFrontpanelLeds leds) { Leds = leds; Calls.Add("leds"); }
        public void SetBrightness(byte panel, byte lcd, byte led) => Calls.Add($"{panel}/{lcd}/{led}");
        public void Reset() => Calls.Add("reset");
        public void Dispose() { }

        public void Press(string control) => ControlActivated?.Invoke(this, new FrontpanelEventArgs(control, []));
        public void Unplug() => Disconnected?.Invoke(this, EventArgs.Empty);
        public bool HasListeners => ControlActivated != null || Disconnected != null;
    }

    /// <summary>A CDU that records the methods called on it.</summary>
    public class FakeCdu : DispatchProxy
    {
        private readonly Screen _screen = new(14, 24);
        private readonly Leds _leds = new();
        private readonly Palette _palette = new();
        private readonly Dictionary<string, object?> _values = [];

        public List<string> Calls { get; } = [];
        public List<(int, int)> ScreenSizes { get; } = [];
        public McduFontFile? Font { get; private set; }

        /// <summary>The last value given to a property, or null.</summary>
        public object? Set(string property) => _values.GetValueOrDefault("set_" + property);

        protected override object? Invoke(MethodInfo? method, object?[]? args)
        {
            switch (method!.Name)
            {
                case "get_Screen": return _screen;
                case "get_Leds": return _leds;
                case "get_Output": return new Compositor(_screen);
                case "get_Palette": return _palette;
                case "get_DefaultScreenSize": return (14, 24);
                case nameof(ICdu.SetScreenSize): ScreenSizes.Add(((int)args![0]!, (int)args[1]!)); break;
                case "get_MaxGlyphHeight": return 32;
                case "get_GlyphPixelWidth": return Font?.GlyphFullWidth ?? 0;
                case nameof(ICdu.UseFont): Font = (McduFontFile)args![0]!; break;
            }

            if (method.Name.StartsWith("set_")) _values[method.Name] = args![0];
            if (!method.IsSpecialName) Calls.Add(method.Name);
            return null;
        }
    }

    [Fact]
    public void Cdu_GetsAFontOnceBeforeItsText()
    {
        var cdu = DispatchProxy.Create<ICdu, FakeCdu>();
        var fake = (FakeCdu)(object)cdu;
        using var tester = new CduTester(CduResetTests.Session(cdu));

        tester.LightAll();
        tester.LightAll();

        Assert.Equal(32, fake.Font?.GlyphHeight);
        Assert.Single(fake.Calls, nameof(ICdu.UseFont));
        Assert.True(fake.Calls.IndexOf(nameof(ICdu.UseFont)) < fake.Calls.IndexOf(nameof(ICdu.RefreshDisplay)));
    }

    [Fact]
    public void LightAll_SendsBrightnessDisplayAndLeds()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "RMP", LedDeviceFamily.Rmp32);

        tester.LightAll();

        Assert.Equal(["255/255/255", "display", "leds"], panel.Calls);
        Assert.Equal("888.888", Assert.IsType<Rmp32State>(panel.Display).ActiveDisplay);
    }

    [Fact]
    public void PanelWithADisplayButNoLeds_GetsItsPattern()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "ICP", family: null, DeviceTestPattern.IcpDisplay());

        tester.LightAll();

        Assert.Equal(["255/255/255", "display"], panel.Calls);
    }

    [Fact]
    public void PanelWithoutLedsOrDisplay_OnlyGetsBrightness()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "PDC", family: null);

        tester.LightAll();

        Assert.Equal(["255/255/255"], panel.Calls);
    }

    [Fact]
    public void ClosedDevice_IsAnErrorNotASilentSuccess()
    {
        using var tester = new FrontpanelTester(new FakePanel { IsConnected = false }, "PAP", LedDeviceFamily.Pap3);

        Assert.Throws<InvalidOperationException>(tester.LightAll);
    }

    [Fact]
    public void AfterFinish_NothingIsWritten()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "PAP", LedDeviceFamily.Pap3);

        tester.Finish();
        tester.LightAll();
        tester.TurnOff();
        tester.Identify();
        tester.Finish();

        Assert.Equal(["reset", "0/255/255"], panel.Calls);
    }

    [Fact]
    public void Identify_EndsLit()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "PAP", LedDeviceFamily.Pap3);

        tester.LightAll();
        tester.Identify();

        Assert.Contains("0/0/0", panel.Calls);
        Assert.Equal("255/255/255", panel.Calls[^1]);
    }

    [Fact]
    public void AfterTurnOff_IdentifyDoesNotLightTheDeviceAgain()
    {
        var panel = new FakePanel();
        using var tester = new FrontpanelTester(panel, "PDC", family: null);

        tester.LightAll();
        tester.TurnOff();
        tester.Identify();
        Assert.Equal("0/255/255", panel.Calls[^1]);

        tester.LightAll();
        Assert.Equal("255/255/255", panel.Calls[^1]);
    }

    [Fact]
    public void ControlsAndUnplugging_AreReportedUntilDisposed()
    {
        var panel = new FakePanel();
        var tester = new FrontpanelTester(panel, "PAP", LedDeviceFamily.Pap3);
        var seen = new List<string>();
        tester.ControlUsed += seen.Add;
        tester.Disconnected += () => seen.Add("unplugged");

        panel.Press("CmdA");
        panel.Unplug();
        tester.Dispose();

        Assert.Equal(["CmdA", "unplugged"], seen);
        Assert.False(panel.HasListeners);
    }

    /// <summary>Checked against the driver's own LED classes, not the catalogue that fills them.</summary>
    [Theory]
    [InlineData(LedDeviceFamily.FcuEfis)]
    [InlineData(LedDeviceFamily.Pap3)]
    public void EveryLedProperty_IsLit(LedDeviceFamily family)
    {
        var leds = DeviceTestPattern.LedsFor(family)!;

        var dark = leds.GetType().GetProperties(BindingFlags.Public | BindingFlags.Instance)
            .Where(p => p.PropertyType == typeof(bool) && !(bool)p.GetValue(leds)!)
            .Select(p => p.Name);

        Assert.Empty(dark);
    }

    [Fact]
    public void EveryAgp32Led_IsLit()
    {
        var leds = Assert.IsType<Agp32State.Agp32Leds>(DeviceTestPattern.LedsFor(LedDeviceFamily.Agp32));

        Assert.Equal(Enum.GetValues<Agp32State.Agp32Led>().Order(),
                     leds.States.Where(s => s.Value).Select(s => s.Key).Order());
    }

    [Fact]
    public void Pap3Magnet_IsNotEngaged() =>
        Assert.False(Assert.IsType<Pap3State>(DeviceTestPattern.DisplayFor(LedDeviceFamily.Pap3)).MagneticActivated);

    [Theory]
    [InlineData(14, 24, "MCDU")]
    [InlineData(16, 24, "A name that is much longer than the screen é")]
    [InlineData(1, 5, "X")]
    public void Screen_IsFilledAroundTheName(int lines, int columns, string name)
    {
        var screen = new Screen(lines, columns);

        DeviceTestPattern.FillScreen(screen, name);

        var expected = name.Length > columns ? name[..columns] : name;
        Assert.Contains(expected, screen.Rows[lines / 2].ToString());
        if (lines > 1) Assert.DoesNotContain(screen.Rows[0].Cells, c => c.Character == ' ');
        if (lines > 1) Assert.DoesNotContain(screen.Rows[^1].Cells, c => c.Character == ' ');
    }
}
