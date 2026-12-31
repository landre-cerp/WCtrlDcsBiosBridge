using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Aircrafts.C130J;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WCtrlDcsBiosBridge.Services;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class C130JPanelTests
{
    private static (FlightDeckState Deck, C130J_Panel Panel) InFlight()
    {
        var deck = new FlightDeckState();
        var panel = new C130J_Panel(deck);
        panel.SetSpeed(189);
        panel.SetHeading(69);
        panel.SetAltitude(4655);
        return (deck, panel);
    }

    [Fact]
    public void ShowsTheActualValuesWithoutTheLiveExport()
    {
        var (deck, _) = InFlight();

        Assert.Equal((189, 69, 4655), (deck.Speed, deck.Heading, deck.Altitude));
        Assert.NotNull(deck.Mach);
        Assert.Null(deck.VerticalSpeed);
        Assert.Null(deck.PltCourse);
        Assert.Null(deck.BaroPressure);
    }

    [Fact]
    public void ShowsTheSelectedValuesFromThePacket()
    {
        var (deck, panel) = InFlight();
        var packet = JsonConvert.DeserializeObject<SimExportData>(
            """{"ver":6,"panel":{"spd":188,"alt":10000,"hdg":2,"crs":29,"baro":1012},"vs_fpm":-650}""")!;

        panel.SetLiveExport(packet.Panel, packet.VerticalSpeedFpm);
        panel.SetSpeed(195);
        panel.SetHeading(70);
        panel.SetAltitude(4700);

        Assert.Equal((188, 2, 10000), (deck.Speed, deck.Heading, deck.Altitude));
        Assert.Equal((29, 1012, -650), (deck.PltCourse, deck.BaroPressure, deck.VerticalSpeed));
    }

    [Fact]
    public void LeavesAWindowBlankWhenThePfdHidesItsValue()
    {
        var (deck, panel) = InFlight();

        panel.SetLiveExport(new PanelData(null, 10000, 2, null, 2992), 0);

        Assert.Null(deck.Speed);
        Assert.Null(deck.Mach);
        Assert.Null(deck.PltCourse);
        Assert.Equal(10000, deck.Altitude);
    }

    [Fact]
    public void ReturnsToTheActualValuesWhenNoPfdIsLit()
    {
        var (deck, panel) = InFlight();
        panel.SetLiveExport(new PanelData(188, 10000, 2, 29, 2992), 0);

        panel.SetLiveExport(null, 100);

        Assert.Equal((189, 69, 4655), (deck.Speed, deck.Heading, deck.Altitude));
        Assert.Null(deck.PltCourse);
        Assert.Null(deck.BaroPressure);
        Assert.Equal(100, deck.VerticalSpeed);
    }

    [Theory]
    [InlineData(1000u, 1300u, true)]
    [InlineData(1000u, 1301u, false)]
    [InlineData(65500u, 100u, true)] // the counter wrapped
    [InlineData(65500u, 300u, false)]
    public void DropsTheSelectedValuesOnceTheExportStops(uint received, uint now, bool kept)
    {
        var (deck, panel) = InFlight();
        panel.SetGameTime(received);
        panel.SetLiveExport(new PanelData(188, 10000, 2, 29, 2992), -650);

        panel.SetGameTime(now);

        Assert.Equal(kept ? (188, 2, 10000) : (189, 69, 4655), (deck.Speed, deck.Heading, deck.Altitude));
        Assert.Equal(kept ? 29 : null, deck.PltCourse);
        Assert.Equal(kept ? 2992 : null, deck.BaroPressure);
        Assert.Equal(kept ? -650 : null, deck.VerticalSpeed);
    }

    [Fact]
    public void ShowsTheSelectedValuesAgainWhenTheExportResumes()
    {
        var (deck, panel) = InFlight();
        panel.SetLiveExport(new PanelData(188, 10000, 2, 29, 2992), 0);
        panel.SetGameTime(5000);
        Assert.Equal(189, deck.Speed);

        panel.SetLiveExport(new PanelData(188, 10000, 2, 29, 2992), 0);
        panel.SetGameTime(5010);

        Assert.Equal(188, deck.Speed);
    }

    [Theory]
    [InlineData("""{"gmt":"183000"}""", "183000", null, null)]
    [InlineData("""{"gmt":"183000","chr":"0145"}""", "183000", "0145", null)]
    [InlineData("""{"gmt":"183000","chr":"011205"}""", "183000", "1205", "0112")]
    [InlineData("""{"spd":188}""", null, null, null)] // an export script older than the clock
    public void ShowsThePfdsTimes(string selected, string? clock, string? chrono, string? elapsed)
    {
        var (deck, panel) = InFlight();

        panel.SetLiveExport(JsonConvert.DeserializeObject<PanelData>(selected), 0);

        Assert.Equal((clock, chrono, elapsed), (deck.ClockUtcTime, deck.ClockChrono, deck.ClockElapsedTime));
    }

    [Fact]
    public void BlanksTheClockOnceTheExportStops()
    {
        var (deck, panel) = InFlight();
        panel.SetGameTime(1000);
        panel.SetLiveExport(new PanelData(188, 10000, 2, 29, 2992, "183000", "011205"), 0);

        panel.SetGameTime(1301);

        Assert.Null(deck.ClockUtcTime);
        Assert.Null(deck.ClockChrono);
        Assert.Null(deck.ClockElapsedTime);
    }

    [Theory]
    [InlineData(3u, " -6.8", -68)]
    [InlineData(3u, "  2.5", 25)]
    [InlineData(3u, "  0.0", 0)]
    [InlineData(3u, "  188", null)] // the display has not followed the selector yet
    [InlineData(3u, "", null)]
    [InlineData(2u, "  188", null)]
    [InlineData(2u, " -6.8", null)]
    public void ReadsTheAngleWhileTheSelectorIsOnFpa(uint selector, string display, int? tenths)
    {
        var (deck, panel) = InFlight();

        panel.SetReferenceSelector(selector);
        panel.SetReferenceDisplay(display);

        Assert.Equal(tenths, deck.FlightPathAngle);
    }

    [Theory]
    [InlineData("Ap1", "PLT_MODE_ANNUNCIATOR_AP_ON")]
    [InlineData("AThr", "PLT_AP_MODE_AT_L")]
    [InlineData("Appr", "PLT_AP_MODE_APPR_L")]
    public void LightsTheFcu(string led, string control) =>
        Assert.Equal(control,
            LedDefaults.For(AircraftRegistry.C130J).For(LedDeviceFamily.FcuEfis, led).Describe());
}
