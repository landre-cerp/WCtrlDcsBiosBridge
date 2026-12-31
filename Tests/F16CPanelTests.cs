using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class F16CPanelTests
{
    private const int Max = 65535;

    [Theory]
    [InlineData(0.0, 0)]
    [InlineData(0.303, 300)]
    [InlineData(0.329, 325)]
    [InlineData(0.850, 850)]
    [InlineData(1.0, 850)]
    public void ReadsTheAirspeedNeedle(double position, int knots) =>
        Assert.Equal(knots, F16C_Gauges.ToKnots((uint)Math.Round(position * Max), Max));

    [Theory]
    [InlineData(-1.0, -10000)]
    [InlineData(-0.77, -6000)]
    [InlineData(-0.385, -3000)]
    [InlineData(0.5, 3000)]
    [InlineData(1.0, 6000)]
    public void ReadsTheVerticalSpeedNeedle(double argument, int feetPerMinute) =>
        Assert.InRange(F16C_Gauges.ToFeetPerMinute((uint)Math.Round((argument + 1) / 2 * Max), Max),
            feetPerMinute - 1, feetPerMinute + 1);

    [Theory]
    [InlineData(1.0, 0)]
    [InlineData(0.9395, 75)]
    [InlineData(0.921, 100)]
    [InlineData(0.7515, 147)]
    [InlineData(0.387, 250)]
    [InlineData(0.0, 250)]
    public void ReadsTheMachDial(double position, int mach) =>
        Assert.Equal(mach, F16C_Gauges.ToMachHundredths((uint)Math.Round(position * Max), Max));

    // The dial stops at 0.50.
    [Theory]
    [InlineData(147, 146, 147)]
    [InlineData(51, 50, 51)]
    [InlineData(50, 51, 50)]
    [InlineData(50, 31, 31)]
    public void EstimatesTheMachNumberBelowTheDialsStop(int dial, int estimated, int shown) =>
        Assert.Equal(shown, F16C_Gauges.MachBelowTheStop(dial, estimated));

    // DCS-BIOS rounds positions down, so these do too.
    [Theory]
    [InlineData(0.0, 12)]
    [InlineData(1 / 12.0, 1)]
    [InlineData(5 / 12.0, 5)]
    [InlineData(5.99 / 12, 5)]
    [InlineData(11.5 / 12, 11)]
    [InlineData(1.0, 12)]
    public void ReadsTheClocksHourNeedle(double position, int hour) =>
        Assert.Equal(hour, F16C_Gauges.ToClockHour((uint)(position * Max), Max));

    [Theory]
    [InlineData(60)]
    [InlineData(3600)]
    public void ReadsANeedleOnEveryMarkOfItsDial(int unitsPerTurn)
    {
        for (var unit = 0; unit < unitsPerTurn; unit++)
            Assert.Equal(unit, F16C_Gauges.ToDialUnits((uint)((double)unit / unitsPerTurn * Max), Max, unitsPerTurn));

        Assert.Equal(0, F16C_Gauges.ToDialUnits(Max, Max, unitsPerTurn));
    }

    [Theory]
    [InlineData("045", 45)]
    [InlineData("360", 360)]
    [InlineData("   ", null)]
    [InlineData("---", null)]
    public void ReadsTheCourse(string text, int? course) =>
        Assert.Equal(course, F16C_Gauges.ToCourse(text));

    [Theory]
    [InlineData(1u, 2u, "")]
    [InlineData(1u, 0u, "")]
    [InlineData(0u, 1u, "CmdA")]
    [InlineData(2u, 1u, "AltHold CmdA")]
    [InlineData(2u, 2u, "AltHold CmdA HdgSel")]
    [InlineData(0u, 0u, "CmdA Lnav")]
    public void LightsTheModesOnlyWhileTheAutopilotIsOn(uint pitch, uint roll, string lit)
    {
        var deck = new FlightDeckState();
        var autopilot = new F16C_Autopilot(deck);
        autopilot.SetRoll(roll);
        autopilot.SetPitch(pitch);

        var on = LedCatalog.For(LedDeviceFamily.Pap3).Select(d => d.Id)
            .Where(id => deck.TryGetDefaultLed(LedDeviceFamily.Pap3, id, out var state) && state)
            .OrderBy(id => id, StringComparer.Ordinal);

        Assert.Equal(lit, string.Join(' ', on));
        Assert.Equal(lit.Contains("CmdA"), deck.TryGetDefaultLed(LedDeviceFamily.FcuEfis, "Ap1", out var ap1) && ap1);
        Assert.Equal(lit.Contains("AltHold"), deck.AltitudeHold);
        Assert.Equal(lit.Contains("HdgSel"), deck.HeadingHold);
    }

    [Fact]
    public void TheEditorDescribesWhatLightsThePanelLeds()
    {
        var defaults = LedDefaults.ForDisplayName("F-16C");

        Assert.All(new[] { "CmdA", "AltHold", "HdgSel", "Lnav" }, led =>
            Assert.NotNull(defaults.For(LedDeviceFamily.Pap3, led).ComputedFrom));
        Assert.NotNull(defaults.For(LedDeviceFamily.FcuEfis, "Ap1").ComputedFrom);
        Assert.False(defaults.For(LedDeviceFamily.Pap3, "VorLoc").Exists);
    }

    [Fact]
    public void AComputedPanelLedIsFoundWhateverItsCase()
    {
        var defaults = LedDefaults.ForDisplayName("F-16C");

        Assert.Equal("AP_PITCH_SW", defaults.For(LedDeviceFamily.Pap3, "CMDA").ComputedFrom);
    }

    [Fact]
    public void EveryComputedPanelLedIsARealLed()
    {
        foreach (var descriptor in AircraftRegistry.All)
        {
            var defaults = LedDefaults.For(descriptor);
            Assert.All(defaults.ComputedPanelLeds.Keys, k =>
            {
                Assert.True(LedCatalog.Find(k.Device, k.Led) is { Signal: null });
                Assert.DoesNotContain(defaults.PanelLeds, l => l.Device == k.Device && l.Led == k.Led);
            });
        }
    }
}
