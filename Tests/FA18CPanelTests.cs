using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class FA18CPanelTests
{
    private const int Max = 65535;

    // 0.7454 was recorded in flight.
    [Theory]
    [InlineData(0.0, 0)]
    [InlineData(0.348, 150)]
    [InlineData(0.7454, 396)]
    [InlineData(1.0, 850)]
    public void ReadsTheAirspeedNeedle(double position, int knots) =>
        Assert.Equal(knots, FA18C_Gauges.ToKnots((uint)Math.Round(position * Max), Max));

    [Theory]
    [InlineData(-1.0, -6000)]
    [InlineData(-0.40, -1000)]
    [InlineData(0.0, 0)]
    [InlineData(0.11, 250)]
    [InlineData(0.73, 3000)]
    [InlineData(1.0, 6000)]
    public void ReadsTheVerticalSpeedNeedle(double argument, int feetPerMinute) =>
        Assert.InRange(FA18C_Gauges.ToFeetPerMinute((uint)Math.Round((argument + 1) / 2 * Max), Max),
            feetPerMinute - 1, feetPerMinute + 1);

    // Drum and pointer positions recorded in flight.
    [Theory]
    [InlineData(0.1111, 0.5654, 0.6537, 15654)]
    [InlineData(0.1111, 0.5636, 0.6360, 15636)]
    public void ReadsTheAltitudesSeenInFlight(double tenThousands, double thousands, double pointer, int feet) =>
        Assert.Equal(feet, FA18C_Gauges.ToFeet(tenThousands, thousands, pointer));

    [Theory]
    [InlineData(0)]
    [InlineData(499)]
    [InlineData(999)]
    [InlineData(1000)]
    [InlineData(9001)]
    [InlineData(9500)]
    [InlineData(9999)]
    [InlineData(10000)]
    [InlineData(19980)]
    [InlineData(20000)]
    [InlineData(45500)]
    public void EveryDigitTurnsOverTogether(int feet)
    {
        var thousands = feet / 1000.0 % 10;
        var tenThousands = feet / 10000 + Math.Max(0, thousands - 9);

        Assert.Equal(feet, FA18C_Gauges.ToFeet(tenThousands / 9, thousands / 10, feet % 1000 / 1000.0));
    }

    // The first setting was recorded in flight.
    [Theory]
    [InlineData(0.3268, 0.8, 0.6, 2983)]
    [InlineData(0.2, 0.9, 0.6, 2992)]
    [InlineData(0.94, 0.94, 0.68, 2999)]
    [InlineData(0.98, 0.98, 0.76, 3000)]
    [InlineData(0.0, 0.0, 0.8, 3000)]
    public void ReadsThePressureSetting(double hundredths, double tenths, double inches, int setting) =>
        Assert.Equal(setting, FA18C_Gauges.ToPressure(hundredths, tenths, inches));

    // Every tenth of a hundredth, with the drums where they stand while they roll over.
    [Fact]
    public void ThePressureSettingNeverJumps()
    {
        for (var step = 26000; step < 31000; step++)
        {
            var hundredths = step % 100 / 10.0;
            var turned = Math.Max(0, hundredths - 9);
            var tenths = step / 100 % 10;
            var tenthsPosition = (tenths + turned) % 10;
            var inches = step / 1000 - 26 + (tenths == 9 ? turned : 0);
            double Exported(double position) => Math.Floor(position * Max) / Max;

            var shown = FA18C_Gauges.ToPressure(
                Exported(hundredths / 10), Exported(tenthsPosition / 10), Exported(inches / 5));

            Assert.InRange(shown, step / 10.0 - 0.5, step / 10.0 + 0.5);
        }
    }

    [Theory]
    [InlineData("ATC   ", true)]
    [InlineData("NWS   ", false)]
    [InlineData("      ", false)]
    [InlineData("", false)]
    public void TheAutothrottleIsOnWhileTheHudShowsAtc(string cue, bool on) =>
        Assert.Equal(on, FA18C_Gauges.IsAutothrottleOn(cue));

    [Fact]
    public void TheEditorDescribesWhatLightsTheAutothrottleLeds()
    {
        var defaults = LedDefaults.ForDisplayName(AircraftRegistry.FA18C.DisplayName);

        Assert.NotNull(defaults.For(LedDeviceFamily.Pap3, "AtArm").ComputedFrom);
        Assert.NotNull(defaults.For(LedDeviceFamily.FcuEfis, "AThr").ComputedFrom);
        Assert.False(defaults.For(LedDeviceFamily.Pap3, "CmdA").Exists);
    }
}
