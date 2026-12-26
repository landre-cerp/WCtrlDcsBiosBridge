using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class AirspeedTests
{
    // Airspeed and altitude exported by DCS-BIOS, and the Mach number the A-10C's CDU showed.
    [Theory]
    [InlineData(247, 11463, 47)]
    [InlineData(312, 3337, 51)]
    [InlineData(290, 2094, 45)]
    [InlineData(317, 2088, 50)]
    public void MatchesTheA10CsCdu(double knots, double feet, int mach) =>
        Assert.InRange(Airspeed.ToMachHundredths(knots, feet), mach - 1, mach + 1);

    // Pressure ratios of the standard atmosphere: 0.2234 at the tropopause, 0.1151 at 50,000 ft.
    [Theory]
    [InlineData(661.47, 0, 100)]
    [InlineData(312.6, 36089, 100)]
    [InlineData(224.4, 50000, 100)]
    [InlineData(0, 10000, 0)]
    public void FollowsTheStandardAtmosphere(double knots, double feet, int mach) =>
        Assert.Equal(mach, Airspeed.ToMachHundredths(knots, feet));
}
