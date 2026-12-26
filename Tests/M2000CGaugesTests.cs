using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class M2000CGaugesTests
{
    private const int Max = 65535;

    private static uint Raw(double position) => (uint)Math.Round(position * Max);

    [Theory]
    [InlineData(0, 0)]
    [InlineData(0.3739, 374)]
    [InlineData(0.3966, 397)]
    public void TheAirspeedNeedleReadsInKnots(double position, int knots) =>
        Assert.Equal(knots, M2000C_Gauges.ToKnots(Raw(position), Max));

    // The altitude's rate of change recorded in flight for a steady needle.
    [Theory]
    [InlineData(0.3611, -1677)]
    [InlineData(0.4342, -795)]
    [InlineData(0.61, 1351)]
    public void TheVariometerMatchesTheMeasuredClimbRate(double position, int measured) =>
        Assert.InRange(M2000C_Gauges.ToFeetPerMinute(Raw(position), Max), measured - 50, measured + 50);

    [Theory]
    [InlineData(0, -6000)]
    [InlineData(0.5, 0)]
    [InlineData(1, 6000)]
    public void TheVariometerStopsAtSixThousand(double position, int feetPerMinute) =>
        Assert.InRange(M2000C_Gauges.ToFeetPerMinute(Raw(position), Max), feetPerMinute - 1, feetPerMinute + 1);
}
