using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class A10CAirspeedScaleTests
{
    private static int ToKnots(double position) => A10C_AirspeedScale.ToKnots((uint)(position * 65535), 65535);

    [Theory]
    [InlineData(0.0, 0)]
    [InlineData(0.048, 49)]
    [InlineData(0.425, 245)]
    [InlineData(0.473, 269)]    // halfway between two marks
    [InlineData(0.997, 538)]
    [InlineData(1.0, 538)]      // past the last mark
    public void FollowsTheGaugeMarks(double position, int expectedKnots) =>
        Assert.Equal(expectedKnots, ToKnots(position));

    [Fact]
    public void ReadsTheAirspeedTheCduShowedInTheSimulator() =>
        Assert.Equal(207, ToKnots(0.3547));     // the gauge read 211.8
}
