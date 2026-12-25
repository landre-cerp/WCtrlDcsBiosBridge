using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class A10CAltimeterTests
{
    [Fact]
    public void ReadsTheAltitudeSeenInTheSimulator() =>
        Assert.Equal(11362, A10C_Altimeter.ToFeet(0.100, 0.100, 0.362));

    // The hundreds used to round up, so the second half of every 100 ft read 100 ft high, and
    // the thousands read 1000 ft high just before turning over.
    [Theory]
    [InlineData(0)]
    [InlineData(49)]
    [InlineData(50)]
    [InlineData(99)]
    [InlineData(949)]
    [InlineData(950)]
    [InlineData(999)]
    [InlineData(1000)]
    [InlineData(9949)]
    [InlineData(9999)]
    [InlineData(10000)]
    [InlineData(19960)]
    [InlineData(29999)]
    public void EveryDigitTurnsOverTogether(int feet)
    {
        var pointer = feet % 1000 / 1000.0;
        var turned = Math.Max(0, (feet % 1000 - 900) / 100.0);
        var thousands = feet / 1000 % 10;
        var thousandsDrum = (thousands + turned) / 10 % 1;
        var tenThousandsDrum = (feet / 10000 + (thousands == 9 ? turned : 0)) / 10 % 1;

        Assert.Equal(feet, A10C_Altimeter.ToFeet(tenThousandsDrum, thousandsDrum, pointer));
    }
}
