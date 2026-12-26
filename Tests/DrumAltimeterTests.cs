using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class DrumAltimeterTests
{
    // Drum positions recorded in the F-16C, the lowest digit first.
    [Theory]
    [InlineData(0.2134, 0.9, 0.9, 0.2, 2992)]
    [InlineData(0.9182, 0.8182, 0.9, 0.2, 2989)]
    [InlineData(0.9221, 0.9221, 0.9221, 0.222, 2999)]
    [InlineData(0.0402, 0.0, 0.0, 0.3, 3000)]
    public void ReadsThePressureSetting(double ones, double tens, double hundreds, double thousands, int setting) =>
        Assert.Equal(setting, DrumAltimeter.ToPressure(new[] { ones, tens, hundreds, thousands }));

    // Drum and pointer positions recorded in flight.
    [Theory]
    [InlineData(0.0, 0.2, 0.896, 2896)]
    [InlineData(0.0, 0.409, 0.909, 4909)]
    [InlineData(0.188, 0.988, 0.988, 19988)]
    [InlineData(0.2, 0.898, 0.999, 28999)]
    public void ReadsTheAltitudesSeenInTheF16C(double tenThousands, double thousands, double pointer, int feet) =>
        Assert.Equal(feet, DrumAltimeter.ToFeet(tenThousands, thousands, pointer, F16C_Gauges.AltimeterTurnover));

    [Fact]
    public void ReadsTheAltitudeSeenInTheA10C() =>
        Assert.Equal(11362, DrumAltimeter.ToFeet(0.100, 0.100, 0.362, turnover: 100));

    // Drum and pointer positions recorded in flight.
    [Theory]
    [InlineData(0.0, 0.9, 0.975, 9975)]
    [InlineData(0.0148, 0.9148, 0.982, 9982)]
    [InlineData(0.0815, 0.9815, 0.996, 9996)]
    [InlineData(0.1, 0.0, 0.003, 10003)]
    [InlineData(0.1, 0.5049, 0.980, 15980)]
    [InlineData(0.2, 0.7, 0.928, 27928)]
    public void ReadsTheAltitudesSeenInTheM2000C(double tenThousands, double thousands, double pointer, int feet) =>
        Assert.Equal(feet, DrumAltimeter.ToFeet(tenThousands, thousands, pointer, M2000C_Gauges.AltimeterTurnover));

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

        Assert.Equal(feet, DrumAltimeter.ToFeet(tenThousandsDrum, thousandsDrum, pointer, turnover: 100));
    }
}
