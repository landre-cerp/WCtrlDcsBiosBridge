using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class RadioTuningTests
{
    private static readonly RadioBand Split = new(25, (30_000, 87_975), (108_000, 173_975), (225_000, 399_975));

    [Theory]
    [InlineData(87_975, +25, 108_000)]       // off the end of a range: the next one starts
    [InlineData(87_500, +1_000, 108_000)]
    [InlineData(108_000, -25, 87_975)]       // and back
    [InlineData(108_500, -1_000, 87_975)]
    [InlineData(173_975, +1_000, 225_000)]
    [InlineData(225_000, -1_000, 173_975)]
    [InlineData(124_500, +1_000, 125_500)]   // within a range
    [InlineData(399_975, +25, 399_975)]      // the ends of the band stop
    [InlineData(30_000, -1_000, 30_000)]
    public void TuningSkipsTheGapsAndStopsAtTheEnds(int khz, int delta, int expected) =>
        Assert.Equal(expected, Split.Tune(khz, delta));

    [Theory]
    [InlineData(124_510, 124_500)]
    [InlineData(124_515, 124_525)]
    [InlineData(90_000, 87_975)]             // in a gap: the nearer edge
    [InlineData(107_000, 108_000)]
    [InlineData(10_000, 30_000)]
    [InlineData(500_000, 399_975)]
    public void SnapGoesToTheClosestChannel(int khz, int expected) =>
        Assert.Equal(expected, Split.Snap(khz));

    [Theory]
    [InlineData("251.000", 251_000)]
    [InlineData(" 45.500", 45_500)]
    [InlineData("-------", null)]
    [InlineData("  0.000", null)]
    [InlineData("", null)]
    [InlineData(null, null)]
    public void ParsesWhatDcsBiosExports(string? text, int? expected) =>
        Assert.Equal(expected, RadioText.ParseMhz(text));

    [Fact]
    public void FrequenciesKeepTheirZeros()
    {
        Assert.Equal("30.025", RadioText.ThreeDecimals(30_025));
        Assert.Equal("251.05", RadioText.TwoDecimals(251_050));
        Assert.Equal("CH   7", RadioText.Channel(7));
    }
}
