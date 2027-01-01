using System;
using WCtrlDcsBiosBridge.Aircrafts;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class A10CCourseCounterTests
{
    private const double Max = 65535;

    // As DCS-BIOS exports it: a whole number, rounded down.
    private static double Export(double position) => Math.Floor(position * Max) / Max;

    [Fact]
    public void ReadsEveryCourseWithDrumsAtTheirDigits()
    {
        for (var course = 0; course < 360; course++)
            Assert.Equal(course, A10C_CourseCounter.ToCourse(Export(course / 10 / 36.0), Export(course % 10 / 10.0)));
    }

    [Fact]
    public void ReadsEveryCourseWithATensDrumThatTurnsWithTheUnits()
    {
        for (var course = 0; course < 360; course++)
            Assert.Equal(course, A10C_CourseCounter.ToCourse(Export(course / 360.0), Export(course % 10 / 10.0)));
    }

    [Theory]
    [InlineData(35, 0.97, 0)]   // 359.7
    [InlineData(36, 0.0, 0)]    // the end of the tens drum
    public void NorthIsZero(double tens, double unitsDrum, int course) =>
        Assert.Equal(course, A10C_CourseCounter.ToCourse(Export(tens / 36), Export(unitsDrum)));
}
