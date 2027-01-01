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

    [Fact]
    public void CountsTheCarryOnceAsBothDrumsTurn()
    {
        // Every thousandth of a degree, which includes 9.999 and 359.999.
        for (var step = 0; step < 360_000; step++)
        {
            var course = step / 1000.0;
            var read = A10C_CourseCounter.ToCourse(Export(course / 360), Export(course % 10 / 10));

            var error = Math.Abs(read - course);
            Assert.True(Math.Min(error, 360 - error) < 0.502, $"{course} read as {read}");
        }
    }

    [Theory]
    [InlineData(9.999, 10)]
    [InlineData(129.99, 130)]
    [InlineData(359.999, 0)]
    public void ReadsTheNextTenJustBeforeTheCarry(double course, int expected) =>
        Assert.Equal(expected, A10C_CourseCounter.ToCourse(Export(course / 360), Export(course % 10 / 10)));

    [Theory]
    [InlineData(35, 0.97, 0)]   // 359.7
    [InlineData(36, 0.0, 0)]    // the end of the tens drum
    public void NorthIsZero(double tens, double unitsDrum, int course) =>
        Assert.Equal(course, A10C_CourseCounter.ToCourse(Export(tens / 36), Export(unitsDrum)));
}
