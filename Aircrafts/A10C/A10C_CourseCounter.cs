using System;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Reads the course counter of the A-10C's HSI. Its first drum carries the hundreds and the tens
/// together, 0 to 36 over its travel, and its second one the units.
/// </summary>
internal static class A10C_CourseCounter
{
    private const int TensPerTurn = 36;

    // Absorbs the rounding of the exported position, which can leave a drum just under its digit.
    private const double Margin = 0.001;

    public static int ToCourse(double tensDrum, double unitsDrum)
    {
        var units = unitsDrum * 10;

        // Just before the units carry, a tens drum that turns along is as close to its next digit
        // as the margin. The units round up to that ten on their own: it must not count twice.
        var margin = units < 10 - 11 * Margin ? Margin : 0;

        // Rounded down: a tens drum that is already turning has not reached its next digit.
        var tens = (int)Math.Floor(tensDrum * TensPerTurn + margin);
        return (tens * 10 + (int)Math.Round(units)) % 360;
    }
}
