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
        // Rounded down: a tens drum that is already turning has not reached its next digit.
        var tens = (int)Math.Floor(tensDrum * TensPerTurn + Margin);
        return (tens * 10 + (int)Math.Round(unitsDrum * 10)) % 360;
    }
}
