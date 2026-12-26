using System;
using System.Collections.Generic;

namespace WCtrlDcsBiosBridge.Aircrafts.F14;

/// <summary>
/// Reads the F-14's instruments. The cockpit files do not give their scales: these were measured
/// in flight against the simulator's own altitude.
/// </summary>
internal static class F14_Gauges
{
    // Distance from the needle's middle position. The gauge is symmetrical.
    private static readonly (double Distance, double Value)[] VerticalSpeedMarks =
    {
        (0.0, 0), (0.1, 500), (0.2, 1000), (0.317, 2000), (0.377, 3000), (0.42, 4000), (0.46, 5000), (0.5, 6000),
    };

    /// <summary>The vertical speed, in feet per minute. The needle stops at 6,000 either way.</summary>
    public static int ToFeetPerMinute(uint raw, int maxValue)
    {
        var offset = (double)raw / maxValue - 0.5;
        var distance = Math.Abs(offset);

        for (var i = 1; i < VerticalSpeedMarks.Length; i++)
        {
            var (from, low) = VerticalSpeedMarks[i - 1];
            var (to, high) = VerticalSpeedMarks[i];
            if (distance > to) continue;
            return Math.Sign(offset) * (int)Math.Round(low + (distance - from) / (to - from) * (high - low));
        }

        return Math.Sign(offset) * (int)VerticalSpeedMarks[^1].Value;
    }

    /// <summary>The altitude, from the thousands drums and the pointer that gives the last three digits.</summary>
    public static int ToFeet(double tenThousandsDrum, double thousandsDrum, double pointer)
    {
        var below = pointer * 10;
        var thousands = Digit(thousandsDrum, ref below);
        var tenThousands = Digit(tenThousandsDrum, ref below);

        return tenThousands * 10000 + thousands * 1000 + Math.Min(999, (int)Math.Round(pointer * 1000));
    }

    /// <summary>
    /// The pressure setting in hundredths of inHg (2992 for 29.92), from its four drums, the
    /// highest digit first.
    /// </summary>
    public static int ToPressure(IReadOnlyList<double> drums)
    {
        var below = drums[3] * 10;
        // Rounds up to 10 while the drums above still show the digits before the carry.
        var last = (int)Math.Round(below);
        var tenths = Digit(drums[2], ref below);
        var units = Digit(drums[1], ref below);
        var tens = Digit(drums[0], ref below);

        return tens * 1000 + units * 100 + tenths * 10 + last;
    }

    /// <summary>
    /// The digit a drum shows, knowing where the one <paramref name="below"/> it stands, from 0 to 10.
    /// A drum creeps towards its next digit as the one below turns, and can lag behind it.
    /// </summary>
    /// <param name="below">Becomes this drum's own position, for the one above.</param>
    private static int Digit(double drum, ref double below)
    {
        var position = drum * 10;
        var digit = below switch
        {
            // The one below has carried: this drum is at its digit, or about to reach it.
            < 5 => (int)Math.Round(position),
            // The margin absorbs the rounding of the exported position.
            < 9.9 => (int)Math.Floor(position + 0.0005),
            // About to carry: a drum already at a digit got there first.
            _ => (int)Math.Floor(position - 0.05),
        };

        below = digit switch { 10 => 0, < 0 => 10, _ => position };
        return (digit + 10) % 10;
    }

    /// <summary>The HSD's selected course: one turn of its knob is 360 degrees.</summary>
    public static int ToCourse(uint raw, int maxValue) => (int)Math.Round(360.0 * raw / maxValue) % 360;
}
