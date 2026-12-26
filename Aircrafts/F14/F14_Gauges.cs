using System;
using System.Collections.Generic;

namespace WCtrlDcsBiosBridge.Aircrafts.F14;

/// <summary>
/// Reads the F-14's instruments. The cockpit files do not give their scales: these were measured
/// in flight against the simulator's own altitude.
/// </summary>
internal static class F14_Gauges
{
    /// <summary>
    /// The thousands drums really turn over the last 30 ft or so, but lag in a steep climb or dive.
    /// 100 ft reads them properly both ways.
    /// </summary>
    public const int AltimeterTurnover = 100;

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

    /// <summary>
    /// The pressure setting in hundredths of inHg, from its four drums, the highest digit first.
    /// Only the last drum stands between two digits: the others creep forward with the ones below.
    /// </summary>
    public static int ToPressure(IReadOnlyList<double> drums) =>
        Passed(drums[0]) * 1000 + Passed(drums[1]) * 100 + Passed(drums[2]) * 10 + (int)Math.Round(drums[3] * 10);

    // The margin absorbs a drum resting a hair before its digit.
    private static int Passed(double drum) => (int)Math.Floor(drum * 10 + 0.005);

    /// <summary>The HSD's selected course: one turn of its knob is 360 degrees.</summary>
    public static int ToCourse(uint raw, int maxValue) => (int)Math.Round(360.0 * raw / maxValue) % 360;
}
