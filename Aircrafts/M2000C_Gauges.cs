namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Reads the M-2000C's needles. The cockpit files do not give their scales: these were measured
/// in flight against the simulator's own altitude and airspeed.
/// </summary>
internal static class M2000C_Gauges
{
    /// <summary>The altimeter's thousands drums turn over the last 20 ft.</summary>
    public const int AltimeterTurnover = 20;

    /// <summary>
    /// The airspeed needle, in knots. The indicated airspeed DCS exports reads up to 20 kt lower at
    /// 28,000 ft, for want of the compressibility correction the instrument has.
    /// </summary>
    public static int ToKnots(uint needle, int maxValue) =>
        (int)Math.Round(1000.0 * needle / maxValue);

    /// <summary>The variometer, in feet per minute. The needle stops at 6,000 either way.</summary>
    public static int ToFeetPerMinute(uint needle, int maxValue) =>
        (int)Math.Round(12000.0 * needle / maxValue - 6000);
}
