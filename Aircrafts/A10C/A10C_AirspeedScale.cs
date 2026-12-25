namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Turns the AIRSPEED_NEEDLE position into the airspeed the HUD and the CDU show. The marks are
/// the gauge's own, from the A-10C's mainpanel_init.lua.
/// </summary>
internal static class A10C_AirspeedScale
{
    private const int KnotsPerMark = 50;

    // The gauge reads about 2% above the CDU. Measured in the simulator from 155 to 321 kt, at
    // 2,000 and 11,400 ft. IAS_US_INT has no such constant ratio: its error grows with the speed.
    private const double HudRatio = 0.979;

    // Needle position at 0, 50, 100 ... 550 kt.
    private static readonly double[] Marks =
        { 0.0, 0.048, 0.141, 0.238, 0.333, 0.425, 0.521, 0.616, 0.712, 0.807, 0.902, 0.997 };

    public static int ToKnots(uint raw, int maxValue)
    {
        var position = (double)raw / maxValue;

        for (var i = 1; i < Marks.Length; i++)
        {
            if (position > Marks[i]) continue;
            var fraction = (position - Marks[i - 1]) / (Marks[i] - Marks[i - 1]);
            return (int)System.Math.Round((i - 1 + fraction) * KnotsPerMark * HudRatio);
        }

        return (int)System.Math.Round((Marks.Length - 1) * KnotsPerMark * HudRatio);
    }
}
