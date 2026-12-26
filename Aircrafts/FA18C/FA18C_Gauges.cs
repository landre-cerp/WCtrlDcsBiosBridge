namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Reads the F/A-18C's standby instruments. The marks are the gauges' own, from the module's
/// mainpanel_init.lua.
/// </summary>
internal static class FA18C_Gauges
{
    private static readonly (double Position, double Value)[] AirspeedMarks =
    {
        (0.0, 0), (0.0445, 60), (0.15, 100), (0.348, 150), (0.586, 200), (0.636, 250), (0.673, 300),
        (0.715, 350), (0.748, 400), (0.782, 450), (0.819, 500), (0.849, 550), (0.870, 600), (0.898, 650),
        (0.922, 700), (0.950, 750), (0.976, 800), (1.0, 850),
    };

    // Either side of the middle. The gauge is symmetrical.
    private static readonly (double Position, double Value)[] VerticalSpeedMarks =
    {
        (0.0, 0), (0.22, 500), (0.40, 1000), (0.605, 2000), (0.73, 3000), (0.83, 4000), (1.0, 6000),
    };

    public static int ToKnots(uint raw, int maxValue) =>
        (int)Math.Round(Read(AirspeedMarks, (double)raw / maxValue));

    /// <summary>The vertical speed, in feet per minute. The needle stops at 6,000 either way.</summary>
    public static int ToFeetPerMinute(uint raw, int maxValue)
    {
        // DCS-BIOS exports -1 to 1 as 0 to the maximum.
        var argument = 2.0 * raw / maxValue - 1;
        return Math.Sign(argument) * (int)Math.Round(Read(VerticalSpeedMarks, Math.Abs(argument)));
    }

    /// <summary>
    /// The altitude. The thousands drum turns all the way between two digits, and one turn of the
    /// ten thousands drum stops at 9.
    /// </summary>
    public static int ToFeet(double tenThousandsDrum, double thousandsDrum, double pointer) =>
        DrumAltimeter.ToFeet(tenThousandsDrum * 0.9, thousandsDrum, pointer, turnover: 1000);

    /// <summary>
    /// The pressure setting in hundredths of inHg (2992 for 29.92). The last drum shows both the
    /// tens and the units, from 26 to 31. A drum only turns while the one below goes from 9 to 0, and
    /// by as much, so they all round together.
    /// </summary>
    public static int ToPressure(double hundredthsDrum, double tenthsDrum, double inchesDrum) =>
        (int)Math.Round(26 + 5 * inchesDrum) * 100
        + (int)Math.Round(tenthsDrum * 10) % 10 * 10
        + (int)Math.Round(hundredthsDrum * 10) % 10;

    /// <summary>The HUD shows ATC while the automatic throttle is engaged.</summary>
    public static bool IsAutothrottleOn(string hudCue) => hudCue.Trim() == "ATC";

    private static double Read((double Position, double Value)[] marks, double position)
    {
        for (var i = 1; i < marks.Length; i++)
        {
            var (from, low) = marks[i - 1];
            var (to, high) = marks[i];
            if (position <= to) return low + (position - from) / (to - from) * (high - low);
        }

        return marks[^1].Value;
    }
}
