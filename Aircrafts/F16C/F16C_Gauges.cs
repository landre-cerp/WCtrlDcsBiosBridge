namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Turns the F-16C's needle positions into values. The marks are the gauges' own, from the
/// module's mainpanel_init.lua.
/// </summary>
internal static class F16C_Gauges
{
    /// <summary>The altimeter's thousands drums turn over the last 100 ft.</summary>
    public const int AltimeterTurnover = 100;

    private static readonly (double Position, double Value)[] AirspeedMarks =
    {
        (0.0, 0), (0.042, 80), (0.095, 100), (0.152, 150), (0.182, 170), (0.199, 200), (0.255, 250),
        (0.303, 300), (0.355, 350), (0.402, 400), (0.455, 450), (0.653, 650), (0.698, 700),
        (0.750, 750), (0.797, 800), (0.850, 850),
    };

    // The Mach dial turns backwards.
    private static readonly (double Position, double Value)[] MachMarks =
    {
        (0.387, 250), (0.422, 240), (0.459, 230), (0.493, 220), (0.528, 210), (0.562, 200), (0.596, 190),
        (0.632, 180), (0.668, 170), (0.704, 160), (0.741, 150), (0.775, 140), (0.812, 130), (0.848, 120),
        (0.885, 110), (0.902, 105), (0.921, 100), (0.958, 50), (1.0, 0),
    };

    // DCS-BIOS exports -1 to 1 as 0 to the maximum. The gauge is not symmetrical.
    private static readonly (double Position, double Value)[] VerticalSpeedMarks =
    {
        (0.0, -10000), (0.115, -6000), (0.5, 0), (1.0, 6000),
    };

    public static int ToKnots(uint raw, int maxValue) => Read(AirspeedMarks, (double)raw / maxValue);

    /// <summary>The Mach number the dial shows, in hundredths (82 for 0.82).</summary>
    public static int ToMachHundredths(uint raw, int maxValue) => Read(MachMarks, (double)raw / maxValue);

    /// <summary>The dial stops at 0.50, so a lower Mach number has to be the estimated one.</summary>
    public static int MachBelowTheStop(int dial, int estimated) =>
        dial > DialStop ? dial : Math.Min(DialStop, estimated);

    private const int DialStop = 50;

    public static int ToFeetPerMinute(uint raw, int maxValue) => Read(VerticalSpeedMarks, (double)raw / maxValue);

    /// <summary>The course shown on the EHSI; null when it shows none.</summary>
    public static int? ToCourse(string text) =>
        int.TryParse(text.Trim(), out var course) && course is >= 0 and <= 360 ? course : null;

    /// <summary>The hour the clock's 12-hour needle is on, 1 to 12.</summary>
    public static int ToClockHour(uint raw, int maxValue)
    {
        var hour = ToDialUnits(raw, maxValue, 12);
        return hour == 0 ? 12 : hour;
    }

    /// <summary>
    /// How far a needle that starts at the top is round its dial, in whole units of
    /// <paramref name="unitsPerTurn"/>. DCS-BIOS rounds positions down, so a needle exactly on a mark
    /// arrives just short of it: the added step puts it back on.
    /// </summary>
    public static int ToDialUnits(uint raw, int maxValue, int unitsPerTurn) =>
        (int)((raw + 1L) * unitsPerTurn / maxValue) % unitsPerTurn;

    private static int Read((double Position, double Value)[] marks, double position)
    {
        if (position <= marks[0].Position) return (int)marks[0].Value;

        for (var i = 1; i < marks.Length; i++)
        {
            if (position > marks[i].Position) continue;
            var fraction = (position - marks[i - 1].Position) / (marks[i].Position - marks[i - 1].Position);
            return (int)Math.Round(marks[i - 1].Value + fraction * (marks[i].Value - marks[i - 1].Value));
        }

        return (int)marks[^1].Value;
    }
}
