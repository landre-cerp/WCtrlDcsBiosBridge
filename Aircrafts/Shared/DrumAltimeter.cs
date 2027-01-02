using System;
using System.Collections.Generic;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Reads an altimeter that has a pointer and drums. The pointer gives the last three digits on its
/// own. The thousands drums give the rest, and turn towards the next digit over the last few feet.
/// </summary>
internal static class DrumAltimeter
{
    /// <param name="turnover">How many feet before the next thousand its drum starts to turn.</param>
    public static int ToFeet(double tenThousandsDrum, double thousandsDrum, double pointer, int turnover)
    {
        var feet = Math.Min(999, (int)Math.Round(pointer * 1000));
        var turned = Math.Max(0, (feet - 1000 + turnover) / (double)turnover);

        var thousands = Digit(thousandsDrum, turned);
        var tenThousands = Digit(tenThousandsDrum, thousands == 9 ? turned : 0);

        return tenThousands * 10000 + thousands * 1000 + feet;
    }

    /// <summary>
    /// The pressure setting in hundredths of inHg (2992 for 29.92), from its four drums, the
    /// lowest digit first.
    /// </summary>
    public static int ToPressure(IReadOnlyList<double> drums) =>
        Digit(drums[3], 0) * 1000 + Digit(drums[2], 0) * 100 + Digit(drums[1], 0) * 10 + Digit(drums[0], 0);

    private static int Digit(double drum, double turned) =>
        ((int)Math.Round(drum * 10 - turned) + 10) % 10;
}
