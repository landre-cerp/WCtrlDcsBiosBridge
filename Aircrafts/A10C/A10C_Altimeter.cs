using System;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Reads the A-10C's altimeter. The pointer gives the last three digits on its own. The
/// thousands drums give the rest, and turn towards the next digit over the last 100 ft.
/// </summary>
internal static class A10C_Altimeter
{
    public static int ToFeet(double tenThousandsDrum, double thousandsDrum, double pointer)
    {
        var feet = Math.Min(999, (int)Math.Round(pointer * 1000));
        var turned = Math.Max(0, (feet - 900) / 100.0);

        var thousands = Digit(thousandsDrum, turned);
        var tenThousands = Digit(tenThousandsDrum, thousands == 9 ? turned : 0);

        return tenThousands * 10000 + thousands * 1000 + feet;
    }

    private static int Digit(double drum, double turned) =>
        ((int)Math.Round(drum * 10 - turned) + 10) % 10;
}
