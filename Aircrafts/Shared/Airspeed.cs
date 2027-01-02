namespace WCtrlDcsBiosBridge.Aircrafts;

internal static class Airspeed
{
    private const double SeaLevelSpeedOfSoundKnots = 661.47;
    private const double TropopauseFeet = 36089;

    /// <summary>
    /// The Mach number in hundredths (82 for 0.82). DCS's indicated airspeed has no compressibility
    /// correction, so the pressure at the altitude is all it takes, in a standard atmosphere.
    /// </summary>
    public static int ToMachHundredths(double indicatedKnots, double altitudeFeet)
    {
        var pressureRatio = Math.Pow(1 - 6.8756e-6 * Math.Min(altitudeFeet, TropopauseFeet), 5.2559);
        if (altitudeFeet > TropopauseFeet)
            pressureRatio *= Math.Exp((TropopauseFeet - altitudeFeet) / 20806);

        return (int)Math.Round(100 * indicatedKnots / (SeaLevelSpeedOfSoundKnots * Math.Sqrt(pressureRatio)));
    }
}
