using System.Globalization;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// The frequencies a radio can be tuned to, in kHz: one range, or several with gaps between
/// them, all with the same channel step. Every frequency it returns is one the radio accepts.
/// </summary>
internal sealed class RadioBand
{
    private readonly (int MinKhz, int MaxKhz)[] _ranges;

    /// <param name="stepKhz">The channel step.</param>
    /// <param name="ranges">The ranges, lowest first, both ends included.</param>
    public RadioBand(int stepKhz, params (int MinKhz, int MaxKhz)[] ranges)
    {
        if (ranges.Length == 0) throw new ArgumentException("A band needs at least one range.", nameof(ranges));

        StepKhz = stepKhz;
        _ranges = ranges;
    }

    public int StepKhz { get; }

    public int MinKhz => _ranges[0].MinKhz;

    /// <summary>The channel closest to a frequency.</summary>
    public int Snap(int khz)
    {
        var (min, max) = _ranges.MinBy(r => Distance(r, khz));
        var clamped = Math.Clamp(khz, min, max);
        var steps = (int)Math.Round((clamped - min) / (double)StepKhz);
        return Math.Min(min + steps * StepKhz, max);
    }

    /// <summary>
    /// The channel <paramref name="deltaKhz"/> away. A move that lands in a gap goes on to the
    /// near end of the next range; one that leaves the band stops at its edge.
    /// </summary>
    public int Tune(int khz, int deltaKhz)
    {
        var target = khz + deltaKhz;

        if (deltaKhz > 0)
        {
            foreach (var (min, max) in _ranges)
            {
                if (target <= max) return Snap(Math.Max(target, min));
            }
        }
        else
        {
            foreach (var (min, max) in _ranges.Reverse())
            {
                if (target >= min) return Snap(Math.Min(target, max));
            }
        }

        return Snap(target);
    }

    private static int Distance((int MinKhz, int MaxKhz) range, int khz) =>
        khz < range.MinKhz ? range.MinKhz - khz : Math.Max(0, khz - range.MaxKhz);
}

/// <summary>
/// The standby frequencies of an aircraft whose radios have none: they are local to the bridge.
/// Each radio has its own, which follows the active frequency until the user tunes it.
/// </summary>
internal sealed class StandbyFrequencies<TRadio>(Func<TRadio, RadioBand> bandOf) where TRadio : struct, Enum
{
    private readonly Dictionary<TRadio, int> _khz = new();

    /// <summary>The standby the user tuned, or the radio's own frequency until they do.</summary>
    public int? Get(TRadio radio, int? activeKhz)
    {
        if (_khz.TryGetValue(radio, out var khz)) return khz;
        return activeKhz is int active ? bandOf(radio).Snap(active) : null;
    }

    public void Set(TRadio radio, int khz) => _khz[radio] = bandOf(radio).Snap(khz);

    public void Tune(TRadio radio, int? activeKhz, int deltaKhz)
    {
        var band = bandOf(radio);
        _khz[radio] = band.Tune(Get(radio, activeKhz) ?? band.MinKhz, deltaKhz);
    }
}

/// <summary>Frequencies and channels as DCS-BIOS and a radio panel write them.</summary>
internal static class RadioText
{
    /// <summary>"123.450" to 123450, or null when the text is not a frequency (DCS shows dashes while off).</summary>
    public static int? ParseMhz(string? text)
    {
        if (string.IsNullOrWhiteSpace(text)) return null;
        return double.TryParse(text.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var mhz) && mhz > 0
            ? (int)Math.Round(mhz * 1000)
            : null;
    }

    /// <summary>123450 to "123.450".</summary>
    public static string ThreeDecimals(int khz) => $"{khz / 1000}.{khz % 1000:000}";

    /// <summary>251050 to "251.05", for a radio that tunes in 50 kHz steps.</summary>
    public static string TwoDecimals(int khz) => $"{khz / 1000}.{khz % 1000 / 10:00}";

    /// <summary>A preset channel, on the six characters of a panel's display.</summary>
    public static string Channel(int channel) => $"CH {channel,3}";
}
