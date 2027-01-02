namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// The F-16's data entry display (DED): five lines of 24 characters, as DCS-BIOS exports them.
/// </summary>
internal class DataEntryDisplayState
{
    public const int LineCount = 5;

    public string[] Lines { get; } = Enumerable.Repeat(string.Empty, LineCount).ToArray();

    /// <summary>One format letter per character of <see cref="Lines"/>: i = inverse, b = big.</summary>
    public string[] Formats { get; } = Enumerable.Repeat(string.Empty, LineCount).ToArray();

    /// <summary>Screen brightness, 0-255. Null when the aircraft does not drive it.</summary>
    public byte? Brightness { get; set; }

    /// <summary>Key backlight, 0-255. Null when the aircraft does not drive it.</summary>
    public byte? KeyBrightness { get; set; }
}
