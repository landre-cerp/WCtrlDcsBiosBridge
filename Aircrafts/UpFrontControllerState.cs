namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// The displays of the F/A-18's up front controller (UFC), as DCS-BIOS exports them.
/// </summary>
internal class UpFrontControllerState
{
    public const int OptionCount = 5;

    public string ScratchpadString1 { get; set; } = string.Empty;
    public string ScratchpadString2 { get; set; } = string.Empty;
    public string ScratchpadNumber { get; set; } = string.Empty;

    /// <summary>The five option windows, from top to bottom.</summary>
    public string[] Options { get; } = Enumerable.Repeat(string.Empty, OptionCount).ToArray();

    /// <summary>Whether the ':' in front of each option window is lit.</summary>
    public bool[] Cues { get; } = new bool[OptionCount];

    public string Comm1 { get; set; } = string.Empty;
    public string Comm2 { get; set; } = string.Empty;

    /// <summary>Display brightness, 0-255. Null when the aircraft does not drive it.</summary>
    public byte? Brightness { get; set; }

    /// <summary>Key backlight, 0-255. Null when the aircraft does not drive it.</summary>
    public byte? KeyBrightness { get; set; }
}
