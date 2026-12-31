using WCtrlDcsBiosBridge.Aircrafts.AJS37;
using WCtrlDcsBiosBridge.Aircrafts.C130J;
using WCtrlDcsBiosBridge.Aircrafts.F14;
using WCtrlDcsBiosBridge.Aircrafts.UH1H;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Everything the bridge needs to know to create a listener for an aircraft.
/// </summary>
internal sealed record AircraftCreationContext(
    UserOptions Options,
    bool IsPilot,
    bool SwitchWithSeat);

/// <summary>
/// Self-describing aircraft registration: DCS-BIOS module id, names, resources
/// and the listener factory. Adding an aircraft means adding one descriptor to
/// <see cref="AircraftRegistry.All"/> (plus the listener class itself) — the
/// factory, the CDU menu, the WPF selection panel and the DCS-BIOS json check
/// all derive from the registry.
/// </summary>
internal sealed record AircraftDescriptor(
    int ModuleId,
    string DisplayName,
    string JsonFile,
    string FontFile,
    bool HasSeatSelection,
    string[] DcsBiosNames,
    Func<AircraftCreationContext, AircraftListener> Create,
    int? DcsBiosModuleId = null)
{
    /// <summary>
    /// The id to look up in DCS-BIOS' own aircraft list. Normally the same as
    /// <see cref="ModuleId"/>, but a variant the bridge lists separately while DCS-BIOS
    /// files it under another module (the F-14B(U), which DCS-BIOS carries as an F-14)
    /// needs a registry id of its own while still loading that module's controls.
    /// </summary>
    public int EffectiveDcsBiosModuleId => DcsBiosModuleId ?? ModuleId;
}

/// <summary>
/// The user's resolved aircraft choice: which module, and which seat (pilot vs
/// copilot) for dual-seat aircraft.
/// </summary>
public sealed record AircraftSelection(int AircraftId, bool IsPilot);

internal static class AircraftRegistry
{
    public static readonly AircraftDescriptor A10C = new(
        5, "A-10C", "A-10C.json", "Resources/a10c-font-21x31.json", false,
        new[] { "A-10C", "A-10C_2" },
        c => new A10C_Listener(c.Options));

    public static readonly AircraftDescriptor AH64D = new(
        46, "AH-64D", "AH-64D.json", "Resources/ah64d-font-21x31.json", true,
        new[] { "AH-64D" },
        c => new AH64D_Listener(c.Options, c.IsPilot, c.SwitchWithSeat));

    public static readonly AircraftDescriptor FA18C = new(
        20, "F/A-18C", "FA-18C_hornet.json", "Resources/a10c-font-21x31.json", false,
        new[] { "FA-18C" },
        c => new FA18C_Listener(c.Options));

    public static readonly AircraftDescriptor CH47 = new(
        50, "CH-47F", "CH-47F.json", "Resources/ch47f-font-21x31.json", true,
        new[] { "CH-47F" },
        c => new CH47F_Listener(c.Options, c.IsPilot, c.SwitchWithSeat));

    public static readonly AircraftDescriptor F15E = new(
        44, "F-15E", "F-15E.json", "Resources/a10c-font-21x31.json", false,
        new[] { "F-15E" },
        c => new F15E_Listener(c.Options));

    public static readonly AircraftDescriptor M2000C = new(
        27, "M-2000C", "M-2000C.json", "Resources/ah64d-font-21x31.json", false,
        new[] { "M-2000C" },
        c => new M2000C_Listener(c.Options));

    public static readonly AircraftDescriptor F16C = new(
        17, "F-16C", "F-16C_50.json", "Resources/ah64d-font-21x31.json", false,
        new[] { "F-16C" },
        c => new F16C_Listener(c.Options));

    public static readonly AircraftDescriptor OH58D = new(
        49, "OH-58D", "OH-58D.json", "Resources/oh58d-font-21x31.json", false,
        new[] { "OH58D" },
        c => new OH58D_Listener(c.Options));

    public static readonly AircraftDescriptor UH1H = new(
        38, "UH-1H", "UH-1H.json", "Resources/a10c-font-21x31.json", false,
        new[] { "UH-1H" },
        c => new UH1H_Listener(c.Options));

    public static readonly AircraftDescriptor F14B = new(
        16, "F-14B", "F-14.json", "Resources/a10c-font-21x31.json", false,
        new[] { "F-14B", "F-14A-135-GR" },
        c => new F14_Listener(c.Options));

    // The F-14B(U) is the F-14B plus a CDNU, and DCS-BIOS' F-14 module covers both: "F-14BU"
    // among its aircraft names since v0.11.7, and the CDNU rows since v0.11.8. So the
    // listener derives from the F-14B's and everything it shows comes off the one module. It still needs a registry entry of its own: its own font (the
    // CDNU wants real lowercase), and the CDNU page on top. The id is ours, the DCS-BIOS one
    // is the F-14's, since that is the module carrying the controls.
    public static readonly AircraftDescriptor F14BU = new(
        1016, "F-14B(U)", "F-14.json", "Resources/f14bu-font-21x31.json", false,
        new[] { "F-14BU" },
        c => new F14BU_Listener(c.Options),
        DcsBiosModuleId: 16);

    // DCS-BIOS carries this aircraft, but not its CNI-MU: the module declares every switch and
    // lamp and not one line of the display. So the panel's LEDs come off DCS-BIOS like any
    // other aircraft's, while the screen still comes from wctrl-export.lua, laid out against
    // Resources/c130j-cni-pages.json.
    //
    // Id 51 is ours rather than DCSFlightpanels' — see the note in dcs-bios_modules.txt.
    //
    // The font is the A-10C's with one glyph redrawn. A CDU font's bitmaps need not look like
    // the characters they are filed under — the A-10C's U+2610 is an open-ended bracket pair,
    // which is what that aircraft wants there. The CNI uses the slot for an empty entry field
    // and wants a closed box, in both sizes.
    public static readonly AircraftDescriptor C130J = new(
        51, "C-130J", "C-130J.json", "Resources/c130j-font-21x31.json", true,
        new[] { "C-130J" },
        c => new C130J_Listener(c.Options, c.IsPilot));

    public static readonly AircraftDescriptor AJS37 = new(
        8, "AJS-37", "AJS37.json", "Resources/ajs37-font-23x31.json", false,
        new[] { "AJS37" },
        c => new AJS37_Listener(c.Options));

    /// <summary>
    /// Registry order is menu order. It is also match order for
    /// <see cref="FindByDcsBiosName"/>, which matches on prefix: "F-14BU" also starts
    /// with "F-14B", so the variant must come before the base aircraft.
    /// </summary>
    public static readonly IReadOnlyList<AircraftDescriptor> All = new[]
    {
        A10C, AH64D, FA18C, CH47, F15E, M2000C, F16C, OH58D, UH1H, F14BU, F14B, C130J, AJS37
    };

    public static AircraftDescriptor Find(int moduleId) =>
        All.FirstOrDefault(d => d.ModuleId == moduleId)
        ?? throw new NotSupportedException($"Aircraft {moduleId} not supported");

    /// <summary>
    /// Looks up a descriptor by the DCS-BIOS aircraft name sent via
    /// <c>MetadataStart/_ACFT_NAME</c>. Matches when the detected name
    /// starts with a registered DCS-BIOS name (case-insensitive), so
    /// e.g. "AH-64D_BLK_II" matches registered name "AH-64D".
    /// Returns <c>null</c> when no match is found.
    /// </summary>
    public static AircraftDescriptor? FindByDcsBiosName(string dcsBiosName)
    {
        if (string.IsNullOrEmpty(dcsBiosName)) return null;
        return All.FirstOrDefault(d =>
            d.DcsBiosNames.Any(n => dcsBiosName.StartsWith(n, StringComparison.OrdinalIgnoreCase)));
    }

    public static IEnumerable<string> ExpectedJsonFiles => All.Select(d => d.JsonFile).Distinct();
}
