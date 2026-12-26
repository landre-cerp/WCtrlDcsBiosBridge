using System;
using System.Collections.Generic;
using System.Linq;
using WCtrlDcsBiosBridge.Devices.Frontpanels;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// The device-agnostic LED signals an aircraft can publish. A listener says "the left gear is
/// down"; each panel family decides which of its LEDs shows that, so one declaration lights
/// the right lamp on every panel that has one.
/// </summary>
public enum FlightDeckSignal
{
    GearLeftDown,
    GearNoseDown,
    GearRightDown,
    GearWarning,
    AutoBrkLoOn,
    AutoBrkMedOn,
    AutoBrkMaxOn,
    AutoBrkLoDecel,
    AutoBrkMedDecel,
    AutoBrkMaxDecel,
    TerrOnNd,
    BrkFanOn,
    BrkFanHot,

    /// <summary>
    /// The radio of a radio panel's first to fifth communication key (VHF1, VHF2, VHF3, HF1 and
    /// HF2 on the RMP32) is the one shown.
    /// </summary>
    RadioSlot1,
    RadioSlot2,
    RadioSlot3,
    RadioSlot4,
    RadioSlot5,

    /// <summary>A radio panel is showing the ADF, or a radio that is in its ADF mode.</summary>
    RadioAdf,

    /// <summary>A radio panel is showing the navigation radio.</summary>
    RadioNav,

    /// <summary>A radio panel is showing the ILS receiver.</summary>
    RadioIls,

    /// <summary>The radio a radio panel is showing is on AM rather than FM.</summary>
    RadioAm,

    /// <summary>The squelch of the radio a radio panel is showing is on.</summary>
    RadioSquelch,
}

/// <summary>
/// A signal this aircraft reads off DCS-BIOS controls: lit when any of them is non-zero.
/// One control is the usual case; several cover a lamp that answers to a set of conditions,
/// like a gear warning that lights when any leg is not locked down.
/// </summary>
public sealed record SignalDefault(FlightDeckSignal Signal, IReadOnlyList<string> Controls)
{
    public SignalDefault(FlightDeckSignal signal, params string[] controls)
        : this(signal, (IReadOnlyList<string>)controls) { }
}

/// <summary>An MCDU annunciator this aircraft drives straight from one DCS-BIOS control.</summary>
public sealed record McduLedDefault(McduLed Led, string Control);

/// <summary>
/// A frontpanel LED this aircraft drives straight from one DCS-BIOS control, for the legends
/// that have no <see cref="FlightDeckSignal"/> — a PAP3's autopilot modes mean nothing to an
/// A-10C, but a C-130J has a lamp for most of them. Lit when the control is non-zero, or at
/// one position of a selector.
/// </summary>
/// <param name="Led">The LED id, as listed by <see cref="LedCatalog.For"/>.</param>
/// <param name="Position">The one value that lights it; null for any but zero.</param>
public sealed record PanelLedDefault(LedDeviceFamily Device, string Led, string Control, uint? Position = null)
{
    public bool IsLit(uint value) => Position is uint position ? value == position : value != 0;

    /// <summary>The control, and the position when only one lights the LED.</summary>
    public string Describe() => Position is uint position ? $"{Control} = {position}" : Control;
}

/// <summary>
/// What the editor shows for a LED nobody has bound: the control it already follows, or a note
/// naming what the code works it out from. Both null means the LED is idle on this aircraft.
/// </summary>
public sealed record LedDefaultInfo(IReadOnlyList<string>? Controls, string? ComputedFrom)
{
    public static readonly LedDefaultInfo None = new(null, null);

    /// <summary>A signal read off these controls.</summary>
    public static LedDefaultInfo From(IReadOnlyList<string> controls) => new(controls, null);

    public static LedDefaultInfo From(string control) => new(new[] { control }, null);

    /// <summary>A signal the listener works out, described by what it derives it from.</summary>
    public static LedDefaultInfo Computed(string from) => new(null, from);

    public bool Exists => Controls is { Count: > 0 } || ComputedFrom != null;

    /// <summary>
    /// Names the controls compactly enough for a placeholder: the first one, and how many
    /// others join it.
    /// </summary>
    public string? Describe()
    {
        if (Controls is not { Count: > 0 }) return null;
        return Controls.Count == 1 ? Controls[0] : $"{Controls[0]} +{Controls.Count - 1}";
    }
}

/// <summary>
/// One aircraft's built-in LED behaviour, declared rather than buried in a lambda, so that the
/// listener that applies it and the editor that displays it read the same table and cannot
/// drift apart.
/// </summary>
public sealed class AircraftLedDefaults
{
    public IReadOnlyList<SignalDefault> Signals { get; init; } = Array.Empty<SignalDefault>();

    public IReadOnlyList<McduLedDefault> McduLeds { get; init; } = Array.Empty<McduLedDefault>();

    public IReadOnlyList<PanelLedDefault> PanelLeds { get; init; } = Array.Empty<PanelLedDefault>();

    /// <summary>
    /// Signals the listener derives in code because no single control expresses them — an OR of
    /// three lights, a bitfield off a raw register. The value names what it is worked out from.
    /// </summary>
    public IReadOnlyDictionary<FlightDeckSignal, string> ComputedSignals { get; init; } =
        new Dictionary<FlightDeckSignal, string>();

    /// <summary>MCDU annunciators derived in code, as <see cref="ComputedSignals"/>.</summary>
    public IReadOnlyDictionary<McduLed, string> ComputedMcduLeds { get; init; } =
        new Dictionary<McduLed, string>();

    /// <summary>Frontpanel LEDs derived in code, as <see cref="ComputedSignals"/>.</summary>
    public IReadOnlyDictionary<(LedDeviceFamily Device, string Led), string> ComputedPanelLeds { get; init; } =
        new Dictionary<(LedDeviceFamily, string), string>();

    public static readonly AircraftLedDefaults None = new();

    public LedDefaultInfo For(FlightDeckSignal signal)
    {
        var direct = Signals.FirstOrDefault(s => s.Signal == signal);
        if (direct != null) return LedDefaultInfo.From(direct.Controls);

        return ComputedSignals.TryGetValue(signal, out var from)
            ? LedDefaultInfo.Computed(from)
            : LedDefaultInfo.None;
    }

    public LedDefaultInfo For(McduLed led)
    {
        var direct = McduLeds.FirstOrDefault(l => l.Led == led);
        if (direct != null) return LedDefaultInfo.From(direct.Control);

        return ComputedMcduLeds.TryGetValue(led, out var from)
            ? LedDefaultInfo.Computed(from)
            : LedDefaultInfo.None;
    }

    public LedDefaultInfo For(LedDeviceFamily family, string ledId)
    {
        var direct = PanelLeds.FirstOrDefault(l =>
            l.Device == family && string.Equals(l.Led, ledId, StringComparison.OrdinalIgnoreCase));

        if (direct != null) return LedDefaultInfo.From(direct.Describe());

        var computed = ComputedPanelLeds.FirstOrDefault(l =>
            l.Key.Device == family && string.Equals(l.Key.Led, ledId, StringComparison.OrdinalIgnoreCase));

        return computed.Value != null ? LedDefaultInfo.Computed(computed.Value) : LedDefaultInfo.None;
    }
}

/// <summary>
/// Every aircraft's built-in LED behaviour, in one table. The base listener registers these
/// on start; the LED editor shows them as each row's starting point, so a user who has bound
/// nothing still sees what the aircraft is driving, and clearing a binding puts it back.
/// </summary>
public static class LedDefaults
{
    private static readonly Dictionary<int, AircraftLedDefaults> _byModuleId = new()
    {
        // A-10C
        [5] = new AircraftLedDefaults
        {
            Signals = new[]
            {
                new SignalDefault(FlightDeckSignal.GearLeftDown, "GEAR_L_SAFE"),
                new SignalDefault(FlightDeckSignal.GearNoseDown, "GEAR_N_SAFE"),
                new SignalDefault(FlightDeckSignal.GearRightDown, "GEAR_R_SAFE"),
                new SignalDefault(FlightDeckSignal.GearWarning, "HANDLE_GEAR_WARNING"),
            },
            // The RMP32's keys pick the radio shown: ARC-210 or VHF AM, UHF, VHF FM, ILS.
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
                [FlightDeckSignal.RadioSlot3] = "RMP VHF3 key",
                [FlightDeckSignal.RadioIls] = "RMP ILS key",
                [FlightDeckSignal.RadioAm] = "ARC210_MODULATION",
                [FlightDeckSignal.RadioAdf] = "UHF_FUNCTION, VHFFM_MODE",
                [FlightDeckSignal.RadioSquelch] = "squelch of the radio shown",
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "MASTER_CAUTION"),
                new McduLedDefault(McduLed.Fm1, "GUN_READY"),
                new McduLedDefault(McduLed.Fm2, "CANOPY_UNLOCKED"),
                new McduLedDefault(McduLed.Ind, "NOSEWHEEL_STEERING"),
            },
            // The LASTE panel. CMD A stays dark: DCS-BIOS does not say whether the autopilot is engaged.
            PanelLeds = new[]
            {
                new PanelLedDefault(LedDeviceFamily.Pap3, "Vs",      "LASTE_AP_MODE", 2), // PATH
                new PanelLedDefault(LedDeviceFamily.Pap3, "HdgSel",  "LASTE_AP_MODE", 1), // ALT/HDG
                new PanelLedDefault(LedDeviceFamily.Pap3, "AltHold", "LASTE_AP_MODE", 0), // ALT
                new PanelLedDefault(LedDeviceFamily.Pap3, "AtArm",   "LASTE_EAC"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "AThr", "LASTE_EAC"),
            },
        },

        // AH-64D
        [46] = new AircraftLedDefaults
        {
            // The RMP32's keys pick the radio shown, in the EUFD's order.
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
                [FlightDeckSignal.RadioSlot3] = "RMP VHF3 key",
                [FlightDeckSignal.RadioSlot4] = "RMP HF1 key",
                [FlightDeckSignal.RadioSlot5] = "RMP HF2 key",
                [FlightDeckSignal.RadioSquelch] = "squelch of the radio shown",
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "PLT_MASTER_CAUTION_L"),
                new McduLedDefault(McduLed.Ind, "PLT_MASTER_WARNING_L"),
            },
        },

        // F/A-18C
        [20] = new AircraftLedDefaults
        {
            ComputedPanelLeds = new Dictionary<(LedDeviceFamily, string), string>
            {
                [(LedDeviceFamily.Pap3, "AtArm")] = "HUD_ATC_NWS_ENGAGED",
                [(LedDeviceFamily.FcuEfis, "AThr")] = "HUD_ATC_NWS_ENGAGED",
            },
            Signals = new[]
            {
                new SignalDefault(FlightDeckSignal.GearLeftDown, "FLP_LG_LEFT_GEAR_LT"),
                new SignalDefault(FlightDeckSignal.GearNoseDown, "FLP_LG_NOSE_GEAR_LT"),
                new SignalDefault(FlightDeckSignal.GearRightDown, "FLP_LG_RIGHT_GEAR_LT"),
                new SignalDefault(FlightDeckSignal.GearWarning, "LANDING_GEAR_HANDLE_LT"),
                new SignalDefault(FlightDeckSignal.AutoBrkLoDecel, "FLP_LG_HALF_FLAPS_LT"),
                new SignalDefault(FlightDeckSignal.AutoBrkMedDecel, "FLP_LG_FULL_FLAPS_LT"),
            },
            // The RMP32's keys pick the radio shown: VHF1 is COMM 1, VHF2 COMM 2.
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "MASTER_CAUTION_LT"),
            },
        },

        // CH-47F
        [50] = new AircraftLedDefaults
        {
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "PLT_MASTER_CAUTION_LIGHT"),
            },
        },

        // M-2000C — every cockpit LED comes off a raw lighting register, so none of them is one control.
        [27] = new AircraftLedDefaults
        {
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.GearLeftDown] = "gear configuration bits",
                [FlightDeckSignal.GearNoseDown] = "gear configuration bits",
                [FlightDeckSignal.GearRightDown] = "gear configuration bits",
                [FlightDeckSignal.GearWarning] = "gear lever and configuration bits",
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
            },
            ComputedMcduLeds = new Dictionary<McduLed, string>
            {
                [McduLed.Fail] = "PCN light register (UNI)",
                [McduLed.Fm1] = "PCN light register (ALN)",
                [McduLed.Fm2] = "PCN light register (SEC)",
                [McduLed.Fm] = "PCN light register (NDEG)",
                [McduLed.Ind] = "PCN light register (MIP)",
                [McduLed.Rdy] = "PCN light register (PRET)",
            },
            // The autopilot panel's lamps. Its amber P means the pilot has the stick while the
            // autopilot waits, the nearest thing to control wheel steering.
            PanelLeds = new[]
            {
                new PanelLedDefault(LedDeviceFamily.Pap3, "CmdA",    "AP_MASTER_VERT"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "CwsA",    "AP_MASTER_AMBRE"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "AltHold", "AP_ALT_VERT"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "LvlChg",  "AP_SELECT_ALT_VERT"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "VorLoc",  "AP_L_VERT"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "App",     "AP_G_VERT"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "Ap1",  "AP_MASTER_VERT"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "Loc",  "AP_L_VERT"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "Appr", "AP_G_VERT"),
            },
        },

        // F-16C
        [17] = new AircraftLedDefaults
        {
            ComputedPanelLeds = new Dictionary<(LedDeviceFamily, string), string>
            {
                [(LedDeviceFamily.Pap3, "CmdA")] = "AP_PITCH_SW",
                [(LedDeviceFamily.Pap3, "AltHold")] = "AP_PITCH_SW",
                [(LedDeviceFamily.Pap3, "HdgSel")] = "AP_ROLL_SW, AP_PITCH_SW",
                [(LedDeviceFamily.Pap3, "Lnav")] = "AP_ROLL_SW, AP_PITCH_SW",
                [(LedDeviceFamily.FcuEfis, "Ap1")] = "AP_PITCH_SW",
            },
            Signals = new[]
            {
                new SignalDefault(FlightDeckSignal.GearLeftDown, "LIGHT_GEAR_L"),
                new SignalDefault(FlightDeckSignal.GearNoseDown, "LIGHT_GEAR_N"),
                new SignalDefault(FlightDeckSignal.GearRightDown, "LIGHT_GEAR_R"),
                new SignalDefault(FlightDeckSignal.GearWarning, "LIGHT_GEAR_WARN"),
            },
            // The RMP32's keys pick the radio shown: VHF1 is COM 1 (UHF), VHF2 COM 2 (VHF).
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
                [FlightDeckSignal.RadioIls] = "RMP ILS key",
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "LIGHT_MASTER_CAUTION"),
            },
        },

        // UH-1H
        [38] = new AircraftLedDefaults
        {
            // The RMP32's keys follow what the intercom selector and the ADF / NAV keys show: VHF1 is
            // the FM (selector position 1), VHF2 the UHF and VHF3 the VHF AM (position 3).
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "intercom selector",
                [FlightDeckSignal.RadioSlot2] = "intercom selector",
                [FlightDeckSignal.RadioSlot3] = "intercom selector",
                [FlightDeckSignal.RadioAdf] = "RMP ADF key",
                [FlightDeckSignal.RadioNav] = "RMP NAV key",
                [FlightDeckSignal.RadioSquelch] = "squelch of the radio shown",
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "MASTER_CAUTION_IND"),
            },
        },

        // C-130J — the gear, the master caution and, since DCS-BIOS v0.11.9, the CNI-MU's EXEC
        // annunciator are the module's own controls (PLT_CNI_EXEC_LED moved to argument 3990;
        // before that it sat on 3390, which never left zero). It is declared on both annunciators
        // because the panels disagree on which one exists: EXEC on the PFPs, RDY on the MCDU.
        [51] = new AircraftLedDefaults
        {
            Signals = new[]
            {
                new SignalDefault(FlightDeckSignal.GearLeftDown, "LANDING_GEAR_LOCKED_L"),
                new SignalDefault(FlightDeckSignal.GearNoseDown, "LANDING_GEAR_LOCKED_C"),
                new SignalDefault(FlightDeckSignal.GearRightDown, "LANDING_GEAR_LOCKED_R"),
                new SignalDefault(FlightDeckSignal.GearWarning, "LANDING_GEAR_LEVER_LIGHT"),
            },
            McduLeds = new[]
            {
                new McduLedDefault(McduLed.Fail, "PLT_REF_MODE_MASTER_CAUTION_L"),
                new McduLedDefault(McduLed.Exec, "PLT_CNI_EXEC_LED"),
                new McduLedDefault(McduLed.Rdy, "PLT_CNI_EXEC_LED"),
            },

            // The PAP3's legends are a 737's, so most map onto the nearest C-130J mode light by
            // role rather than name; the ones without a counterpart carry the warning lamps.
            // Layout shared by Furlow on the ED forum ("Winwing MCDU, can it be used in DCS for
            // other aircraft", page 12).
            PanelLeds = new[]
            {
                new PanelLedDefault(LedDeviceFamily.Pap3, "Speed",   "PLT_AP_MODE_IAS_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "LvlChg",  "PLT_AP_MODE_SEL_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "HdgSel",  "PLT_AP_MODE_HDG_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "Lnav",    "PLT_AP_MODE_NAV_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "VorLoc",  "PLT_HUD_CAT2_ON"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "App",     "PLT_AP_MODE_APPR_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "AltHold", "PLT_AP_MODE_ALT_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "Vs",      "PLT_AP_MODE_VS_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "CmdA",    "PLT_REF_MODE_MASTER_WARNING_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "CwsA",    "PLT_MODE_ANNUNCIATOR_GO_ARND"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "CmdB",    "PLT_REF_MODE_MASTER_CAUTION_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "CwsB",    "PLT_AP_MODE_CAPS_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "AtArm",   "PLT_AP_MODE_AT_L"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "FdL",     "PLT_HUD_VIS_ON"),
                new PanelLedDefault(LedDeviceFamily.Pap3, "FdR",     "PLT_HUD_UNCG_ON"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "Ap1",  "PLT_MODE_ANNUNCIATOR_AP_ON"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "AThr", "PLT_AP_MODE_AT_L"),
                new PanelLedDefault(LedDeviceFamily.FcuEfis, "Appr", "PLT_AP_MODE_APPR_L"),
            },
        },

        // F-14B — the warning lights when any leg reports itself not locked down.
        [16] = new AircraftLedDefaults
        {
            Signals = new[]
            {
                new SignalDefault(FlightDeckSignal.GearLeftDown, "PLT_GEAR_L_IND_L"),
                new SignalDefault(FlightDeckSignal.GearNoseDown, "PLT_GEAR_NOSE_IND_L"),
                new SignalDefault(FlightDeckSignal.GearRightDown, "PLT_GEAR_R_IND_L"),
                new SignalDefault(FlightDeckSignal.GearWarning,
                    "PLT_GEAR_L_OFF_L", "PLT_GEAR_NOSE_OFF_L", "PLT_GEAR_R_OFF_L"),
            },
            // The RMP32's keys pick the radio shown: VHF1 the pilot's ARC-159, VHF2 the RIO's ARC-182.
            ComputedSignals = new Dictionary<FlightDeckSignal, string>
            {
                [FlightDeckSignal.RadioSlot1] = "RMP VHF1 key",
                [FlightDeckSignal.RadioSlot2] = "RMP VHF2 key",
                [FlightDeckSignal.RadioAm] = "RIO_VUHF_FM_AM",
                [FlightDeckSignal.RadioSquelch] = "squelch of the radio shown",
            },
            ComputedPanelLeds = new Dictionary<(LedDeviceFamily, string), string>
            {
                [(LedDeviceFamily.Pap3, "CmdA")] = "PLT_AUTOPLT_ENGAGE",
                [(LedDeviceFamily.Pap3, "AltHold")] = "PLT_AUTOPLT_ALT",
                [(LedDeviceFamily.Pap3, "HdgSel")] = "PLT_AUTOPLT_HDG, PLT_AUTOPLT_ENGAGE",
                [(LedDeviceFamily.Pap3, "Lnav")] = "PLT_AUTOPLT_HDG, PLT_AUTOPLT_ENGAGE, PLT_VDI_LIGHT_APREF",
                [(LedDeviceFamily.FcuEfis, "Ap1")] = "PLT_AUTOPLT_ENGAGE",
            },
        },
    };

    /// <summary>
    /// What <paramref name="descriptor"/>'s aircraft lights on its own. Keyed by the DCS-BIOS
    /// module id rather than the registry one, so a variant the bridge lists separately but
    /// DCS-BIOS files under another module (the F-14B(U)) lights what that module declares.
    /// </summary>
    internal static AircraftLedDefaults For(AircraftDescriptor descriptor) =>
        _byModuleId.GetValueOrDefault(descriptor.EffectiveDcsBiosModuleId, AircraftLedDefaults.None);

    /// <summary>What the aircraft with this registry display name lights on its own.</summary>
    internal static AircraftLedDefaults ForDisplayName(string displayName)
    {
        var descriptor = AircraftRegistry.All.FirstOrDefault(d =>
            string.Equals(d.DisplayName, displayName, StringComparison.Ordinal));

        return descriptor is null ? AircraftLedDefaults.None : For(descriptor);
    }
}
