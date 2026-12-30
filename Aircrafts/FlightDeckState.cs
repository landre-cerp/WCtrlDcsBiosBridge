using System.Collections.Concurrent;
using WCtrlDcsBiosBridge.Devices.Frontpanels;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Semantic, device-agnostic flight deck state. Aircraft listeners write the values
/// they can provide; frontpanel renderers read whatever their device can show.
/// A null value means "this aircraft does not provide it".
/// </summary>
internal class FlightDeckState
{
    // User LED bindings bypass the semantic properties below: the listener evaluates the
    // user's condition when the DCS-BIOS value arrives and drops the resulting on/off here,
    // keyed by device family and LED id. Concurrent because DCS-BIOS handlers write on the
    // receive thread while the frontpanel hub reads on its 100 ms render timer.
    private readonly ConcurrentDictionary<string, bool> _userLeds = new();

    private static string UserLedKey(LedDeviceFamily family, string ledId) =>
        $"{family}:{ledId.ToUpperInvariant()}";

    /// <summary>Records the evaluated state of a user-bound LED.</summary>
    public void SetUserLed(LedDeviceFamily family, string ledId, bool on) =>
        _userLeds[UserLedKey(family, ledId)] = on;

    /// <summary>
    /// Reads a user-bound LED. False when the user did not bind it — the renderer then
    /// leaves that LED to its built-in mapping.
    /// </summary>
    public bool TryGetUserLed(LedDeviceFamily family, string ledId, out bool on) =>
        _userLeds.TryGetValue(UserLedKey(family, ledId), out on);

    /// <summary>Whether any user binding writes here, so renderers can skip the overlay.</summary>
    public bool HasUserLeds => !_userLeds.IsEmpty;

    // The aircraft's own bindings for legends that have no semantic signal (see
    // PanelLedDefault): kept apart from the user's so a user binding always wins over them.
    private readonly ConcurrentDictionary<string, bool> _defaultLeds = new();

    /// <summary>Records the state of a LED the aircraft drives by default.</summary>
    public void SetDefaultLed(LedDeviceFamily family, string ledId, bool on) =>
        _defaultLeds[UserLedKey(family, ledId)] = on;

    /// <summary>Reads a LED the aircraft drives by default; false when it drives none.</summary>
    public bool TryGetDefaultLed(LedDeviceFamily family, string ledId, out bool on) =>
        _defaultLeds.TryGetValue(UserLedKey(family, ledId), out on);

    /// <summary>Whether the aircraft drives any LED by default, so renderers can skip the lookup.</summary>
    public bool HasDefaultLeds => !_defaultLeds.IsEmpty;

    /// <summary>
    /// Writes one of the LED signals by name, for the declared per-aircraft defaults. The
    /// properties below stay the way listeners and renderers read them; this is only the door
    /// that a table-driven default comes in through.
    /// </summary>
    public void SetSignal(FlightDeckSignal signal, bool on)
    {
        switch (signal)
        {
            case FlightDeckSignal.GearLeftDown: GearLeftDown = on; break;
            case FlightDeckSignal.GearNoseDown: GearNoseDown = on; break;
            case FlightDeckSignal.GearRightDown: GearRightDown = on; break;
            case FlightDeckSignal.GearWarning: GearWarning = on; break;
            case FlightDeckSignal.AutoBrkLoOn: LedAutoBrkLoOn = on; break;
            case FlightDeckSignal.AutoBrkMedOn: LedAutoBrkMedOn = on; break;
            case FlightDeckSignal.AutoBrkMaxOn: LedAutoBrkMaxOn = on; break;
            case FlightDeckSignal.AutoBrkLoDecel: LedAutoBrkLoDecel = on; break;
            case FlightDeckSignal.AutoBrkMedDecel: LedAutoBrkMedDecel = on; break;
            case FlightDeckSignal.AutoBrkMaxDecel: LedAutoBrkMaxDecel = on; break;
            case FlightDeckSignal.TerrOnNd: LedTerrOnNd = on; break;
            case FlightDeckSignal.BrkFanOn: LedBrkFanOn = on; break;
            case FlightDeckSignal.BrkFanHot: LedBrkFanHot = on; break;
            case FlightDeckSignal.RadioSlot1: RadioSlot1 = on; break;
            case FlightDeckSignal.RadioSlot2: RadioSlot2 = on; break;
            case FlightDeckSignal.RadioSlot3: RadioSlot3 = on; break;
            case FlightDeckSignal.RadioSlot4: RadioSlot4 = on; break;
            case FlightDeckSignal.RadioSlot5: RadioSlot5 = on; break;
            case FlightDeckSignal.RadioAdf: RadioAdf = on; break;
            case FlightDeckSignal.RadioNav: RadioNav = on; break;
            case FlightDeckSignal.RadioIls: RadioIls = on; break;
            case FlightDeckSignal.RadioAm: RadioAm = on; break;
            case FlightDeckSignal.RadioSquelch: RadioSquelch = on; break;
        }
    }

    /// <summary>
    /// Reads a LED signal. Null means this aircraft does not publish it, which renderers show
    /// as off.
    /// </summary>
    public bool? GetSignal(FlightDeckSignal signal) => signal switch
    {
        FlightDeckSignal.GearLeftDown => GearLeftDown,
        FlightDeckSignal.GearNoseDown => GearNoseDown,
        FlightDeckSignal.GearRightDown => GearRightDown,
        FlightDeckSignal.GearWarning => GearWarning,
        FlightDeckSignal.AutoBrkLoOn => LedAutoBrkLoOn,
        FlightDeckSignal.AutoBrkMedOn => LedAutoBrkMedOn,
        FlightDeckSignal.AutoBrkMaxOn => LedAutoBrkMaxOn,
        FlightDeckSignal.AutoBrkLoDecel => LedAutoBrkLoDecel,
        FlightDeckSignal.AutoBrkMedDecel => LedAutoBrkMedDecel,
        FlightDeckSignal.AutoBrkMaxDecel => LedAutoBrkMaxDecel,
        FlightDeckSignal.TerrOnNd => LedTerrOnNd,
        FlightDeckSignal.BrkFanOn => LedBrkFanOn,
        FlightDeckSignal.BrkFanHot => LedBrkFanHot,
        FlightDeckSignal.RadioSlot1 => RadioSlot1,
        FlightDeckSignal.RadioSlot2 => RadioSlot2,
        FlightDeckSignal.RadioSlot3 => RadioSlot3,
        FlightDeckSignal.RadioSlot4 => RadioSlot4,
        FlightDeckSignal.RadioSlot5 => RadioSlot5,
        FlightDeckSignal.RadioAdf => RadioAdf,
        FlightDeckSignal.RadioNav => RadioNav,
        FlightDeckSignal.RadioIls => RadioIls,
        FlightDeckSignal.RadioAm => RadioAm,
        FlightDeckSignal.RadioSquelch => RadioSquelch,
        _ => null,
    };


    /// <summary>
    /// The active and standby frequencies for radio panels (RMP32), and where their keys go.
    /// Null when the aircraft does not drive one; the panel's displays then stay blank.
    /// </summary>
    public RadioPanelState? RadioPanel { get; set; }

    /// <summary>
    /// The data entry display, for the ICP. Null when the aircraft has none; the screen then
    /// stays blank.
    /// </summary>
    public DataEntryDisplayState? DataEntryDisplay { get; set; }

    /// <summary>
    /// The up front controller's displays, for the UFC 2. Null when the aircraft has none; the
    /// displays then stay blank.
    /// </summary>
    public UpFrontControllerState? UpFrontController { get; set; }

    /// <summary>Airspeed in knots.</summary>
    public int? Speed { get; set; }

    /// <summary>Mach number in hundredths (82 for 0.82).</summary>
    public int? Mach { get; set; }

    private readonly object _showMachLock = new();
    private volatile bool _showMach;

    /// <summary>
    /// Changes the speed windows over between knots and Mach, on every panel at once. Only the
    /// display changes: nothing is sent to the aircraft.
    /// </summary>
    public void ToggleMach()
    {
        // Each panel calls this from its own input thread.
        lock (_showMachLock) _showMach = !_showMach;
    }

    /// <summary>What a speed window shows. Knots when the aircraft provides no Mach number.</summary>
    public (int? Value, bool IsMach) SpeedWindow =>
        _showMach && Mach is int mach ? (mach, true) : (Speed, false);

    public int? Heading { get; set; }
    public int? Altitude { get; set; }
    public int? VerticalSpeed { get; set; }

    /// <summary>
    /// Selected flight path angle in tenths of a degree (-68 for -6.8), shown instead of the
    /// vertical speed. The FCU's window stops at 9.9.
    /// </summary>
    public int? FlightPathAngle { get; set; }

    public int? PltCourse { get; set; }
    public int? CplCourse { get; set; }

    /// <summary>The autopilot mode selected holds the heading.</summary>
    public bool HeadingHold { get; set; }

    /// <summary>The autopilot mode selected holds the altitude.</summary>
    public bool AltitudeHold { get; set; }


    /// <summary>
    /// Barometric pressure in inHg * 100 (FCU convention, e.g. 2992 for 29.92 inHg), or in whole
    /// hPa (1013). The FCU tells them apart by their size.
    /// </summary>
    public int? BaroPressure { get; set; }

    public bool? GearLeftDown { get; set; }
    public bool? GearNoseDown { get; set; }
    public bool? GearRightDown { get; set; }

    public bool? LedAutoBrkLoOn { get; set; }
    public bool? LedAutoBrkMedOn { get; set; }
    public bool? LedAutoBrkMaxOn { get; set; }

    public bool? LedAutoBrkLoDecel { get; set; }
    public bool? LedAutoBrkMedDecel { get; set; }
    public bool? LedAutoBrkMaxDecel { get; set; }

    public bool? LedTerrOnNd { get; set; }

    public bool? LedBrkFanOn { get; set; }
    public bool? LedBrkFanHot { get; set; }

    public bool? RadioSlot1 { get; set; }
    public bool? RadioSlot2 { get; set; }
    public bool? RadioSlot3 { get; set; }
    public bool? RadioSlot4 { get; set; }
    public bool? RadioSlot5 { get; set; }
    public bool? RadioAdf { get; set; }
    public bool? RadioNav { get; set; }
    public bool? RadioIls { get; set; }
    public bool? RadioAm { get; set; }
    public bool? RadioSquelch { get; set; }

    /// <summary>Gear handle warning light (red).</summary>
    public bool? GearWarning { get; set; }

    /// <summary>
    /// Cockpit console brightness, 0-255. Null when the aircraft does not drive it
    /// (or lighting management is disabled); renderers then keep their family default.
    /// </summary>
    public byte? ConsoleBrightness { get; set; }

    /// <summary>
    /// 7 Segment LCD display brightness, 0-255. Null when the aircraft does not drive it
    /// (or lighting management is disabled); renderers then keep their family default.
    /// </summary>
    public int SegmentBrightnessPercent { get; set; } = 100;

    /// <summary>
    /// Chronograph display as "MMSS" digits (e.g. "1234" for 12:34).
    /// </summary>
    public string? ClockChrono { get; set; }

    /// <summary>
    /// UTC clock display as "HHMMSS" digits (e.g. "123456" for 12:34:56).
    /// </summary>
    public string? ClockUtcTime { get; set; }

    /// <summary>
    /// Elapsed-time display as "HHMM" digits (e.g. "1234" for 12:34).
    /// </summary>
    public string? ClockElapsedTime { get; set; }

}
