using DCS_BIOS;
using DCS_BIOS.EventArgs;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts;

internal enum DisplayMode { DED, NAV, RWR }

internal partial class F16C_Listener : AircraftListener
{
    private const string NAV_PAGE = "NAV";
    private const string RWR_PAGE = "RWR";

    private readonly Key _dedDisplayKey;
    private readonly Key _navDisplayKey;
    private readonly Key _rwrDisplayKey;

    private F16C_RmpRadio? _rmpRadio;
    private Timer? _rmpTimer;

    public F16C_Listener(UserOptions options)
        : base(AircraftRegistry.F16C, options)
    {
        _dedDisplayKey = Enum.TryParse<Key>(options.F16C.DedKey, out var prevKey)
            ? prevKey
            : Key.PrevPage;
        _navDisplayKey = Enum.TryParse<Key>(options.F16C.NavKey, out var nextKey)
            ? nextKey
            : Key.NextPage;
        _rwrDisplayKey = Enum.TryParse<Key>(options.F16C.RwrKey, out var rwrKey)
            ? rwrKey
            : Key.LineSelectRight1;

        AddNewPage(NAV_PAGE);
        AddNewPage(RWR_PAGE);
    }

    ~F16C_Listener() => Dispose(false);

    private void HandleKeyDown(object? sender, KeyEventArgs e)
    {
        if (e.Key == _dedDisplayKey)
        {
            SwitchDisplay(DisplayMode.DED);
        }
        else if (e.Key == _navDisplayKey)
        {
            SwitchDisplay(DisplayMode.NAV);
        }
        else if (e.Key == _rwrDisplayKey)
        {
            SwitchDisplay(DisplayMode.RWR);
        }
    }

    public void SwitchDisplay(DisplayMode newMode)
    {
        switch (newMode)
        {
            case DisplayMode.DED:
                _currentPage = DEFAULT_PAGE;
                InvalidateDedCache();
                RenderDed();
                break;
            case DisplayMode.NAV:
                _currentPage = NAV_PAGE;
                RenderNav();
                break;
            case DisplayMode.RWR:
                _currentPage = RWR_PAGE;
                RenderRwr();
                break;
        }
    }

    protected override void RegisterCduControls()
    {
        if (CduDevice != null)
        {
            CduDevice.KeyDown -= HandleKeyDown;
            CduDevice.KeyDown += HandleKeyDown;
        }

        RegisterLight("PRI_CONSOLES_BRT_KNB",    (ctrl, v) => SetCduBacklightBrightnessPercent((int)(v * 100 / ctrl.MaxValue)));
        RegisterLight("PRI_DATA_DISPLAY_BRT_KNB", (ctrl, v) => SetCduDisplayBrightnessPercent((int)(v * 100 / ctrl.MaxValue)));

        RegisterDedControls();
        RegisterNavControls();
        RegisterRwrControls();
    }

    protected override void RegisterFrontpanelControls()
    {
        // Gear lights and the master caution are declared in LedDefaults.

        RegisterActualValues(speed: false, altitude: false, mach: false);

        RegisterUInt("AIRSPEED", (ctrl, v) => FlightDeck.Speed = F16C_Gauges.ToKnots(v, ctrl.MaxValue));
        RegisterUInt("VVI", (ctrl, v) => FlightDeck.VerticalSpeed = F16C_Gauges.ToFeetPerMinute(v, ctrl.MaxValue));
        RegisterStr("EHSI_COURSE", v => FlightDeck.PltCourse = F16C_Gauges.ToCourse(v));

        RegisterMach();
        RegisterAltimeter();
        RegisterClock();

        var autopilot = new F16C_Autopilot(FlightDeck);
        RegisterUInt("AP_PITCH_SW", autopilot.SetPitch);
        RegisterUInt("AP_ROLL_SW", autopilot.SetRoll);

        RegisterRadioPanel();
        RegisterDataEntryDisplay();
    }

    private void RegisterDataEntryDisplay()
    {
        var ded = new DataEntryDisplayState();
        FlightDeck.DataEntryDisplay = ded;

        for (var i = 0; i < DataEntryDisplayState.LineCount; i++)
        {
            var line = i;
            RegisterStr($"DED_L{line + 1}", v => ded.Lines[line] = v);
            RegisterStr($"DED_L{line + 1}_FORMAT", v => ded.Formats[line] = v);
        }

        RegisterLight("PRI_DATA_DISPLAY_BRT_KNB", (ctrl, v) => ded.Brightness = (byte)(v * 255 / ctrl.MaxValue));
        RegisterLight("PRI_CONSOLES_BRT_KNB", (ctrl, v) => ded.KeyBrightness = (byte)(v * 255 / ctrl.MaxValue));
    }

    /// <summary>The cockpit clock, for the AGP32 and for the NAV page when there is a CDU.</summary>
    private void RegisterClock()
    {
        RegisterUInt("CLOCK_CURRTIME_H", (ctrl, v) =>
        {
            _clockH = F16C_Gauges.ToClockHour(v, ctrl.MaxValue);
            UpdateClock();
        });

        RegisterUInt("CLOCK_CURRTIME_MS", (ctrl, v) =>
        {
            // The clock has no seconds hand: the seconds are how far the minute hand is past its mark.
            (_clockMin, _clockSec) = Math.DivRem(F16C_Gauges.ToDialUnits(v, ctrl.MaxValue, 3600), 60);
            UpdateClock();
        });

        RegisterUInt("CLOCK_ELAPSED_TIME_M", (ctrl, v) =>
        {
            _elapsedMin = F16C_Gauges.ToDialUnits(v, ctrl.MaxValue, 60);
            UpdateChrono();
        });

        RegisterUInt("CLOCK_ELAPSED_TIME_SEC", (ctrl, v) =>
        {
            _elapsedSec = F16C_Gauges.ToDialUnits(v, ctrl.MaxValue, 60);
            UpdateChrono();
        });
    }

    private void UpdateClock()
    {
        FlightDeck.ClockUtcTime = $"{_clockH:D2}{_clockMin:D2}{_clockSec:D2}";
        if (HasCdu) RenderNav();
    }

    private void UpdateChrono()
    {
        FlightDeck.ClockChrono = $"{_elapsedMin:D2}{_elapsedSec:D2}";
        if (HasCdu) RenderNav();
    }

    private void RegisterMach()
    {
        int dial = 0;
        uint indicatedKnots = 0, feet = 0;
        void Update() => FlightDeck.Mach =
            F16C_Gauges.MachBelowTheStop(dial, Airspeed.ToMachHundredths(indicatedKnots, feet));

        RegisterUInt("MACH_INDICATOR", (ctrl, v) => { dial = F16C_Gauges.ToMachHundredths(v, ctrl.MaxValue); Update(); });
        RegisterUInt("IAS_US_INT", v => { indicatedKnots = v; Update(); });
        RegisterUInt("ALT_MSL_FT", v => { feet = v; Update(); });
    }

    private void RegisterAltimeter()
    {
        double tenThousandsDrum = 0, thousandsDrum = 0, pointer = 0;
        void Watch(string control, Action<double> update) => RegisterUInt(control, (ctrl, v) =>
        {
            update((double)v / ctrl.MaxValue);
            FlightDeck.Altitude = DrumAltimeter.ToFeet(
                tenThousandsDrum, thousandsDrum, pointer, F16C_Gauges.AltimeterTurnover);
        });
        Watch("ALT_10000_FT_CNT", v => tenThousandsDrum = v);
        Watch("ALT_1000_FT_CNT", v => thousandsDrum = v);
        Watch("ALT_100_FT_PTR", v => pointer = v);

        var pressureDrums = new double[4];
        for (var i = 0; i < pressureDrums.Length; i++)
        {
            var drum = i;
            RegisterUInt($"ALT_PRESSURE_DRUM_{drum}_CNT", (ctrl, v) =>
            {
                pressureDrums[drum] = (double)v / ctrl.MaxValue;
                FlightDeck.BaroPressure = DrumAltimeter.ToPressure(pressureDrums);
            });
        }
    }

    private void RegisterRadioPanel()
    {
        var state = new F16C_RadioState();
        var panel = new RadioPanelState();
        var radio = new F16C_RmpRadio(
            state,
            panel,
            (control, value) => DCSBIOS.Send("F16C_RMP", $"{control} {value}\n"),
            FlightDeck.SetSignal);
        _rmpRadio = radio;
        FlightDeck.RadioPanel = panel;

        void Watch(Action update) => radio.Update(update);

        RegisterStr("UHF_RADIO", v => Watch(() => state.UhfFreq = v));
        RegisterStr("VHF_RADIO", v => Watch(() => state.VhfFreq = v));
        RegisterStr("DED_L1", v => Watch(() => state.DedLine1 = v));
        RegisterStr("DED_L3", v => Watch(() => state.DedLine3 = v));
        RegisterStr("DED_L4", v => Watch(() => state.DedLine4 = v));
        RegisterUInt("COMM1_PWR_KNB", v => Watch(() => state.UhfOn = v > 0));
        RegisterUInt("COMM2_PWR_KNB", v => Watch(() => state.VhfOn = v > 0));
        RegisterUInt("ILS_PWR_KNB", v => Watch(() => state.IlsOn = v > 0));

        RegisterLight("PRI_DATA_DISPLAY_BRT_KNB", (ctrl, v) => panel.Brightness = (byte)(v * 255 / ctrl.MaxValue));

        radio.Refresh();
        _rmpTimer = new Timer(_ => radio.Tick(), null, F16C_RmpRadio.TickInterval, F16C_RmpRadio.TickInterval);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _rmpTimer?.Dispose();
            _rmpRadio?.Stop();
            if (CduDevice != null) CduDevice.KeyDown -= HandleKeyDown;
        }

        base.Dispose(disposing);
    }
}
