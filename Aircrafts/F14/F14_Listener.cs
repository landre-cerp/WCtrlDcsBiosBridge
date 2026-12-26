using DCS_BIOS;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts.F14;

internal partial class F14_Listener : AircraftListener
{
    private const string RADIO_PAGE = "RADIO";

    private readonly Key _rioDisplayKey;
    private readonly Key _radioDisplayKey;


    private string _clockH  = "00";
    private string _clockM  = "00";
    private string _timerT  = "00";
    private string _timerTm = "00";
    private string _timerTs = "00";

    public F14_Listener(UserOptions options) : this(AircraftRegistry.F14B, options) { }

    /// <summary>
    /// Variant constructor: the F-14B(U) is the same aircraft plus a CDNU and takes every
    /// F-14 control from here, while registering under its own descriptor and font. See
    /// <see cref="F14BU_Listener"/>.
    /// </summary>
    protected F14_Listener(AircraftDescriptor descriptor, UserOptions options)
        : base(descriptor, options)
    {
        _rioDisplayKey = Enum.TryParse<Key>(options.F14.RioKey, out var rioKey)
            ? rioKey : Key.PrevPage;
        _radioDisplayKey = Enum.TryParse<Key>(options.F14.RadioKey, out var radioKey)
            ? radioKey : Key.NextPage;

        AddNewPage(RADIO_PAGE);
    }

    ~F14_Listener() => Dispose(false);

    protected virtual void HandleKeyDown(object? sender, KeyEventArgs e)
    {
        if (e.Key == _rioDisplayKey)
        {
            _currentPage = DEFAULT_PAGE;
            RenderRioPage();
        }
        else if (e.Key == _radioDisplayKey)
        {
            _currentPage = RADIO_PAGE;
            RenderRadioPage();
        }
    }

    protected override void RegisterCduControls()
    {
        if (CduDevice != null)
        {
            CduDevice.KeyDown -= HandleKeyDown;
            CduDevice.KeyDown += HandleKeyDown;
        }

        RegisterRioControls();
        RegisterRadioControls();
        _currentPage = RADIO_PAGE;
        RenderRadioPage();
    }

    protected override void RegisterFrontpanelControls()
    {
        // The gear lights, warning included, are declared in LedDefaults.

        RegisterUInt("PLT_CLOCK_H",  (ctrl, v) => { _clockH  = ((int)(v * 12 / (ctrl.MaxValue + 1))).ToString("D2"); FlightDeck.ClockUtcTime = _clockH + _clockM + "00"; });
        RegisterUInt("PLT_CLOCK_M",  (ctrl, v) => { _clockM  = ((int)(v * 60 / (ctrl.MaxValue + 1))).ToString("D2"); FlightDeck.ClockUtcTime = _clockH + _clockM + "00"; });
        RegisterUInt("PLT_CLOCK_T",  (ctrl, v) => { _timerT  = ((int)(v * 12 / (ctrl.MaxValue + 1))).ToString("D2"); UpdateChrono(); });
        RegisterUInt("PLT_CLOCK_TM", (ctrl, v) => { _timerTm = ((int)(v * 60 / (ctrl.MaxValue + 1))).ToString("D2"); UpdateChrono(); });
        RegisterUInt("PLT_CLOCK_TS", (ctrl, v) => { _timerTs = ((int)(v * 60 / (ctrl.MaxValue + 1))).ToString("D2"); UpdateChrono(); });

        RegisterActualValues(altitude: false);
        RegisterUInt("PLT_VSI_NEEDLE", (ctrl, v) => FlightDeck.VerticalSpeed = F14_Gauges.ToFeetPerMinute(v, ctrl.MaxValue));
        RegisterAltimeter();
        // HSD_MAN_CRS and HSD_TACAN_CRS stay empty in the simulator. The knob's position is the course.
        RegisterUInt("PLT_HSD_KNOB_CRS", (ctrl, v) => FlightDeck.PltCourse = F14_Gauges.ToCourse(v, ctrl.MaxValue));

        var autopilot = new F14_Autopilot(FlightDeck);
        RegisterUInt("PLT_AUTOPLT_ENGAGE", autopilot.SetEngage);
        RegisterUInt("PLT_AUTOPLT_ALT", autopilot.SetAltitude);
        RegisterUInt("PLT_AUTOPLT_HDG", autopilot.SetHeading);
        RegisterUInt("PLT_VDI_LIGHT_APREF", autopilot.SetReferenceLight);

        RegisterRadioPanel();
    }

    private void RegisterAltimeter()
    {
        double tenThousandsDrum = 0, thousandsDrum = 0, pointer = 0;
        void Watch(string control, Action<double> update) => RegisterUInt(control, (ctrl, v) =>
        {
            update((double)v / ctrl.MaxValue);
            FlightDeck.Altitude = DrumAltimeter.ToFeet(
                tenThousandsDrum, thousandsDrum, pointer, F14_Gauges.AltimeterTurnover);
        });
        Watch("PLT_ALT_METER_10000", v => tenThousandsDrum = v);
        Watch("PLT_ALT_METER_1000", v => thousandsDrum = v);
        Watch("PLT_ALT_METER_100", v => pointer = v);

        var pressureDrums = new double[4];
        for (var i = 0; i < pressureDrums.Length; i++)
        {
            var drum = i;
            RegisterUInt($"PLT_ALT_METER_SMALL_{drum + 1}", (ctrl, v) =>
            {
                pressureDrums[drum] = (double)v / ctrl.MaxValue;
                FlightDeck.BaroPressure = F14_Gauges.ToPressure(pressureDrums);
            });
        }
    }

    // The RMP32 radio panel. It listens to the radios on its own: the CDU radio page's handlers
    // only exist when a CDU does.
    private void RegisterRadioPanel()
    {
        var state = new F14_RadioState();
        var panel = new RadioPanelState();
        var radio = new F14_RmpRadio(
            state,
            panel,
            (control, value) => DCSBIOS.Send("F14_RMP", $"{control} {value}\n"),
            FlightDeck.SetSignal);
        FlightDeck.RadioPanel = panel;

        void Watch(Action update) { update(); radio.Refresh(); }

        RegisterStr("UHF_FREQ", v => Watch(() => state.UhfFreq = v));
        RegisterStr("PLT_UHF_DISP", v => Watch(() => state.UhfOwnDisplay = v));
        RegisterStr("PLT_UHF_REMOTE_DISP", v => Watch(() => state.UhfDisplay = v));
        RegisterUInt("PLT_UHF1_FUNCTION", v => Watch(() => state.UhfFunction = (int)v));
        RegisterUInt("PLT_UHF1_SQUELCH", v => Watch(() => state.UhfSquelch = v != 0));
        RegisterUInt("PLT_UHF1_FREQ_MODE", v => Watch(() => state.UhfFreqMode = (int)v));

        RegisterStr("VUHF_FREQ", v => Watch(() => state.VuhfFreq = v));
        RegisterStr("RIO_VUHF_DISP", v => Watch(() => state.VuhfDisplay = v));
        RegisterUInt("RIO_VUHF_MODE", v => Watch(() => state.VuhfMode = (int)v));
        RegisterUInt("RIO_VUHF_FM_AM", v => Watch(() => state.VuhfAm = v != 0));
        RegisterUInt("RIO_VUHF_SQUELCH", v => Watch(() => state.VuhfSquelch = v != 0));
        RegisterUInt("RIO_VUHF_FREQ_MODE", v => Watch(() => state.VuhfFreqMode = (int)v));

        RegisterLight("PLT_UHF1_BRIGHTNESS", (ctrl, v) => Watch(() => state.UhfBrightness = (byte)(v * 255 / ctrl.MaxValue)));
        RegisterLight("RIO_VUHF_BRIGHTNESS", (ctrl, v) => Watch(() => state.VuhfBrightness = (byte)(v * 255 / ctrl.MaxValue)));

        radio.Refresh();
    }

    private void UpdateChrono()
    {
        FlightDeck.ClockChrono = _timerTm + _timerTs;
        FlightDeck.ClockElapsedTime = _timerT != "00" ? _timerT + _timerTm : string.Empty;
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing && CduDevice != null)
            CduDevice.KeyDown -= HandleKeyDown;
        base.Dispose(disposing);
    }
}
