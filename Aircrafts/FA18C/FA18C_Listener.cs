using DCS_BIOS;
using DCS_BIOS.EventArgs;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts;

internal partial class FA18C_Listener : AircraftListener
{
    private const string IFEI_PAGE = "IFEI";

    uint _lightMode = 0; // 2=NVG, 1=NITE, 0=DAY

    private readonly Key _nextPageKey;
    private readonly Key _prevPageKey;
    private readonly bool _useGreen;

    // RenderUfc/RenderIfei run on the DCS-BIOS receive thread and on the MCDU key thread, and a
    // page's Screen keeps a shared cursor/colour. Unserialised, a fast page switch interleaves
    // them and writes one page's title onto another's row.
    private readonly object _renderLock = new();

    public FA18C_Listener(UserOptions options)
        : base(AircraftRegistry.FA18C, options)
    {
        _useGreen = options.FA18C.UseGreen;
        _nextPageKey = Enum.TryParse<Key>(options.FA18C.ShowIfeiKey, out var nextKey)
            ? nextKey
            : Key.NextPage;
        _prevPageKey = Enum.TryParse<Key>(options.FA18C.ShowUfcKey, out var prevKey)
            ? prevKey
            : Key.PrevPage;

        AddNewPage(IFEI_PAGE);
        
    }

    private void HandleKeyDown(object? sender, KeyEventArgs e)
    {
               
        if (e.Key == _nextPageKey) { _currentPage = IFEI_PAGE;   RenderIfei(); }
        else if (e.Key == _prevPageKey) { _currentPage = DEFAULT_PAGE; RenderUfc(); }
        
    }

    protected override void RegisterCduControls()
    {
        if (CduDevice != null)
        {
            CduDevice.KeyDown -= HandleKeyDown;
            CduDevice.KeyDown += HandleKeyDown;
        }

        RegisterUInt("COCKKPIT_LIGHT_MODE_SW", v => _lightMode = v);
        RegisterUfcControls();
        RegisterIfeiControls();
    }

    protected override void RegisterFrontpanelControls()
    {
        // Gear and flap lights are declared in LedDefaults.

        RegisterActualValues(speed: false, altitude: false);

        RegisterUInt("STBY_ASI_AIRSPEED", (ctrl, v) => FlightDeck.Speed = FA18C_Gauges.ToKnots(v, ctrl.MaxValue));
        RegisterUInt("VSI", (ctrl, v) => FlightDeck.VerticalSpeed = FA18C_Gauges.ToFeetPerMinute(v, ctrl.MaxValue));
        RegisterAltimeter();

        RegisterStr("HUD_ATC_NWS_ENGAGED", cue =>
        {
            var on = FA18C_Gauges.IsAutothrottleOn(cue);
            FlightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "AtArm", on);
            FlightDeck.SetDefaultLed(LedDeviceFamily.FcuEfis, "AThr", on);
        });

        RegisterIfeiFrontPanelControls();
        RegisterRadioPanel();
        RegisterUpFrontController();
    }

    private void RegisterUpFrontController()
    {
        var ufc = new UpFrontControllerState();
        FlightDeck.UpFrontController = ufc;

        RegisterStr("UFC_SCRATCHPAD_STRING_1_DISPLAY", v => ufc.ScratchpadString1 = v);
        RegisterStr("UFC_SCRATCHPAD_STRING_2_DISPLAY", v => ufc.ScratchpadString2 = v);
        RegisterStr("UFC_SCRATCHPAD_NUMBER_DISPLAY", v => ufc.ScratchpadNumber = v);
        RegisterStr("UFC_COMM1_DISPLAY", v => ufc.Comm1 = v);
        RegisterStr("UFC_COMM2_DISPLAY", v => ufc.Comm2 = v);

        for (var i = 0; i < UpFrontControllerState.OptionCount; i++)
        {
            var option = i;
            RegisterStr($"UFC_OPTION_DISPLAY_{option + 1}", v => ufc.Options[option] = v);
            RegisterStr($"UFC_OPTION_CUEING_{option + 1}", v => ufc.Cues[option] = v == ":");
        }

        RegisterLight("UFC_BRT", (ctrl, v) => ufc.Brightness = (byte)(v * 255 / ctrl.MaxValue));
        RegisterLight("INST_PNL_DIMMER", (ctrl, v) => ufc.KeyBrightness = (byte)(v * 255 / ctrl.MaxValue));
    }

    private void RegisterAltimeter()
    {
        double tenThousandsDrum = 0, thousandsDrum = 0, pointer = 0;
        void WatchAltitude(string control, Action<double> update) => RegisterUInt(control, (ctrl, v) =>
        {
            update((double)v / ctrl.MaxValue);
            FlightDeck.Altitude = FA18C_Gauges.ToFeet(tenThousandsDrum, thousandsDrum, pointer);
        });
        WatchAltitude("STBY_ALT_10000_FT_CNT", v => tenThousandsDrum = v);
        WatchAltitude("STBY_ALT_1000_FT_CNT", v => thousandsDrum = v);
        WatchAltitude("STBY_ALT_100_FT_PTR", v => pointer = v);

        double hundredthsDrum = 0, tenthsDrum = 0, inchesDrum = 0;
        void WatchPressure(string control, Action<double> update) => RegisterUInt(control, (ctrl, v) =>
        {
            update((double)v / ctrl.MaxValue);
            FlightDeck.BaroPressure = FA18C_Gauges.ToPressure(hundredthsDrum, tenthsDrum, inchesDrum);
        });
        WatchPressure("STBY_PRESS_SET_0", v => hundredthsDrum = v);
        WatchPressure("STBY_PRESS_SET_1", v => tenthsDrum = v);
        WatchPressure("STBY_PRESS_SET_2", v => inchesDrum = v);
    }

    private void RegisterRadioPanel()
    {
        var comm1 = new FA18C_RadioState();
        var comm2 = new FA18C_RadioState();
        var panel = new RadioPanelState();
        var radio = new FA18C_RmpRadio(
            comm1,
            comm2,
            panel,
            (control, value) => DCSBIOS.Send("FA18C_RMP", $"{control} {value}\n"),
            FlightDeck.SetSignal);
        FlightDeck.RadioPanel = panel;

        void Watch(Action update) { update(); radio.Refresh(); }

        RegisterStr("COMM1", v => Watch(() => comm1.Freq = v));
        RegisterUInt("COMM1_CHANNEL_NUMERIC", v => Watch(() => comm1.Channel = (int)v));
        RegisterStr("COMM2", v => Watch(() => comm2.Freq = v));
        RegisterUInt("COMM2_CHANNEL_NUMERIC", v => Watch(() => comm2.Channel = (int)v));

        RegisterLight("UFC_BRT", (ctrl, v) => panel.Brightness = (byte)(v * 255 / ctrl.MaxValue));

        radio.Refresh();
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing && CduDevice != null)
        {
            CduDevice.KeyDown -= HandleKeyDown;
        }
        base.Dispose(disposing);
    }
}
