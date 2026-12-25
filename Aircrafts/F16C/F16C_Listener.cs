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

        RegisterRadioPanel();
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
