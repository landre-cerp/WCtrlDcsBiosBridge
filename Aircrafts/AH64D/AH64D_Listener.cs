using DCS_BIOS;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts;

internal class AH64D_Listener : AircraftListener
{
    private const string CPG_PAGE = "CPG";
    private const int PLT_SEAT = 0;
    private const int CPG_SEAT = 1;

    private readonly bool _switchWithSeat;
    private int _seatPosition;

    public AH64D_Listener(UserOptions options, bool isPilot = true, bool switchWithSeat = false) : base(AircraftRegistry.AH64D, options)
    {
        _switchWithSeat = switchWithSeat;
        _seatPosition = isPilot ? PLT_SEAT : CPG_SEAT;

        // Always create the CPG page so CPG data is tracked regardless of active seat.
        AddNewPage(CPG_PAGE);

        // A dedicated CPG device always shows the CPG page.
        if (_seatPosition == CPG_SEAT)
            _currentPage = CPG_PAGE;
    }

    ~AH64D_Listener()
    {
        Dispose(false);
    }

    protected override void RegisterCduControls()
    {
        // --- Brightness: only the active seat drives the physical device ---
        RegisterLight("PLT_EUFD_BRT", v => { if (_seatPosition == PLT_SEAT) ApplyBrightness((int)v); });
        RegisterLight("CPG_EUFD_BRT", v => { if (_seatPosition == CPG_SEAT) ApplyBrightness((int)v); });

        // --- LEDs (PLT) ---
        // Note that they share the same Address but bit is different (10 and 11)
        // The two master lights are declared in LedDefaults.

        // --- PLT EUFD lines → DEFAULT_PAGE ---
        RegisterStr("PLT_EUFD_LINE14", s =>
        {
            var data = NormalizeEufdString(s);
            GetCompositor(DEFAULT_PAGE).Line(0).Green().WriteLine($"{data.Substring(0, 10)}    {data.Substring(46, 10)}");
        });

        for (int i = 1; i <= 5; i++)
        {
            int line = i;
            RegisterStr($"PLT_EUFD_LINE{line}", s => GetCompositor(DEFAULT_PAGE).Line(line).Green().WriteLine(NormalizeEufdString(s).Substring(38, 17)));
        }

        for (int i = 8; i <= 12; i++)
        {
            int line = i;
            RegisterStr($"PLT_EUFD_LINE{line}", s => GetCompositor(DEFAULT_PAGE).Line(line - 1).Green().WriteLine(NormalizeEufdString(s).Substring(0, 18)));
        }

        GetCompositor(DEFAULT_PAGE).Line(12).Amber().WriteLine("- Keyboard -------------");
        RegisterStr("PLT_KU_DISPLAY", s => GetCompositor(DEFAULT_PAGE).Line(13).Green().WriteLine(NormalizeEufdString(s)));

        // --- CPG EUFD lines → CPG_PAGE (always registered so CPG data is tracked regardless of active seat) ---
        RegisterStr("CPG_EUFD_LINE14", s =>
        {
            var data = NormalizeEufdString(s);
            GetCompositor(CPG_PAGE).Line(0).Green().WriteLine($"{data.Substring(0, 10)}    {data.Substring(46, 10)}");
        });

        for (int i = 1; i <= 5; i++)
        {
            int line = i;
            RegisterStr($"CPG_EUFD_LINE{line}", s => GetCompositor(CPG_PAGE).Line(line).Green().WriteLine(NormalizeEufdString(s).Substring(38, 17)));
        }

        for (int i = 8; i <= 12; i++)
        {
            int line = i;
            RegisterStr($"CPG_EUFD_LINE{line}", s => GetCompositor(CPG_PAGE).Line(line - 1).Green().WriteLine(NormalizeEufdString(s).Substring(0, 18)));
        }

        GetCompositor(CPG_PAGE).Line(12).Amber().WriteLine("- Keyboard -------------");
        RegisterStr("CPG_KU_DISPLAY", s => GetCompositor(CPG_PAGE).Line(13).Green().WriteLine(NormalizeEufdString(s)));

        // --- Seat-position switching ---
        if (_switchWithSeat)
        {
            RegisterUInt("SEAT_POSITION", v =>
            {
                _seatPosition = (int)v;
                _currentPage = _seatPosition == PLT_SEAT ? DEFAULT_PAGE : CPG_PAGE;
            });
        }
    }

    protected override void RegisterFrontpanelControls() => RegisterRadioPanel();

    // The RMP32 radio panel. It reads the EUFD on its own: the CDU pages' handlers only exist when a CDU
    // does. Both seats show the same radios, but each EUFD has its own brightness and can be off.
    private void RegisterRadioPanel()
    {
        AH64D_RadioState[] seats = [new(), new()];
        var shown = new AH64D_RadioState();
        var panel = new RadioPanelState();
        var radio = new AH64D_RmpRadio(
            shown,
            panel,
            (control, value) => DCSBIOS.Send("AH64D_RMP", $"{control} {value}\n"),
            FlightDeck.SetSignal,
            () => Environment.TickCount64);
        FlightDeck.RadioPanel = panel;

        var seat = _seatPosition;

        void Show()
        {
            seats[seat].Rows.CopyTo(shown.Rows, 0);
            shown.Brightness = seats[seat].Brightness;
        }

        void Watch(Action change) => radio.Update(() => { change(); Show(); });

        foreach (var (prefix, state) in new[] { ("PLT", seats[PLT_SEAT]), ("CPG", seats[CPG_SEAT]) })
        {
            for (var i = 0; i < state.Rows.Length; i++)
            {
                var row = i;
                RegisterStr($"{prefix}_EUFD_LINE{8 + row}", s => Watch(() => state.Rows[row] = s));
            }

            RegisterLight($"{prefix}_EUFD_BRT", (ctrl, v) => Watch(() => state.Brightness = (byte)(v * 255 / ctrl.MaxValue)));
        }

        if (_switchWithSeat)
            RegisterUInt("SEAT_POSITION", v => Watch(() => seat = v == CPG_SEAT ? CPG_SEAT : PLT_SEAT));

        Watch(() => { });
    }

    private void ApplyBrightness(int rawValue)
    {
        int bright = 100 * rawValue / 65536;
        SetCduBacklightBrightnessPercent(bright);
        SetCduDisplayBrightnessPercent(bright);
        SetCduLedBrightnessPercent(bright);
    }

    private static string NormalizeEufdString(string s) =>
        s.Replace("~", "█")
         .Replace(">", "▶")
         .Replace("<", "◀")
         .Replace("=", "■")
         .Replace("#", "█")
         .PadRight(60)
         [..60];
}
