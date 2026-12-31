using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts.AJS37;

internal class AJS37_Listener : AircraftListener
{
    private const int DATA_LINE = 2;
    private const int WEAPON_LINE = 6;
    private const int DEST_LINE = 8;
    private const int SWITCH_LINE = 11;
    private const int BOTTOM_LINE = 13;

    private const int DIGIT_WIDTH = 4;

    // On the MCDU, MODE sits above DIR and PROG, DATA above PERF and INIT, IN above DATA
    // and UT above the blank key, so that those keys can be bound to the switches in DCS.
    private const int MODE_COLUMN = 0;
    private const int SELECTOR_COLUMN = 7;
    private const int IN_COLUMN = 16;
    private const int UT_COLUMN = 21;

    // The fonts have no Å, Ä or Ö.
    private static readonly (string Upper, string Lower)[] _selectorLabels =
    {
        ("", "ID-NR"), ("", "TAKT"), ("", "TID"), ("VIND", "RUTA/MAL"),
        ("BANA", "GRANS"), ("REF", "LOLA"), ("AKT", "POS"),
    };
    private static readonly (string Upper, string Lower)[] _modeLabels =
    {
        ("", "FK"), ("", "BER"), ("", "NAV"), ("", "ANF"), ("", "SPA"), ("LANDN", "NAV"), ("LANDN", "P/O"),
    };
    private static readonly string[] _weaponLabels =
        { "SJO/PLAN", "RB75/MARK/DYK", "LUFT/RR", "AKAN/JAKT", "ATTACK", "IR-RB" };
    private static readonly string[] _intervalLabels =
        { "60 M", "50 M", "40 M", "30 M", "25 M", "20 M", "15 M", "10 M", "HO", "RAKT", "VA" };

    private readonly char[] _data = { ' ', ' ', ' ', ' ', ' ', ' ' };
    private readonly char[] _dest = { ' ', ' ' };
    private uint? _selector;
    private uint? _inOut; // 0=UT 1=IN
    private uint? _masterMode;
    private uint? _weapon;
    private uint? _interval;

    public AJS37_Listener(UserOptions options) : base(AircraftRegistry.AJS37, options)
    {
    }

    protected override void RegisterCduControls()
    {
        for (var i = 0; i < _data.Length; i++)
        {
            var digit = i;
            RegisterStr($"AJS37_NAV_INDICATOR_DATA_{digit + 1}", s => Set(ref _data[digit], ToDigit(s)));
        }

        for (var i = 0; i < _dest.Length; i++)
        {
            var digit = i;
            RegisterStr($"AJS37_DEST_INDICATOR_DATA_{digit + 1}", s => Set(ref _dest[digit], ToDigit(s)));
        }

        RegisterUInt("DATAPANEL_SELECTOR", v => Set(ref _selector, v));
        RegisterUInt("DATA_IN_OUT", v => Set(ref _inOut, v));
        RegisterUInt("MASTER_MODE_SELECT", v => Set(ref _masterMode, v));
        RegisterUInt("WEAPON_SELECT", v => Set(ref _weapon, v));
        RegisterUInt("WEAPON_INTERVAL", v => Set(ref _interval, v));

        Render();
    }

    protected override void RegisterFrontpanelControls() { }

    // Strings arrive on every frame, changed or not.
    private void Set<T>(ref T field, T value)
    {
        if (EqualityComparer<T>.Default.Equals(field, value)) return;
        field = value;
        Render();
    }

    private void Render()
    {
        var output = GetCompositor(DEFAULT_PAGE);

        output.Line(0).ClearRow().Cyan().Centered("AJS 37 VIGGEN");

        output.Line(DATA_LINE).ClearRow(AJS37_BigDigits.ROWS);
        for (var i = 0; i < _data.Length; i++)
        {
            var column = i * DIGIT_WIDTH;
            if (i > 0) AJS37_BigDigits.WriteDivider(output.Grey(), DATA_LINE, column);
            AJS37_BigDigits.Write(output.White(), DATA_LINE, column + 1, _data[i]);
        }

        output.Line(WEAPON_LINE).ClearRow();
        if (options.AJS37.DisplayWeaponSelectors)
            output.Small().Grey().Centered($"{Label(_weaponLabels, _weapon, "---")}  {Label(_intervalLabels, _interval, "---")}");

        output.Line(DEST_LINE).ClearRow().Small().White().Write("DEST");
        output.Line(DEST_LINE + 1).ClearRow().Large().Write(ToDestination(_dest[0], _dest[1]));

        output.Line(SWITCH_LINE).ClearRow(BOTTOM_LINE - SWITCH_LINE + 1);
        if (options.AJS37.DisplayMasterMode)
        {
            var (modeUpper, modeLower) = Label(_modeLabels, _masterMode, ("", "---"));
            WriteSwitch(output, MODE_COLUMN, "MODE", modeUpper, modeLower);
        }
        var (selectorUpper, selectorLower) = Label(_selectorLabels, _selector, ("", "---"));
        WriteSwitch(output, SELECTOR_COLUMN, "DATA", selectorUpper, selectorLower);
        WriteInOut(output, IN_COLUMN, "IN", _inOut == 1);
        WriteInOut(output, UT_COLUMN, "UT", _inOut == 0);
    }

    private static void WriteSwitch(Compositor output, int column, string name, string upper, string lower)
    {
        output.Line(SWITCH_LINE).Column(column).Small().White().Write(name);
        output.Line(BOTTOM_LINE - 1).Column(column).Large().Amber().Write(upper);
        output.Line(BOTTOM_LINE).Column(column).Write(lower);
    }

    private static void WriteInOut(Compositor output, int column, string label, bool active)
    {
        output.Line(BOTTOM_LINE).Column(column);
        if (active) output.Black().BGAmber().Write(label).BGBlack();
        else output.Grey().Write(label);
    }

    private static T Label<T>(T[] labels, uint? position, T unknown) =>
        position < labels.Length ? labels[position.Value] : unknown;

    /// <summary>An unlit digit arrives as a space or as nothing, and keeps its place.</summary>
    internal static char ToDigit(string value) =>
        string.IsNullOrEmpty(value) || value[0] == '\0' ? ' ' : value[0];

    /// <summary>DCS files the types that take two letters under a character of their own.</summary>
    internal static string ToDestination(char type, char number) => type switch
    {
        'O' => $"LB{number}",
        'F' => $"LF{number}",
        'X' => $"BX{number}",
        _ => $"{type}{number}",
    };
}
