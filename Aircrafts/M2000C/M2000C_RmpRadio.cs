namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>What the M-2000C cockpit reports of its two radios, as DCS-BIOS exports it.</summary>
internal sealed class M2000C_RadioState
{
    /// <summary>VUHF_RADIO: the V/UHF radio's frequency. It does not follow the guard mode.</summary>
    public string VuhfFreq { get; set; } = "";

    /// <summary>
    /// VHF_FREQUENCY: the V/UHF display, cut to five characters. "FF 24" for 124.50 set by hand,
    /// "FF  0" for channel P 01: enough to tell the two apart, not to read the channel. With the
    /// keypad in CONF mode, it turns to digits while the 1/READ key is held.
    /// </summary>
    public string VuhfDisplay { get; set; } = "";

    /// <summary>VHF_MODE: 0 off, 1 FF, 2 HQ, 3 SV, 4 DL, 5 G, 6 EN. DCS only gives FF and G a function.</summary>
    public int VuhfMode { get; set; }

    /// <summary>UHF_RADIO: the UHF radio's frequency.</summary>
    public string UhfFreq { get; set; } = "";

    /// <summary>UHF_MODE_SW: 0 off (AR), 3 on (M), 5 F1, 8 H.</summary>
    public int UhfMode { get; set; }

    /// <summary>UHF_PRESET_KNOB: 0 to 19 for channels 1 to 20.</summary>
    public int UhfPreset { get; set; }
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the M-2000C. VHF1 shows the V/UHF (green)
/// radio and VHF2 the UHF (red) one. The V/UHF is tuned through a standby local to the bridge,
/// exchanged by SWAP. The UHF has preset channels only, as in the cockpit: the panel shows the
/// channel and its frequency, and both rings change the channel.
/// </summary>
/// <remarks>
/// <c>VUHF_RADIO</c> sets any frequency, but while the radio is on a channel its display goes on
/// showing that channel. Typing the frequency on the radio's keypad takes it off the channel, as
/// the pilot would; from then on the display follows <c>VUHF_RADIO</c> (checked in the simulator).
/// In CONF mode the keys change the radio's options (squelch, guard watch) instead of typing, and
/// DCS-BIOS does not export that mode. So the 1/READ key goes first: in CONF mode it only shows the
/// channel's frequency, and CONF is then switched off; otherwise it types a 1, which is cleared.
/// </remarks>
internal sealed class M2000C_RmpRadio
{
    private enum Radio { Vuhf, Uhf }

    // What the radio's keypad accepts, checked in the simulator. The flight manual gives other
    // limits, and VUHF_RADIO takes frequencies the radio does not have.
    private static readonly RadioBand VuhfBand = new(25, (118_000, 149_975), (225_000, 399_975));

    private const int CoarseKhz = 1_000;
    private const int GuardKhz = 243_000;
    private const int FixedFrequencyMode = 1;
    private const int GuardMode = 5;
    private const int UhfOff = 0;
    private const int UhfF1 = 5;
    private const int UhfPresetCount = 20;

    /// <summary>
    /// The time between two commands of the keypad sequence. Keys held and released for 50 ms
    /// were missed, 90 ms were not (checked in the simulator).
    /// </summary>
    public static readonly TimeSpan KeyInterval = TimeSpan.FromMilliseconds(100);

    // Steps of the keypad sequence that are not a key: one to wait, one resolved when its turn comes,
    // and one that ends it.
    private const string Pause = "PAUSE";
    private const string ClearOrLeaveConf = "CLEAR_OR_LEAVE_CONF";
    private const string Done = "DONE";

    // How long the last channel asked for counts as the current one. Its report does not end this
    // early: a report that matches may be older than the request, after a quick turn back.
    private const long PresetSettleMs = 1_000;

    private static readonly string[] Digits =
    [
        "VHF_0", "VHF_1_READ", "VHF_2_SQL", "VHF_3_GR", "VHF_4",
        "VHF_5_20_LOW", "VHF_6_TONE", "VHF_7", "VHF_8_TOD", "VHF_9_ZERO",
    ];

    private readonly object _gate = new();
    private readonly M2000C_RadioState _state;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<IReadOnlyList<(string Control, string Value)>> _sendInOrder;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly Func<long> _nowMs;
    private readonly StandbyFrequencies<Radio> _standby = new(_ => VuhfBand);

    private Radio _shown = Radio.Vuhf;
    private (int Preset, long Until)? _pendingPreset;

    // NextKey uses these without the lock, on the thread that sends the keys.
    private volatile bool _confSeen;
    private volatile bool _typing;
    private volatile string? _heldKey;
    private string _clearOrConfKey = "VHF_MEM_CLR";

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="sendInOrder">
    /// Takes commands to send one after the other, <see cref="KeyInterval"/> apart, each passed through
    /// <see cref="NextKey"/> when its turn comes.
    /// </param>
    /// <param name="setSignal">Lights the panel's key LEDs: which radio is shown.</param>
    /// <param name="nowMs">A millisecond clock.</param>
    public M2000C_RmpRadio(
        M2000C_RadioState state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<IReadOnlyList<(string Control, string Value)>> sendInOrder,
        Action<FlightDeckSignal, bool> setSignal,
        Func<long>? nowMs = null)
    {
        _state = state;
        _panel = panel;
        _send = send;
        _sendInOrder = sendInOrder;
        _setSignal = setSignal;
        _nowMs = nowMs ?? (() => Environment.TickCount64);
        _panel.KeyHandler = OnKey;
    }

    /// <summary>Recomputes the displays. Call after any cockpit value they depend on changes.</summary>
    public void Refresh()
    {
        lock (_gate) RefreshLocked();
    }

    /// <summary>
    /// The command to send for a step of the keypad sequence, or null to send nothing. Takes no lock:
    /// the caller may hold its own, which <c>sendInOrder</c> takes from under this class's.
    /// </summary>
    public (string Control, string Value)? NextKey(string control, string value)
    {
        if (control == Done) _typing = false;
        if (control is Pause or Done) return null;

        if (control == ClearOrLeaveConf)
        {
            // Chosen on the press, so that the release goes to the same key.
            if (value == "1") _clearOrConfKey = _confSeen ? "VHF_CONF" : "VHF_MEM_CLR";
            control = _clearOrConfKey;
        }

        if (value == "1") _heldKey = control;
        else if (value == "0") _heldKey = null;
        return (control, value);
    }

    /// <summary>
    /// Releases the key a sequence cut short has left pressed. Call once nothing more of the
    /// sequence can go out.
    /// </summary>
    public void ReleaseHeldKey()
    {
        if (_heldKey is not { } key) return;
        _heldKey = null;
        _send(key, "0");
    }

    private void RefreshLocked()
    {
        if (_state.VuhfDisplay is { Length: >= 5 } text && text.All(char.IsAsciiDigit)) _confSeen = true;

        // The key of the radio shown stays lit when that radio is off: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _shown == Radio.Vuhf);
        _setSignal(FlightDeckSignal.RadioSlot2, _shown == Radio.Uhf);

        if (_shown == Radio.Uhf) ShowUhf();
        else ShowVuhf();
    }

    private void ShowUhf()
    {
        if (!UhfUsable) _panel.Show(null, null);
        else _panel.Show(RadioText.Channel(_state.UhfPreset + 1), Text(RadioText.ParseMhz(_state.UhfFreq)));
    }

    private void ShowVuhf()
    {
        var active = RadioText.ParseMhz(_state.VuhfFreq);

        switch (_state.VuhfMode)
        {
            case 0:
                _panel.Show(null, null);
                break;
            case GuardMode:
                _panel.Show(Text(GuardKhz), null);
                break;
            case FixedFrequencyMode:
                _panel.Show(Text(active), Text(_standby.Get(Radio.Vuhf, active)));
                break;
            default:
                _panel.Show(Text(active), null);
                break;
        }
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            switch (key)
            {
                case RadioPanelKey.ShowComm1:
                    _shown = Radio.Vuhf;
                    break;
                case RadioPanelKey.ShowComm2:
                    _shown = Radio.Uhf;
                    break;
                default:
                    if (_shown == Radio.Uhf) OnUhfKey(key);
                    // In the other modes the standby is not on display: nothing may change it unseen.
                    else if (_state.VuhfMode == FixedFrequencyMode) OnVuhfKey(key);
                    break;
            }

            RefreshLocked();
        }
    }

    private void OnUhfKey(RadioPanelKey key)
    {
        if (!UhfUsable) return;

        var step = key switch
        {
            RadioPanelKey.CoarseUp or RadioPanelKey.FineUp => +1,
            RadioPanelKey.CoarseDown or RadioPanelKey.FineDown => -1,
            _ => 0,
        };
        if (step == 0) return;

        // Detents arrive faster than DCS answers, so they count from the channel asked for last.
        // The knob goes round without a stop, from 20 to 1.
        var now = _nowMs();
        var current = _pendingPreset is var (preset, until) && now < until ? preset : _state.UhfPreset;
        var next = (current + step + UhfPresetCount) % UhfPresetCount;

        _pendingPreset = (next, now + PresetSettleMs);
        _send("UHF_PRESET_KNOB", $"{next}");
    }

    private void OnVuhfKey(RadioPanelKey key)
    {
        var active = RadioText.ParseMhz(_state.VuhfFreq);

        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(active);
                break;
            case RadioPanelKey.Sync:
                if (active is int khz) _standby.Set(Radio.Vuhf, khz);
                break;
            case RadioPanelKey.CoarseUp:
                _standby.Tune(Radio.Vuhf, active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                _standby.Tune(Radio.Vuhf, active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                _standby.Tune(Radio.Vuhf, active, +VuhfBand.StepKhz);
                break;
            case RadioPanelKey.FineDown:
                _standby.Tune(Radio.Vuhf, active, -VuhfBand.StepKhz);
                break;
        }
    }

    private void Swap(int? activeKhz)
    {
        // A second sequence would drop the end of the first: a key left pressed, digits mixed.
        if (activeKhz is not int active || _typing) return;

        var target = _standby.Get(Radio.Vuhf, active) ?? active;
        if (target == active) return;

        _standby.Set(Radio.Vuhf, active);

        if (OnManualFrequency)
        {
            _send("VUHF_RADIO", RadioText.ThreeDecimals(target));
            return;
        }

        _confSeen = false;
        _typing = true;
        _sendInOrder(TypeFrequency(target));
    }

    /// <summary>
    /// The keypad takes five digits, so it leaves out the last one (124.525 is typed 12452):
    /// VUHF_RADIO then sets the exact frequency.
    /// </summary>
    private static List<(string Control, string Value)> TypeFrequency(int khz)
    {
        var commands = new List<(string Control, string Value)>();
        void Press(string key)
        {
            commands.Add((key, "1"));
            commands.Add((key, "0"));
        }

        // The display answers in about a tenth of a second.
        commands.Add(("VHF_1_READ", "1"));
        commands.Add((Pause, ""));
        commands.Add((Pause, ""));
        commands.Add(("VHF_1_READ", "0"));
        Press(ClearOrLeaveConf);

        foreach (var digit in $"{khz / 10:00000}") Press(Digits[digit - '0']);
        Press("VHF_VLD_XFR");
        commands.Add(("VUHF_RADIO", RadioText.ThreeDecimals(khz)));
        commands.Add((Done, ""));
        return commands;
    }

    // In F1 the radio serves the ground control's data link through the EVF panel, not voice.
    private bool UhfUsable => _state.UhfMode is not (UhfOff or UhfF1);

    private bool OnManualFrequency =>
        _state.VuhfDisplay is { Length: >= 5 } text
        && text.StartsWith("FF", StringComparison.Ordinal)
        && char.IsAsciiDigit(text[3])
        && char.IsAsciiDigit(text[4]);

    private static string? Text(int? khz) => khz is int k ? RadioText.ThreeDecimals(k) : null;
}
