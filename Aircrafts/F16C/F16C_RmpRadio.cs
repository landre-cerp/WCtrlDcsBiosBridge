namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>What the F-16C cockpit reports of its two radios.</summary>
internal sealed class F16C_RadioState
{
    /// <summary>UHF_RADIO: the frequency of COM 1, also on a preset channel.</summary>
    public string UhfFreq { get; set; } = "";

    /// <summary>VHF_RADIO: the frequency of COM 2.</summary>
    public string VhfFreq { get; set; } = "";

    /// <summary>
    /// DED_L1. On the main (CNI) page: " UHF   5      STPT a  1 " on a preset channel,
    /// " UHF  305.00  STPT a  1 " on a manual frequency. The "a" is the DED's arrow.
    /// </summary>
    public string DedLine1 { get; set; } = "";

    /// <summary>DED_L3, the same for the VHF: " VHF a 5         3:00:27 ".</summary>
    public string DedLine3 { get; set; } = "";

    /// <summary>COMM1_PWR_KNB is not at zero.</summary>
    public bool UhfOn { get; set; } = true;

    /// <summary>COMM2_PWR_KNB is not at zero.</summary>
    public bool VhfOn { get; set; } = true;
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the F-16C: VHF1 shows COM 1 (UHF) and VHF2
/// COM 2 (VHF). On a preset channel the panel shows the channel and its frequency, and the rings
/// change the channel. On manual the rings tune a standby local to the bridge, exchanged by SWAP.
/// The knob push goes from one to the other.
/// </summary>
/// <remarks>
/// DCS-BIOS has no control for the channel, so it is read off the DED's main page and changed as
/// the pilot would: the DED's arrow is moved to the radio, then the increment / decrement switch
/// is used. The arrow goes back where it was once the rings are left alone, because that switch
/// normally changes the steerpoint. Setting a frequency takes a radio off its channel. All of
/// this was checked in the simulator.
/// </remarks>
internal sealed class F16C_RmpRadio
{
    // What the ICP accepts, checked in the simulator. VHF_RADIO takes more, so the panel must not
    // offer it.
    private static readonly RadioBand UhfBand = new(25, (225_000, 399_975));
    private static readonly RadioBand VhfBand = new(25, (30_000, 87_975), (108_000, 151_975));

    /// <summary>
    /// How often <see cref="Tick"/> is to be called. Each call presses or releases one key;
    /// keys held and released for 70 ms were all taken (checked in the simulator).
    /// </summary>
    public static readonly TimeSpan TickInterval = TimeSpan.FromMilliseconds(70);

    private const int CoarseKhz = 1_000;
    private const int PresetCount = 20;

    // How long after the last detent the arrow goes back.
    private const long ArrowReturnMs = 1_500;

    // How long the DED has to show the arrow moved before the key is pressed again.
    private const long ArrowAnswerMs = 500;

    // How long the DED has to open the radio's page, and to show a radio on manual.
    private const long ComPageAnswerMs = 500;
    private const long ManualAnswerMs = 1_000;

    // How long the channel turned to counts as the current one: the DED answers late.
    private const long PresetSettleMs = 1_000;

    // Steps that could not be sent by then are dropped rather than sent out of the blue.
    private const long TurnTimeoutMs = 3_000;

    private const char ArrowMark = 'a';
    private const string ArrowSwitch = "ICP_DATA_UP_DN_SW";
    private const string ChannelSwitch = "ICP_DED_SW";
    private const string SwitchUp = "2";
    private const string SwitchDown = "0";
    private const string SwitchCentre = "1";

    private enum Com { Uhf, Vhf }

    private enum Mode { Unknown, Preset, Manual }

    /// <summary>Where the DED's arrow can be, in the order the UP switch goes through them.</summary>
    private enum Arrow { Steerpoint, Vhf, Uhf }

    private sealed class Radio(Com com, string name, string number, Arrow arrow)
    {
        public Com Com { get; } = com;
        public string Name { get; } = name;
        public string FrequencyControl { get; } = $"{name}_RADIO";
        public string ComButton { get; } = $"ICP_COM{number}_BTN";
        public Arrow Arrow { get; } = arrow;

        /// <summary>Last seen on the DED: kept while another page is up.</summary>
        public Mode Mode { get; set; }

        public int Preset { get; set; }

        /// <summary>Where the knob push goes back to from manual.</summary>
        public int LastPreset { get; set; } = 1;

        /// <summary>The channel the steps already sent lead to.</summary>
        public (int Preset, long Until)? Sent { get; set; }

        /// <summary>Until when a frequency just set counts as manual, whatever the DED says.</summary>
        public long? ManualUntil { get; set; }
    }

    private readonly object _gate = new();
    private readonly F16C_RadioState _state;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly Func<long> _nowMs;
    private readonly StandbyFrequencies<Com> _standby = new(com => com == Com.Uhf ? UhfBand : VhfBand);
    private readonly Radio _uhf = new(Com.Uhf, "UHF", "1", Arrow.Uhf);
    private readonly Radio _vhf = new(Com.Vhf, "VHF", "2", Arrow.Vhf);

    private Radio _shown;
    private bool _stopped;

    // The key Tick has pressed and releases on its next turn, and the buttons waiting for theirs.
    private (string Control, string Released)? _held;
    private readonly Queue<string> _buttons = new();

    // The radio whose page the buttons are for, and until when that page may still be opening.
    private (Radio Radio, long Until)? _typing;

    // The channel asked for with the rings, and when they last moved.
    private (Radio Radio, int Preset)? _target;
    private long _lastDetentMs;

    // Where the arrow goes back to, where the bridge last put it, and the move not yet on the DED.
    private Arrow? _arrowHome;
    private Arrow _arrowLeftAt;
    private (Arrow From, long Until)? _arrowMove;

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="setSignal">Lights the panel's key LEDs: which radio is shown.</param>
    /// <param name="nowMs">A millisecond clock.</param>
    public F16C_RmpRadio(
        F16C_RadioState state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<FlightDeckSignal, bool> setSignal,
        Func<long>? nowMs = null)
    {
        _state = state;
        _panel = panel;
        _send = send;
        _setSignal = setSignal;
        _nowMs = nowMs ?? (() => Environment.TickCount64);
        _shown = _uhf;
        _panel.KeyHandler = OnKey;
    }

    /// <summary>
    /// Changes the cockpit state, then recomputes the displays, with <see cref="Tick"/> kept out:
    /// it must not see the DED change page halfway through.
    /// </summary>
    public void Update(Action change)
    {
        lock (_gate)
        {
            change();
            RefreshLocked();
        }
    }

    /// <summary>Recomputes the displays.</summary>
    public void Refresh()
    {
        lock (_gate) RefreshLocked();
    }

    /// <summary>Sends the next cockpit key, if any is due. Call every <see cref="TickInterval"/>.</summary>
    public void Tick()
    {
        lock (_gate)
        {
            if (_stopped) return;

            if (_held is var (control, released))
            {
                _held = null;
                _send(control, released);
            }
            else if (_buttons.Count > 0)
            {
                TypeNext();
            }
            else
            {
                TurnChannel();
            }
        }
    }

    /// <summary>Sends nothing more, whatever key is pressed, except the release of one left pressed.</summary>
    public void Stop()
    {
        lock (_gate)
        {
            _stopped = true;
            _buttons.Clear();
            if (_held is var (control, released)) _send(control, released);
            _held = null;
        }
    }

    private void RefreshLocked()
    {
        ReadDed(_uhf);
        ReadDed(_vhf);

        // The key of the radio shown stays lit when that radio is off: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _shown == _uhf);
        _setSignal(FlightDeckSignal.RadioSlot2, _shown == _vhf);

        var active = Active(_shown);

        if (!IsOn(_shown)) _panel.Show(null, null);
        else if (_shown.Mode == Mode.Preset) _panel.Show(RadioText.Channel(_shown.Preset), Text(active));
        else if (_shown.Mode == Mode.Manual) _panel.Show(Text(active), Text(_standby.Get(_shown.Com, active)));
        else _panel.Show(Text(active), null);
    }

    private void ReadDed(Radio radio)
    {
        if (!IsOnMainPage(radio)) return;

        var field = Line(radio)[6..12].Trim();

        if (field.Contains('.'))
        {
            radio.Mode = Mode.Manual;
            radio.ManualUntil = null;
        }
        else if (_nowMs() < radio.ManualUntil)
        {
            // Not yet on the DED: it still has the channel the radio is leaving.
        }
        else if (int.TryParse(field, out var preset) && preset is >= 1 and <= PresetCount)
        {
            radio.Mode = Mode.Preset;
            radio.Preset = preset;
            radio.LastPreset = preset;
        }
        else
        {
            radio.Mode = Mode.Unknown;
        }
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            if (_stopped) return;

            switch (key)
            {
                case RadioPanelKey.ShowComm1:
                    _shown = _uhf;
                    break;
                case RadioPanelKey.ShowComm2:
                    _shown = _vhf;
                    break;
                default:
                    // Not while a channel is being typed: the radio is between two modes.
                    if (!IsOn(_shown) || _buttons.Count > 0) break;
                    if (_shown.Mode == Mode.Preset) OnPresetKey(_shown, key);
                    else if (_shown.Mode == Mode.Manual) OnManualKey(_shown, key);
                    break;
            }

            RefreshLocked();
        }
    }

    private void OnPresetKey(Radio radio, RadioPanelKey key)
    {
        switch (key)
        {
            case RadioPanelKey.CoarseUp or RadioPanelKey.FineUp:
                Step(radio, +1);
                break;
            case RadioPanelKey.CoarseDown or RadioPanelKey.FineDown:
                Step(radio, -1);
                break;
            case RadioPanelKey.Sync when Active(radio) is int khz:
                // Setting a frequency, even the same one, takes the radio off its channel.
                _target = null;
                SetFrequency(radio, khz);
                break;
        }
    }

    private void Step(Radio radio, int step)
    {
        // On another page the switches do something else.
        if (!OnMainPage) return;

        var from = _target is var (turning, preset) && turning == radio ? preset : Position(radio);

        // The channels go round, from 20 to 1, as with the cockpit's own switch.
        _target = (radio, (from - 1 + step + PresetCount) % PresetCount + 1);
        _lastDetentMs = _nowMs();
    }

    private void OnManualKey(Radio radio, RadioPanelKey key)
    {
        var active = Active(radio);
        var fineKhz = radio == _uhf ? UhfBand.StepKhz : VhfBand.StepKhz;

        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(radio, active);
                break;
            case RadioPanelKey.Sync:
                TypeChannel(radio);
                break;
            case RadioPanelKey.CoarseUp:
                _standby.Tune(radio.Com, active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                _standby.Tune(radio.Com, active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                _standby.Tune(radio.Com, active, +fineKhz);
                break;
            case RadioPanelKey.FineDown:
                _standby.Tune(radio.Com, active, -fineKhz);
                break;
        }
    }

    private void Swap(Radio radio, int? activeKhz)
    {
        if (activeKhz is not int active) return;

        var target = _standby.Get(radio.Com, active) ?? active;
        if (target == active) return;

        _standby.Set(radio.Com, active);
        SetFrequency(radio, target);
    }

    private void SetFrequency(Radio radio, int khz)
    {
        _send(radio.FrequencyControl, RadioText.ThreeDecimals(khz));
        radio.Mode = Mode.Manual;
        radio.ManualUntil = _nowMs() + ManualAnswerMs;
        radio.Sent = null;
    }

    /// <summary>Goes back to the last channel, typed on the radio's page of the DED.</summary>
    private void TypeChannel(Radio radio)
    {
        // The pilot may be typing something on another page.
        if (!OnMainPage) return;

        _buttons.Enqueue(radio.ComButton);
        foreach (var digit in $"{radio.LastPreset}") _buttons.Enqueue($"ICP_BTN_{digit}");
        _buttons.Enqueue("ICP_ENTR_BTN");
        _typing = (radio, 0);
    }

    /// <summary>
    /// The next button of the channel being typed. All but the first are for the radio's page: they
    /// are dropped if the pilot opens another one, where they would change something else.
    /// </summary>
    private void TypeNext()
    {
        if (_typing is not var (radio, until)) return;

        if (_buttons.Peek() == radio.ComButton)
        {
            if (!OnMainPage)
            {
                _buttons.Clear();
                return;
            }

            _typing = (radio, _nowMs() + ComPageAnswerMs);
        }
        else if (!IsOnComPage(radio))
        {
            if (!OnMainPage || _nowMs() >= until) _buttons.Clear();
            return;
        }

        Press(_buttons.Dequeue(), "1", "0");
    }

    /// <summary>One key towards the channel asked for, or towards putting the arrow back.</summary>
    private void TurnChannel()
    {
        if (_target is null && _arrowHome is null) return;

        var now = _nowMs();
        if (now - _lastDetentMs > TurnTimeoutMs) _target = null;

        if (!OnMainPage)
        {
            // The arrow is put back once the main page is up again.
            _target = null;
            return;
        }

        // Null while the DED is halfway through a change: it is sent one line at a time.
        if (FindArrow() is not Arrow arrow) return;

        if (_arrowMove is var (from, until))
        {
            if (arrow == from && now < until) return;
            if (arrow == from) _arrowLeftAt = arrow;
            _arrowMove = null;
        }

        if (_target is var (radio, preset)) TurnTo(radio, preset, arrow);
        else if (_arrowHome is Arrow home && now - _lastDetentMs >= ArrowReturnMs) ReturnArrow(arrow, home);
    }

    private void TurnTo(Radio radio, int preset, Arrow arrow)
    {
        if (radio.Mode != Mode.Preset)
        {
            _target = null;
            return;
        }

        var position = Position(radio);
        if (position == preset)
        {
            _target = null;
            return;
        }

        _arrowHome ??= arrow;

        if (arrow != radio.Arrow)
        {
            MoveArrow(arrow, radio.Arrow);
            return;
        }

        _arrowLeftAt = arrow;

        var up = (preset - position + PresetCount) % PresetCount;
        var step = up <= PresetCount - up ? +1 : -1;
        var next = (position - 1 + step + PresetCount) % PresetCount + 1;

        Press(ChannelSwitch, step > 0 ? SwitchUp : SwitchDown, SwitchCentre);
        radio.Sent = (next, _nowMs() + PresetSettleMs);
    }

    private void ReturnArrow(Arrow arrow, Arrow home)
    {
        // An arrow that is not where the bridge left it was moved by the pilot: it stays there.
        if (arrow == home || arrow != _arrowLeftAt) _arrowHome = null;
        else MoveArrow(arrow, home);
    }

    private void MoveArrow(Arrow from, Arrow to)
    {
        var up = to > from;

        Press(ArrowSwitch, up ? SwitchUp : SwitchDown, SwitchCentre);
        _arrowMove = (from, _nowMs() + ArrowAnswerMs);
        _arrowLeftAt = up ? from + 1 : from - 1;
    }

    private void Press(string control, string pressed, string released)
    {
        _send(control, pressed);
        _held = (control, released);
    }

    private Arrow? FindArrow()
    {
        var uhf = _state.DedLine1[5] == ArrowMark;
        var vhf = _state.DedLine3[5] == ArrowMark;
        var steerpoint = _state.DedLine1.IndexOf(ArrowMark, 12) >= 0;

        return (uhf, vhf, steerpoint) switch
        {
            (true, false, false) => Arrow.Uhf,
            (false, true, false) => Arrow.Vhf,
            (false, false, true) => Arrow.Steerpoint,
            _ => null,
        };
    }

    private int Position(Radio radio) =>
        radio.Sent is var (preset, until) && _nowMs() < until ? preset : radio.Preset;

    private bool OnMainPage => IsOnMainPage(_uhf) && IsOnMainPage(_vhf);

    private bool IsOnMainPage(Radio radio) =>
        Line(radio) is { Length: >= 12 } line && line.StartsWith($" {radio.Name} ", StringComparison.Ordinal);

    /// <summary>The radio's own page: "     UHF     BOTH       " or "        VHF  ON         ".</summary>
    private bool IsOnComPage(Radio radio) =>
        !IsOnMainPage(_uhf)
        && _state.DedLine1.TrimStart().StartsWith($"{radio.Name} ", StringComparison.Ordinal);

    private string Line(Radio radio) => radio == _uhf ? _state.DedLine1 : _state.DedLine3;

    private bool IsOn(Radio radio) => radio == _uhf ? _state.UhfOn : _state.VhfOn;

    private int? Active(Radio radio) => RadioText.ParseMhz(radio == _uhf ? _state.UhfFreq : _state.VhfFreq);

    // The DED cuts the last digit (125.375 reads 125.37 there): the panel shows the real frequency.
    private static string? Text(int? khz) => khz is int k ? RadioText.ThreeDecimals(k) : null;
}
