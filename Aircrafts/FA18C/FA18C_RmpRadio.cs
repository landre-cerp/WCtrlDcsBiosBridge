namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>What the F/A-18C cockpit reports of one of its two ARC-210 radios.</summary>
internal sealed class FA18C_RadioState
{
    /// <summary>COMM1 / COMM2: the frequency in use, whatever the channel.</summary>
    public string Freq { get; set; } = "";

    /// <summary>
    /// COMMn_CHANNEL_NUMERIC: the position of the channel knob. 1 to 20 are the preset channels,
    /// then 21 guard (G), 22 manual (M), 23 cue (C) and 24 maritime (S). 0 while the radio is off.
    /// </summary>
    public int Channel { get; set; }
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the F/A-18C: VHF1 shows COMM 1 and VHF2
/// COMM 2. On a preset channel the panel shows the channel and its frequency, and the rings
/// change the channel. On manual the rings tune a standby local to the bridge, exchanged by
/// SWAP. The aircraft has no switch between the two, only the channel knob, so the panel's knob
/// push turns it: to manual, then back to the last preset channel.
/// </summary>
internal sealed class FA18C_RmpRadio : IDisposable
{
    // What the UFC accepts, checked in the simulator. COMM1 / COMM2 take anything, so the panel
    // must not offer more.
    private static readonly RadioBand Band = new(25, (30_000, 87_975), (108_000, 173_975), (225_000, 399_975));

    private const int CoarseKhz = 1_000;
    private const int PresetCount = 20;
    private const int ManualPosition = 22;
    private const int PositionCount = 24;

    // Time between two knob steps, both radios together. The knob would follow a burst, but keys
    // pressed in a hurry must not flood DCS. Half way round the knob takes 1.2 s.
    internal static readonly TimeSpan StepInterval = TimeSpan.FromMilliseconds(100);

    // How long after its last step the position asked for counts as the current one. A report
    // does not end this early: one that matches may be older, after a quick turn back.
    private const long SettleMs = 1_000;

    private enum Comm { One, Two }

    private sealed class Radio(Comm comm, string number, FA18C_RadioState state)
    {
        public Comm Comm { get; } = comm;
        public string FrequencyControl { get; } = $"COMM{number}";
        public string ChannelControl { get; } = $"UFC_COMM{number}_CHANNEL_SELECT";
        public FA18C_RadioState State { get; } = state;

        /// <summary>Where the knob push goes back to from manual.</summary>
        public int LastPreset { get; set; } = 1;

        /// <summary>The position asked for last.</summary>
        public int Target { get; set; }

        /// <summary>Where the steps sent so far have brought the knob.</summary>
        public int Knob { get; set; }

        public bool IsMoving => Knob != Target;

        public long LastStepMs { get; set; } = long.MinValue;
    }

    private readonly object _gate = new();
    private readonly Radio _comm1;
    private readonly Radio _comm2;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly Func<long> _nowMs;
    private readonly Action<TimeSpan, Action> _after;
    private readonly StandbyFrequencies<Comm> _standby = new(_ => Band);

    private Radio _shown;
    private bool _stepping;
    private bool _disposed;

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="setSignal">Lights the panel's key LEDs: which radio is shown.</param>
    /// <param name="nowMs">A millisecond clock.</param>
    /// <param name="after">Runs an action once, after a delay.</param>
    public FA18C_RmpRadio(
        FA18C_RadioState comm1,
        FA18C_RadioState comm2,
        RadioPanelState panel,
        Action<string, string> send,
        Action<FlightDeckSignal, bool> setSignal,
        Func<long>? nowMs = null,
        Action<TimeSpan, Action>? after = null)
    {
        _comm1 = new Radio(Comm.One, "1", comm1);
        _comm2 = new Radio(Comm.Two, "2", comm2);
        _shown = _comm1;
        _panel = panel;
        _send = send;
        _setSignal = setSignal;
        _nowMs = nowMs ?? (() => Environment.TickCount64);
        _after = after ?? ((delay, action) => _ = Task.Delay(delay).ContinueWith(_ => action(), TaskScheduler.Default));
        _panel.KeyHandler = OnKey;
    }

    /// <summary>Recomputes the displays. Call after any cockpit value they depend on changes.</summary>
    public void Refresh()
    {
        lock (_gate) RefreshLocked();
    }

    private void RefreshLocked()
    {
        KeepLastPreset(_comm1);
        KeepLastPreset(_comm2);

        // The key of the radio shown stays lit when that radio is off: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _shown == _comm1);
        _setSignal(FlightDeckSignal.RadioSlot2, _shown == _comm2);

        var position = _shown.State.Channel;
        var active = RadioText.ParseMhz(_shown.State.Freq);

        if (position == 0) _panel.Show(null, null);
        else if (IsPreset(position)) _panel.Show(RadioText.Channel(position), Text(active));
        else if (position == ManualPosition) _panel.Show(Text(active), Text(_standby.Get(_shown.Comm, active)));
        else _panel.Show(Text(active), null);
    }

    // The knob goes through other channels on its way to the one asked for: those do not count.
    private void KeepLastPreset(Radio radio)
    {
        if (IsPreset(radio.State.Channel) && !IsTurning(radio)) radio.LastPreset = radio.State.Channel;
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            if (_disposed) return;

            switch (key)
            {
                case RadioPanelKey.ShowComm1:
                    _shown = _comm1;
                    break;
                case RadioPanelKey.ShowComm2:
                    _shown = _comm2;
                    break;
                default:
                    if (_shown.State.Channel != 0) OnRadioKey(_shown, key);
                    break;
            }

            RefreshLocked();
        }
    }

    private void OnRadioKey(Radio radio, RadioPanelKey key)
    {
        var position = Position(radio);

        if (key == RadioPanelKey.Sync)
        {
            if (IsPreset(position)) radio.LastPreset = position;
            TurnTo(radio, position, position == ManualPosition ? radio.LastPreset : ManualPosition);
        }
        else if (IsPreset(position))
        {
            OnPresetKey(radio, position, key);
        }
        // Not while the knob is still on its way: the frequency reported is another channel's.
        else if (position == ManualPosition && radio.State.Channel == ManualPosition && !radio.IsMoving)
        {
            OnManualKey(radio, key);
        }
    }

    private void OnPresetKey(Radio radio, int position, RadioPanelKey key)
    {
        var step = key switch
        {
            RadioPanelKey.CoarseUp or RadioPanelKey.FineUp => +1,
            RadioPanelKey.CoarseDown or RadioPanelKey.FineDown => -1,
            _ => 0,
        };

        // The rings stop at both ends: past them the knob has guard, manual, cue and maritime.
        if (step == 0 || !IsPreset(position + step)) return;

        TurnTo(radio, position, position + step);
        radio.LastPreset = position + step;
    }

    private void OnManualKey(Radio radio, RadioPanelKey key)
    {
        var active = RadioText.ParseMhz(radio.State.Freq);

        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(radio, active);
                break;
            case RadioPanelKey.CoarseUp:
                _standby.Tune(radio.Comm, active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                _standby.Tune(radio.Comm, active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                _standby.Tune(radio.Comm, active, +Band.StepKhz);
                break;
            case RadioPanelKey.FineDown:
                _standby.Tune(radio.Comm, active, -Band.StepKhz);
                break;
        }
    }

    private void Swap(Radio radio, int? activeKhz)
    {
        if (activeKhz is not int active) return;

        var target = _standby.Get(radio.Comm, active) ?? active;
        if (target == active) return;

        _standby.Set(radio.Comm, active);
        _send(radio.FrequencyControl, RadioText.ThreeDecimals(target));
    }

    /// <summary>
    /// Asks for a knob position. It replaces the one asked for before, even half way there, so
    /// keys pressed in a hurry never pile up steps.
    /// </summary>
    private void TurnTo(Radio radio, int from, int to)
    {
        if (!IsTurning(radio)) radio.Knob = from;
        radio.Target = to;

        if (_stepping) return;
        _stepping = true;
        StepLocked();
    }

    private void OnStepDue()
    {
        lock (_gate) StepLocked();
    }

    // Sends one step, the shorter way round, and comes back for the next. The wait also follows
    // the last step, so that a new request cannot go out right behind it.
    private void StepLocked()
    {
        var radio = _comm1.IsMoving ? _comm1 : _comm2;
        if (_disposed || !radio.IsMoving)
        {
            _stepping = false;
            return;
        }

        var up = (radio.Target - radio.Knob + PositionCount) % PositionCount;
        var direction = up <= PositionCount - up ? +1 : -1;

        radio.Knob = (radio.Knob - 1 + direction + PositionCount) % PositionCount + 1;
        radio.LastStepMs = _nowMs();
        _after(StepInterval, OnStepDue);
        _send(radio.ChannelControl, direction > 0 ? "INC" : "DEC");
    }

    /// <summary>Stops the knob where it is: steps not sent yet are dropped.</summary>
    public void Dispose()
    {
        lock (_gate) _disposed = true;
    }

    private bool IsTurning(Radio radio) =>
        radio.IsMoving || (radio.LastStepMs != long.MinValue && _nowMs() - radio.LastStepMs < SettleMs);

    // Detents arrive faster than DCS answers, so they count from the position asked for last.
    private int Position(Radio radio) => IsTurning(radio) ? radio.Target : radio.State.Channel;

    private static bool IsPreset(int position) => position is >= 1 and <= PresetCount;

    private static string? Text(int? khz) => khz is int k ? RadioText.ThreeDecimals(k) : null;
}
