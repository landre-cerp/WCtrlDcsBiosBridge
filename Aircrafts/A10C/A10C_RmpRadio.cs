namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>What an ARC-186 (VHF AM or VHF FM) reports, as DCS-BIOS exports it.</summary>
internal sealed class A10C_VhfState
{
    /// <summary>VHFxM_MODE: 0 OFF, 1 TR, 2 DF.</summary>
    public int Mode { get; set; }

    /// <summary>VHFxM_FREQEMER: 0 emergency FM, 1 emergency AM, 2 MAN, 3 PRE.</summary>
    public int Dial { get; set; }

    /// <summary>VHFxM_SQUELCH: 0 squelch disabled, 1 squelch, 2 tone (held).</summary>
    public int Squelch { get; set; }

    /// <summary>VHFxM_PRESET: 0 to 19 for channels 1 to 20.</summary>
    public int Preset { get; set; }

    /// <summary>VHFxM_FREQ1 to 4: 0-12 for 3 to 15 (tens of MHz), 0-9, 0-9, 0-3 (25 kHz).</summary>
    public int[] Wheels { get; } = new int[4];

    public int Khz => (3 + Wheels[0]) * 10_000 + Wheels[1] * 1_000 + Wheels[2] * 100 + Wheels[3] * 25;
}

/// <summary>What the A-10C cockpit reports of its radios and its ILS receiver.</summary>
internal sealed class A10C_RadioState
{
    /// <summary>ARC210_PRESENT: the ARC-210 is fitted, in place of the VHF AM.</summary>
    public bool ArcPresent { get; set; }

    /// <summary>ARC210_MASTER: 0 OFF, 1 TR+G, 2 TR, 3 ADF, 4 CHG PRST, 5 TEST, 6 ZERO.</summary>
    public int ArcMaster { get; set; }

    /// <summary>ARC210_SEC_SW: 2 PRST, 3 MAN, 5 243 guard, 6 121.5 guard.</summary>
    public int ArcSecondary { get; set; }

    /// <summary>ARC210_FREQUENCY, "." while the radio's screen shows none.</summary>
    public string ArcFreq { get; set; } = "";

    /// <summary>ARC210_MODULATION: "AM" or "FM", empty while the radio's screen shows none.</summary>
    public string ArcModulation { get; set; } = "";

    /// <summary>ARC210_ACTIVE_CHANNEL, on the radio's preset page.</summary>
    public string ArcChannel { get; set; } = "";

    /// <summary>
    /// The brightness of the ARC-210's screen, 0-255. DCS-BIOS exports the presses of its two buttons but
    /// not the level, so it is counted from the maximum.
    /// </summary>
    public byte ArcBrightness { get; private set; } = 255;

    // 16 levels: 15 presses from one end to the other (counted in the simulator).
    private const int BrightnessStep = 17;

    private bool _brighterHeld;
    private bool _dimmerHeld;

    /// <summary>ARC210_BRIGHT_INC: a press is one step, however often it is reported.</summary>
    public void PressBrighter(bool pressed)
    {
        if (pressed && !_brighterHeld) ArcBrightness = (byte)Math.Min(255, ArcBrightness + BrightnessStep);
        _brighterHeld = pressed;
    }

    /// <summary>ARC210_BRIGHT_DEC.</summary>
    public void PressDimmer(bool pressed)
    {
        if (pressed && !_dimmerHeld) ArcBrightness = (byte)Math.Max(0, ArcBrightness - BrightnessStep);
        _dimmerHeld = pressed;
    }

    /// <summary>ARC210_SQUELCH is on.</summary>
    public bool ArcSquelch { get; set; }

    public A10C_VhfState VhfAm { get; } = new();

    public A10C_VhfState VhfFm { get; } = new();

    /// <summary>UHF_FUNCTION: 0 OFF, 1 MAIN, 2 BOTH, 3 ADF.</summary>
    public int UhfFunction { get; set; }

    /// <summary>UHF_MODE: 0 MNL, 1 PRESET, 2 GRD.</summary>
    public int UhfMode { get; set; }

    /// <summary>UHF_PRESET_SEL: 0 to 19 for channels 1 to 20.</summary>
    public int UhfPreset { get; set; }

    /// <summary>UHF_SQUELCH is on.</summary>
    public bool UhfSquelch { get; set; }

    /// <summary>UHF_FREQUENCY: the radio's frequency window.</summary>
    public string UhfFreq { get; set; } = "";

    /// <summary>The five UHF selectors: 0-2 for 2, 3 and A, then 0-9 three times, then 0-3 (25 kHz).</summary>
    public int[] UhfSelectors { get; } = new int[5];

    public bool IlsOn { get; set; }

    /// <summary>ILS_MHZ: 0 to 3 for 108 to 111.</summary>
    public int IlsMhz { get; set; }

    /// <summary>ILS_KHZ: 0 to 9 for .10, .15, .30, .35 ... .95.</summary>
    public int IlsKhz { get; set; }
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the A-10C: VHF1 shows the ARC-210, or the VHF AM
/// on an aircraft without it, VHF2 the UHF and VHF3 the VHF FM. The ILS key shows the ILS. On a
/// manual frequency the rings tune a standby local to the bridge, exchanged by SWAP; on a preset
/// channel they change the channel. While the ARC-210 is shown, the AM key is lit on AM and presses the
/// radio's AM/FM button. The ADF key is lit while the UHF or the VHF FM shown is in its ADF position,
/// and does nothing. The ARC-210's ADF position has no function in DCS.
/// SEL is lit while the squelch of the radio shown is on. The displays follow the brightness buttons of the
/// ARC-210 whichever radio is shown: the others have none.
/// </summary>
/// <remarks>
/// DCS-BIOS has no frequency control for these radios, so SWAP turns their selectors. Those of the
/// ARC-210, the UHF and the ILS take a position. The wheels of the two ARC-186 only take steps, and drop
/// one that comes before the last has finished turning: <see cref="Tick"/> sends them one by one, each
/// worked out from where the cockpit says the wheel is. Switch positions and bands come from the DCS
/// cockpit files. Checked in the simulator, except the VHF AM of an aircraft without the ARC-210.
/// </remarks>
internal sealed class A10C_RmpRadio
{
    private enum Radio { Arc210, VhfAm, Uhf, VhfFm, Ils }

    private enum Key { Comm1, Comm2, Comm3, Ils }

    /// <summary>Manual: tuned with a standby. Preset: the rings change the channel. Fixed: display only.</summary>
    private enum Tuning { Off, Manual, Preset, Fixed }

    private static readonly RadioBand ArcBand = new(25, (30_000, 87_975), (108_000, 173_975), (225_000, 399_975));
    private static readonly RadioBand VhfAmBand = new(25, (116_000, 151_950));
    private static readonly RadioBand UhfBand = new(25, (225_000, 399_975));
    private static readonly RadioBand VhfFmBand = new(25, (30_000, 76_000));

    // The 40 ILS channels: 108.10, 108.15, 108.30, 108.35 ... 111.95.
    private static readonly RadioBand IlsBand = new(
        50,
        Enumerable.Range(0, 20).Select(i => (108_100 + i * 200, 108_150 + i * 200)).ToArray());

    private static readonly string[] ArcSelectors =
        ["ARC210_100MHZ_SEL", "ARC210_10MHZ_SEL", "ARC210_1MHZ_SEL", "ARC210_100KHZ_SEL", "ARC210_25KHZ_SEL"];

    public static readonly string[] UhfSelectors =
        ["UHF_100MHZ_SEL", "UHF_10MHZ_SEL", "UHF_1MHZ_SEL", "UHF_POINT1MHZ_SEL", "UHF_POINT25_SEL"];

    /// <summary>The time between a button's press and its release.</summary>
    public static readonly TimeSpan ButtonInterval = TimeSpan.FromMilliseconds(200);

    /// <summary>How often <see cref="Tick"/> is to be called.</summary>
    public static readonly TimeSpan TickInterval = TimeSpan.FromMilliseconds(50);

    // The time between two steps of each wheel. Measured in the simulator: at 200 ms some are lost and at
    // 250 ms none, except on the last wheel, which still loses some at 500 ms.
    private static readonly long[] WheelStepMs = [250, 250, 250, 550];

    // The wheels go round without a stop (checked in the simulator).
    private static readonly int[] WheelPositions = [13, 10, 10, 4];

    private const int UhfAdf = 3;
    private const int VhfDf = 2;

    private const int CoarseKhz = 1_000;
    private const int UhfGuardKhz = 243_000;
    private const int VhfAmGuardKhz = 121_500;
    private const int VhfFmGuardKhz = 40_500;
    private const int UhfPresetCount = 20;

    // One notch of the mouse wheel on the ARC-210's channel knob: 0.1 of its travel. It turns
    // one channel (checked in the simulator).
    private const int ArcChannelStep = 6_554;

    // How long a swap has to show in the cockpit: selectors are set at once, while a wheel takes up to
    // a second and a half, more if steps are lost.
    private const long SelectorSettleMs = 1_000;
    private const long WheelSettleMs = 8_000;

    // How long the last UHF channel asked for counts as the current one.
    private const long PresetSettleMs = 1_000;

    private readonly object _gate = new();
    private readonly A10C_RadioState _state;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<IReadOnlyList<(string Control, string Value)>> _sendPaced;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly Func<long> _nowMs;
    private readonly StandbyFrequencies<Radio> _standby = new(BandOf);
    private readonly Dictionary<Radio, (int Khz, long Until)> _swapping = new();

    // When each wheel of a radio can take its next step.
    private readonly Dictionary<Radio, long[]> _wheelReadyAt = new()
    {
        [Radio.VhfAm] = new long[4],
        [Radio.VhfFm] = new long[4],
    };

    private bool _stopped;
    private Key _key = Key.Comm1;
    private (int Preset, long Until)? _pendingPreset;
    private int _reportedPreset;

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="sendPaced">
    /// Sends a button's press and release, <see cref="ButtonInterval"/> apart.
    /// </param>
    /// <param name="setSignal">Lights the panel's key LEDs: which radio is shown.</param>
    /// <param name="nowMs">A millisecond clock.</param>
    public A10C_RmpRadio(
        A10C_RadioState state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<IReadOnlyList<(string Control, string Value)>> sendPaced,
        Action<FlightDeckSignal, bool> setSignal,
        Func<long>? nowMs = null)
    {
        _state = state;
        _panel = panel;
        _send = send;
        _sendPaced = sendPaced;
        _setSignal = setSignal;
        _nowMs = nowMs ?? (() => Environment.TickCount64);
        _panel.KeyHandler = OnKey;
    }

    /// <summary>Changes the cockpit state, then recomputes the displays.</summary>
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

    /// <summary>Sends the wheel steps that are due. Call every <see cref="TickInterval"/>.</summary>
    public void Tick()
    {
        lock (_gate)
        {
            if (_stopped) return;

            foreach (var radio in _swapping.Keys.ToList())
            {
                if (_wheelReadyAt.ContainsKey(radio) && StillSwapping(radio)) TurnWheels(radio, _swapping[radio].Khz);
            }
        }
    }

    /// <summary>Turns no wheel any more.</summary>
    public void Stop()
    {
        lock (_gate) _stopped = true;
    }

    private Radio Shown => _key switch
    {
        Key.Comm1 => _state.ArcPresent ? Radio.Arc210 : Radio.VhfAm,
        Key.Comm2 => Radio.Uhf,
        Key.Comm3 => Radio.VhfFm,
        _ => Radio.Ils,
    };

    private void RefreshLocked()
    {
        // Seen as they arrive: a selector the pilot turns later must not make them look unfinished.
        foreach (var radio in _swapping.Keys.ToList()) StillSwapping(radio);

        // Likewise for the UHF channel asked for: once it arrives, the cockpit's selector counts again.
        if (_state.UhfPreset != _reportedPreset)
        {
            _reportedPreset = _state.UhfPreset;
            if (_pendingPreset?.Preset == _reportedPreset) _pendingPreset = null;
        }

        // The key of the radio shown stays lit when that radio is off: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _key == Key.Comm1);
        _setSignal(FlightDeckSignal.RadioSlot2, _key == Key.Comm2);
        _setSignal(FlightDeckSignal.RadioSlot3, _key == Key.Comm3);
        _setSignal(FlightDeckSignal.RadioIls, _key == Key.Ils);

        var shown = Shown;
        _setSignal(
            FlightDeckSignal.RadioAdf,
            (shown == Radio.Uhf && _state.UhfFunction == UhfAdf) || (shown == Radio.VhfFm && _state.VhfFm.Mode == VhfDf));
        _setSignal(
            FlightDeckSignal.RadioAm,
            shown == Radio.Arc210 && TuningOf(shown) != Tuning.Off && _state.ArcModulation.Trim() == "AM");

        _panel.Brightness = _state.ArcPresent ? _state.ArcBrightness : null;
        _setSignal(FlightDeckSignal.RadioSquelch, TuningOf(shown) != Tuning.Off && SquelchOn(shown));

        var active = ActiveKhz(shown);

        switch (TuningOf(shown))
        {
            case Tuning.Manual when active is not null:
                _panel.Show(Text(shown, active), Text(shown, _standby.Get(shown, active)));
                break;
            case Tuning.Preset:
                _panel.Show(Channel(shown) is int channel ? RadioText.Channel(channel) : null, Text(shown, active));
                break;
            case Tuning.Fixed:
                _panel.Show(Text(shown, active), null);
                break;
            default:
                _panel.Show(null, null);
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
                    _key = Key.Comm1;
                    break;
                case RadioPanelKey.ShowComm2:
                    _key = Key.Comm2;
                    break;
                case RadioPanelKey.ShowComm3:
                    _key = Key.Comm3;
                    break;
                case RadioPanelKey.ShowIls:
                    _key = Key.Ils;
                    break;
                case RadioPanelKey.ToggleAm:
                    if (Shown == Radio.Arc210 && TuningOf(Radio.Arc210) != Tuning.Off)
                        _sendPaced([("ARC210_AMP_FREQ_MODUL", "1"), ("ARC210_AMP_FREQ_MODUL", "0")]);
                    break;
                default:
                    var shown = Shown;
                    var tuning = TuningOf(shown);
                    if (tuning == Tuning.Manual && ActiveKhz(shown) is int active) OnManualKey(shown, key, active);
                    else if (tuning == Tuning.Preset) OnPresetKey(shown, key);
                    break;
            }

            RefreshLocked();
        }
    }

    private void OnManualKey(Radio radio, RadioPanelKey key, int active)
    {
        var fineKhz = BandOf(radio).StepKhz;

        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(radio, active);
                break;
            case RadioPanelKey.Sync:
                _standby.Set(radio, active);
                break;
            case RadioPanelKey.CoarseUp:
                _standby.Tune(radio, active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                _standby.Tune(radio, active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                _standby.Tune(radio, active, +fineKhz);
                break;
            case RadioPanelKey.FineDown:
                _standby.Tune(radio, active, -fineKhz);
                break;
        }
    }

    private void OnPresetKey(Radio radio, RadioPanelKey key)
    {
        var step = key switch
        {
            RadioPanelKey.CoarseUp or RadioPanelKey.FineUp => +1,
            RadioPanelKey.CoarseDown or RadioPanelKey.FineDown => -1,
            _ => 0,
        };
        if (step == 0) return;

        switch (radio)
        {
            case Radio.Arc210:
                _send("ARC210_CHN_KNB", step > 0 ? $"+{ArcChannelStep}" : $"-{ArcChannelStep}");
                break;
            case Radio.VhfAm:
                _send("VHFAM_PRESET", step > 0 ? "INC" : "DEC");
                break;
            case Radio.VhfFm:
                _send("VHFFM_PRESET", step > 0 ? "INC" : "DEC");
                break;
            case Radio.Uhf:
                // Detents arrive faster than DCS answers, so they count from the channel asked for last.
                var now = _nowMs();
                var current = _pendingPreset is var (preset, until) && now < until ? preset : _state.UhfPreset;

                // The selector stops at 1 and 20 (checked in the simulator).
                var next = Math.Clamp(current + step, 0, UhfPresetCount - 1);
                if (next == current) break;

                _pendingPreset = (next, now + PresetSettleMs);
                _send("UHF_PRESET_SEL", $"{next}");
                break;
        }
    }

    /// <summary>
    /// Sets the radio to the standby and keeps the frequency it had as the new standby. Not while an
    /// earlier swap is under way: the frequency the cockpit reports is then a passing one.
    /// </summary>
    private void Swap(Radio radio, int active)
    {
        if (StillSwapping(radio)) return;

        var target = _standby.Get(radio, active) ?? active;
        if (target == active) return;

        _standby.Set(radio, active);
        _swapping[radio] = (target, _nowMs() + (_wheelReadyAt.ContainsKey(radio) ? WheelSettleMs : SelectorSettleMs));

        switch (radio)
        {
            case Radio.Arc210:
                SetSelectors(ArcSelectors, target / 100_000, target);
                break;
            case Radio.Uhf:
                SetSelectors(UhfSelectors, target / 100_000 - 2, target);
                break;
            case Radio.VhfAm or Radio.VhfFm:
                TurnWheels(radio, target);
                break;
            case Radio.Ils:
                var khz = target % 1_000;
                _send("ILS_MHZ", $"{target / 1_000 - 108}");
                _send("ILS_KHZ", $"{khz / 200 * 2 + (khz % 100 == 50 ? 1 : 0)}");
                break;
        }
    }

    private void SetSelectors(string[] controls, int hundreds, int khz)
    {
        int[] positions = [hundreds, khz / 10_000 % 10, khz / 1_000 % 10, khz / 100 % 10, khz % 100 / 25];
        for (var i = 0; i < controls.Length; i++) _send(controls[i], $"{positions[i]}");
    }

    /// <summary>
    /// One step, the shorter way round, of each wheel that is not where it should be and has finished its
    /// last one.
    /// </summary>
    private void TurnWheels(Radio radio, int khz)
    {
        var (control, vhf) = radio == Radio.VhfAm ? ("VHFAM_FREQ", _state.VhfAm) : ("VHFFM_FREQ", _state.VhfFm);
        int[] positions = [khz / 10_000 - 3, khz / 1_000 % 10, khz / 100 % 10, khz % 100 / 25];
        var readyAt = _wheelReadyAt[radio];
        var now = _nowMs();

        for (var i = 0; i < positions.Length; i++)
        {
            if (positions[i] == vhf.Wheels[i] || now < readyAt[i]) continue;

            var count = WheelPositions[i];
            var up = (positions[i] - vhf.Wheels[i] + count) % count;
            _send($"{control}{i + 1}", up <= count / 2 ? "INC" : "DEC");
            readyAt[i] = now + WheelStepMs[i];
        }
    }

    private bool StillSwapping(Radio radio)
    {
        if (!_swapping.TryGetValue(radio, out var swap)) return false;

        // The pilot turned the radio off or to another mode: it is left alone.
        var now = _nowMs();
        var turning = _wheelReadyAt.TryGetValue(radio, out var readyAt) && readyAt.Any(at => now < at);
        if (TuningOf(radio) == Tuning.Manual && now < swap.Until && (turning || ActiveKhz(radio) != swap.Khz)) return true;

        _swapping.Remove(radio);
        return false;
    }

    private bool SquelchOn(Radio radio) => radio switch
    {
        Radio.Arc210 => _state.ArcSquelch,
        Radio.Uhf => _state.UhfSquelch,
        Radio.VhfAm => _state.VhfAm.Squelch != 0,
        Radio.VhfFm => _state.VhfFm.Squelch != 0,
        _ => false,
    };

    private Tuning TuningOf(Radio radio) => radio switch
    {
        Radio.Arc210 => _state.ArcMaster switch
        {
            1 or 2 or 3 => _state.ArcSecondary switch
            {
                2 => Tuning.Preset,
                3 => Tuning.Manual,
                _ => Tuning.Fixed,
            },
            4 => Tuning.Fixed,
            _ => Tuning.Off,
        },
        Radio.Uhf => (_state.UhfFunction, _state.UhfMode) switch
        {
            (0, _) => Tuning.Off,
            (_, 0) => Tuning.Manual,
            (_, 1) => Tuning.Preset,
            _ => Tuning.Fixed,
        },
        Radio.VhfAm => TuningOf(_state.VhfAm),
        Radio.VhfFm => TuningOf(_state.VhfFm),
        _ => _state.IlsOn ? Tuning.Manual : Tuning.Off,
    };

    private static Tuning TuningOf(A10C_VhfState vhf) => (vhf.Mode, vhf.Dial) switch
    {
        (0, _) => Tuning.Off,
        (_, 2) => Tuning.Manual,
        (_, 3) => Tuning.Preset,
        _ => Tuning.Fixed,
    };

    /// <summary>The frequency the radio is on, or null when the cockpit does not tell.</summary>
    private int? ActiveKhz(Radio radio) => radio switch
    {
        Radio.Arc210 => RadioText.ParseMhz(_state.ArcFreq),
        Radio.Uhf => _state.UhfMode switch
        {
            0 => UhfManualKhz,
            1 => RadioText.ParseMhz(_state.UhfFreq),
            _ => UhfGuardKhz,
        },
        // Each ARC-186 has an emergency position of its own; the other's does nothing.
        Radio.VhfAm => VhfKhz(_state.VhfAm, 1, VhfAmGuardKhz),
        Radio.VhfFm => VhfKhz(_state.VhfFm, 0, VhfFmGuardKhz),
        _ => (108 + _state.IlsMhz) * 1_000 + 100 + _state.IlsKhz / 2 * 200 + _state.IlsKhz % 2 * 50,
    };

    private static int? VhfKhz(A10C_VhfState vhf, int guardDial, int guardKhz) => vhf.Dial switch
    {
        2 => vhf.Khz,
        var dial when dial == guardDial => guardKhz,
        _ => null,
    };

    /// <summary>The frequency on the UHF's selectors. The A position is not a frequency.</summary>
    private int? UhfManualKhz => _state.UhfSelectors is [var hundreds and < 2, var tens, var units, var tenths, var quarter]
        ? (2 + hundreds) * 100_000 + tens * 10_000 + units * 1_000 + tenths * 100 + quarter * 25
        : null;

    private int? Channel(Radio radio) => radio switch
    {
        Radio.Arc210 => int.TryParse(_state.ArcChannel, out var channel) ? channel : null,
        Radio.Uhf => _state.UhfPreset + 1,
        Radio.VhfAm => _state.VhfAm.Preset + 1,
        Radio.VhfFm => _state.VhfFm.Preset + 1,
        _ => null,
    };

    private static RadioBand BandOf(Radio radio) => radio switch
    {
        Radio.Arc210 => ArcBand,
        Radio.VhfAm => VhfAmBand,
        Radio.Uhf => UhfBand,
        Radio.VhfFm => VhfFmBand,
        _ => IlsBand,
    };

    private static string? Text(Radio radio, int? khz) => khz switch
    {
        null => null,
        int k when radio == Radio.Ils => RadioText.TwoDecimals(k),
        int k => RadioText.ThreeDecimals(k),
    };
}
