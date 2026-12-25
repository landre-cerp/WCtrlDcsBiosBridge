namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>The five radios, in the order the EUFD lists them.</summary>
internal enum AH64DRadio
{
    Vhf,
    Uhf,
    Fm1,
    Fm2,
    Hf,
}

/// <summary>What the cockpit reports of the radios: the rows of one seat's EUFD.</summary>
internal sealed class AH64D_RadioState
{
    /// <summary>
    /// xxx_EUFD_LINE8 to 12, one row for each radio: "~&lt;&gt;VHF*  134.000   MAN ...". Both seats show
    /// the same radios. The primary frequency and the squelch keep their place on the PRESET page.
    /// </summary>
    public string[] Rows { get; } = ["", "", "", "", ""];

    /// <summary>xxx_EUFD_BRT, 0-255. Null until the cockpit reports it.</summary>
    public byte? Brightness { get; set; }

    /// <summary>
    /// The primary frequency. Read here rather than from the radio's own control, which drifts by a
    /// few hundred hertz: 134.001 for 134.000. Null while the EUFD is blank.
    /// </summary>
    public int? Khz(AH64DRadio radio) => RadioText.ParseMhz(ActiveText(radio));

    /// <summary>The same as the EUFD writes it, to 100 Hz on the HF.</summary>
    public string? ActiveText(AH64DRadio radio)
    {
        var row = Rows[(int)radio];
        return row.Length < 18 ? null : row.Substring(9, 8).Trim();
    }

    /// <summary>
    /// The standby frequency, as the EUFD writes it. Null while the EUFD is blank, or on its PRESET page,
    /// which lists the presets in its place.
    /// </summary>
    public string? StandbyText(AH64DRadio radio)
    {
        var row = Rows[(int)radio];
        if (row.Length < 47) return null;

        var text = row.Substring(38, 8).Trim();
        return text.Contains('.') && RadioText.ParseMhz(text) != null ? text : null;
    }

    /// <summary>The asterisk next to the radio's name. The squelch switches spring back, so they say nothing.</summary>
    public bool SquelchOn(AH64DRadio radio)
    {
        var row = Rows[(int)radio];
        return row.Length > 6 && row[6] == '*';
    }
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the AH-64D. One key for each radio, in the EUFD's
/// order: VHF1 the VHF, VHF2 the UHF, VHF3 the FM1, HF1 the FM2 and HF2 the HF. The keys pick the radio
/// shown, not the one the crew transmits on. The standby is the EUFD's. DCS-BIOS cannot write it, so one
/// tuned with the rings stays on the panel until SWAP sends it to the radio. SEL is lit while the squelch of the radio shown is on.
/// </summary>
/// <remarks>
/// DCS-BIOS sets the five radios to an absolute frequency. The EUFD follows, and moves the frequency the
/// radio had to its own standby, as it does for one typed on the keyboard unit; one outside the band is
/// refused (checked in the simulator). The bands are those of the DCS flight manual.
/// </remarks>
internal sealed class AH64D_RmpRadio
{
    private const int CoarseKhz = 1_000;

    // How long a swap has to show on the EUFD.
    private const long SwapSettleMs = 2_000;

    private static readonly RadioBand VhfBand = new(25, (108_000, 151_975));
    private static readonly RadioBand UhfBand = new(25, (225_000, 399_975));

    // The missions' FM presets can be 5 kHz apart (30.015, 30.020). The lower ring tunes by 25 kHz, but the
    // upper one keeps the kHz of such a frequency.
    private static readonly RadioBand FmBand = new(5, (30_000, 87_975));

    // The radio tunes by 100 Hz; the panel stops at 1 kHz.
    private static readonly RadioBand HfBand = new(1, (2_000, 29_999));

    private readonly object _gate = new();
    private readonly AH64D_RadioState _state;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly Func<long> _nowMs;

    // The EUFD's standbys, kept while its PRESET page hides them.
    private readonly Dictionary<AH64DRadio, string> _eufdStandby = new();

    // The standbys the rings tuned, until SWAP.
    private readonly Dictionary<AH64DRadio, int> _tuned = new();

    // The swaps the EUFD does not show yet: the frequency asked for, and the one it replaces.
    private readonly Dictionary<AH64DRadio, (string Target, int Old, long Until)> _swapping = new();

    private AH64DRadio _shown = AH64DRadio.Vhf;

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="setSignal">Lights the panel's LEDs: which radio is shown, and its squelch.</param>
    /// <param name="nowMs">A millisecond clock.</param>
    public AH64D_RmpRadio(
        AH64D_RadioState state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<FlightDeckSignal, bool> setSignal,
        Func<long> nowMs)
    {
        _state = state;
        _panel = panel;
        _send = send;
        _setSignal = setSignal;
        _nowMs = nowMs;
        _panel.KeyHandler = OnKey;
    }

    /// <summary>Changes the state, then recomputes the displays.</summary>
    public void Update(Action change)
    {
        lock (_gate)
        {
            change();
            RefreshLocked();
        }
    }

    private void RefreshLocked()
    {
        foreach (var radio in Enum.GetValues<AH64DRadio>())
        {
            if (_state.StandbyText(radio) is string text) _eufdStandby[radio] = text;
            if (_swapping.TryGetValue(radio, out var swap) && (SameFrequency(_state.ActiveText(radio), swap.Target) || _nowMs() >= swap.Until))
                _swapping.Remove(radio);
        }

        // The key of the radio shown stays lit while the EUFD is blank: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _shown == AH64DRadio.Vhf);
        _setSignal(FlightDeckSignal.RadioSlot2, _shown == AH64DRadio.Uhf);
        _setSignal(FlightDeckSignal.RadioSlot3, _shown == AH64DRadio.Fm1);
        _setSignal(FlightDeckSignal.RadioSlot4, _shown == AH64DRadio.Fm2);
        _setSignal(FlightDeckSignal.RadioSlot5, _shown == AH64DRadio.Hf);
        _setSignal(FlightDeckSignal.RadioSquelch, _state.SquelchOn(_shown));

        _panel.Brightness = _state.Brightness;

        var active = _state.Khz(_shown);
        if (active is int khz) _panel.Show(RadioText.ThreeDecimals(khz), RadioText.ThreeDecimals(Standby(khz)));
        else _panel.Show(null, null);
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            AH64DRadio? picked = key switch
            {
                RadioPanelKey.ShowComm1 => AH64DRadio.Vhf,
                RadioPanelKey.ShowComm2 => AH64DRadio.Uhf,
                RadioPanelKey.ShowComm3 => AH64DRadio.Fm1,
                RadioPanelKey.ShowComm4 => AH64DRadio.Fm2,
                RadioPanelKey.ShowComm5 => AH64DRadio.Hf,
                _ => null,
            };

            // While the displays are blank, nothing may change the standby unseen.
            if (picked is AH64DRadio radio) _shown = radio;
            else if (_state.Khz(_shown) is int active) OnTuningKey(key, active);

            RefreshLocked();
        }
    }

    private void OnTuningKey(RadioPanelKey key, int active)
    {
        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(active);
                break;
            case RadioPanelKey.Sync:
                _tuned[_shown] = active;
                break;
            case RadioPanelKey.CoarseUp:
                Tune(active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                Tune(active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                TuneToNextChannel(active, up: true);
                break;
            case RadioPanelKey.FineDown:
                TuneToNextChannel(active, up: false);
                break;
        }
    }

    /// <summary>The standby of the radio shown: the rings', else the EUFD's.</summary>
    private int Standby(int active)
    {
        if (_tuned.TryGetValue(_shown, out var tuned)) return tuned;
        if (_swapping.TryGetValue(_shown, out var swap)) return swap.Old;
        return _eufdStandby.TryGetValue(_shown, out var text) && RadioText.ParseMhz(text) is int khz ? khz : active;
    }

    private void Tune(int active, int deltaKhz) =>
        _tuned[_shown] = BandOf(_shown).Tune(Standby(active), deltaKhz);

    /// <summary>One channel, or to the nearest one that way from a frequency between two.</summary>
    private void TuneToNextChannel(int active, bool up)
    {
        var step = _shown == AH64DRadio.Hf ? 1 : 25;
        var past = Standby(active) % step;
        Tune(active, up ? step - past : -(past == 0 ? step : past));
    }

    /// <summary>
    /// Sets the radio to the standby. The EUFD then takes the old frequency as its standby, so the panel
    /// goes back to showing that one. Not while an earlier swap is under way.
    /// </summary>
    private void Swap(int active)
    {
        if (_swapping.ContainsKey(_shown)) return;

        string? target;
        if (_tuned.TryGetValue(_shown, out var tuned))
        {
            if (tuned == active) return;
            _tuned.Remove(_shown);
            target = RadioText.ThreeDecimals(tuned);
        }
        else
        {
            // The EUFD's own text keeps the 100 Hz digit of an HF frequency.
            if (!_eufdStandby.TryGetValue(_shown, out target) || SameFrequency(target, _state.ActiveText(_shown))) return;
        }

        _swapping[_shown] = (target, active, _nowMs() + SwapSettleMs);
        _send(ControlOf(_shown), target);
    }

    /// <summary>To 100 Hz, the last digit of the HF: "3.001" is "3.0010", but not "3.0011".</summary>
    private static bool SameFrequency(string? a, string? b) =>
        a != null && b != null && a.TrimEnd('0') == b.TrimEnd('0');

    private static string ControlOf(AH64DRadio radio) => radio switch
    {
        AH64DRadio.Vhf => "VHF_AM_RADIO",
        AH64DRadio.Uhf => "UHF_RADIO",
        AH64DRadio.Fm1 => "FM1_RADIO",
        AH64DRadio.Fm2 => "FM2_RADIO",
        _ => "HF_RADIO",
    };

    private static RadioBand BandOf(AH64DRadio radio) => radio switch
    {
        AH64DRadio.Vhf => VhfBand,
        AH64DRadio.Uhf => UhfBand,
        AH64DRadio.Hf => HfBand,
        _ => FmBand,
    };
}
