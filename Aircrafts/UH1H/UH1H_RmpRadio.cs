using System.Globalization;

namespace WCtrlDcsBiosBridge.Aircrafts.UH1H;

/// <summary>
/// The radio the panel shows and tunes: the one the intercom selector points at, or the VHF
/// NAV, which the selector does not reach and the NAV key brings up.
/// </summary>
internal enum UH1HRadio
{
    None,
    VhfAm,
    Uhf,
    Fm,
    Nav,
}

/// <summary>What the panel shows: the selected communication radio, the ADF or the VHF NAV.</summary>
internal enum UH1HPanelMode
{
    Comm,
    Adf,
    Nav,
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the UH-1H. The aircraft has no standby
/// frequency, so the standby is local to the bridge: it starts at the radio's current frequency
/// and the panel's rings tune it. SWAP sets the radio to the standby frequency through DCS-BIOS
/// and keeps the frequency it had as the new standby. Which radio is shown and tuned follows
/// the intercom mode selector (PVT - INT - FM - UHF - VHF AM). The ADF and NAV keys show the
/// ADF or the VHF NAV in its place, one at a time: each toggles its own, switches from the other,
/// and survives a move of the selector; pressing it again or a VHF key brings back whichever
/// radio the selector then points at. While the ADF is shown the coarse ring turns its tuning
/// knob and the fine ring steps its three-position band switch, which stops at the ends rather
/// than wrapping round. The VHF NAV tunes like a communication radio, with a standby.
/// </summary>
internal sealed class UH1H_RmpRadio
{
    private sealed record Band(int MinKhz, int MaxKhz, int StepKhz);

    private static readonly Band VhfAmBand = new(116_000, 149_975, 25);
    private static readonly Band UhfBand = new(225_000, 399_950, 50);
    private static readonly Band FmBand = new(30_000, 75_950, 50);
    private static readonly Band NavBand = new(108_000, 126_950, 50);

    private const int CoarseKhz = 1_000;

    // One detent of the coarse ring on the ADF TUNE knob, out of its 65535 travel. The knob
    // takes relative steps (DCS-BIOS variable_step) and there is no frequency to aim for, so
    // this is a feel setting, not a derived value. 200 is about 1 kHz per detent on the low and
    // mid bands (the dial runs 130-330 raw per kHz there), enough to land on any whole kHz; the
    // high band's 50 kHz segments make it about 3 kHz there.
    private const int AdfTuneStep = 200;

    // Turned fast, the ring tunes five times further per detent: about 5 kHz, to cross the band
    // quickly, while a slow turn keeps the 1 kHz needed to land on a beacon. Fast is a detent
    // in the same direction within 80 ms of the last one. The panel reports each detent as a
    // press held for its "knob hold time" (30 ms by default in SimAppPro), so detents closer
    // than that merge into one and 80 ms stays well above it.
    private const int AdfFastTuneStep = 1_000;
    private const long AdfFastDetentMs = 80;

    private readonly Func<long> _nowMs;
    private long _lastAdfDetentMs = long.MinValue;
    private int _lastAdfDetentDirection;

    private const int AdfBandCount = 3;

    private readonly object _gate = new();
    private readonly UH1H_State _state;
    private readonly RadioPanelState _panel;

    private readonly Action<string, string> _send;
    private readonly Action<IReadOnlyList<(string Control, string Value)>, string[]> _sendPaced;
    private readonly Action<FlightDeckSignal, bool> _setSignal;

    private readonly Dictionary<UH1HRadio, int> _standbyKhz = new();

    // A UHF or VHF NAV swap whose knobs may still be turning: where it is heading (null once
    // cancelled) and when to stop waiting for the cockpit to say so. The longest swap takes two
    // seconds; the margin covers the report coming back.
    private readonly Dictionary<UH1HRadio, (int? Target, long Deadline)> _turning = new();
    private const long SwapSettleMs = 4_000;
    private const long CancelSettleMs = 500;

    private static readonly string[] UhfKnobs = ["UHF_10MHZ", "UHF_1MHZ", "UHF_50KHZ"];
    private static readonly string[] NavKnobs = ["VHFNAV_MHZ", "VHFNAV_KHZ"];

    // The UHF's standby channel while its mode dial is on PRESET, 1-20. Null follows the active one.
    private int? _standbyPreset;
    private const int UhfPresetCount = 20;

    private UH1HPanelMode _mode;

    // The band asked for and not yet reported back. Detents arrive faster than DCS answers, so
    // stepping from the reported band would send the same step twice and miss the last position.
    private int? _pendingAdfBand;

    /// <param name="send">
    /// Sends a DCS-BIOS command: the control id and its argument. The VHF AM and FM radios are
    /// set through their "Radio Frequencies" controls (<c>VHF_ARC134</c>, <c>VHF_ARC131</c>),
    /// which take an absolute frequency as text; the UHF through its knobs (INC / DEC).
    /// </param>
    /// <param name="setSignal">
    /// Lights the panel's key LEDs: which communication radio is selected, the ADF or the NAV.
    /// </param>
    /// <param name="sendPaced">
    /// Sends knob steps spaced out, replacing any not sent yet to the same radio's knobs, which
    /// are given alongside (see <see cref="PacedCommandQueue.Replace"/>).
    /// Defaults to sending them all at once through <paramref name="send"/>.
    /// </param>
    /// <param name="nowMs">A millisecond clock, to tell a fast turn of a ring from a slow one.</param>
    public UH1H_RmpRadio(
        UH1H_State state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<FlightDeckSignal, bool> setSignal,
        Action<IReadOnlyList<(string Control, string Value)>, string[]>? sendPaced = null,
        Func<long>? nowMs = null)
    {
        _nowMs = nowMs ?? (() => Environment.TickCount64);
        _state = state;
        _panel = panel;
        _send = send;
        _sendPaced = sendPaced ?? ((commands, _) => { foreach (var (c, v) in commands) send(c, v); });
        _setSignal = setSignal;
        _panel.KeyHandler = OnKey;
    }

    /// <summary>
    /// The radio selected on the intercom panel. The DCS-BIOS INT_MODE value is 0 PVT, 1 INT,
    /// then 2 VHF FM, 3 UHF and 4 VHF AM; 5 is not wired to a radio. PVT and INT select none.
    /// </summary>
    public static UH1HRadio RadioForIntMode(int intMode) => intMode switch
    {
        2 => UH1HRadio.Fm,
        3 => UH1HRadio.Uhf,
        4 => UH1HRadio.VhfAm,
        _ => UH1HRadio.None,
    };

    /// <summary>Recomputes the displays. Call after any cockpit value they depend on changes.</summary>
    public void Refresh()
    {
        lock (_gate) RefreshLocked();
    }

    private void RefreshLocked()
    {
        // Notice a swap arriving as it arrives: a later turn of the cockpit knob must not make
        // it look unfinished again.
        foreach (var turning in _turning.Keys.ToList()) StillTurning(turning, ActiveKhz(turning));

        if (_mode == UH1HPanelMode.Adf)
        {
            if (_pendingAdfBand == (int)_state.adfBand) _pendingAdfBand = null;

            LightKeys(UH1HRadio.None, adf: true);
            ShowAdfLocked();
            return;
        }

        var radio = ShownRadio;
        LightKeys(radio, adf: false);
        if (radio == UH1HRadio.None)
        {
            _panel.Show(null, null);
            return;
        }

        // In preset mode DCS-BIOS exports the channel number, not its frequency: both displays
        // show channels, and the panel picks the preset.
        if (radio == UH1HRadio.Uhf && UhfOnPreset)
        {
            _panel.Show(Channel(_state.UhfPreset), Channel(_standbyPreset ?? _state.UhfPreset));
            return;
        }

        var activeKhz = ActiveKhz(radio);

        // A radio that is off, or one the cockpit shows no frequency for, blanks the panel.
        if (activeKhz is null)
        {
            _panel.Show(null, null);
            return;
        }

        var active = Display(radio, activeKhz);
        var standby = Display(radio, StandbyKhz(radio, activeKhz));

        _panel.Show(active, standby);
    }

    /// <summary>
    /// Coarse ring: the ADF tuning knob, clockwise raising the frequency. Fine ring: the band
    /// switch, one position per detent and stopping at the first and last. The other keys have no
    /// meaning for the ADF, which has no standby.
    /// </summary>
    /// <remarks>
    /// The signs look backwards but are right: ADF_TUNE hands its value straight to the cockpit
    /// knob, and on the UH-1H a positive step lowers the frequency (checked in the simulator).
    /// </remarks>
    private void OnAdfKey(RadioPanelKey key)
    {
        switch (key)
        {
            case RadioPanelKey.CoarseUp:
                _send("ADF_TUNE", $"-{AdfStep(+1)}");
                break;
            case RadioPanelKey.CoarseDown:
                _send("ADF_TUNE", $"+{AdfStep(-1)}");
                break;
            case RadioPanelKey.FineUp:
                StepAdfBand(+1);
                break;
            case RadioPanelKey.FineDown:
                StepAdfBand(-1);
                break;
        }
    }

    /// <summary>The ADF_TUNE step for a detent of the coarse ring: larger when the ring turns fast.</summary>
    private int AdfStep(int direction)
    {
        var now = _nowMs();
        var fast = direction == _lastAdfDetentDirection
            && _lastAdfDetentMs != long.MinValue
            && now - _lastAdfDetentMs < AdfFastDetentMs;

        _lastAdfDetentMs = now;
        _lastAdfDetentDirection = direction;
        return fast ? AdfFastTuneStep : AdfTuneStep;
    }

    private void StepAdfBand(int delta)
    {
        var current = _pendingAdfBand ?? (int)_state.adfBand;
        var next = Math.Clamp(current + delta, 0, AdfBandCount - 1);
        if (next == current) return;

        _pendingAdfBand = next;
        _send("ADF_BAND", next.ToString(CultureInfo.InvariantCulture));
    }

    /// <summary>
    /// The keys follow the selector's order: VHF1 is the FM (position 1), VHF2 the UHF and VHF3
    /// the VHF AM (position 3). The key of the radio the
    /// selector points at is lit, even when that radio is off: it is the selection that shows.
    /// </summary>
    private void LightKeys(UH1HRadio radio, bool adf)
    {
        _setSignal(FlightDeckSignal.RadioSlot1, radio == UH1HRadio.Fm);
        _setSignal(FlightDeckSignal.RadioSlot2, radio == UH1HRadio.Uhf);
        _setSignal(FlightDeckSignal.RadioSlot3, radio == UH1HRadio.VhfAm);
        _setSignal(FlightDeckSignal.RadioAdf, adf);
        _setSignal(FlightDeckSignal.RadioNav, radio == UH1HRadio.Nav);
    }

    /// <summary>The radio the rings and SWAP act on: the VHF NAV in NAV mode, else the selector's.</summary>
    private UH1HRadio ShownRadio => _mode == UH1HPanelMode.Nav ? UH1HRadio.Nav : RadioForIntMode(_state.IntMode);

    private void SetMode(UH1HPanelMode mode)
    {
        _mode = mode;
        _pendingAdfBand = null;
        RefreshLocked();
    }

    /// <summary>
    /// The ADF frequency in kHz on the left and the mode on the right (ADF, ANT or LOOP). The ADF
    /// dial can only be read, so there is no standby. An ADF that is off blanks the panel.
    /// </summary>
    private void ShowAdfLocked()
    {
        if (_state.adfMode == ADFMode.OFF)
        {
            _panel.Show(null, null);
            return;
        }

        var mode = _state.adfMode switch
        {
            ADFMode.ADF => "ADF",
            ADFMode.ANT => "ANT",
            _ => "LOOP",
        };

        _panel.Show(((int)_state.AdfFrequency).ToString(CultureInfo.InvariantCulture), mode);
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            switch (key)
            {
                case RadioPanelKey.ShowAdf:
                    SetMode(_mode == UH1HPanelMode.Adf ? UH1HPanelMode.Comm : UH1HPanelMode.Adf);
                    return;
                case RadioPanelKey.ShowNav:
                    SetMode(_mode == UH1HPanelMode.Nav ? UH1HPanelMode.Comm : UH1HPanelMode.Nav);
                    return;
                case RadioPanelKey.ShowComm:
                    SetMode(UH1HPanelMode.Comm);
                    return;
            }

            if (_mode == UH1HPanelMode.Adf)
            {
                OnAdfKey(key);
                return;
            }

            var radio = ShownRadio;
            if (radio == UH1HRadio.None) return;

            if (radio == UH1HRadio.Uhf && UhfOnPreset)
            {
                OnPresetKey(key);
                RefreshLocked();
                return;
            }

            var band = BandOf(radio);
            var activeKhz = ActiveKhz(radio);

            switch (key)
            {
                case RadioPanelKey.Swap:
                    Swap(radio, band, activeKhz);
                    break;
                case RadioPanelKey.Sync:
                    if (activeKhz is int khz) _standbyKhz[radio] = Snap(band, khz);
                    break;
                case RadioPanelKey.CoarseUp:
                    Tune(radio, band, activeKhz, +CoarseKhz);
                    break;
                case RadioPanelKey.CoarseDown:
                    Tune(radio, band, activeKhz, -CoarseKhz);
                    break;
                case RadioPanelKey.FineUp:
                    Tune(radio, band, activeKhz, +band.StepKhz);
                    break;
                case RadioPanelKey.FineDown:
                    Tune(radio, band, activeKhz, -band.StepKhz);
                    break;
            }

            RefreshLocked();
        }
    }

    private bool UhfOnPreset => _state.UhfFunction != UHFFunctionDial.OFF && _state.UhfMode == UHFModeDial.PRESET;

    private static string Channel(int channel) => $"CH {channel,3}";

    /// <summary>
    /// The UHF on PRESET: either ring steps the standby channel by one, stopping at 1 and 20.
    /// SWAP turns the preset selector to it, in one command (UHF_PRESET takes the position, checked
    /// in the simulator), and keeps the channel it was on as the new standby. Knob push copies
    /// the active channel into the standby.
    /// </summary>
    private void OnPresetKey(RadioPanelKey key)
    {
        var active = _state.UhfPreset;
        var standby = _standbyPreset ?? active;

        switch (key)
        {
            case RadioPanelKey.CoarseUp:
            case RadioPanelKey.FineUp:
                _standbyPreset = Math.Min(standby + 1, UhfPresetCount);
                break;
            case RadioPanelKey.CoarseDown:
            case RadioPanelKey.FineDown:
                _standbyPreset = Math.Max(standby - 1, 1);
                break;
            case RadioPanelKey.Sync:
                _standbyPreset = null;
                break;
            case RadioPanelKey.Swap:
                if (standby == active) return;
                _standbyPreset = active;
                _send("UHF_PRESET", (standby - 1).ToString(CultureInfo.InvariantCulture));
                break;
        }
    }

    private bool StillTurning(UH1HRadio radio, int? activeKhz)
    {
        if (!_turning.TryGetValue(radio, out var turning)) return false;

        var arrived = turning.Target is int target && target == activeKhz;
        if (!arrived && _nowMs() < turning.Deadline) return true;

        _turning.Remove(radio);
        return false;
    }

    /// <summary>
    /// Sets the radio to the standby and keeps what it was on as the new standby. Does nothing
    /// when the radio is off: its frequency is unknown, and there is nothing to keep as the
    /// standby.
    /// </summary>
    /// <remarks>
    /// While the knobs of an earlier swap are still turning, the frequency the cockpit reports
    /// is one they have already left, so steps cannot be counted from it: SWAP waits. Except
    /// when the standby is that very frequency (knob push, then SWAP): the steps left are
    /// dropped and the radio stays about where it is.
    /// </remarks>
    private void Swap(UH1HRadio radio, Band band, int? activeKhz)
    {
        if (activeKhz is not int active) return;

        var target = StandbyKhz(radio, activeKhz) ?? active;

        if (StillTurning(radio, active))
        {
            if (target != active) return;

            _sendPaced([], radio == UH1HRadio.Uhf ? UhfKnobs : NavKnobs);
            _turning[radio] = (null, _nowMs() + CancelSettleMs);
            return;
        }

        _standbyKhz[radio] = Snap(band, active);
        if (target == active) return;

        if (radio is UH1HRadio.Uhf or UH1HRadio.Nav)
        {
            _turning[radio] = (target, _nowMs() + SwapSettleMs);
            if (radio == UH1HRadio.Uhf) StepUhfDials(active, target);
            else StepNavDials(active, target);
            return;
        }

        _send(ControlOf(radio), Format(radio, target));
    }

    /// <summary>
    /// Tunes the VHF NAV by turning its two knobs: DCS-BIOS has no frequency control for it. The
    /// MHz knob (107-126) and the 50 kHz knob (00-95) each go round without a stop or a carry,
    /// like the UHF's, and drop steps sent faster than about 150 ms (checked in the simulator).
    /// </summary>
    private void StepNavDials(int activeKhz, int targetKhz)
    {
        var steps = new List<(string Control, string Value)>();
        AddSteps(steps, "VHFNAV_MHZ", targetKhz / 1_000 - activeKhz / 1_000, 20);
        AddSteps(steps, "VHFNAV_KHZ", (targetKhz % 1_000 - activeKhz % 1_000) / NavBand.StepKhz, 20);
        _sendPaced(steps, NavKnobs);
    }

    /// <summary>
    /// Adds the steps that turn a knob of <paramref name="positions"/> detents, which goes round
    /// without a stop, by <paramref name="detents"/>: the shorter way round.
    /// </summary>
    private static void AddSteps(List<(string Control, string Value)> steps, string control, int detents, int positions)
    {
        detents = ((detents % positions) + positions) % positions;
        if (detents > positions / 2) detents -= positions;

        var command = detents > 0 ? "INC" : "DEC";
        for (var i = 0; i < Math.Abs(detents); i++) steps.Add((control, command));
    }

    /// <summary>
    /// Tunes the UHF by turning its three frequency knobs, one detent per command. The
    /// "Radio Frequencies" control (<c>UHF_ARC51</c>) sets the radio's frequency without moving
    /// the knobs, and the ARC-51 goes back to what its knobs say, so the cockpit never changed.
    /// The knobs are the 10 MHz (20-39), the 1 MHz (0-9) and the 50 kHz (00-95) selectors, each
    /// going round without a stop and without carrying into the next one (checked in the
    /// simulator), so each takes the shorter way round. The three turn together, each one's
    /// steps spaced out: a knob given a step before it has finished the last one drops it.
    /// </summary>
    private void StepUhfDials(int activeKhz, int targetKhz)
    {
        var steps = new List<(string Control, string Value)>();
        AddSteps(steps, "UHF_10MHZ", targetKhz / 10_000 - activeKhz / 10_000, 20);
        AddSteps(steps, "UHF_1MHZ", targetKhz / 1_000 % 10 - activeKhz / 1_000 % 10, 10);
        AddSteps(steps, "UHF_50KHZ", (targetKhz % 1_000 - activeKhz % 1_000) / UhfBand.StepKhz, 20);
        _sendPaced(steps, UhfKnobs);
    }

    private static string ControlOf(UH1HRadio radio) => radio switch
    {
        UH1HRadio.Fm => "VHF_ARC131",
        _ => "VHF_ARC134",
    };

    private void Tune(UH1HRadio radio, Band band, int? activeKhz, int deltaKhz)
    {
        var current = StandbyKhz(radio, activeKhz) ?? band.MinKhz;
        _standbyKhz[radio] = Snap(band, current + deltaKhz);
    }

    /// <summary>The standby the user tuned, or the radio's own frequency until they do.</summary>
    private int? StandbyKhz(UH1HRadio radio, int? activeKhz)
    {
        if (_standbyKhz.TryGetValue(radio, out var khz)) return khz;
        return activeKhz is int a ? Snap(BandOf(radio), a) : null;
    }

    private int? ActiveKhz(UH1HRadio radio) => radio switch
    {
        UH1HRadio.VhfAm when _state.VhfPwr => ParseMhz(_state.VhfFreq),
        UH1HRadio.Uhf when _state.UhfFunction != UHFFunctionDial.OFF && _state.UhfMode != UHFModeDial.PRESET => ParseMhz(_state.UhfFreq),
        UH1HRadio.Fm when _state.FmMode != VhfFmMode.OFF => ParseMhz(_state.FmFreq),
        UH1HRadio.Nav when _state.NavPwr => ParseMhz(_state.NavFreq),
        _ => null,
    };

    private static Band BandOf(UH1HRadio radio) => radio switch
    {
        UH1HRadio.Uhf => UhfBand,
        UH1HRadio.Fm => FmBand,
        UH1HRadio.Nav => NavBand,
        _ => VhfAmBand,
    };

    private static int Snap(Band band, int khz)
    {
        var clamped = Math.Clamp(khz, band.MinKhz, band.MaxKhz);
        var steps = (int)Math.Round((clamped - band.MinKhz) / (double)band.StepKhz);
        return Math.Min(band.MinKhz + steps * band.StepKhz, band.MaxKhz);
    }

    /// <summary>"123.450" to 123450, or null when the text is not a frequency (DCS shows dashes while off).</summary>
    private static int? ParseMhz(string? text)
    {
        if (string.IsNullOrWhiteSpace(text)) return null;
        return double.TryParse(text.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var mhz) && mhz > 0
            ? (int)Math.Round(mhz * 1000)
            : null;
    }

    /// <summary>
    /// The text the radio's DCS-BIOS control takes. The FM radio's display has two decimals
    /// (51.75), the others three.
    /// </summary>
    private static string Format(UH1HRadio radio, int khz) => radio == UH1HRadio.Fm
        ? $"{khz / 1000}.{khz % 1000 / 10:00}"
        : Format(khz)!;

    /// <summary>
    /// The text on the panel. The UHF and the VHF NAV tune in 50 kHz steps and their windows show
    /// two decimals (251.05), so the panel does too; the others show three.
    /// </summary>
    private static string Display(UH1HRadio radio, int? khz) => radio is UH1HRadio.Uhf or UH1HRadio.Nav && khz is int k
        ? $"{k / 1000}.{k % 1000 / 10:00}"
        : Format(khz);

    /// <summary>123450 to "123.450": the decimal point rides on the digit before it.</summary>
    private static string Format(int? khz) =>
        khz is int k ? $"{k / 1000}.{k % 1000:000}" : string.Empty;
}
