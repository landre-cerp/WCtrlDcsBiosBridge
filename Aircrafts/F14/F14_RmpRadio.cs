using System.Globalization;

namespace WCtrlDcsBiosBridge.Aircrafts.F14;

internal enum F14Radio
{
    /// <summary>The pilot's ARC-159 (UHF 1).</summary>
    Uhf,

    /// <summary>The RIO's ARC-182 (V/UHF 2).</summary>
    Vuhf,
}

/// <summary>What the cockpit reports of the two radios, as DCS-BIOS exports it.</summary>
internal sealed class F14_RadioState
{
    /// <summary>UHF_FREQ: the frequency in use, whatever the mode.</summary>
    public string UhfFreq { get; set; } = "";

    /// <summary>
    /// PLT_UHF_DISP: the radio's own display. All eights while its brightness knob is at the
    /// maximum, which is the ARC-159's lamp test; the remote display does not follow it.
    /// </summary>
    public string UhfOwnDisplay { get; set; } = "";

    /// <summary>PLT_UHF_REMOTE_DISP: the channel number while on PRESET.</summary>
    public string UhfDisplay { get; set; } = "";

    /// <summary>PLT_UHF1_FUNCTION: 0 OFF, 1 MAIN, 2 BOTH, 3 ADF.</summary>
    public int UhfFunction { get; set; }

    /// <summary>PLT_UHF1_FREQ_MODE: 0 PRESET, 1 MANUAL, 2 GUARD.</summary>
    public int UhfFreqMode { get; set; } = 1;

    /// <summary>PLT_UHF1_SQUELCH is on.</summary>
    public bool UhfSquelch { get; set; }

    /// <summary>PLT_UHF1_BRIGHTNESS, 0-255. Null until the cockpit reports it.</summary>
    public byte? UhfBrightness { get; set; }

    /// <summary>VUHF_FREQ: the frequency in use, whatever the mode.</summary>
    public string VuhfFreq { get; set; } = "";

    /// <summary>RIO_VUHF_DISP: the channel number while on PRESET.</summary>
    public string VuhfDisplay { get; set; } = "";

    /// <summary>RIO_VUHF_MODE: 0 OFF, 1 T/R, 2 T/R&amp;G, 3 DF, 4 TEST.</summary>
    public int VuhfMode { get; set; }

    /// <summary>RIO_VUHF_FREQ_MODE: 0 243, 1 MAN, 2 G, 3 PRESET, 4 READ, 5 LOAD.</summary>
    public int VuhfFreqMode { get; set; } = 1;

    /// <summary>RIO_VUHF_FM_AM is on AM (1); 0 is FM.</summary>
    public bool VuhfAm { get; set; }

    /// <summary>RIO_VUHF_SQUELCH is on.</summary>
    public bool VuhfSquelch { get; set; }

    /// <summary>RIO_VUHF_BRIGHTNESS, 0-255. Null until the cockpit reports it.</summary>
    public byte? VuhfBrightness { get; set; }
}

/// <summary>
/// Drives a two-display radio panel (the RMP32) on the F-14B and F-14B(U). No cockpit switch
/// says which radio is being worked on, so the panel's keys do: VHF1 shows the pilot's ARC-159
/// and VHF2 the RIO's ARC-182. The rings tune a standby local to the bridge, and SWAP exchanges
/// it with the radio's frequency. The displays follow the brightness knob of the radio shown, and
/// SEL its squelch switch. AM is lit while the ARC-182 shown has its AM/FM switch on AM.
/// </summary>
/// <remarks>
/// DCS-BIOS sets both radios to an absolute frequency (<c>UHF_FREQ</c>, <c>VUHF_FREQ</c>). The
/// cockpit display follows, the frequency holds, and a cockpit knob then carries on from it
/// (checked in the simulator). That only makes sense in manual mode, so there is no standby in the
/// others: guard shows its frequency alone, and PRESET its channel, which both rings then change.
/// The preset selectors take relative steps only. Their exported position says nothing of the
/// channel: it goes round while the channel stops at 1, so the channel is read off the display.
/// </remarks>
internal sealed class F14_RmpRadio
{
    private static readonly RadioBand UhfBand = new(25, (225_000, 399_975));

    // The ARC-182 refuses a frequency outside these ranges, and its knobs jump from 87.975 to
    // 108.000 (checked in the simulator).
    private static readonly RadioBand VuhfBand = new(25, (30_000, 87_975), (108_000, 173_975), (225_000, 399_975));

    private const int CoarseKhz = 1_000;

    /// <summary>What a radio's display reads during its lamp test.</summary>
    private const string LampTest = "888.888";

    private readonly object _gate = new();
    private readonly F14_RadioState _state;
    private readonly RadioPanelState _panel;
    private readonly Action<string, string> _send;
    private readonly Action<FlightDeckSignal, bool> _setSignal;
    private readonly StandbyFrequencies<F14Radio> _standby = new(BandOf);

    private F14Radio _shown = F14Radio.Uhf;

    /// <param name="send">Sends a DCS-BIOS command: the control id and its argument.</param>
    /// <param name="setSignal">Lights the panel's key LEDs: which radio is shown.</param>
    public F14_RmpRadio(
        F14_RadioState state,
        RadioPanelState panel,
        Action<string, string> send,
        Action<FlightDeckSignal, bool> setSignal)
    {
        _state = state;
        _panel = panel;
        _send = send;
        _setSignal = setSignal;
        _panel.KeyHandler = OnKey;
    }

    /// <summary>Recomputes the displays. Call after any cockpit value they depend on changes.</summary>
    public void Refresh()
    {
        lock (_gate) RefreshLocked();
    }

    private void RefreshLocked()
    {
        // The key of the radio shown stays lit when that radio is off: it is the selection.
        _setSignal(FlightDeckSignal.RadioSlot1, _shown == F14Radio.Uhf);
        _setSignal(FlightDeckSignal.RadioSlot2, _shown == F14Radio.Vuhf);

        _setSignal(
            FlightDeckSignal.RadioSquelch,
            !IsOff && (_shown == F14Radio.Uhf ? _state.UhfSquelch : _state.VuhfSquelch));

        // Only the ARC-182 has an AM/FM switch.
        _setSignal(FlightDeckSignal.RadioAm, !IsOff && _shown == F14Radio.Vuhf && _state.VuhfAm);

        _panel.Brightness = _shown == F14Radio.Uhf ? _state.UhfBrightness : _state.VuhfBrightness;

        if (IsOff)
        {
            _panel.Show(null, null);
            return;
        }

        if (OnLampTest)
        {
            _panel.Show(LampTest, LampTest);
            return;
        }

        if (OnPreset)
        {
            var text = _shown == F14Radio.Uhf ? _state.UhfDisplay : _state.VuhfDisplay;
            var known = int.TryParse(text.Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out var channel);
            _panel.Show(known ? RadioText.Channel(channel) : null, null);
            return;
        }

        var active = ActiveKhz;
        _panel.Show(Text(active), OnManual ? Text(_standby.Get(_shown, active)) : null);
    }

    private void OnKey(RadioPanelKey key)
    {
        lock (_gate)
        {
            switch (key)
            {
                case RadioPanelKey.ShowComm1:
                    _shown = F14Radio.Uhf;
                    break;
                case RadioPanelKey.ShowComm2:
                    _shown = F14Radio.Vuhf;
                    break;
                default:
                    // Outside manual the standby is not on display, so nothing may change it unseen.
                    if (IsOff || OnLampTest) return;
                    if (OnPreset) OnPresetKey(key);
                    else if (OnManual) OnTuningKey(key);
                    break;
            }

            RefreshLocked();
        }
    }

    private void OnPresetKey(RadioPanelKey key)
    {
        var step = key switch
        {
            RadioPanelKey.CoarseUp or RadioPanelKey.FineUp => "INC",
            RadioPanelKey.CoarseDown or RadioPanelKey.FineDown => "DEC",
            _ => null,
        };

        if (step != null) _send(_shown == F14Radio.Uhf ? "PLT_UHF1_PRESETS" : "RIO_VUHF_PRESETS", step);
    }

    private void OnTuningKey(RadioPanelKey key)
    {
        var active = ActiveKhz;

        switch (key)
        {
            case RadioPanelKey.Swap:
                Swap(active);
                break;
            case RadioPanelKey.Sync:
                if (active is int khz) _standby.Set(_shown, khz);
                break;
            case RadioPanelKey.CoarseUp:
                _standby.Tune(_shown, active, +CoarseKhz);
                break;
            case RadioPanelKey.CoarseDown:
                _standby.Tune(_shown, active, -CoarseKhz);
                break;
            case RadioPanelKey.FineUp:
                _standby.Tune(_shown, active, +BandOf(_shown).StepKhz);
                break;
            case RadioPanelKey.FineDown:
                _standby.Tune(_shown, active, -BandOf(_shown).StepKhz);
                break;
        }
    }

    private void Swap(int? activeKhz)
    {
        if (activeKhz is not int active) return;

        var target = _standby.Get(_shown, active) ?? active;
        if (target == active) return;

        _standby.Set(_shown, active);
        _send(_shown == F14Radio.Uhf ? "UHF_FREQ" : "VUHF_FREQ", RadioText.ThreeDecimals(target));
    }

    private bool IsOff => _shown == F14Radio.Uhf ? _state.UhfFunction == 0 : _state.VuhfMode == 0;

    private bool OnLampTest => (_shown == F14Radio.Uhf ? _state.UhfOwnDisplay : _state.VuhfDisplay).Trim() == LampTest;

    private bool OnPreset => _shown == F14Radio.Uhf ? _state.UhfFreqMode == 0 : _state.VuhfFreqMode == 3;

    private bool OnManual => _shown == F14Radio.Uhf ? _state.UhfFreqMode == 1 : _state.VuhfFreqMode == 1;

    private int? ActiveKhz => RadioText.ParseMhz(_shown == F14Radio.Uhf ? _state.UhfFreq : _state.VuhfFreq);

    private static RadioBand BandOf(F14Radio radio) => radio == F14Radio.Uhf ? UhfBand : VuhfBand;

    private static string? Text(int? khz) => khz is int k ? RadioText.ThreeDecimals(k) : null;
}
