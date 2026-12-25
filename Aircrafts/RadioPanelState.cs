namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// What a radio panel can ask of the aircraft, whatever the panel looks like. A renderer maps
/// its device's buttons and rings onto these.
/// </summary>
internal enum RadioPanelKey
{
    /// <summary>Exchange the active and standby displays.</summary>
    Swap,

    /// <summary>Standby frequency up by one MHz.</summary>
    CoarseUp,

    /// <summary>Standby frequency down by one MHz.</summary>
    CoarseDown,

    /// <summary>Standby frequency up by one channel step.</summary>
    FineUp,

    /// <summary>Standby frequency down by one channel step.</summary>
    FineDown,

    /// <summary>Copy the active frequency into the standby.</summary>
    Sync,

    /// <summary>Toggle the ADF in place of the communication radio.</summary>
    ShowAdf,

    /// <summary>Toggle the navigation radio in place of the communication radio.</summary>
    ShowNav,

    /// <summary>Show the ILS receiver in place of the communication radio.</summary>
    ShowIls,

    /// <summary>Switch the radio shown between AM and FM.</summary>
    ToggleAm,

    /// <summary>
    /// The panel's first communication key (VHF1 on the RMP32). An aircraft with a radio selector
    /// goes back to the radio it points at, whichever of the three keys is pressed; one without
    /// shows the radio that key stands for.
    /// </summary>
    ShowComm1,

    /// <summary>The second communication key (VHF2).</summary>
    ShowComm2,

    /// <summary>The third communication key (VHF3).</summary>
    ShowComm3,

    /// <summary>The fourth communication key (HF1).</summary>
    ShowComm4,

    /// <summary>The fifth communication key (HF2).</summary>
    ShowComm5,
}

/// <summary>
/// The two frequencies a radio panel shows — active and standby — and the way its keys reach
/// the aircraft. An aircraft listener writes the text and installs the key handler; the panel's
/// renderer reads the text and forwards the keys. Both run on different threads.
/// </summary>
internal sealed class RadioPanelState
{
    private readonly object _gate = new();
    private string _active = string.Empty;
    private string _standby = string.Empty;
    private byte? _brightness;

    /// <summary>Receives the panel's keys. Set once by the listener when it starts.</summary>
    public Action<RadioPanelKey>? KeyHandler { get; set; }

    public string Active
    {
        get { lock (_gate) return _active; }
    }

    public string Standby
    {
        get { lock (_gate) return _standby; }
    }

    /// <summary>
    /// Brightness of the displays, 0-255. Null when the aircraft does not drive it: the panel
    /// then keeps the brightness its renderer gives it.
    /// </summary>
    public byte? Brightness
    {
        get { lock (_gate) return _brightness; }
        set { lock (_gate) _brightness = value; }
    }

    /// <summary>Sets both displays. Empty blanks one.</summary>
    public void Show(string? active, string? standby)
    {
        lock (_gate)
        {
            _active = active ?? string.Empty;
            _standby = standby ?? string.Empty;
        }
    }

    /// <summary>Forwards a key from the panel to the aircraft.</summary>
    public void Press(RadioPanelKey key) => KeyHandler?.Invoke(key);
}
