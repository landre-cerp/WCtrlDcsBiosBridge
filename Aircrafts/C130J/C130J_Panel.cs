using WCtrlDcsBiosBridge.Services;

namespace WCtrlDcsBiosBridge.Aircrafts.C130J;

/// <summary>
/// Chooses what the autopilot panels show: the values selected on the PFD when the live export
/// sends them, the aircraft's own from DCS-BIOS otherwise.
/// </summary>
internal sealed class C130J_Panel(FlightDeckState flightDeck)
{
    // DCS-BIOS and the live export each write from their own thread.
    private readonly object _lock = new();

    private int? _speed, _heading, _altitude;
    private PanelData? _selected;

    // In hundredths of a second of game time, so that a paused game does not look like a lost export.
    private const ushort LiveExportTimeout = 300;
    private ushort _time, _receivedAt;
    private bool _live;

    public void SetSpeed(uint knots) => Update(() => _speed = (int)knots);
    public void SetHeading(uint degrees) => Update(() => _heading = (int)degrees);
    public void SetAltitude(uint feet) => Update(() => _altitude = (int)feet);

    public void SetLiveExport(PanelData? selected, int? feetPerMinute) => Update(() =>
    {
        _live = true;
        _receivedAt = _time;
        ShowLiveExport(selected, feetPerMinute);
    });

    /// <summary>The low word of the game time. Drops the live export once it has stopped.</summary>
    public void SetGameTime(uint hundredths) => Update(() =>
    {
        _time = (ushort)hundredths;
        if (!_live || (ushort)(_time - _receivedAt) <= LiveExportTimeout) return;
        _live = false;
        ShowLiveExport(null, null);
    });

    private void ShowLiveExport(PanelData? selected, int? feetPerMinute)
    {
        _selected = selected;
        flightDeck.VerticalSpeed = feetPerMinute;
        flightDeck.PltCourse = selected?.Course;
        flightDeck.BaroPressure = selected?.Baro;
    }

    private void Update(Action change)
    {
        lock (_lock)
        {
            change();

            var speed = _selected is null ? _speed : _selected.Speed;
            flightDeck.Speed = speed;
            flightDeck.Heading = _selected is null ? _heading : _selected.Heading;
            flightDeck.Altitude = _selected is null ? _altitude : _selected.Altitude;
            flightDeck.Mach = speed is int knots && _altitude is int feet
                ? Airspeed.ToMachHundredths(knots, feet)
                : null;
        }
    }
}
