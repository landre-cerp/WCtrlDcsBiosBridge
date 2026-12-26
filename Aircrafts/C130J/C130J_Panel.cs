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

    public void SetSpeed(uint knots) => Update(() => _speed = (int)knots);
    public void SetHeading(uint degrees) => Update(() => _heading = (int)degrees);
    public void SetAltitude(uint feet) => Update(() => _altitude = (int)feet);

    public void SetLiveExport(PanelData? selected, int? feetPerMinute) => Update(() =>
    {
        _selected = selected;
        flightDeck.VerticalSpeed = feetPerMinute;
        flightDeck.PltCourse = selected?.Course;
        flightDeck.BaroPressure = selected?.Baro;
    });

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
