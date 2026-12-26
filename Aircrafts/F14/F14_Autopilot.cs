using WCtrlDcsBiosBridge.Devices.Frontpanels;

namespace WCtrlDcsBiosBridge.Aircrafts.F14;

/// <summary>
/// Shows the F-14's autopilot. The ALT switch lights its LED on its own. Ground track waits for the
/// nosewheel steering button after its switch is set, and the A/P REF light stays on until then.
/// </summary>
internal sealed class F14_Autopilot(FlightDeckState flightDeck)
{
    private const uint GroundTrack = 0, HeadingOff = 1, Heading = 2;

    private bool _engaged;
    private bool _altitude;
    private bool _waiting;
    private uint _heading = HeadingOff;

    public void SetEngage(uint position) { _engaged = position != 0; Update(); }

    public void SetAltitude(uint position) { _altitude = position != 0; Update(); }

    public void SetHeading(uint position) { _heading = position; Update(); }

    public void SetReferenceLight(uint lit) { _waiting = lit != 0; Update(); }

    private void Update()
    {
        var heading = _engaged && _heading == Heading;

        flightDeck.AltitudeHold = _altitude;
        flightDeck.HeadingHold = heading;

        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "CmdA", _engaged);
        flightDeck.SetDefaultLed(LedDeviceFamily.FcuEfis, "Ap1", _engaged);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "AltHold", _altitude);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "HdgSel", heading);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "Lnav", _engaged && _heading == GroundTrack && !_waiting);
    }
}
