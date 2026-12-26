using WCtrlDcsBiosBridge.Devices.Frontpanels;

namespace WCtrlDcsBiosBridge.Aircrafts;

/// <summary>
/// Shows the F-16C's autopilot switches. The ROLL switch keeps its position when the autopilot is
/// off, so its modes only count while the PITCH switch is away from A/P OFF.
/// </summary>
internal sealed class F16C_Autopilot(FlightDeckState flightDeck)
{
    private const uint PitchOff = 1, PitchAltitudeHold = 2;
    private const uint RollSteeringSelect = 0, RollHeadingSelect = 2;

    private uint _pitch = PitchOff;
    private uint _roll = 1;

    public void SetPitch(uint position)
    {
        _pitch = position;
        Update();
    }

    public void SetRoll(uint position)
    {
        _roll = position;
        Update();
    }

    private void Update()
    {
        var engaged = _pitch != PitchOff;
        var headingSelect = engaged && _roll == RollHeadingSelect;

        flightDeck.AltitudeHold = _pitch == PitchAltitudeHold;
        flightDeck.HeadingHold = headingSelect;

        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "CmdA", engaged);
        flightDeck.SetDefaultLed(LedDeviceFamily.FcuEfis, "Ap1", engaged);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "AltHold", _pitch == PitchAltitudeHold);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "HdgSel", headingSelect);
        flightDeck.SetDefaultLed(LedDeviceFamily.Pap3, "Lnav", engaged && _roll == RollSteeringSelect);
    }
}
