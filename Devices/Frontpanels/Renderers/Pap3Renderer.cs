using System.Collections.Generic;
using WwDevicesDotNet.Winctrl.Pap3;
using WCtrlDcsBiosBridge.Aircrafts;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;

/// <summary>
/// Renders the flight deck state to PAP3 devices (Boeing 737 style).
/// </summary>
internal class Pap3Renderer : FrontpanelRenderer
{
    private readonly Pap3State _state = new();

    private readonly Pap3Leds _leds = new();

    public Pap3Renderer(IReadOnlyList<IFrontpanelAdapter> adapters, bool manageLighting)
        : base(adapters, manageLighting)
    {
    }

    private (int? Speed, int? Heading, int? Altitude, int? VerticalSpeed, int? PltCourse, int? CplCourse)? _lastSent;

    public override void Invalidate()
    {
        base.Invalidate();
        _lastSent = null;
    }

    public override void RenderDisplay(FlightDeckState model)
    {
        ApplyBrightness(model);

        // A frame is four HID writes, so only one that differs from the last is sent.
        var frame = (model.Speed, model.Heading, model.Altitude, model.VerticalSpeed, model.PltCourse, model.CplCourse);
        if (_lastSent == frame) return;

        _state.Speed = frame.Speed;
        _state.Heading = frame.Heading;
        _state.Altitude = frame.Altitude;
        _state.VerticalSpeed = frame.VerticalSpeed;
        _state.PltCourseValue = frame.PltCourse;
        _state.CplCourseValue = frame.CplCourse;

        SendDisplay(_state);
        _lastSent = frame;
    }

    public override void RenderLeds(FlightDeckState model)
    {
        // The Boeing autopilot legends have no semantic equivalent, so every lit LED here comes
        // from the aircraft's own panel defaults or from a user binding.
        var mask = BuildLeds(model, _leds, LedDeviceFamily.Pap3);
        if (LedsChanged(mask)) SendLeds(_leds);
    }
}
