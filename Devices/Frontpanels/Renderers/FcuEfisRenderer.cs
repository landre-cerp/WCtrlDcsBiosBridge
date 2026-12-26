using System.Collections.Generic;
using WwDevicesDotNet.Winctrl.FcuAndEfis;
using WCtrlDcsBiosBridge.Aircrafts;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;

/// <summary>
/// Renders the flight deck state to FCU/EFIS devices (Airbus style).
/// </summary>
internal class FcuEfisRenderer : FrontpanelRenderer
{
    private readonly FcuEfisState _state = new()
    {
        LeftBaroQnh = true,
        RightBaroQnh = true,
    };
    private readonly FcuEfisLeds _leds = new();

    public FcuEfisRenderer(IReadOnlyList<IFrontpanelAdapter> adapters, bool manageLighting)
        : base(adapters, manageLighting)
    {
    }

    private FlightDeckState? _model;

    public override void OnAttach(FlightDeckState model)
    {
        _model = model;
        foreach (var adapter in adapters)
        {
            if (adapter is FcuEfisAdapter panel) panel.ControlActivated += OnControl;
        }
    }

    public override void OnDetach()
    {
        foreach (var adapter in adapters)
        {
            if (adapter is FcuEfisAdapter panel) panel.ControlActivated -= OnControl;
        }
        _model = null;
    }

    // SPD/MACH is the only key used, and only for the display.
    internal void OnControl(string controlId)
    {
        if (controlId == nameof(Control.FcuSpdMach)) _model?.ToggleMach();
    }

    public override void RenderDisplay(FlightDeckState model)
    {
        ApplyBrightness(model);

        (_state.Speed, _state.SpeedIsMach) = model.SpeedWindow;
        _state.Heading = model.Heading;
        _state.Altitude = model.Altitude;
        var angle = model.FlightPathAngle;
        _state.VsIsFpa = angle is not null;
        _state.VerticalSpeed = angle ?? model.VerticalSpeed;
        _state.HeadingManaged = model.HeadingHold;
        _state.AltitudeManaged = model.AltitudeHold;
        _state.LeftBaroPressure = model.BaroPressure;
        _state.RightBaroPressure = model.BaroPressure;

        SendDisplay(_state);
    }

    public override void RenderLeds(FlightDeckState model)
    {
        // As on the PAP3, the Airbus legends have no semantic equivalent, so every lit LED here
        // comes from the aircraft's own panel defaults or from a user binding.
        var mask = BuildLeds(model, _leds, LedDeviceFamily.FcuEfis);
        if (LedsChanged(mask)) SendLeds(_leds);
    }
}
