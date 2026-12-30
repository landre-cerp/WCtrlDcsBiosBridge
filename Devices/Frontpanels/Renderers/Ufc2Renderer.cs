using System.Collections.Generic;
using WwDevicesDotNet.Winctrl.Ufc2;
using WCtrlDcsBiosBridge.Aircrafts;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;

/// <summary>
/// Renders the up front controller to UFC 2 panels. The displays stay blank for an aircraft
/// that has none.
/// </summary>
internal class Ufc2Renderer : FrontpanelRenderer
{
    private static readonly UpFrontControllerState Blank = new();

    private string? _lastSent;

    // Set before a frame is sent: a write that fails can still have reached some of the panels.
    private bool _mayShowAFrame;

    public Ufc2Renderer(IReadOnlyList<IFrontpanelAdapter> adapters, bool manageLighting)
        : base(adapters, manageLighting)
    {
    }

    /// <summary>
    /// The hub only resets the panels when it manages the lighting. Without that, the last
    /// frame would stay on the displays after the mission.
    /// </summary>
    public override void OnDetach()
    {
        if (!_mayShowAFrame) return;

        BlankDisplays(new Ufc2State());
        _mayShowAFrame = false;
        _lastSent = null;
    }

    public override void Invalidate()
    {
        base.Invalidate();
        _lastSent = null;
    }

    public override void RenderDisplay(FlightDeckState model)
    {
        var ufc = model.UpFrontController ?? Blank;

        ApplyBrightness(model, fallbackPanelBacklight: ufc.KeyBrightness ?? 127, lcdBacklight: ufc.Brightness);

        var state = new Ufc2State
        {
            ScratchpadString1 = ufc.ScratchpadString1,
            ScratchpadString2 = ufc.ScratchpadString2,
            ScratchpadNumber = ufc.ScratchpadNumber,
            Option1 = ufc.Options[0],
            Option2 = ufc.Options[1],
            Option3 = ufc.Options[2],
            Option4 = ufc.Options[3],
            Option5 = ufc.Options[4],
            Option1Cued = ufc.Cues[0],
            Option2Cued = ufc.Cues[1],
            Option3Cued = ufc.Cues[2],
            Option4Cued = ufc.Cues[3],
            Option5Cued = ufc.Cues[4],
            Comm1 = ufc.Comm1,
            Comm2 = ufc.Comm2,
        };

        var frame = Describe(state);
        if (frame == _lastSent) return;

        _mayShowAFrame = true;
        SendDisplay(state);
        _lastSent = frame;
    }

    private static string Describe(Ufc2State s) => string.Join('\n',
        s.ScratchpadString1, s.ScratchpadString2, s.ScratchpadNumber,
        s.Option1, s.Option2, s.Option3, s.Option4, s.Option5,
        s.Option1Cued, s.Option2Cued, s.Option3Cued, s.Option4Cued, s.Option5Cued,
        s.Comm1, s.Comm2);

    public override void RenderLeds(FlightDeckState model)
    {
        // Nothing to light on this one.
    }
}
