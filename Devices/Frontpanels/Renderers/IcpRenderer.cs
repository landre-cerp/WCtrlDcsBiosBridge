using System.Linq;
using WwDevicesDotNet.Winctrl.Icp;
using WCtrlDcsBiosBridge.Aircrafts;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels.Renderers;

/// <summary>
/// Renders the data entry display to ICP panels. The screen stays blank for an aircraft that
/// has none.
/// </summary>
internal class IcpRenderer : FrontpanelRenderer
{
    private static readonly string[] BlankFrame =
        Enumerable.Repeat(string.Empty, 2 * DataEntryDisplayState.LineCount).ToArray();

    private readonly IcpState _state = new();

    private string[]? _lastSent;

    // Set before a frame is sent: a write that fails can still have reached the panel in part.
    private bool _mayShowAFrame;

    public IcpRenderer(IFrontpanelAdapter adapter, bool manageLighting)
        : base(adapter, manageLighting)
    {
    }

    /// <summary>
    /// The hub only resets the panel when it manages the lighting. Without that, the last page
    /// would stay on the screen after the mission.
    /// </summary>
    public override void BlankPanel()
    {
        if (!_mayShowAFrame) return;

        BlankDisplay(new IcpState());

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
        var ded = model.DataEntryDisplay;

        ApplyBrightness(model, fallbackPanelBacklight: ded?.KeyBrightness ?? 127, lcdBacklight: ded?.Brightness);

        var frame = ded == null ? BlankFrame : ded.Lines.Concat(ded.Formats).ToArray();
        if (_lastSent != null && frame.SequenceEqual(_lastSent)) return;

        Send(frame);
    }

    private void Send(string[] frame)
    {
        for (var i = 0; i < DataEntryDisplayState.LineCount; i++)
        {
            _state.Lines[i] = frame[i];
            _state.Formats[i] = frame[DataEntryDisplayState.LineCount + i];
        }

        _mayShowAFrame = true;
        SendDisplay(_state);
        _lastSent = frame;
    }

    public override void RenderLeds(FlightDeckState model)
    {
        // Nothing to light on this one.
    }
}
