using System;
using System.Collections.Generic;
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

    // Set before a frame is sent: a write that fails can still have reached some of the panels.
    private bool _mayShowAFrame;

    public IcpRenderer(IReadOnlyList<IFrontpanelAdapter> adapters, bool manageLighting)
        : base(adapters, manageLighting)
    {
    }

    /// <summary>
    /// The hub only resets the panels when it manages the lighting. Without that, the last page
    /// would stay on the screen after the mission.
    /// </summary>
    public override void OnDetach()
    {
        if (!_mayShowAFrame) return;

        var blank = new IcpState();
        foreach (var adapter in adapters)
        {
            if (!adapter.IsConnected) continue;

            try
            {
                adapter.UpdateDisplay(blank);
            }
            catch (Exception ex)
            {
                App.Logger.Warn(ex, $"Failed to blank {adapter.DisplayName}");
            }
        }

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
