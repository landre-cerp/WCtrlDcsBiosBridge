using System;
using WwDevicesDotNet;
using WwDevicesDotNet.Winctrl.FcuAndEfis;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels;

/// <summary>
/// Adapter for FCU/EFIS devices that implements the capability-based pattern.
/// </summary>
public class FcuEfisAdapter : IFrontpanelAdapter
{
    private readonly FcuEfisDevice _device;

    public string DisplayName { get; }
    public bool IsConnected => _device.IsConnected;

    public IFrontpanelCapabilities Capabilities => _device.Capabilities;

    public FcuEfisAdapter(FcuEfisDevice device, string displayName)
    {
        _device = device ?? throw new ArgumentNullException(nameof(device));
        DisplayName = displayName ?? throw new ArgumentNullException(nameof(displayName));
    }

    /// <summary>
    /// Raised on the device's input thread when a control is used, with its name as it appears in
    /// <c>WwDevicesDotNet.Winctrl.FcuAndEfis.Control</c>.
    /// </summary>
    /// <remarks>
    /// The device outlives this adapter, so it is only listened to while somebody listens here.
    /// </remarks>
    public event Action<string>? ControlActivated
    {
        add
        {
            if (_controlActivated == null) _device.ControlActivated += OnDeviceControl;
            _controlActivated += value;
        }
        remove
        {
            _controlActivated -= value;
            if (_controlActivated == null) _device.ControlActivated -= OnDeviceControl;
        }
    }

    private Action<string>? _controlActivated;

    private void OnDeviceControl(object? sender, FrontpanelEventArgs e) => _controlActivated?.Invoke(e.ControlId);

    public void Reset()
    {
        _device.Reset();
    }

    public void UpdateDisplay(IFrontpanelState state)
    {
        _device.UpdateDisplay(state);
    }

    public void UpdateLeds(IFrontpanelLeds leds)
    {
        _device.UpdateLeds(leds);
    }

    public void SetBrightness(byte panelBacklight, byte lcdBacklight, byte ledBacklight)
    {
        _device.SetBrightness(panelBacklight, lcdBacklight, ledBacklight);
    }
}
