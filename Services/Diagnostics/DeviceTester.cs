using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Devices.Frontpanels;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <summary>What the test of one device established, for the report.</summary>
/// <param name="Error">Why nothing could be sent, or null.</param>
/// <param name="LastInput">The last control used on it, or null when none was.</param>
internal sealed record DeviceTestResult(string DeviceName, string? Error, string? LastInput);

/// <summary>
/// Lights everything on one device and reports the controls used on it.
/// </summary>
/// <remarks>
/// Not throwing proves little: the CDU driver swallows write errors. The proof is what
/// the user sees on the device, and the controls they use showing up in the panel.
/// The methods write to USB and block, so call them off the UI thread. They may be called
/// from any thread; the device is only written to by one at a time.
/// </remarks>
internal abstract class DeviceTester : IDisposable
{
    private const int BlinkCount = 3;
    private static readonly TimeSpan BlinkInterval = TimeSpan.FromMilliseconds(250);

    private readonly object _gate = new();
    private bool _lit;
    private bool _finished;

    protected DeviceTester(string deviceName) => DeviceName = deviceName;

    public string DeviceName { get; }

    /// <summary>Raised on the device's input thread, with the name of the control.</summary>
    public event Action<string>? ControlUsed;

    /// <summary>Raised on any thread when the device is unplugged.</summary>
    public event Action? Disconnected;

    public static DeviceTester For(DeviceInfo device) => device.Cdu is { } cdu
        ? new CduTester(cdu, device.DisplayName)
        : new FrontpanelTester(device.Frontpanel!, device.DisplayName, DeviceTestPattern.FamilyOf(device.Frontpanel!),
            DeviceTestPattern.DisplayOf(device.Frontpanel!));

    public void LightAll() => WhileTesting(() =>
    {
        _lit = true;
        SendPattern();
    });

    /// <summary>
    /// Blinks the device so it can be told from another of the same model. Does nothing once
    /// it is turned off: ending lit, it would stay so with nothing left to turn it off.
    /// </summary>
    public void Identify() => WhileTesting(() =>
    {
        if (!_lit) return;

        for (var i = 0; i < BlinkCount; i++)
        {
            SetLights(false);
            Thread.Sleep(BlinkInterval);
            SetLights(true);
            Thread.Sleep(BlinkInterval);
        }
    });

    /// <summary>Makes the device dark. It can be lit again.</summary>
    public void TurnOff() => WhileTesting(() =>
    {
        _lit = false;
        Blank();
    });

    /// <summary>
    /// Makes the device dark and ends the test: whatever is still queued no longer writes to it,
    /// so the bridge can have it.
    /// </summary>
    public void Finish()
    {
        lock (_gate)
        {
            if (_finished) return;
            _finished = true;
            Blank();
        }
    }

    public abstract void Dispose();

    protected abstract void SendPattern();
    protected abstract void SetLights(bool on);

    /// <summary>
    /// Clears the displays and LEDs and turns the backlight off. The display and LED levels
    /// stay up: with nothing on them they are dark already, and when the user leaves lighting
    /// to SimApp Pro the bridge would not raise them again, and would run on a black screen.
    /// </summary>
    protected abstract void Blank();

    protected void RaiseControlUsed(string control) => ControlUsed?.Invoke(control);
    protected void OnDisconnected(object? sender, EventArgs e) => Disconnected?.Invoke();

    private void WhileTesting(Action action)
    {
        lock (_gate)
        {
            if (!_finished) action();
        }
    }
}

internal sealed class CduTester : DeviceTester
{
    private readonly ICdu _cdu;

    public CduTester(ICdu cdu, string deviceName) : base(deviceName)
    {
        _cdu = cdu;
        _cdu.KeyDown += OnKeyDown;
        _cdu.Disconnected += OnDisconnected;
    }

    protected override void SendPattern()
    {
        DeviceTestPattern.FillScreen(_cdu.Screen, DeviceName);
        SendFontIfNoneWasSent();
        _cdu.Leds.TurnAllOn(true);
        SetLights(true);
        _cdu.RefreshDisplay(skipDuplicateCheck: true);
        _cdu.RefreshLeds(skipDuplicateCheck: true);
    }

    /// <summary>
    /// The panels lose their glyphs with the power and then draw no text at all. Only sent when
    /// this connection has sent none: fonts uploaded in close succession corrupt the glyphs.
    /// </summary>
    private void SendFontIfNoneWasSent()
    {
        if (_cdu.GlyphPixelWidth > 0) return;

        var path = AircraftListener.ResolveFontForPanel(AircraftRegistry.A10C.FontFile, _cdu.MaxGlyphHeight);
        var font = JsonConvert.DeserializeObject<McduFontFile>(File.ReadAllText(path))
                   ?? throw new InvalidDataException($"Empty font file: {path}");
        _cdu.UseFont(font, useFullWidth: true);
    }

    protected override void SetLights(bool on)
    {
        var percent = on ? 100 : 0;
        _cdu.DisplayBrightnessPercent = percent;
        _cdu.BacklightBrightnessPercent = percent;
        _cdu.LedBrightnessPercent = percent;
        // The setters skip a value they already hold, which may not be what the device shows.
        _cdu.RefreshBrightnesses();
    }

    protected override void Blank()
    {
        _cdu.Reset();
        _cdu.BacklightBrightnessPercent = 0;
    }

    private void OnKeyDown(object? sender, KeyEventArgs e) => RaiseControlUsed(e.Key.ToString());

    public override void Dispose()
    {
        _cdu.KeyDown -= OnKeyDown;
        _cdu.Disconnected -= OnDisconnected;
    }
}

internal sealed class FrontpanelTester : DeviceTester
{
    private readonly IFrontpanel _panel;
    private readonly LedDeviceFamily? _family;
    private readonly IFrontpanelState? _display;

    public FrontpanelTester(IFrontpanel panel, string deviceName, LedDeviceFamily? family, IFrontpanelState? display = null) : base(deviceName)
    {
        _panel = panel;
        _family = family;
        _display = display ?? DeviceTestPattern.DisplayFor(family);
        _panel.ControlActivated += OnControlActivated;
        _panel.Disconnected += OnDisconnected;
    }

    protected override void SendPattern()
    {
        // The driver ignores writes to a closed device, which would pass for a success.
        if (!_panel.IsConnected) throw new InvalidOperationException("Device is not connected.");

        SetLights(true);
        if (_display != null) _panel.UpdateDisplay(_display);
        if (DeviceTestPattern.LedsFor(_family) is { } leds) _panel.UpdateLeds(leds);
    }

    protected override void SetLights(bool on)
    {
        var value = on ? byte.MaxValue : byte.MinValue;
        _panel.SetBrightness(value, value, value);
    }

    protected override void Blank()
    {
        _panel.Reset();
        _panel.SetBrightness(0, byte.MaxValue, byte.MaxValue);
    }

    private void OnControlActivated(object? sender, FrontpanelEventArgs e) => RaiseControlUsed(e.ControlId);

    public override void Dispose()
    {
        _panel.ControlActivated -= OnControlActivated;
        _panel.Disconnected -= OnDisconnected;
    }
}
