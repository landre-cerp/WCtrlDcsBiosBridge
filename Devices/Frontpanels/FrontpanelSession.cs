using WCtrlDcsBiosBridge.Config;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices.Frontpanels;

/// <summary>A connected front panel. The <see cref="FrontpanelHub"/> renders to its adapter.</summary>
internal sealed class FrontpanelSession : DeviceSession
{
    public override IFrontpanel Frontpanel { get; }

    /// <summary>Null for a panel the bridge has no adapter for.</summary>
    public IFrontpanelAdapter? Adapter { get; }

    public override event EventHandler Disconnected
    {
        add => Frontpanel.Disconnected += value;
        remove => Frontpanel.Disconnected -= value;
    }

    public FrontpanelSession(IFrontpanel frontpanel, DeviceIdentifier deviceId, string displayName)
        : base(deviceId, displayName)
    {
        Frontpanel = frontpanel;
        Adapter = FrontpanelAdapterFactory.CreateAdapter(frontpanel, deviceId.ToString());
    }

    internal override void Initialise() => Frontpanel.Reset();

    internal override void Close(CloseResetOptions? options)
    {
        // Without the lighting there is nothing to do: a renderer whose panel keeps its last
        // frame blanks it when the hub detaches it.
        if (options == null) return;

        // Blanks the display and turns the LEDs off, at full brightness.
        Frontpanel.Reset();
        var b = options.BrightnessByte;
        Frontpanel.SetBrightness(b, b, b);
    }

    public override void Dispose() => (Frontpanel as IDisposable)?.Dispose();
}
