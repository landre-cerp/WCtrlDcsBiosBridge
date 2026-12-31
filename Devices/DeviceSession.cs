using WCtrlDcsBiosBridge.Config;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices;

/// <summary>
/// One connected device, from the moment its USB stream opens until it closes. It is put in a
/// known state once, by <see cref="Initialise"/>. What the bridge shows on it changes without
/// starting over, and <see cref="Close"/> is the only place that turns it off.
/// </summary>
public abstract class DeviceSession : IDisposable
{
    public DeviceIdentifier DeviceId { get; }
    public string DisplayName { get; }

    public virtual ICdu? Cdu => null;
    public virtual IFrontpanel? Frontpanel => null;

    /// <summary>Raised on any thread when the device leaves the bus, possibly more than once.</summary>
    public abstract event EventHandler Disconnected;

    private protected DeviceSession(DeviceIdentifier deviceId, string displayName)
    {
        DeviceId = deviceId;
        DisplayName = displayName;
    }

    /// <summary>
    /// Resets the device, which keeps its state across app restarts. Called once, after
    /// connecting, and only when the app manages the lighting.
    /// </summary>
    internal abstract void Initialise();

    /// <summary>
    /// Clears what the app drew. With <paramref name="options"/> it also leaves the lights as the
    /// user wants them on closing; null, when the user manages the lighting, leaves them alone.
    /// The device stays usable: the bridge can start again on it.
    /// </summary>
    internal abstract void Close(CloseResetOptions? options);

    public abstract void Dispose();
}
