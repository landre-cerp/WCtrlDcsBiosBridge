using WwDevicesDotNet;
using WCtrlDcsBiosBridge.Devices;
using WCtrlDcsBiosBridge.Devices.Cdu;
using WCtrlDcsBiosBridge.Devices.Frontpanels;

namespace WCtrlDcsBiosBridge;

/// <summary>
/// Finds and connects the supported CDUs and front panels. <see cref="DeviceRegistry"/> decides when.
/// </summary>
public class DeviceManager
{
    /// <summary>
    /// Connects to a single device (CDU or frontpanel) identified by <paramref name="deviceId"/>.
    /// Returns the wrapped <see cref="DeviceSession"/>, or <see langword="null"/> if the
    /// underlying factory could not produce a device. Connection failures (e.g. the USB
    /// stream cannot be opened) propagate as exceptions for the caller to handle.
    /// </summary>
    /// <param name="resetDevices">
    /// Reset the device to its known-good state after connecting. No font is flashed here:
    /// the CDU session sends one when there is text to draw, and spaces it from the next.
    /// </param>
    public static async Task<DeviceSession?> ConnectDeviceAsync(
        DeviceIdentifier deviceId,
        bool resetDevices = true,
        CancellationToken cancellationToken = default)
    {
        var displayName = GetDeviceName(deviceId);

        DeviceSession session;
        if (IsCdu(deviceId))
        {
            var cdu = await Task.Run(() => CduFactory.ConnectLocal(deviceId), cancellationToken).ConfigureAwait(false);
            if (cdu == null) return null;
            session = new CduSession(cdu, deviceId, displayName);
        }
        else
        {
            var frontpanel = await Task.Run(() => FrontpanelFactory.ConnectLocal(deviceId), cancellationToken).ConfigureAwait(false);
            if (frontpanel == null) return null;
            session = new FrontpanelSession(frontpanel, deviceId, displayName);
        }

        if (resetDevices)
        {
            try
            {
                session.Initialise();
            }
            catch
            {
                // Left open, it would stand in the way of the next attempt.
                session.Dispose();
                throw;
            }
        }
        return session;
    }

    /// <summary>
    /// Returns the identifiers of every supported CDU and frontpanel currently present on
    /// the local machine, CDUs first.
    /// </summary>
    public static IReadOnlyList<DeviceIdentifier> FindLocalSupportedDevices()
    {
        var result = new List<DeviceIdentifier>();
        result.AddRange(CduFactory.FindLocalDevices());
        result.AddRange(FrontpanelFactory.FindLocalDevices());
        return result;
    }

    /// <summary>
    /// True if the identifier denotes a CDU device (as opposed to a frontpanel).
    /// </summary>
    public static bool IsCdu(DeviceIdentifier deviceId) =>
        SupportedDevices.AllSupportedDevices.Any(d => d.Equals(deviceId));

    /// <summary>
    /// Gets a friendly name for a device
    /// </summary>
    public static string GetDeviceName(DeviceIdentifier deviceId) => deviceId.Description;
}
