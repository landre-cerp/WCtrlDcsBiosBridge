using System.Net;
using System.Net.Sockets;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

/// <param name="Error">Why the port could not be listened on, or null when it could.</param>
/// <param name="Packets">Packets received while listening.</param>
internal sealed record TrafficFact(string? Error, int Packets);

/// <summary>
/// Listens for DCS-BIOS packets for a few seconds on a socket of its own, set up like the
/// bridge's. Multicast is delivered to every listener, so this neither needs the bridge to be
/// running nor takes anything away from it when it is.
/// </summary>
internal static class DcsBiosTrafficProbe
{
    /// <summary>DCS-BIOS sends about 30 packets a second, so this is generous.</summary>
    public static readonly TimeSpan DefaultDuration = TimeSpan.FromSeconds(3);

    public static async Task<TrafficFact> ListenAsync(string multicastIp, int port, TimeSpan duration)
    {
        var packets = 0;
        try
        {
            using var udp = new UdpClient();
            udp.Client.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
            udp.Client.Bind(new IPEndPoint(IPAddress.Any, port));
            udp.JoinMulticastGroup(IPAddress.Parse(multicastIp));

            using var timeout = new CancellationTokenSource(duration);
            try
            {
                while (true)
                {
                    await udp.ReceiveAsync(timeout.Token).ConfigureAwait(false);
                    packets++;
                }
            }
            catch (OperationCanceledException)
            {
                // The listening time is up.
            }

            return new TrafficFact(null, packets);
        }
        catch (Exception ex) when (ex is SocketException or FormatException or ArgumentException)
        {
            return new TrafficFact(ex.Message, packets);
        }
    }
}
