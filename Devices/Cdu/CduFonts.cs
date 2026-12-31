using System.IO;
using System.Runtime.CompilerServices;
using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices.Cdu;

/// <summary>
/// Sends fonts to the CDUs and remembers when. Kept per device rather than per renderer: the
/// device test and the bridge write to the same panel one after the other.
/// </summary>
internal static class CduFonts
{
    /// <summary>
    /// Fonts uploaded in close succession corrupt the panel's glyphs until it is replugged.
    /// The exact limit is not known; this is a margin.
    /// </summary>
    public static readonly TimeSpan MinimumInterval = TimeSpan.FromSeconds(3);

    private static readonly ConditionalWeakTable<ICdu, StrongBox<long>> _sentAt = new();

    public static bool IsTooSoonForAnother(ICdu cdu, TimeProvider time) =>
        _sentAt.TryGetValue(cdu, out var sentAt) && time.GetElapsedTime(sentAt.Value) < MinimumInterval;

    public static void Send(ICdu cdu, McduFontFile font, TimeProvider time)
    {
        cdu.UseFont(font, useFullWidth: true);
        _sentAt.AddOrUpdate(cdu, new StrongBox<long>(time.GetTimestamp()));
    }

    /// <summary>
    /// The panels lose their glyphs with the power and then draw no text at all. Sends the
    /// A-10C's font unless this connection has already sent one.
    /// </summary>
    public static void SendDefaultIfNoneWasSent(ICdu cdu, TimeProvider time)
    {
        if (cdu.GlyphPixelWidth > 0) return;

        var path = AircraftListener.ResolveFontForPanel(AircraftRegistry.A10C.FontFile, cdu.MaxGlyphHeight);
        var font = JsonConvert.DeserializeObject<McduFontFile>(File.ReadAllText(path))
                   ?? throw new InvalidDataException($"Empty font file: {path}");
        Send(cdu, font, time);
    }
}
