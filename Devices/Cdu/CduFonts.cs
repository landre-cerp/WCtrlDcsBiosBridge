using System.IO;
using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts;
using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Devices.Cdu;

internal static class CduFonts
{
    /// <summary>
    /// Fonts uploaded in close succession corrupt the panel's glyphs until it is replugged.
    /// The exact limit is not known; this is a margin.
    /// </summary>
    public static readonly TimeSpan MinimumInterval = TimeSpan.FromSeconds(3);

    /// <summary>
    /// The panels lose their glyphs with the power and then draw no text at all. Sends the
    /// A-10C's font unless this connection has already sent one.
    /// </summary>
    /// <returns>True when a font was sent.</returns>
    public static bool SendDefaultIfNoneWasSent(ICdu cdu)
    {
        if (cdu.GlyphPixelWidth > 0) return false;

        var path = AircraftListener.ResolveFontForPanel(AircraftRegistry.A10C.FontFile, cdu.MaxGlyphHeight);
        var font = JsonConvert.DeserializeObject<McduFontFile>(File.ReadAllText(path))
                   ?? throw new InvalidDataException($"Empty font file: {path}");
        cdu.UseFont(font, useFullWidth: true);
        return true;
    }
}
