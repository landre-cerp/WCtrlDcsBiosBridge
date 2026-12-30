using Newtonsoft.Json;
using WCtrlDcsBiosBridge.Aircrafts.AJS37;
using WwDevicesDotNet;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

public class AJS37DisplayTests
{
    private static readonly (char Character, bool Small)[] DigitGlyphs =
        (from digit in Enumerable.Range(0, 10)
         from tile in Enumerable.Range(0, AJS37_BigDigits.TILES)
         select AJS37_BigDigits.Glyph(digit, tile)).ToArray();

    private static T Resource<T>(string file)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Resources", file);
        return JsonConvert.DeserializeObject<T>(File.ReadAllText(path))!;
    }

    [Theory]
    [InlineData("7", '7')]
    [InlineData(" ", ' ')]
    [InlineData("", ' ')]
    [InlineData("\0", ' ')]
    public void AnUnlitDigitIsASpace(string sent, char expected) =>
        Assert.Equal(expected, AJS37_Listener.ToDigit(sent));

    [Theory]
    [InlineData('B', "B1")]
    [InlineData('L', "L1")]
    [InlineData('O', "LB1")]
    [InlineData('F', "LF1")]
    [InlineData('X', "BX1")]
    [InlineData(' ', " 1")]
    public void NamesTheDestination(char type, string expected) =>
        Assert.Equal(expected, AJS37_Listener.ToDestination(type, '1'));

    [Fact]
    public void WritesADigitOverThreeRows()
    {
        var screen = new Screen();
        AJS37_BigDigits.Write(new Compositor(screen), 2, 5, '4');

        for (var tile = 0; tile < AJS37_BigDigits.TILES; tile++)
        {
            var cell = screen.Rows[2 + tile / 2].Cells[5 + tile % 2];
            Assert.Equal(AJS37_BigDigits.Glyph(4, tile), (cell.Character, cell.Small));
        }
    }

    [Fact]
    public void NoTwoTilesShareAGlyph()
    {
        var glyphs = DigitGlyphs
            .Concat(AJS37_BigDigits.MINUS.Append(AJS37_BigDigits.DIVIDER).Select(c => (c, true)))
            .ToList();

        Assert.Equal(glyphs.Count, glyphs.Distinct().Count());
    }

    /// <summary>The upload skips a glyph the font lacks or the device has no slot for.</summary>
    [Theory]
    [InlineData("ajs37-font-23x31.json", "WinctrlFontPacketMap-3x31.json")]
    [InlineData("ajs37-font-23x32.json", "WinctrlFontPacketMap-3x32.json")]
    public void EveryTileReachesTheDevice(string fontFile, string packetMapFile)
    {
        var font = Resource<McduFontFile>(fontFile);
        var map = Resource<McduFontPacketMap>(packetMapFile);

        Assert.All(DigitGlyphs, glyph =>
        {
            Assert.Contains(glyph.Small ? font.SmallGlyphs : font.LargeGlyphs, g => g.Character == glyph.Character);
            Assert.Contains(glyph.Small ? map.SmallGlyphOffsets : map.LargeGlyphOffsets, o => o.Character == glyph.Character);
        });
    }
}
