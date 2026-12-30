using WwDevicesDotNet;

namespace WCtrlDcsBiosBridge.Aircrafts.AJS37;

/// <summary>
/// Writes a digit three rows high, out of six glyphs of the AJS-37's font. They are filed under
/// characters the page has no other use for: a-z large, a-z small, then the symbols.
/// tools/ajs37-font/build-font.py draws them in the same order.
/// </summary>
internal static class AJS37_BigDigits
{
    internal const int ROWS = 3;
    private const int COLUMNS = 2;
    internal const int TILES = ROWS * COLUMNS;

    private const string LETTERS = "abcdefghijklmnopqrstuvwxyz";
    private const string SYMBOLS = "°☐←↑→↓Δ⬡";
    internal const string MINUS = "←→";    // small
    internal const char DIVIDER = '°';     // small

    public static void Write(Compositor output, int line, int column, char value)
    {
        // Otherwise lowercase is shown as small capitals.
        output.UseLowercaseFont();

        if (char.IsAsciiDigit(value))
        {
            for (var tile = 0; tile < TILES; tile++)
            {
                var (character, small) = Glyph(value - '0', tile);
                output.Small(small).Line(line + tile / COLUMNS).Column(column + tile % COLUMNS).Write(character);
            }
        }
        else if (value == '-')
            output.Small().Line(line + 1).Column(column).Write(MINUS);
        else
            output.Large().Line(line + 1).Column(column).Write(value);

        output.Large();
    }

    public static void WriteDivider(Compositor output, int line, int column)
    {
        output.Small();
        for (var row = 0; row < ROWS; row++)
            output.Line(line + row).Column(column).Write(DIVIDER);
        output.Large();
    }

    internal static (char Character, bool Small) Glyph(int digit, int tile)
    {
        var slot = digit * TILES + tile;
        if (slot < LETTERS.Length) return (LETTERS[slot], false);
        slot -= LETTERS.Length;
        if (slot < LETTERS.Length) return (LETTERS[slot], true);
        return (SYMBOLS[slot - LETTERS.Length], false);
    }
}
