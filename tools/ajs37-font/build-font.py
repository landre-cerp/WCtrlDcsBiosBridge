#!/usr/bin/env python3
"""Derive the AJS-37 CDU font from the A-10C one, adding the big digits of its data panel.

Each digit takes six glyphs, two across and three down, filed under characters the page has no
other use for. The order of SLOTS is the one AJS37_BigDigits.cs reads.

The glyphs are 23 pixels wide instead of 21, the full advance, so that tiles join without a gap.

Needs Pillow and a bold sans serif font:

    python build-font.py LiberationSans-Bold.ttf ../../Resources
"""

import json
import string
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

WIDTH = 23
COLUMNS, ROWS = 2, 3
INK_WIDTH, INK_HEIGHT = 40, 74
SYMBOLS = "°☐←↑→↓Δ⬡"
DIVIDER = "°"  # small: the line between two digits, on the left edge of its cell
MINUS = "←→"  # small: the two halves of the minus sign, which only needs the middle row

SLOTS = (
    [("LargeGlyphs", c) for c in string.ascii_lowercase]
    + [("SmallGlyphs", c) for c in string.ascii_lowercase]
    + [("LargeGlyphs", c) for c in SYMBOLS]
)


def draw_digits(ttf):
    """Every digit at one scale, so that a 1 stays narrower than a 0."""
    font = ImageFont.truetype(ttf, 400)
    boxes = {d: font.getbbox(d) for d in string.digits}
    top = min(b[1] for b in boxes.values())
    bottom = max(b[3] for b in boxes.values())
    widest = max(b[2] - b[0] for b in boxes.values())

    digits = {}
    for digit, (left, _, right, _) in boxes.items():
        image = Image.new("L", (widest, bottom - top))
        ImageDraw.Draw(image).text(((widest - right + left) // 2 - left, -top), digit, 255, font)
        digits[digit] = image.resize((INK_WIDTH, INK_HEIGHT), Image.LANCZOS)
    return digits


def tiles(ink, height, rows=ROWS):
    canvas = Image.new("L", (COLUMNS * WIDTH, rows * height))
    canvas.paste(ink, ((canvas.width - ink.width) // 2, (canvas.height - ink.height) // 2))
    for row in range(rows):
        for column in range(COLUMNS):
            yield [
                "".join(
                    "X" if canvas.getpixel((column * WIDTH + x, row * height + y)) > 127 else "."
                    for x in range(WIDTH)
                )
                for y in range(height)
            ]


def build(source, digits):
    font = json.loads(source.read_text(encoding="utf-8-sig"))
    height = font["GlyphHeight"]
    font["Name"] = "AJS37"
    font["GlyphWidth"] = font["GlyphFullWidth"] = WIDTH

    glyphs = {
        size: {g["Character"]: [row.ljust(WIDTH, ".") for row in g["BitArray"]] for g in font[size]}
        for size in ("LargeGlyphs", "SmallGlyphs")
    }

    slots = iter(SLOTS)
    for digit in string.digits:
        for tile in tiles(digits[digit], height):
            size, character = next(slots)
            glyphs[size][character] = tile
    glyphs["SmallGlyphs"].update(zip(MINUS, tiles(Image.new("L", (40, 11), 255), height, rows=1)))
    glyphs["SmallGlyphs"][DIVIDER] = ["XX".ljust(WIDTH, ".")] * height

    for size, entries in glyphs.items():
        font[size] = [{"Character": c, "BitArray": rows} for c, rows in entries.items()]
    return font


def main():
    ttf, resources = sys.argv[1], Path(sys.argv[2])
    digits = draw_digits(ttf)
    for height in (31, 32):
        font = build(resources / f"a10c-font-21x{height}.json", digits)
        target = resources / f"ajs37-font-23x{height}.json"
        target.write_text(json.dumps(font, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
