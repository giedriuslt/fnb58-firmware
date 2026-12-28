#!/usr/bin/env python3
"""Render firmware/src/font_aa.bin, the anti-aliased glyphs of lcd.rs.

    pip install pillow
    python tools/mkfont.py JetBrainsMono-Bold.ttf

Each size fills the same cell as the 5x7 font drawn at that scale
(5*scale x 7*scale px), so a page's layout does not depend on the font.
Two pixels per byte (4-bit coverage, high nibble first), rows run on without
padding. Scale 2 and 3 hold every character of CHARS, scale 5 those of BIG.

JetBrains Mono: Copyright 2020 The JetBrains Mono Project Authors,
SIL Open Font License 1.1 (docs/JetBrainsMono-OFL.txt).
"""

import sys
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFont

CHARS = [chr(c) for c in range(0x20, 0x7F)] + ["\u00b0"]
BIG = list(" -.0123456789AVW")
SIZES = [(2, CHARS), (3, CHARS), (5, BIG)]
OVER = 16  # supersampling
RAISED = "gjpqy_,;"  # no room below the baseline: the glyph stands on its tail


def draw(font, ch):
    """The glyph as (image, baseline row), cropped to its advance width."""
    big = font.size
    image = Image.new("L", (int(font.getlength("0")) + big, big * 2), 0)
    ImageDraw.Draw(image).text((big // 2, big), ch, font=font, fill=255, anchor="ls")
    return image


def glyph(path, ch, scale):
    w, h = 5 * scale, 7 * scale
    W, H = w * OVER, h * OVER
    # Font size at which a capital is exactly the cell's height.
    probe = ImageFont.truetype(path, 1000)
    _, top, _, _ = probe.getbbox("H", anchor="ls")
    font = ImageFont.truetype(path, round(1000 * H / -top))
    image = draw(font, ch)
    box = image.getbbox()
    cell = Image.new("L", (W, H), 0)
    if box is None:
        return cell.resize((w, h))
    base, half = font.size, font.size // 2
    x0, y0, x1, y1 = box
    y0, y1 = y0 - (base - H), y1 - (base - H)  # rows of the cell
    ink = image.crop(box)
    if ch in RAISED:
        y0, y1 = y0 - (y1 - H), H
    # Round letters overshoot, brackets hang out: squeeze into the cell.
    top, bottom = max(y0, 0), min(y1, H)
    # Centred on the advance; a glyph wider than the cell is narrowed.
    centre = x0 + x1 - 2 * half - int(font.getlength(ch))
    width = min(x1 - x0, W)
    ink = ink.resize((width, bottom - top), Image.LANCZOS)
    left = min(max((W - width + centre) // 2, 0), W - width)
    cell.paste(ink, (left, top))
    return cell.resize((w, h), Image.BOX)


def pack(image):
    px = [(v * 15 + 127) // 255 for v in image.tobytes()]
    px += [0] * (len(px) % 2)
    return bytes(a << 4 | b for a, b in zip(px[::2], px[1::2]))


def main():
    path = sys.argv[1]
    out = b"".join(pack(glyph(path, ch, s)) for s, chars in SIZES for ch in chars)
    target = Path(__file__).parent.parent / "firmware/src/font_aa.bin"
    target.write_bytes(out)
    print(f"{target}: {len(out)} bytes")


if __name__ == "__main__":
    main()
