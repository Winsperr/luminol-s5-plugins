#!/usr/bin/env python3
"""Render a text line into a DC-S5 Luminol watermark text asset (.WM).

The camera cannot load fonts, so the text is rasterised here (any TTF/OTF) and
stored as the same .WM bitmap format the icon assets use.

Usage:
    python3 tools/make_text_wm.py "SEAN" A:\\WM\\TXT\\01.WM --font /path/to/font.ttf
    python3 tools/make_text_wm.py "© 2026" out.WM --font font.ttf --size 96 --color 255,255,255

The plugin draws the text UNDER the icon, both inside the reference box, so the
asset only needs to be about as wide as the largest text you want (the plugin
upsamples at most 2x; the width is set on the camera in 文字宽度).
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def render(text: str, font_path: str, size: int, color: tuple[int, int, int],
           tracking: int = 0) -> Image.Image:
    font = ImageFont.truetype(font_path, size)
    # measure with a scratch canvas, then draw with optional letter tracking
    tmp = Image.new("L", (8, 8), 0)
    d = ImageDraw.Draw(tmp)
    if tracking == 0:
        w = int(d.textlength(text, font=font))
        bbox = d.textbbox((0, 0), text, font=font)
        h = bbox[3] - bbox[1]
        im = Image.new("RGBA", (max(1, w), max(1, h)), (0, 0, 0, 0))
        ImageDraw.Draw(im).text((0, -bbox[1]), text, font=font, fill=color + (255,))
        return im
    widths = [d.textlength(ch, font=font) for ch in text]
    w = int(sum(widths) + tracking * (len(text) - 1))
    bbox = d.textbbox((0, 0), text, font=font)
    h = bbox[3] - bbox[1]
    im = Image.new("RGBA", (max(1, w), max(1, h)), (0, 0, 0, 0))
    d2 = ImageDraw.Draw(im)
    x = 0.0
    for ch, cw in zip(text, widths):
        d2.text((x, -bbox[1]), ch, font=font, fill=color + (255,))
        x += cw + tracking
    return im


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("text")
    ap.add_argument("out")
    ap.add_argument("--font", required=True, help="TTF/OTF path")
    ap.add_argument("--size", type=int, default=96)
    ap.add_argument("--color", default="255,255,255")
    ap.add_argument("--tracking", type=int, default=0, help="extra px between glyphs")
    ap.add_argument("--max-width", type=int, default=512)
    a = ap.parse_args()

    r, g, b = (int(v) for v in a.color.split(","))
    im = render(a.text, a.font, a.size, (r, g, b), a.tracking)
    if im.width > a.max_width:
        im = im.resize((a.max_width, max(1, round(im.height * a.max_width / im.width))),
                       Image.LANCZOS)
    with tempfile.NamedTemporaryFile(suffix=".png", delete=False) as tf:
        png = Path(tf.name)
    im.save(png)
    here = Path(__file__).resolve().parent
    rc = subprocess.call([sys.executable, str(here / "make_wm.py"), str(png), a.out])
    png.unlink(missing_ok=True)
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
