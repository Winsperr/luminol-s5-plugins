#!/usr/bin/env python3
"""Convert an image (PNG/JPG/WebP/SVG) into a DC-S5 Luminol watermark asset (.WM).

Output layout (little-endian), see plugins/wm_inc/wm_format.h:
    u32 magic "S5WM" | u16 version=1 | u16 flags=0 | u16 w | u16 h | u32 reserved=0
    u8  alpha[w*h]      straight (non-premultiplied) alpha, row-major
    u16 rgb565[w*h]     little-endian RGB565, row-major

Budget: 8 <= w <= 512, 8 <= h <= 512 and w*h <= 131,072 px (3 B/px => max 393,216 B
in the plugin heap). Landscape 512x256 and portrait 256x512 / 303x432 all fit.

The plugin scales the asset in-camera to a percentage of the frame width, so the
asset only needs to be about as wide as the largest watermark you want:
8 % of a 6000 px frame = 480 px, and the plugin upsamples at most 2x.

Usage:
    python3 tools/make_wm.py logo.png 01.WM
    python3 tools/make_wm.py logo.svg 01.WM            # rendered with CairoSVG, auto-trimmed
    python3 tools/make_wm.py logo.png 01.WM --width 512 --no-trim
"""

from __future__ import annotations

import argparse
import io
import math
import re
import struct
import sys
from pathlib import Path

from PIL import Image, ImageOps

WM_MAGIC = 0x4D573553  # "S5WM"
WM_VERSION = 1
WM_HDR_SIZE = 16
WM_MAX_W = 512
WM_MAX_H = 512
WM_MAX_PIXELS = 131072
WM_MIN_W = 8
WM_MIN_H = 8


def fit_budget(w: int, h: int) -> tuple[int, int]:
    """Largest (w, h) with the same aspect that respects the plugin's asset budget."""
    scale = 1.0
    if w > WM_MAX_W:
        scale = min(scale, WM_MAX_W / w)
    if h > WM_MAX_H:
        scale = min(scale, WM_MAX_H / h)
    if w * h > WM_MAX_PIXELS:
        scale = min(scale, math.sqrt(WM_MAX_PIXELS / (w * h)))
    nw, nh = max(WM_MIN_W, int(w * scale)), max(WM_MIN_H, int(h * scale))
    while nw * nh > WM_MAX_PIXELS or nw > WM_MAX_W or nh > WM_MAX_H:
        if nw >= nh and nw > WM_MIN_W:
            nw -= 1
        elif nh > WM_MIN_H:
            nh -= 1
        else:
            break
    return nw, nh


def render_svg(path: Path, render_w: int, pad_ratio: float) -> Image.Image:
    """Rasterise an SVG, padding the viewBox first so clipped artwork is recovered."""
    import cairosvg

    svg = path.read_text(encoding="utf-8")
    m = re.search(r'viewBox\s*=\s*"([^"]+)"', svg)
    if m and pad_ratio > 0:
        parts = [float(v) for v in re.split(r"[ ,]+", m.group(1).strip())]
        if len(parts) == 4:
            x, y, w, h = parts
            nx, ny = x - w * pad_ratio, y - h * pad_ratio
            nw, nh = w * (1 + 2 * pad_ratio), h * (1 + 2 * pad_ratio)
            svg = svg[: m.start()] + f'viewBox="{nx} {ny} {nw} {nh}"' + svg[m.end():]
    png = cairosvg.svg2png(bytestring=svg.encode("utf-8"), output_width=render_w)
    return Image.open(io.BytesIO(png)).convert("RGBA")


def trim_alpha(im: Image.Image) -> Image.Image:
    bbox = im.getchannel("A").getbbox()
    return im.crop(bbox) if bbox else im


def main() -> int:
    ap = argparse.ArgumentParser(description="Convert an image into a Luminol watermark asset (.WM)")
    ap.add_argument("src", type=Path, help="Input image (.png/.jpg/.webp/.svg); alpha is honoured")
    ap.add_argument("dst", type=Path, help="Output asset, e.g. 01.WM (strict 8.3 recommended)")
    ap.add_argument("--width", type=int, default=WM_MAX_W,
                    help=f"Target asset width in px (default {WM_MAX_W}, clamped to the budget)")
    ap.add_argument("--no-alpha", action="store_true",
                    help="Ignore source alpha and emit a fully opaque asset")
    ap.add_argument("--no-trim", action="store_true",
                    help="Keep transparent margins (default: SVG is trimmed to its alpha bbox)")
    ap.add_argument("--svg-pad", type=float, default=0.25,
                    help="Expand the SVG viewBox by this ratio per side before rendering (default 0.25)")
    ap.add_argument("--render-width", type=int, default=1024,
                    help="Intermediate raster width for SVG input (default 1024)")
    args = ap.parse_args()

    stem, ext = args.dst.stem, args.dst.suffix.lstrip(".")
    if not (1 <= len(stem) <= 8 and 1 <= len(ext) <= 3 and all(c.isalnum() or c in "_-" for c in stem + ext)):
        print(f"[WARN] '{args.dst.name}' is not strict 8.3 (<=8 stem, <=3 ext, [A-Za-z0-9_-]); "
              f"the camera may not list it. Prefer 01.WM .. 08.WM.")

    is_svg = args.src.suffix.lower() in (".svg", ".svgz")
    if is_svg:
        img = render_svg(args.src, max(64, args.render_width), args.svg_pad)
    else:
        img = ImageOps.exif_transpose(Image.open(args.src)).convert("RGBA")

    if not args.no_trim and (is_svg or args.src.suffix.lower() == ".png"):
        img = trim_alpha(img)

    target_w = max(WM_MIN_W, min(WM_MAX_W, args.width))
    if img.width > target_w:
        img = img.resize((target_w, max(1, round(img.height * target_w / img.width))), Image.Resampling.LANCZOS)

    w, h = fit_budget(img.width, img.height)
    if (w, h) != img.size:
        img = img.resize((w, h), Image.Resampling.LANCZOS)
    if not (WM_MIN_W <= w <= WM_MAX_W and WM_MIN_H <= h <= WM_MAX_H and w * h <= WM_MAX_PIXELS):
        print(f"[ERROR] asset {w}x{h} outside the supported budget", file=sys.stderr)
        return 1

    px = img.tobytes()  # RGBA, row-major
    alpha = bytearray(w * h)
    rgb565 = bytearray(w * h * 2)
    for i in range(w * h):
        r, g, b, a = px[i * 4], px[i * 4 + 1], px[i * 4 + 2], px[i * 4 + 3]
        alpha[i] = 255 if args.no_alpha else a
        p = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
        rgb565[i * 2] = p & 0xFF
        rgb565[i * 2 + 1] = (p >> 8) & 0xFF

    hdr = struct.pack("<IHHHHI", WM_MAGIC, WM_VERSION, 0, w, h, 0)
    assert len(hdr) == WM_HDR_SIZE
    args.dst.parent.mkdir(parents=True, exist_ok=True)
    args.dst.write_bytes(hdr + bytes(alpha) + bytes(rgb565))

    opaque = sum(1 for v in alpha if v == 255)
    max_stamp = min(w * 2, 480)  # plugin upsamples at most 2x; 8 % of a 6000 px frame = 480 px
    print(f"[OK] {args.dst}  {w}x{h}  {WM_HDR_SIZE + len(alpha) + len(rgb565):,} B  "
          f"(opaque px {opaque}/{w * h}, covers up to {max_stamp} px wide on a 6000 px frame)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
