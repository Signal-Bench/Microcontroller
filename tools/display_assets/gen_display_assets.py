#!/usr/bin/env python3
"""Generate main/signalbench_display_assets.{c,h} for the status TFT.

Sources (all Apache-2.0, see the LICENSE.txt next to each):
  icons/*.svg  Material Icons "Filled" set, the same glyphs the Android app uses
               on its protocol-select pager (Icons.Default.*):
                 I2C  settings_input_component   SPI  memory
                 DIO  toggle_on                  CAN  directions_car
                 UART terminal
  fonts/*.ttf  Roboto (Android's default typeface, which the app renders in).

Everything is stored as 4-bit alpha (16 levels), two pixels per byte, high
nibble first, rows padded to a whole byte. The firmware tints and blends at
draw time, so one bitmap serves every colour.

Usage:  python tools/display_assets/gen_display_assets.py
Needs numpy and Pillow (host only; nothing here runs on the ESP32).
"""
from pathlib import Path
import re

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT_C = ROOT / "main/signalbench_display_assets.c"
OUT_H = ROOT / "main/signalbench_display_assets.h"

# name in C, svg file, pixel size (Material icons are on a 24-unit grid).
ICONS = [
    ("i2c", "settings_input_component", 64),
    ("spi", "memory", 64),
    ("dio", "toggle_on", 64),
    ("can", "directions_car", 64),
    ("uart", "terminal", 64),
    ("idle", "touch_app", 64),
    ("bt_on", "bluetooth_connected", 24),
    ("bt_off", "bluetooth_disabled", 24),
    ("ok", "check_circle", 20),
    ("bolt", "flash_on", 18),
]
# name in C, ttf, pixel size, characters
ASCII = "".join(chr(c) for c in range(32, 127))
FONTS = [
    ("medium20", "Roboto-Medium.ttf", 20, ASCII),
    ("medium16", "Roboto-Medium.ttf", 16, ASCII),
    ("bold40", "Roboto-Bold.ttf", 40, ASCII),
]
SUPERSAMPLE = 4

# ---------------------------------------------------------------- SVG paths
NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
TOKEN = re.compile(r"[MmLlHhVvCcSsZz]|" + NUM.pattern)


def svg_path_data(svg_text):
    """All drawable <path d> strings (the 24x24 fill='none' frame is skipped)."""
    out = []
    for tag in re.findall(r"<path\b[^>]*>", svg_text):
        if 'fill="none"' in tag:
            continue
        d = re.search(r'\bd="([^"]*)"', tag)
        if d:
            out.append(d.group(1))
    if not out:
        raise ValueError("no drawable path")
    return out


def cubic(p0, p1, p2, p3, steps=24):
    t = np.linspace(0.0, 1.0, steps + 1)[1:, None]
    return ((1 - t) ** 3) * p0 + 3 * ((1 - t) ** 2) * t * p1 + 3 * (1 - t) * t * t * p2 + t ** 3 * p3


def flatten(d):
    """SVG path -> list of closed polylines (numpy Nx2), supporting M L H V C S Z."""
    tokens = TOKEN.findall(d)
    if re.search(r"[AaQqTt]", d):
        raise ValueError("unsupported path command in " + d)
    polys, cur, pos, start = [], [], np.zeros(2), np.zeros(2)
    last_ctrl, cmd, i = None, None, 0

    def nums(n):
        nonlocal i
        vals = [float(tokens[i + k]) for k in range(n)]
        i += n
        return vals

    def finish():
        nonlocal cur
        if len(cur) > 2:
            polys.append(np.array(cur))
        cur = []

    while i < len(tokens):
        if re.fullmatch(r"[A-Za-z]", tokens[i]):
            cmd = tokens[i]
            i += 1
            if cmd in "Zz":
                finish()
                pos = start.copy()
                last_ctrl = None
                continue
        rel = cmd.islower()
        c = cmd.upper()
        base = pos if rel else np.zeros(2)
        if c == "M":
            finish()
            pos = base + nums(2)
            start = pos.copy()
            cur = [pos.copy()]
            cmd = "l" if rel else "L"  # implicit lineto after moveto
            last_ctrl = None
        elif c == "L":
            pos = base + nums(2)
            cur.append(pos.copy())
            last_ctrl = None
        elif c == "H":
            x = nums(1)[0]
            pos = np.array([pos[0] + x if rel else x, pos[1]])
            cur.append(pos.copy())
            last_ctrl = None
        elif c == "V":
            y = nums(1)[0]
            pos = np.array([pos[0], pos[1] + y if rel else y])
            cur.append(pos.copy())
            last_ctrl = None
        elif c in "CS":
            if c == "C":
                v = nums(6)
                p1 = base + v[0:2]
            else:
                v = [0, 0] + nums(4)
                p1 = 2 * pos - last_ctrl if last_ctrl is not None else pos.copy()
            p2, p3 = base + v[2:4], base + v[4:6]
            cur.extend(cubic(pos, p1, p2, p3))
            last_ctrl, pos = p2, p3
    finish()
    return polys


def rasterize_svg(svg_file, size):
    """Nonzero-winding coverage (0..1) of the icon at size x size pixels."""
    polys = [p for d in svg_path_data(svg_file.read_text()) for p in flatten(d)]
    n = size * SUPERSAMPLE
    scale = n / 24.0
    centers = (np.arange(n) + 0.5) / scale
    px, py = np.meshgrid(centers, centers)
    winding = np.zeros((n, n), dtype=np.int32)
    for poly in polys:
        a, b = poly, np.roll(poly, -1, axis=0)
        for (x0, y0), (x1, y1) in zip(a, b):
            if y0 == y1:
                continue
            up = y0 <= py
            crosses = np.where(y0 < y1, (y0 <= py) & (py < y1), (y1 <= py) & (py < y0))
            if not crosses.any():
                continue
            xi = x0 + (py - y0) * (x1 - x0) / (y1 - y0)
            hit = crosses & (xi > px)
            winding += np.where(hit, 1 if y1 > y0 else -1, 0)
            del up
    inside = (winding != 0).astype(np.float32)
    return inside.reshape(size, SUPERSAMPLE, size, SUPERSAMPLE).mean(axis=(1, 3))


# ----------------------------------------------------------------- packing
def pack4(coverage):
    """Coverage HxW (0..1) -> bytes, 4 bits per pixel, rows padded to bytes."""
    q = np.clip(np.rint(coverage * 15.0), 0, 15).astype(np.uint8)
    h, w = q.shape
    if w % 2:
        q = np.hstack([q, np.zeros((h, 1), np.uint8)])
    return bytes(((q[:, 0::2] << 4) | q[:, 1::2]).flatten())


def c_bytes(data, indent="    "):
    lines = []
    for k in range(0, len(data), 16):
        lines.append(indent + ",".join(f"0x{b:02X}" for b in data[k:k + 16]) + ",")
    return "\n".join(lines)


# ------------------------------------------------------------------- fonts
def render_font(ttf, size, chars):
    font = ImageFont.truetype(str(HERE / "fonts" / ttf), size)
    ascent, descent = font.getmetrics()
    glyphs, blob = [], bytearray()
    for ch in chars:
        advance = int(round(font.getlength(ch)))
        left, top, right, bottom = font.getbbox(ch, anchor="ls")
        w, h = max(0, right - left), max(0, bottom - top)
        if w == 0 or h == 0:
            glyphs.append((ch, 0, 0, 0, 0, advance, len(blob)))
            continue
        img = Image.new("L", (w, h), 0)
        ImageDraw.Draw(img).text((-left, -top), ch, font=font, fill=255, anchor="ls")
        cov = np.asarray(img, dtype=np.float32) / 255.0
        glyphs.append((ch, w, h, left, top, advance, len(blob)))
        blob += pack4(cov)
    return ascent, descent, glyphs, bytes(blob)


def main():
    h_lines = [
        "// Generated by tools/display_assets/gen_display_assets.py - do not edit.",
        "// Material Icons and Roboto, both Apache-2.0 (tools/display_assets/*/LICENSE.txt).",
        "#pragma once",
        "",
        "#include <stdint.h>",
        "",
        "// 4-bit alpha, two pixels per byte (high nibble = left), rows padded to bytes.",
        "typedef struct {",
        "    uint8_t width, height;",
        "    const uint8_t *alpha;",
        "} sb_icon_t;",
        "",
        "typedef struct {",
        "    uint8_t width, height;  // bitmap size; 0 for blank glyphs (space)",
        "    int8_t left, top;       // bitmap origin relative to pen x / baseline",
        "    uint8_t advance;",
        "    uint32_t offset;        // into sb_font_t.alpha",
        "} sb_glyph_t;",
        "",
        "typedef struct {",
        "    uint8_t first, count;   // contiguous character range",
        "    uint8_t ascent, descent;",
        "    const sb_glyph_t *glyphs;",
        "    const uint8_t *alpha;",
        "} sb_font_t;",
        "",
    ]
    c_lines = [
        "// Generated by tools/display_assets/gen_display_assets.py - do not edit.",
        '#include "signalbench_display_assets.h"',
        "",
    ]
    total = 0
    for name, svg, size in ICONS:
        data = pack4(rasterize_svg(HERE / "icons" / f"{svg}.svg", size))
        total += len(data)
        h_lines.append(f"extern const sb_icon_t sb_icon_{name}; // {svg}, {size}px")
        c_lines += [f"static const uint8_t icon_{name}_alpha[{len(data)}] = {{", c_bytes(data), "};",
                    f"const sb_icon_t sb_icon_{name} = {{{size}, {size}, icon_{name}_alpha}};", ""]
    h_lines.append("")
    for name, ttf, size, chars in FONTS:
        ascent, descent, glyphs, blob = render_font(ttf, size, chars)
        total += len(blob) + len(glyphs) * 12
        h_lines.append(f"extern const sb_font_t sb_font_{name}; // {ttf} {size}px")
        c_lines.append(f"static const uint8_t font_{name}_alpha[{max(1, len(blob))}] = {{")
        c_lines.append(c_bytes(blob))
        c_lines.append("};")
        c_lines.append(f"static const sb_glyph_t font_{name}_glyphs[{len(glyphs)}] = {{")
        for ch, w, h, left, top, adv, off in glyphs:
            c_lines.append(f"    {{{w},{h},{left},{top},{adv},{off}}}, // {ch!r}")
        c_lines.append("};")
        c_lines.append(f"const sb_font_t sb_font_{name} = {{{ord(chars[0])}, {len(chars)}, {ascent}, "
                       f"{descent}, font_{name}_glyphs, font_{name}_alpha}};")
        c_lines.append("")
    OUT_H.write_text("\n".join(h_lines) + "\n")
    OUT_C.write_text("\n".join(c_lines))
    print(f"wrote {OUT_C} and {OUT_H}: ~{total} bytes of const data")


if __name__ == "__main__":
    main()
