#!/usr/bin/env python3
"""checks that a screenshot png is a real rendered frame, not a blank window.

stdlib only (zlib), so the clean-machine smoke can run it with the system python.
decodes 8-bit rgb/rgba pngs (what bevy writes), samples a grid of pixels and
fails when the image is too small, mostly one colour or has almost no variance.

usage: png_check.py shot.png [--min-width W] [--min-height H]
prints one line of stats and exits 0 (ok) or 1 (blank or unreadable).
"""

import argparse
import struct
import sys
import zlib


def read_png(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a png file")
    pos = 8
    idat = []
    width = height = bit_depth = color_type = interlace = None
    while pos < len(data):
        (length,) = struct.unpack(">I", data[pos : pos + 4])
        kind = data[pos + 4 : pos + 8]
        body = data[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if kind == b"IHDR":
            width, height, bit_depth, color_type, _, _, interlace = struct.unpack(">IIBBBBB", body)
        elif kind == b"IDAT":
            idat.append(body)
        elif kind == b"IEND":
            break
    if width is None or height is None:
        raise ValueError("no IHDR chunk")
    if bit_depth != 8 or color_type not in (2, 6) or interlace != 0:
        raise ValueError(f"unsupported png (depth {bit_depth}, colour type {color_type}, interlace {interlace})")
    bpp = 3 if color_type == 2 else 4
    raw = zlib.decompress(b"".join(idat))
    stride = width * bpp
    rows = []
    prev = bytearray(stride)
    i = 0
    for _ in range(height):
        ftype = raw[i]
        line = bytearray(raw[i + 1 : i + 1 + stride])
        i += 1 + stride
        if ftype == 1:
            for x in range(bpp, stride):
                line[x] = (line[x] + line[x - bpp]) & 0xFF
        elif ftype == 2:
            for x in range(stride):
                line[x] = (line[x] + prev[x]) & 0xFF
        elif ftype == 3:
            for x in range(stride):
                left = line[x - bpp] if x >= bpp else 0
                line[x] = (line[x] + ((left + prev[x]) >> 1)) & 0xFF
        elif ftype == 4:
            for x in range(stride):
                a = line[x - bpp] if x >= bpp else 0
                b = prev[x]
                c = prev[x - bpp] if x >= bpp else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pred = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
                line[x] = (line[x] + pred) & 0xFF
        elif ftype != 0:
            raise ValueError(f"bad filter type {ftype}")
        rows.append(line)
        prev = line
    return width, height, bpp, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("png")
    ap.add_argument("--min-width", type=int, default=640)
    ap.add_argument("--min-height", type=int, default=360)
    args = ap.parse_args()
    try:
        width, height, bpp, rows = read_png(args.png)
    except (OSError, ValueError, zlib.error) as e:
        print(f"png_check: {args.png}: {e}")
        return 1
    # 64 x 36 sample grid
    samples = []
    for gy in range(36):
        y = min(height - 1, int((gy + 0.5) * height / 36))
        row = rows[y]
        for gx in range(64):
            x = min(width - 1, int((gx + 0.5) * width / 64))
            samples.append(tuple(row[x * bpp : x * bpp + 3]))
    counts = {}
    for s in samples:
        counts[s] = counts.get(s, 0) + 1
    top_share = max(counts.values()) / len(samples)
    luma = [0.299 * r + 0.587 * g + 0.114 * b for r, g, b in samples]
    mean = sum(luma) / len(luma)
    std = (sum((v - mean) ** 2 for v in luma) / len(luma)) ** 0.5
    stats = (
        f"{width}x{height}, {len(counts)} distinct colours in {len(samples)} samples, "
        f"top colour {top_share:.0%}, luma mean {mean:.1f} std {std:.1f}"
    )
    problems = []
    if width < args.min_width or height < args.min_height:
        problems.append(f"smaller than {args.min_width}x{args.min_height}")
    if len(counts) < 16:
        problems.append("fewer than 16 distinct colours")
    if top_share > 0.9:
        problems.append("one colour covers more than 90%")
    if std < 4:
        problems.append("almost no brightness variance")
    if problems:
        print(f"png_check: BLANK? {stats}: {'; '.join(problems)}")
        return 1
    print(f"png_check: ok, {stats}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
