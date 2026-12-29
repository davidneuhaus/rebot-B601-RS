#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
et_floor_guard.py - LOCAL head-camera floor obstacle guard for E.T. (XLeRobot).

Pure Python 3.9 standard library (+ macOS built-in `sips` for JPEG decoding).
No cloud, no API tokens, no third-party packages. Never touches servos.

What it does
------------
Given one head-camera frame (head pan/tilt ~2048/2048 while driving), it decides
whether the floor directly ahead (~0.3-1.2 m) is free and returns
    signal = "floor_clear" | "slow" | "stop"
with a confidence, the obstacle regions (normalised image boxes) and an
approximate distance for each region.

Method (classical CV, ~10-30 ms per frame on an Apple M5 at 256 px width)
  1. Decode (BMP/PNG natively, JPEG via /usr/bin/sips -> BMP) and downscale to
     ~256 px width by box averaging.
  2. Learn the floor appearance from small patches in the lower trapezoid ahead
     of the robot (dominant colour cluster, robust to the robot's own body,
     laptop screens on the arms, and obstacles standing in the near field).
  3. Seed = pixels matching that floor model; grow the floor region to
     neighbours that change only gradually (adapts to lighting gradients,
     shadows and specular reflections on the laminate).
  4. Everything inside the driving corridor that the floor region did not reach
     is "non-floor". The robot's own body / arm screens (dark or white regions
     connected to the bottom image edge) are masked out.
  5. Connected non-floor blobs above a minimum size are obstacles; the bottom
     row of each blob (where it touches the floor) gives an approximate
     distance via a configurable row->metre table.
  6. Decision uses the nearest obstacle inside the corridor, with temporal
     hysteresis (FloorGuard) so single-frame flicker does not brake.

CLI
---
  python3 et_floor_guard.py IMAGE [IMAGE ...] [--debug-dir DIR] [--json]
  python3 et_floor_guard.py --bench IMAGE [--runs 30]
  python3 et_floor_guard.py --stream DIR_OR_GLOB [--hz 8]      (offline replay)

Integration hook for et_nav.py (later, not wired yet):
  import et_floor_guard
  guard = et_floor_guard.FloorGuard()
  res = guard.update(jpeg_bytes)          # or guard.update_path(path)
  res["signal"] in ("floor_clear", "slow", "stop")
"""
import argparse
import glob as globmod
import json
import os
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from collections import deque

VERSION = "floor_guard_v1"

DEFAULT_CONFIG = {
    "work_width": 256,
    # driving corridor trapezoid (fractions of image width/height)
    "roi_top": 0.45,          # far end of the analysed floor band
    "roi_bottom": 0.87,       # near end (below this the robot body dominates)
    "half_width_top": 0.15,
    "half_width_bottom": 0.38,
    "center_x": 0.50,
    # floor model / classification
    "seed_chroma": 0.045,
    "seed_dark": 0.35,
    "seed_bright": 2.1,
    "grow_chroma": 0.022,
    "grow_dark": 0.70,
    "grow_bright": 1.45,
    "max_drift": 0.13,
    "abs_dark": 14.0,
    # self (robot body) mask
    "self_dark": 22.0,
    "self_bright": 200.0,
    "self_top": 0.62,
    "screen_min_area": 200,
    "bottom_ignore": 0.885,   # rows below this are always ignored (robot body)
    # fixed masks of the robot's own front hardware (folded arms / wrist boards),
    # polygons in normalised image coords; dark obstacles rising above them stay visible
    "self_polygons": [
        [[0.10, 0.705], [0.37, 0.705], [0.37, 0.90], [0.10, 0.90]],
        [[0.63, 0.705], [0.90, 0.705], [0.90, 0.90], [0.63, 0.90]],
    ],
    # decision lanes: obstacle overlapping the centre lane -> stop/slow by distance;
    # obstacle only in the side bands of the corridor -> slow if closer than side_slow_distance_m
    "center_lane_top": 0.09,
    "center_lane_bottom": 0.19,
    "side_slow_distance_m": 0.70,
    "side_min_area_frac": 0.008,
    # obstacles
    "min_blob_frac": 0.0035,  # min blob area as fraction of corridor area
    "close_gap_px": 1,
    # dark horizontal strip cue (kitchen threshold strip / cable across the lane):
    # a row in the centre lane that is clearly darker than the rows 3 px above AND below
    "strip_dark_ratio": 0.72,
    "strip_min_frac": 0.60,
    # decision distances (metres, approximate)
    "stop_distance_m": 0.75,
    "slow_distance_m": 1.25,
    # row (fraction of image height) -> distance ahead of robot (m), linear interp.
    # Coarse default for head tilt ~2048; calibrate on the robot.
    "row_distance": [[0.45, 2.30], [0.50, 1.70], [0.55, 1.30], [0.60, 1.02],
                     [0.65, 0.82], [0.70, 0.66], [0.75, 0.54], [0.80, 0.44],
                     [0.85, 0.36], [0.90, 0.30]],
    # temporal hysteresis
    "stop_frames": 2,
    "slow_frames": 2,
    "clear_frames": 3,
}


# --------------------------------------------------------------------------
# image decoding (stdlib only)
# --------------------------------------------------------------------------

def _read_bmp(data):
    if data[:2] != b"BM":
        raise ValueError("not a BMP")
    offset = struct.unpack_from("<I", data, 10)[0]
    hsize = struct.unpack_from("<I", data, 14)[0]
    if hsize < 40:
        raise ValueError("unsupported BMP header")
    w, h = struct.unpack_from("<ii", data, 18)
    planes, bpp = struct.unpack_from("<HH", data, 26)
    comp = struct.unpack_from("<I", data, 30)[0]
    if comp not in (0, 3) or bpp not in (24, 32):
        raise ValueError("unsupported BMP format bpp=%d comp=%d" % (bpp, comp))
    top_down = h < 0
    h = abs(h)
    bpp_bytes = bpp // 8
    stride = ((w * bpp_bytes + 3) // 4) * 4
    rows = []
    for j in range(h):
        src = j if top_down else (h - 1 - j)
        base = offset + src * stride
        row = data[base:base + w * bpp_bytes]
        # BGR(A) -> RGB
        rgb = bytearray(w * 3)
        rgb[0::3] = row[2::bpp_bytes]
        rgb[1::3] = row[1::bpp_bytes]
        rgb[2::3] = row[0::bpp_bytes]
        rows.append(bytes(rgb))
    return w, h, b"".join(rows)


def _read_png(data):
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    pos = 8
    w = h = bd = ct = None
    idat = []
    palette = None
    while pos < len(data):
        ln = struct.unpack_from(">I", data, pos)[0]
        typ = data[pos + 4:pos + 8]
        chunk = data[pos + 8:pos + 8 + ln]
        pos += 12 + ln
        if typ == b"IHDR":
            w, h, bd, ct, comp, filt, inter = struct.unpack(">IIBBBBB", chunk)
            if bd != 8 or inter != 0:
                raise ValueError("only 8-bit non-interlaced PNG supported")
        elif typ == b"PLTE":
            palette = chunk
        elif typ == b"IDAT":
            idat.append(chunk)
        elif typ == b"IEND":
            break
    channels = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ct]
    raw = zlib.decompress(b"".join(idat))
    stride = w * channels
    out = bytearray(w * h * 3)
    prev = bytearray(stride)
    p = 0
    for y in range(h):
        ft = raw[p]
        p += 1
        line = bytearray(raw[p:p + stride])
        p += stride
        if ft == 1:
            for i in range(channels, stride):
                line[i] = (line[i] + line[i - channels]) & 255
        elif ft == 2:
            for i in range(stride):
                line[i] = (line[i] + prev[i]) & 255
        elif ft == 3:
            for i in range(stride):
                a = line[i - channels] if i >= channels else 0
                line[i] = (line[i] + ((a + prev[i]) >> 1)) & 255
        elif ft == 4:
            for i in range(stride):
                a = line[i - channels] if i >= channels else 0
                b = prev[i]
                c = prev[i - channels] if i >= channels else 0
                pp = a + b - c
                pa, pb, pc = abs(pp - a), abs(pp - b), abs(pp - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                line[i] = (line[i] + pr) & 255
        prev = line
        o = y * w * 3
        if ct == 2:
            out[o:o + w * 3] = line
        elif ct == 6:
            out[o::3] = line[0::4][:w] if False else bytes(line[0::4])
            out[o + 1::3] = bytes(line[1::4])
            out[o + 2::3] = bytes(line[2::4])
        elif ct == 0:
            out[o::3] = bytes(line)
            out[o + 1::3] = bytes(line)
            out[o + 2::3] = bytes(line)
        elif ct == 4:
            g = bytes(line[0::2])
            out[o::3] = g
            out[o + 1::3] = g
            out[o + 2::3] = g
        elif ct == 3:
            for x in range(w):
                idx = line[x] * 3
                out[o + 3 * x:o + 3 * x + 3] = palette[idx:idx + 3]
    return w, h, bytes(out)


def _jpeg_to_bmp_bytes(jpeg_bytes=None, path=None):
    sips = "/usr/bin/sips"
    if not os.path.exists(sips):
        raise RuntimeError("JPEG decoding needs macOS sips (or pass BMP/PNG)")
    tmpdir = tempfile.mkdtemp(prefix="et_floor_")
    try:
        src = path
        if src is None:
            src = os.path.join(tmpdir, "in.jpg")
            with open(src, "wb") as f:
                f.write(jpeg_bytes)
        dst = os.path.join(tmpdir, "out.bmp")
        r = subprocess.run([sips, "-s", "format", "bmp", src, "--out", dst],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if r.returncode != 0 or not os.path.exists(dst):
            raise RuntimeError("sips failed: %s" % r.stderr.decode("utf-8", "replace")[:200])
        with open(dst, "rb") as f:
            return f.read()
    finally:
        for n in os.listdir(tmpdir):
            try:
                os.unlink(os.path.join(tmpdir, n))
            except OSError:
                pass
        try:
            os.rmdir(tmpdir)
        except OSError:
            pass


def decode_image_bytes(data):
    """Return (w, h, rgb_bytes) for BMP, PNG or JPEG bytes."""
    if data[:2] == b"BM":
        return _read_bmp(data)
    if data[:8] == b"\x89PNG\r\n\x1a\n":
        return _read_png(data)
    if data[:2] == b"\xff\xd8":
        return _read_bmp(_jpeg_to_bmp_bytes(jpeg_bytes=data))
    raise ValueError("unsupported image format")


def load_image(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:2] == b"\xff\xd8" and os.path.exists("/usr/bin/sips"):
        return _read_bmp(_jpeg_to_bmp_bytes(path=path))
    return decode_image_bytes(data)


def write_png(path, w, h, rgb):
    def chunk(tag, payload):
        c = struct.pack(">I", len(payload)) + tag + payload
        return c + struct.pack(">I", zlib.crc32(tag + payload) & 0xffffffff)
    raw = bytearray()
    stride = w * 3
    for y in range(h):
        raw.append(0)
        raw += rgb[y * stride:(y + 1) * stride]
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def write_bmp(path, w, h, rgb):
    """24-bit BMP writer (used by tests / synthetic images)."""
    stride = ((w * 3 + 3) // 4) * 4
    pix = bytearray()
    for y in range(h - 1, -1, -1):
        row = rgb[y * w * 3:(y + 1) * w * 3]
        bgr = bytearray(w * 3)
        bgr[0::3] = row[2::3]
        bgr[1::3] = row[1::3]
        bgr[2::3] = row[0::3]
        bgr += b"\x00" * (stride - w * 3)
        pix += bgr
    hdr = b"BM" + struct.pack("<IHHI", 54 + len(pix), 0, 0, 54)
    hdr += struct.pack("<IiiHHIIiiII", 40, w, h, 1, 24, 0, len(pix), 2835, 2835, 0, 0)
    with open(path, "wb") as f:
        f.write(hdr + pix)


# --------------------------------------------------------------------------
# core analysis
# --------------------------------------------------------------------------

def _downscale(w, h, rgb, tw):
    if w <= tw:
        return w, h, rgb
    f = int(round(w / float(tw)))
    f = max(1, f)
    nw, nh = w // f, h // f
    out = bytearray(nw * nh * 3)
    if f >= 3:
        off = f // 2
        for y in range(nh):
            src = ((y * f + off) * w) * 3
            o = y * nw * 3
            for x in range(nw):
                i = src + (x * f + off) * 3
                out[o] = rgb[i]
                out[o + 1] = rgb[i + 1]
                out[o + 2] = rgb[i + 2]
                o += 3
        return nw, nh, bytes(out)
    n = f * f
    for y in range(nh):
        for x in range(nw):
            r = g = b = 0
            for dy in range(f):
                base = ((y * f + dy) * w + x * f) * 3
                for dx in range(f):
                    i = base + dx * 3
                    r += rgb[i]
                    g += rgb[i + 1]
                    b += rgb[i + 2]
            o = (y * nw + x) * 3
            out[o] = r // n
            out[o + 1] = g // n
            out[o + 2] = b // n
    return nw, nh, bytes(out)


def _features(w, h, rgb):
    F = []
    for y in range(h):
        row = []
        base = y * w * 3
        for x in range(w):
            i = base + x * 3
            r = rgb[i]
            g = rgb[i + 1]
            b = rgb[i + 2]
            s = r + g + b + 1e-6
            row.append((r / s, g / s, 0.2126 * r + 0.7152 * g + 0.0722 * b))
        F.append(row)
    # smooth over 3 rows to suppress laminate grain
    S = [F[0]]
    for y in range(1, h - 1):
        a, b_, c = F[y - 1], F[y], F[y + 1]
        S.append([((a[x][0] + b_[x][0] + c[x][0]) / 3.0,
                   (a[x][1] + b_[x][1] + c[x][1]) / 3.0,
                   (a[x][2] + b_[x][2] + c[x][2]) / 3.0) for x in range(w)])
    S.append(F[h - 1])
    return F, S


def _median(vals):
    v = sorted(vals)
    n = len(v)
    if n == 0:
        return 0.0
    if n % 2:
        return v[n // 2]
    return 0.5 * (v[n // 2 - 1] + v[n // 2])


class _Geom(object):
    def __init__(self, cfg, w, h):
        self.cfg = cfg
        self.w = w
        self.h = h
        self.y0 = int(cfg["roi_top"] * h)
        self.y1 = int(cfg["roi_bottom"] * h)
        self.bounds = []
        for y in range(h):
            if self.y0 <= y < self.y1:
                hw = self.half_width(y / float(h)) * w
                cx = cfg["center_x"] * w
                self.bounds.append((int(cx - hw + 0.5), int(cx + hw - 0.5)))
            else:
                self.bounds.append((1, 0))

    def half_width(self, yf):
        c = self.cfg
        t = (yf - c["roi_top"]) / max(1e-6, (c["roi_bottom"] - c["roi_top"]))
        t = max(0.0, min(1.0, t))
        return c["half_width_top"] + (c["half_width_bottom"] - c["half_width_top"]) * t


    def inside(self, x, y):
        lo, hi = self.bounds[y]
        return lo <= x <= hi

    def center_bounds(self, y):
        c = self.cfg
        yf = y / float(self.h)
        t = (yf - c["roi_top"]) / max(1e-6, (c["roi_bottom"] - c["roi_top"]))
        t = max(0.0, min(1.0, t))
        hw = (c["center_lane_top"] + (c["center_lane_bottom"] - c["center_lane_top"]) * t) * self.w
        cx = c["center_x"] * self.w
        return cx - hw, cx + hw


def _floor_reference(F, G):
    cfg = G.cfg
    w, h = G.w, G.h
    cells = []
    for cy in (0.60, 0.65, 0.70, 0.75, 0.80, 0.84):
        for cx in (0.22, 0.30, 0.38, 0.46, 0.54, 0.62, 0.70, 0.78):
            if abs(cx - cfg["center_x"]) > G.half_width(cy) + 0.08:
                continue
            vals = []
            for y in range(int((cy - 0.02) * h), int((cy + 0.02) * h)):
                if not (0 <= y < h):
                    continue
                for x in range(int((cx - 0.025) * w), int((cx + 0.025) * w)):
                    if 0 <= x < w:
                        vals.append(F[y][x])
            if not vals:
                continue
            mu = tuple(_median([v[k] for v in vals]) for k in range(3))
            cells.append(((cx, cy), mu))
    best = None
    for c, m in cells:
        if m[2] < 28 or m[2] > 225:
            continue
        grp = []
        for c2, m2 in cells:
            if not (28 <= m2[2] <= 225):
                continue
            if abs(m2[0] - m[0]) < 0.028 and abs(m2[1] - m[1]) < 0.028 and \
                    0.45 < (m2[2] + 4) / (m[2] + 4) < 2.2:
                grp.append((c2, m2))
        score = len(grp) + 0.5 * sum(c2[1] for c2, _ in grp)
        if best is None or score > best[0]:
            best = (score, grp)
    if not best or not cells:
        return None, 0.0
    grp = best[1]
    ref = tuple(_median([m[k] for _, m in grp]) for k in range(3))
    support = len(grp) / float(len(cells))
    return ref, support


def _point_in_poly(px, py, poly):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > py) != (yj > py):
            xint = (xj - xi) * (py - yi) / ((yj - yi) or 1e-9) + xi
            if px < xint:
                inside = not inside
        j = i
    return inside


def _self_mask(F, G):
    """Robot's own body parts.
    - fixed polygons for the folded-arm / wrist-board hardware in the lower corners
    - white arm laptop screens: bright, unsaturated regions connected to the bottom edge
    - bottom strip below bottom_ignore
    Dark obstacles are NOT flood-filled, so a dark object standing in front stays visible."""
    cfg = G.cfg
    w, h = G.w, G.h
    out = [[False] * w for _ in range(h)]
    for poly in cfg.get("self_polygons", []):
        ys = [p[1] for p in poly]
        for y in range(max(0, int(min(ys) * h)), min(h, int(max(ys) * h) + 1)):
            for x in range(w):
                if _point_in_poly((x + 0.5) / w, (y + 0.5) / h, poly):
                    out[y][x] = True
    # white arm laptop screens: large bright, unsaturated blobs in the lower centre
    bright = [[(F[y][x][2] > cfg["self_bright"] and abs(F[y][x][0] - 1 / 3) < 0.03
                and abs(F[y][x][1] - 1 / 3) < 0.03) for x in range(w)] for y in range(h)]
    scr = [[False] * w for _ in range(h)]
    screen_boxes = []
    for comp in _components(bright, w, h):
        if len(comp) < cfg["screen_min_area"]:
            continue
        ys = [p[1] for p in comp]
        xs = [p[0] for p in comp]
        top = min(ys) / float(h)
        bot = max(ys) / float(h)
        cx = (sum(xs) / float(len(xs))) / float(w)
        if top >= cfg["self_top"] - 0.02 and bot >= 0.80 and abs(cx - cfg["center_x"]) < 0.25:
            screen_boxes.append((min(xs), max(xs), min(ys), max(ys)))
            for x, y in comp:
                scr[y][x] = True
    # the dark gap between the two arm screens is robot too: mask the span
    # between detected screen blobs, from the highest screen top downwards
    if len(screen_boxes) >= 2:
        gx0 = min(b[0] for b in screen_boxes)
        gx1 = max(b[1] for b in screen_boxes)
        gy0 = min(b[2] for b in screen_boxes)
        for y in range(max(0, gy0 - 2), h):
            for x in range(max(0, gx0), min(w, gx1 + 1)):
                out[y][x] = True
    for y in range(h):
        for x in range(w):
            if scr[y][x]:
                for dy in (-2, -1, 0, 1, 2):
                    for dx in (-3, -2, -1, 0, 1, 2, 3):
                        if 0 <= x + dx < w and 0 <= y + dy < h:
                            out[y + dy][x + dx] = True
    yb = int(cfg["bottom_ignore"] * h)
    for y in range(yb, h):
        for x in range(w):
            out[y][x] = True
    return out


def _grow_floor(S, G, ref):
    cfg = G.cfg
    w, h = G.w, G.h

    def glob_ok(c):
        dc = ((c[0] - ref[0]) ** 2 + (c[1] - ref[1]) ** 2) ** 0.5
        lr = (c[2] + 3) / (ref[2] + 3)
        return dc <= cfg["seed_chroma"] and cfg["seed_dark"] <= lr <= cfg["seed_bright"] \
            and c[2] >= cfg["abs_dark"]

    floor = [[False] * w for _ in range(h)]
    q = deque()
    for y in range(int(0.62 * h), G.y1):
        for x in range(w):
            if G.inside(x, y) and glob_ok(S[y][x]):
                floor[y][x] = True
                q.append((x, y))
    seeds = len(q)
    while q:
        x, y = q.popleft()
        c = S[y][x]
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and G.inside(nx, ny) and not floor[ny][nx]:
                d = S[ny][nx]
                dcl = ((d[0] - c[0]) ** 2 + (d[1] - c[1]) ** 2) ** 0.5
                lrl = (d[2] + 3) / (c[2] + 3)
                if dcl <= cfg["grow_chroma"] and cfg["grow_dark"] <= lrl <= cfg["grow_bright"] \
                        and d[2] >= cfg["abs_dark"]:
                    dg = ((d[0] - ref[0]) ** 2 + (d[1] - ref[1]) ** 2) ** 0.5
                    if dg <= cfg["max_drift"]:
                        floor[ny][nx] = True
                        q.append((nx, ny))
    return floor, seeds


def _components(mask, w, h):
    seen = [[False] * w for _ in range(h)]
    comps = []
    for y in range(h):
        for x in range(w):
            if mask[y][x] and not seen[y][x]:
                q = deque([(x, y)])
                seen[y][x] = True
                pts = []
                while q:
                    cx, cy = q.popleft()
                    pts.append((cx, cy))
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            nx, ny = cx + dx, cy + dy
                            if 0 <= nx < w and 0 <= ny < h and mask[ny][nx] and not seen[ny][nx]:
                                seen[ny][nx] = True
                                q.append((nx, ny))
                comps.append(pts)
    return comps


def _detect_strip(F, G, selfm):
    """Detect a dark horizontal strip crossing the centre lane (e.g. threshold strip).
    Region growing can step over such thin, low-contrast strips because vertical
    smoothing turns them into gradual ramps; this cue compares rows +/-3 px."""
    cfg = G.cfg
    w, h = G.w, G.h
    best = None
    for y in range(G.y0 + 3, G.y1 - 3):
        lo, hi = G.center_bounds(y)
        xs = [x for x in range(int(lo), int(hi) + 1) if 0 <= x < w and not selfm[y][x]]
        if len(xs) < 6:
            continue
        dark = [x for x in xs if F[y][x][2] < cfg["strip_dark_ratio"] * F[y - 3][x][2]
                and F[y][x][2] < cfg["strip_dark_ratio"] * F[y + 3][x][2]]
        frac = len(dark) / float(len(xs))
        if frac >= cfg["strip_min_frac"] and (best is None or frac > best[1]):
            best = (y, frac, min(dark), max(dark))
    if best is None:
        return None
    y, frac, x0, x1 = best
    contact = (y + 2) / float(h)
    return {
        "lane": "center",
        "kind": "dark_strip",
        "bbox": [round(x0 / float(w), 3), round((y - 2) / float(h), 3),
                 round((x1 - x0 + 1) / float(w), 3), round(5 / float(h), 3)],
        "area_px": x1 - x0 + 1,
        "area_frac": round(frac, 4),
        "center_x": round((x0 + x1) / 2.0 / float(w), 3),
        "contact_row": round(contact, 3),
        "distance_m": round(row_to_distance(contact, cfg), 2),
        "side": "center",
    }


def row_to_distance(yf, cfg=None):
    cfg = cfg or DEFAULT_CONFIG
    tbl = cfg["row_distance"]
    if yf <= tbl[0][0]:
        return tbl[0][1]
    for (r0, d0), (r1, d1) in zip(tbl, tbl[1:]):
        if r0 <= yf <= r1:
            t = (yf - r0) / (r1 - r0)
            return d0 + t * (d1 - d0)
    return tbl[-1][1]


def analyze_rgb(w, h, rgb, config=None, debug_path=None, source=None):
    """Analyse an RGB image buffer. Returns result dict."""
    t0 = time.perf_counter()
    cfg = dict(DEFAULT_CONFIG)
    if config:
        cfg.update(config)
    ow, oh = w, h
    w, h, rgb = _downscale(w, h, rgb, int(cfg["work_width"]))
    G = _Geom(cfg, w, h)
    F, S = _features(w, h, rgb)
    ref, support = _floor_reference(F, G)
    result = {
        "version": VERSION,
        "source": source,
        "image_size": [ow, oh],
        "work_size": [w, h],
    }
    if ref is None:
        result.update({"signal": "slow", "confidence": 0.2, "obstacles": [],
                       "nearest_m": None, "reason": "floor_reference_not_found",
                       "floor_support": 0.0})
        result["latency_ms"] = round((time.perf_counter() - t0) * 1000, 1)
        return result
    selfm = _self_mask(F, G)
    floor, seeds = _grow_floor(S, G, ref)
    corridor = 0
    nonfloor = [[False] * w for _ in range(h)]
    floor_count = 0
    for y in range(G.y0, G.y1):
        for x in range(w):
            if not G.inside(x, y):
                continue
            if selfm[y][x]:
                continue
            corridor += 1
            if floor[y][x]:
                floor_count += 1
            else:
                nonfloor[y][x] = True
    # close small gaps: dilate then erode (3x3) to merge fragments
    dil = [row[:] for row in nonfloor]
    for y in range(G.y0, G.y1):
        for x in range(w):
            if nonfloor[y][x]:
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if 0 <= x + dx < w and 0 <= y + dy < h:
                            dil[y + dy][x + dx] = True
    closed = [[False] * w for _ in range(h)]
    for y in range(h):
        for x in range(w):
            if dil[y][x]:
                ok = True
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        nx, ny = x + dx, y + dy
                        if not (0 <= nx < w and 0 <= ny < h and dil[ny][nx]):
                            ok = False
                if ok:
                    closed[y][x] = True
    # keep closed pixels only where original nonfloor or adjacent to it, and inside corridor & not self
    merged = [[False] * w for _ in range(h)]
    for y in range(G.y0, G.y1):
        for x in range(w):
            if closed[y][x] and G.inside(x, y) and not selfm[y][x]:
                merged[y][x] = True
            elif nonfloor[y][x]:
                merged[y][x] = True
    comps = _components(merged, w, h)
    min_area = max(6, int(cfg["min_blob_frac"] * max(1, corridor)))
    obstacles = []
    for pts in comps:
        orig = [(x, y) for x, y in pts if nonfloor[y][x]]
        if len(orig) < min_area:
            continue
        xs = [p[0] for p in orig]
        ys = [p[1] for p in orig]
        x0, x1 = min(xs), max(xs)
        ytop, ybot = min(ys), max(ys)
        # contact row: bottom of blob; if blob touches ROI bottom, it is near
        contact_yf = (ybot + 1) / float(h)
        dist = row_to_distance(contact_yf, cfg)
        cx = (sum(xs) / float(len(xs))) / float(w)
        center_pts = []
        for x, y in orig:
            lo, hi = G.center_bounds(y)
            if lo <= x <= hi:
                center_pts.append((x, y))
        in_center = len(center_pts) >= max(4, 0.12 * len(orig))
        if in_center:
            contact_yf = (max(p[1] for p in center_pts) + 1) / float(h)
            dist = row_to_distance(contact_yf, cfg)
        obstacles.append({
            "lane": "center" if in_center else "side",
            "bbox": [round(x0 / float(w), 3), round(ytop / float(h), 3),
                     round((x1 - x0 + 1) / float(w), 3), round((ybot - ytop + 1) / float(h), 3)],
            "area_px": len(orig),
            "area_frac": round(len(orig) / float(max(1, corridor)), 4),
            "center_x": round(cx, 3),
            "contact_row": round(contact_yf, 3),
            "distance_m": round(dist, 2),
            "side": "left" if cx < cfg["center_x"] - 0.08 else ("right" if cx > cfg["center_x"] + 0.08 else "center"),
        })
    strip = _detect_strip(F, G, selfm)
    if strip is not None:
        obstacles.append(strip)
    obstacles.sort(key=lambda o: o["distance_m"])
    floor_frac = floor_count / float(max(1, corridor))
    center_obs = [o for o in obstacles if o["lane"] == "center"]
    side_obs = [o for o in obstacles if o["lane"] == "side"
                and o["area_frac"] >= cfg["side_min_area_frac"]]
    nearest = center_obs[0]["distance_m"] if center_obs else None
    nearest_any = obstacles[0]["distance_m"] if obstacles else None
    if nearest is not None and nearest <= cfg["stop_distance_m"]:
        signal = "stop"
    elif nearest is not None and nearest <= cfg["slow_distance_m"]:
        signal = "slow"
    else:
        signal = "floor_clear"
    if signal == "floor_clear" and side_obs and side_obs[0]["distance_m"] <= cfg["side_slow_distance_m"]:
        signal = "slow"
        result["reason"] = "side_obstacle_close"
    # confidence
    conf = 0.45 + 0.5 * min(1.0, support / 0.5)
    if floor_frac < 0.35:
        conf -= 0.15
    if seeds < 20:
        conf -= 0.2
        if signal == "floor_clear":
            signal = "slow"
            result["reason"] = "few_floor_seeds"
    conf = max(0.05, min(0.98, conf))
    result.update({
        "signal": signal,
        "confidence": round(conf, 2),
        "obstacles": obstacles,
        "nearest_m": nearest,
        "nearest_any_m": nearest_any,
        "floor_fraction": round(floor_frac, 3),
        "floor_support": round(support, 3),
        "floor_model": {"chroma_r": round(ref[0], 3), "chroma_g": round(ref[1], 3),
                        "luma": round(ref[2], 1)},
    })
    if debug_path:
        _write_debug(debug_path, w, h, rgb, G, merged, selfm, result, cfg)
        result["debug_png"] = debug_path
    result["latency_ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return result


def _write_debug(path, w, h, rgb, G, merged, selfm, result, cfg):
    """Annotated PNG cropped to the floor band (privacy: upper image cut away)."""
    top = max(0, int((cfg["roi_top"] - 0.03) * h))
    ch = h - top
    scale = 3
    out_w, out_h = w * scale, ch * scale
    buf = bytearray(out_w * out_h * 3)
    for y in range(ch):
        sy = y + top
        for x in range(w):
            i = (sy * w + x) * 3
            r, g, b = rgb[i], rgb[i + 1], rgb[i + 2]
            if merged[sy][x]:
                r, g, b = 255, g // 3, b // 3
            elif selfm[sy][x] and G.inside(x, sy):
                b = min(255, b // 2 + 110)
            elif not G.inside(x, sy) and G.y0 <= sy < G.y1:
                r, g, b = r * 2 // 3, g * 2 // 3, b * 2 // 3
            for dy in range(scale):
                for dx in range(scale):
                    o = ((y * scale + dy) * out_w + x * scale + dx) * 3
                    buf[o] = r
                    buf[o + 1] = g
                    buf[o + 2] = b

    def put(px, py, col):
        if 0 <= px < out_w and 0 <= py < out_h:
            o = (py * out_w + px) * 3
            buf[o], buf[o + 1], buf[o + 2] = col

    # corridor outline
    for y in range(G.y0, G.y1):
        hw = G.half_width(y / float(h))
        for xf in (cfg["center_x"] - hw, cfg["center_x"] + hw):
            px = int(xf * w * scale)
            py = (y - top) * scale
            for k in range(scale):
                put(px, py + k, (0, 255, 0))
    # obstacle boxes
    for ob in result["obstacles"]:
        bx, by, bw, bh = ob["bbox"]
        x0 = int(bx * w * scale)
        x1 = int((bx + bw) * w * scale)
        y0 = int((by * h - top) * scale)
        y1 = int(((by + bh) * h - top) * scale)
        col = (255, 230, 0) if ob["distance_m"] > cfg["stop_distance_m"] else (255, 0, 255)
        for x in range(x0, x1 + 1):
            for t in range(2):
                put(x, y0 + t, col)
                put(x, y1 - t, col)
        for y in range(y0, y1 + 1):
            for t in range(2):
                put(x0 + t, y, col)
                put(x1 - t, y, col)
    # signal banner
    col = {"floor_clear": (0, 200, 0), "slow": (255, 170, 0), "stop": (230, 0, 0)}[result["signal"]]
    for y in range(0, 10):
        for x in range(0, 60):
            put(x, y, col)
    write_png(path, out_w, out_h, bytes(buf))


def analyze_path(path, config=None, debug_path=None):
    t0 = time.perf_counter()
    w, h, rgb = load_image(path)
    res = analyze_rgb(w, h, rgb, config=config, debug_path=debug_path, source=path)
    res["latency_total_ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return res


def analyze_bytes(data, config=None, debug_path=None, source=None):
    t0 = time.perf_counter()
    w, h, rgb = decode_image_bytes(data)
    res = analyze_rgb(w, h, rgb, config=config, debug_path=debug_path, source=source)
    res["latency_total_ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return res


# --------------------------------------------------------------------------
# temporal guard + integration hook
# --------------------------------------------------------------------------

class FloorGuard(object):
    """Stateful wrapper with hysteresis. Feed frames in driving order.

    update(jpeg_or_png_or_bmp_bytes) -> dict (adds "raw_signal" and "stable_signal").
    The returned "signal" is the stable (hysteresis-filtered) signal.
    """

    def __init__(self, config=None):
        self.cfg = dict(DEFAULT_CONFIG)
        if config:
            self.cfg.update(config)
        self.state = "floor_clear"
        self.pending = None
        self.count = 0
        self.frames = 0

    def reset(self):
        self.state = "floor_clear"
        self.pending = None
        self.count = 0

    def _filter(self, raw):
        order = {"floor_clear": 0, "slow": 1, "stop": 2}
        if raw == self.state:
            self.pending = None
            self.count = 0
            return self.state
        if raw != self.pending:
            self.pending = raw
            self.count = 1
        else:
            self.count += 1
        if order[raw] > order[self.state]:
            need = self.cfg["stop_frames"] if raw == "stop" else self.cfg["slow_frames"]
        else:
            need = self.cfg["clear_frames"]
        if self.count >= need:
            self.state = raw
            self.pending = None
            self.count = 0
        return self.state

    def update_rgb(self, w, h, rgb, debug_path=None):
        res = analyze_rgb(w, h, rgb, config=self.cfg, debug_path=debug_path)
        return self._finish(res)

    def update(self, image_bytes, debug_path=None):
        res = analyze_bytes(image_bytes, config=self.cfg, debug_path=debug_path)
        return self._finish(res)

    def update_path(self, path, debug_path=None):
        res = analyze_path(path, config=self.cfg, debug_path=debug_path)
        return self._finish(res)

    def _finish(self, res):
        self.frames += 1
        raw = res["signal"]
        stable = self._filter(raw)
        res["raw_signal"] = raw
        res["signal"] = stable
        res["stable_signal"] = stable
        return res


_DEFAULT_GUARD = None


def floor_guard_hook(image=None, image_path=None, guard=None, debug_path=None):
    """Optional hook for et_nav.py.

    image: bytes of a head-camera frame (JPEG from the bridge snapshot, or BMP/PNG)
    image_path: alternatively a path to a saved frame
    guard: optional FloorGuard instance to keep hysteresis across calls
           (if None, a module-level guard is used)
    Returns dict with keys: signal ('floor_clear'|'slow'|'stop'), confidence,
    obstacles[{bbox, distance_m, ...}], nearest_m, latency_ms, ...
    Never moves any hardware. On error returns signal 'slow' with confidence 0.
    """
    global _DEFAULT_GUARD
    try:
        g = guard
        if g is None:
            if _DEFAULT_GUARD is None:
                _DEFAULT_GUARD = FloorGuard()
            g = _DEFAULT_GUARD
        if image is not None:
            return g.update(image, debug_path=debug_path)
        if image_path is not None:
            return g.update_path(image_path, debug_path=debug_path)
        raise ValueError("no image given")
    except Exception as e:  # fail safe: never crash the navigation loop
        return {"signal": "slow", "confidence": 0.0, "obstacles": [],
                "error": "%s: %s" % (type(e).__name__, e), "version": VERSION}


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def _expand(paths):
    out = []
    for p in paths:
        if os.path.isdir(p):
            for ext in ("*.jpg", "*.jpeg", "*.png", "*.bmp"):
                out += sorted(globmod.glob(os.path.join(p, ext)))
        elif any(ch in p for ch in "*?["):
            out += sorted(globmod.glob(p))
        else:
            out.append(p)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="E.T. local head-camera floor obstacle guard")
    ap.add_argument("images", nargs="*", help="image files, directories or globs")
    ap.add_argument("--debug-dir", help="write annotated floor-band PNG per image")
    ap.add_argument("--json", action="store_true", help="print full JSON per image")
    ap.add_argument("--config", help="JSON file overriding DEFAULT_CONFIG")
    ap.add_argument("--bench", action="store_true", help="measure latency")
    ap.add_argument("--runs", type=int, default=20)
    ap.add_argument("--stream", action="store_true", help="replay images in order through FloorGuard hysteresis")
    ap.add_argument("--no-hysteresis", action="store_true")
    args = ap.parse_args(argv)
    cfg = None
    if args.config:
        with open(args.config) as f:
            cfg = json.load(f)
    files = _expand(args.images)
    if not files:
        ap.error("no images")
    if args.debug_dir:
        os.makedirs(args.debug_dir, exist_ok=True)
    if args.bench:
        for p in files:
            w, h, rgb = load_image(p)
            analyze_rgb(w, h, rgb, config=cfg)
            ts = []
            tt = []
            for _ in range(args.runs):
                t0 = time.perf_counter()
                analyze_rgb(w, h, rgb, config=cfg)
                ts.append((time.perf_counter() - t0) * 1000)
                t0 = time.perf_counter()
                analyze_path(p, config=cfg)
                tt.append((time.perf_counter() - t0) * 1000)
            ts.sort()
            tt.sort()
            print(json.dumps({"image": p, "runs": args.runs,
                              "analysis_ms_median": round(ts[len(ts) // 2], 1),
                              "analysis_ms_p90": round(ts[int(len(ts) * 0.9)], 1),
                              "total_with_decode_ms_median": round(tt[len(tt) // 2], 1),
                              "total_with_decode_ms_p90": round(tt[int(len(tt) * 0.9)], 1)}))
        return 0
    guard = FloorGuard(cfg)
    for p in files:
        dbg = None
        if args.debug_dir:
            base = os.path.splitext(os.path.basename(p))[0]
            dbg = os.path.join(args.debug_dir, base + "_floor.png")
        if args.stream:
            res = guard.update_path(p, debug_path=dbg)
        else:
            res = analyze_path(p, config=cfg, debug_path=dbg)
        if args.json:
            print(json.dumps(res, ensure_ascii=False))
        else:
            obs = ", ".join("%s %.2fm %s" % (o["side"], o["distance_m"], o["bbox"]) for o in res["obstacles"][:4])
            extra = (" raw=" + res["raw_signal"]) if "raw_signal" in res else ""
            print("%-40s %-11s conf=%.2f nearest=%s %sms%s | %s" % (
                os.path.basename(p), res["signal"], res["confidence"],
                res.get("nearest_m"), res.get("latency_total_ms", res.get("latency_ms")), extra, obs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
