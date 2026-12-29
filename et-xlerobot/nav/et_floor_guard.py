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
import math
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
    "side_slow_distance_m": 0.50,
    "side_min_area_frac": 0.015,
    "center_min_frac": 0.25,
    # obstacles
    "min_blob_frac": 0.0035,  # min blob area as fraction of corridor area
    "close_gap_px": 1,
    # dark horizontal strip cue (kitchen threshold strip / cable across the lane):
    # a row in the centre lane that is clearly darker than the rows 3 px above AND below
    "strip_dark_ratio": 0.72,
    "strip_min_frac": 0.60,
    # decision distances (metres, approximate)
    "stop_distance_m": 0.75,
    "slow_distance_m": 1.12,
    # row (fraction of image height) -> distance ahead of robot (m), linear interp.
    # Coarse default for head tilt ~2048; calibrate on the robot.
    "row_distance": [[0.45, 2.30], [0.50, 1.70], [0.55, 1.30], [0.60, 1.02],
                     [0.65, 0.82], [0.70, 0.66], [0.75, 0.54], [0.80, 0.44],
                     [0.85, 0.36], [0.90, 0.30]],
    # temporal hysteresis
    # sun / glare patches on the floor: high luma, low saturation, clearly brighter than
    # the floor model -> treated as floor, not as obstacle
    "glare_luma_ratio": 1.22,
    "glare_luma_add": 30.0,
    "glare_max_sat": 0.10,
    "glare_min_frac": 0.60,
    "stop_frames": 2,
    "slow_frames": 2,
    "clear_frames": 3,
    # D415 / camera mount geometry awareness (populated from ~/.et_camera.json when present)
    "calibration_uncertain": False,
    "nearest_visible_floor_m": None,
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
        try:
            import io
            from PIL import Image as _PILImage
            im = _PILImage.open(path) if path is not None else _PILImage.open(io.BytesIO(jpeg_bytes))
            im = im.convert("RGB")
            buf = io.BytesIO()
            im.save(buf, format="BMP")
            return buf.getvalue()
        except Exception:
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
    glare_regions = []
    glare_luma_min = max(float(ref[2]) * float(cfg.get("glare_luma_ratio", 1.22)),
                         float(ref[2]) + float(cfg.get("glare_luma_add", 30.0)))
    glare_max_sat = float(cfg.get("glare_max_sat", 0.10))
    glare_min_frac = float(cfg.get("glare_min_frac", 0.60))

    def _is_glare_px(x, y):
        cr, cg, lu = F[y][x]
        if lu < glare_luma_min:
            return False
        mn = min(cr, cg, 1.0 - cr - cg)
        sat = max(0.0, 1.0 - 3.0 * mn)
        return sat <= glare_max_sat

    for pts in comps:
        orig = [(x, y) for x, y in pts if nonfloor[y][x]]
        if len(orig) < min_area:
            continue
        glare_pts = sum(1 for x, y in orig if _is_glare_px(x, y))
        if glare_pts >= glare_min_frac * len(orig):
            # bright, unsaturated sunlight / glare patch on the floor: ignore as obstacle.
            # Dark or coloured parts (legs, shoes, objects) are not glare, so a blob that
            # is only partly bright keeps its non-glare pixels.
            rest = [(x, y) for x, y in orig if not _is_glare_px(x, y)]
            glare_regions.append(len(orig))
            if len(rest) < min_area:
                continue
            orig = rest
        xs = [p[0] for p in orig]
        ys = [p[1] for p in orig]
        x0, x1 = min(xs), max(xs)
        ytop, ybot = min(ys), max(ys)
        # contact row: bottom of blob; if blob touches ROI bottom, it is near
        contact_yf = (ybot + 1) / float(h)
        dist = row_to_distance(contact_yf, cfg)
        cx = (sum(xs) / float(len(xs))) / float(w)
        center_pts = []
        left_edge_pts = 0
        right_edge_pts = 0
        for x, y in orig:
            lo_c, hi_c = G.center_bounds(y)
            if lo_c <= x <= hi_c:
                center_pts.append((x, y))
            lo_o, hi_o = G.bounds[y]
            if x <= lo_o + 2:
                left_edge_pts += 1
            if x >= hi_o - 2:
                right_edge_pts += 1
        touches_side_edge = (left_edge_pts >= 4) or (right_edge_pts >= 4)
        center_frac = len(center_pts) / float(max(1, len(orig)))
        center_span_frac = 0.0
        if center_pts:
            c_ybot = max(p[1] for p in center_pts)
            lo_b, hi_b = G.center_bounds(c_ybot)
            band_xs = [p[0] for p in center_pts if p[1] >= c_ybot - 3]
            if band_xs:
                center_span_frac = (max(band_xs) - min(band_xs) + 1) / float(max(1, hi_b - lo_b + 1))
        # A different floor colour entering from the left/right corridor edge (e.g. dark
        # hallway tiles through an open door, mat/kitchen border at the side) must not
        # trigger a center-lane STOP.
        is_side_floor_region = (
            touches_side_edge
            and center_frac < 0.42
            and center_span_frac < 0.55
            and abs(cx - cfg["center_x"]) > 0.11
        )
        c_min_frac = float(cfg.get("center_min_frac", 0.25))
        in_center = (not is_side_floor_region) and (
            len(center_pts) >= max(6, int(c_min_frac * len(orig)))
            or (len(center_pts) >= 6 and center_span_frac >= 0.30)
        )
        if in_center:
            contact_yf = (max(p[1] for p in center_pts) + 1) / float(h)
            dist = row_to_distance(contact_yf, cfg)
        obs_entry = {
            "lane": "center" if in_center else "side",
            "bbox": [round(x0 / float(w), 3), round(ytop / float(h), 3),
                     round((x1 - x0 + 1) / float(w), 3), round((ybot - ytop + 1) / float(h), 3)],
            "area_px": len(orig),
            "area_frac": round(len(orig) / float(max(1, corridor)), 4),
            "center_x": round(cx, 3),
            "contact_row": round(contact_yf, 3),
            "distance_m": round(dist, 2),
            "side": "left" if cx < cfg["center_x"] - 0.08 else ("right" if cx > cfg["center_x"] + 0.08 else "center"),
        }
        if is_side_floor_region:
            obs_entry["kind"] = "floor_edge_region"
        obstacles.append(obs_entry)
    strip = _detect_strip(F, G, selfm)
    if strip is not None:
        obstacles.append(strip)
    obstacles.sort(key=lambda o: o["distance_m"])
    floor_frac = floor_count / float(max(1, corridor))
    center_obs = [o for o in obstacles if o["lane"] == "center"]
    side_obs = [o for o in obstacles if o["lane"] == "side"
                and o.get("kind") != "floor_edge_region"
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
    # Conservative fallback when camera mount pitch leaves a near-field blind spot (e.g. D415 horizontal)
    if cfg.get("calibration_uncertain"):
        conf = min(conf, 0.40)
        if signal == "floor_clear":
            signal = "slow"
            result["reason"] = "camera_blind_spot_tilt_needed"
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
        "glare_regions_ignored": len(glare_regions),
        "calibration_uncertain": bool(cfg.get("calibration_uncertain", False)),
        "nearest_visible_floor_m": cfg.get("nearest_visible_floor_m"),
    })
    if cfg.get("head_geometry") is not None or cfg.get("head_tilt_source"):
        result["head_geometry"] = cfg.get("head_geometry")
        result["head_tilt_source"] = cfg.get("head_tilt_source")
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
# HETX-97: LIVE integration (persistent head-camera stream + nav supervisor)
# --------------------------------------------------------------------------
import shutil
import threading
import urllib.request

LIVE_VERSION = "floor_guard_live_v1"
STREAM_DIR = "/tmp/et_cam_stream"
STREAM_BASE_URL = "http://127.0.0.1:8767"
LIVE_CONFIG_PATH = os.path.expanduser("~/.et_floor_guard.json")
CAMERA_CONFIG_PATH = os.path.expanduser("~/.et_camera.json")


def compute_row_distance_table(height_m, pitch_deg, vfov_deg=42.5):
    """Compute pinhole row (0..1) -> floor distance (m) table for a fixed head camera mount.
    pitch_deg < 0 means tilted downward (e.g. -35.0). Returns (table, nearest_visible_m)."""
    h = max(0.20, float(height_m))
    vfov = max(15.0, float(vfov_deg))
    pitch = float(pitch_deg)
    bottom_dep = -pitch + 0.5 * vfov
    nearest_m = round(h / math.tan(math.radians(bottom_dep)), 2) if bottom_dep > 1.0 else None
    tbl = []
    for row in (0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.95):
        dep = -pitch + (row - 0.5) * vfov
        if dep > 2.0:
            dist = round(h / math.tan(math.radians(dep)), 2)
            tbl.append([row, min(8.0, dist)])
    return tbl, nearest_m


def load_camera_geometry(path=None):
    """Read mount geometry from ~/.et_camera.json and return detector overrides if applicable."""
    p = path or CAMERA_CONFIG_PATH
    try:
        with open(p, "r", encoding="utf-8") as f:
            raw = json.load(f)
        if not isinstance(raw, dict):
            return {}
        mount = raw.get("mount") or {}
        if "height_m" not in mount or "pitch_deg" not in mount:
            return {}
        if mount.get("moves_with_head_tilt"):
            live = {}
            apply_live_head_geometry(live, mount)
            if live.get("head_geometry"):
                return live
            # head tilt unknown -> fall back to the static mount values below (conservative)
        tbl, nearest_m = compute_row_distance_table(
            mount["height_m"], mount["pitch_deg"], mount.get("vfov_deg", 42.5)
        )
        out = {"nearest_visible_floor_m": nearest_m}
        if len(tbl) >= 3:
            out["row_distance"] = tbl
        # If nearest visible floor is beyond ~0.90 m, near-field floor (0.3-0.9 m) is in a blind spot
        out["calibration_uncertain"] = bool(nearest_m is None or nearest_m > 0.90)
        if mount.get("moves_with_head_tilt"):
            out["calibration_uncertain"] = True
            out["head_tilt_source"] = "unknown"
        return out
    except Exception:
        return {}



# --------------------------------------------------------------------------
# HETX-99: D415 on the pan/tilt head -> geometry follows the live tilt servo (ID 8)
# --------------------------------------------------------------------------
HEAD_POSE_CACHE_PATH = os.path.expanduser("~/.et_head_pose.json")
HEAD_POSE_URL = "http://127.0.0.1:8767/api/head"
TICKS_PER_DEG = 4096.0 / 360.0
_HEAD_POSE_PROVIDER = None   # set by et_bridge.py (same process): callable -> dict(pan, tilt, source)


def set_head_pose_provider(fn):
    """Bridge registers a reader that returns the live (or cached) head pose."""
    global _HEAD_POSE_PROVIDER
    _HEAD_POSE_PROVIDER = fn


def read_head_pose(max_cache_age_s=None):
    """Current head pose {pan, tilt, source}. Prefers the bridge provider (live read if the
    serial bus is free, else bridge cache), then the bridge HTTP API, then the cache file."""
    fn = _HEAD_POSE_PROVIDER
    if fn is not None:
        try:
            pose = fn()
            if pose and pose.get("tilt") is not None:
                return pose
        except Exception:
            pass
    else:
        try:
            d = _http_json(HEAD_POSE_URL, timeout=0.6)
            if isinstance(d, dict) and d.get("tilt") is not None:
                return d
        except Exception:
            pass
    try:
        with open(HEAD_POSE_CACHE_PATH, "r", encoding="utf-8") as f:
            d = json.load(f)
        if isinstance(d, dict) and d.get("tilt") is not None:
            if max_cache_age_s is not None and time.time() - float(d.get("t_unix", 0)) > max_cache_age_s:
                return None
            d.setdefault("source", "cache_file")
            return d
    except Exception:
        pass
    return None


def tilt_ticks_to_down_deg(tilt_ticks, zero_ticks=1850):
    """STS3215: 4096 ticks = 360 deg. ID 8: HIGHER ticks = tilt DOWN (verified 24.12.2026).
    Returns degrees below the straight-ahead zero (positive = looking down)."""
    return (float(tilt_ticks) - float(zero_ticks)) / TICKS_PER_DEG


def head_tilt_geometry(mount, tilt_ticks):
    """Camera pitch/height for the D415 sitting on the pan/tilt head.
    pitch_deg < 0 = optical axis down (convention of compute_row_distance_table).
    The camera sits `camera_above_tilt_axis_m` above and `camera_forward_of_tilt_axis_m`
    in front of the tilt axis; both rotate with the head."""
    zero = float(mount.get("tilt_zero_ticks", 1850))
    off = float(mount.get("mount_pitch_offset_deg", 0.0))
    down = tilt_ticks_to_down_deg(tilt_ticks, zero) - off   # offset > 0: camera looks higher than head
    pitch = -down
    axis_h = float(mount.get("tilt_axis_height_m", 0.79))
    up = float(mount.get("camera_above_tilt_axis_m", 0.058))
    fwd = float(mount.get("camera_forward_of_tilt_axis_m", 0.02))
    th = math.radians(down)
    height = axis_h + up * math.cos(th) - fwd * math.sin(th)
    forward = fwd * math.cos(th) + up * math.sin(th)
    return {"pitch_deg": round(pitch, 2), "height_m": round(height, 3),
            "forward_of_axis_m": round(forward, 3), "tilt_ticks": int(tilt_ticks),
            "down_deg": round(down, 2)}


def _load_mount(path=None):
    try:
        with open(path or CAMERA_CONFIG_PATH, "r", encoding="utf-8") as f:
            raw = json.load(f)
        m = raw.get("mount") if isinstance(raw, dict) else None
        return m if isinstance(m, dict) else {}
    except Exception:
        return {}


def apply_live_head_geometry(cfg, mount=None, pose=None):
    """Update detector cfg dict in place from the live head tilt. Returns info dict or None."""
    mount = _load_mount() if mount is None else mount
    if not mount.get("moves_with_head_tilt"):
        return None
    pose = read_head_pose() if pose is None else pose
    if not pose or pose.get("tilt") is None:
        cfg["calibration_uncertain"] = True
        cfg["head_tilt_source"] = "unknown"
        return {"head_tilt_source": "unknown"}
    g = head_tilt_geometry(mount, pose["tilt"])
    tbl, nearest_m = compute_row_distance_table(g["height_m"], g["pitch_deg"], mount.get("vfov_deg", 42.5))
    # distances are measured from the camera; shift to the robot centre / tilt axis
    shift = g["forward_of_axis_m"]
    tbl = [[r, round(max(0.05, d + shift), 2)] for r, d in tbl]
    if nearest_m is not None:
        nearest_m = round(nearest_m + shift, 2)
    cfg["nearest_visible_floor_m"] = nearest_m
    if len(tbl) >= 3:
        cfg["row_distance"] = tbl
    cfg["calibration_uncertain"] = bool(nearest_m is None or nearest_m > 0.90)
    cfg["head_tilt_source"] = pose.get("source", "unknown")
    cfg["head_geometry"] = g
    if pose.get("pan") is not None:
        cfg["head_pan_ticks"] = int(pose["pan"])
    return dict(g, head_tilt_source=cfg["head_tilt_source"], nearest_visible_floor_m=nearest_m)


def fuse_depth_obstacles(result, depth_obstacles, stop_m=0.75, slow_m=1.12):
    """Optional hook: fuse 3D depth obstacles from et_realsense.RealSenseD415.depth_obstacles()
    into a FloorGuard frame result when depth.enabled is active."""
    if not depth_obstacles:
        return result
    corridor = [p for p in depth_obstacles if abs(p.get("y_m", 0.0)) <= 0.28 and p.get("x_m", 9.9) >= 0.15]
    if not corridor:
        return result
    nearest_d = min(p["x_m"] for p in corridor)
    out = dict(result)
    out["depth_nearest_m"] = round(nearest_d, 3)
    if nearest_d <= stop_m:
        out["signal"] = "stop"
        out["reason"] = "depth_obstacle_stop"
    elif nearest_d <= slow_m and out.get("signal") == "floor_clear":
        out["signal"] = "slow"
        out["reason"] = "depth_obstacle_slow"
    return out
LIVE_LOG_DIR = os.path.expanduser("~/et_floor_guard_work/last_drive")

LIVE_DEFAULTS = {
    "enabled": True,
    "poll_hz": 5.0,
    "slow_scale": 0.5,
    "stale_unknown_s": 0.6,
    "stale_slow_s": 2.0,
    "side_brush_m": 0.40,
    "side_speed_scale": 0.7,
    "side_steer_deg": 10.0,
    "home_dock_radius_m": 0.5,
    "stop_distance_m": 0.75,
    "slow_distance_m": 1.25,
    "log_frames": False,
    "log_max_frames": 400,
    "stream_width": 384,
    "stream_fps": 10,
    # detector overrides (passed to FloorGuard)
    "detector": {},
}


def load_live_config(path=None):
    cfg = dict(LIVE_DEFAULTS)
    cfg["detector"] = dict(LIVE_DEFAULTS.get("detector") or {})
    # Merge D415 mount geometry from ~/.et_camera.json as base detector calibration
    geom = load_camera_geometry()
    if geom:
        cfg["detector"].update(geom)
    p = path or LIVE_CONFIG_PATH
    try:
        with open(p, "r", encoding="utf-8") as f:
            raw = json.load(f)
        if isinstance(raw, dict):
            for k, v in raw.items():
                if k == "detector" and isinstance(v, dict):
                    cfg["detector"].update(v)
                elif k in cfg:
                    cfg[k] = v
    except Exception:
        pass
    return cfg


def _http_json(url, timeout=3.0):
    req = urllib.request.Request(url, headers={"Host": "127.0.0.1:8767"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


class StreamFrameSource(object):
    """Reads the latest frame written by the bridge-owned persistent stream helper.

    start()/stop() talk to the bridge's local HTTP API (127.0.0.1:8767), so the Swift
    helper is always a child of the bridge process (same camera permission context).
    Falls back to the bridge snapshot helper (/tmp/et_cam_snap) if the stream fails.
    """

    def __init__(self, stream_dir=STREAM_DIR, base_url=STREAM_BASE_URL, allow_snapshot_fallback=True,
                 snapshot_period_s=2.5):
        self.dir = stream_dir
        self.base = base_url.rstrip("/")
        self.allow_snapshot_fallback = allow_snapshot_fallback
        self.snapshot_period_s = snapshot_period_s
        self.mode = None
        self.started = False
        self.last_seq = None
        self.last_snapshot_t = 0.0
        self.info = {}
        self.errors = []

    def start(self, wait_s=6.0):
        # The root D415 server owns the head camera and serves colour itself.
        # Starting the UVC helper in parallel only waits for a timeout.
        try:
            saved_seq = getattr(self, "_ds_seq", None)
            self._ds_seq = None
            first = self._read_depth_server_color()
            self._ds_seq = saved_seq
        except Exception:
            first = None
        if first is not None:
            self.mode = "depth_server_color"
            self.started = True
            self._ds_last_ok = time.monotonic()
            return True
        try:
            r = _http_json(self.base + "/api/camstream/start", timeout=max(3.0, wait_s + 4.0))
            self.info = r
            if r.get("ok") and r.get("running"):
                self.mode = "stream"
                self.started = True
                return True
            self.errors.append("stream: %s" % str(r.get("error") or r)[:160])
        except Exception as e:
            self.errors.append("stream: %s: %s" % (type(e).__name__, e))
        if self.allow_snapshot_fallback and os.access("/tmp/et_cam_snap", os.X_OK):
            self.mode = "snapshot"
            self.started = True
            return True
        self.mode = None
        return False

    def status(self):
        try:
            return _http_json(self.base + "/api/camstream/status", timeout=2.0)
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def stop(self):
        if self.mode == "depth_server_color":
            self.started = False
            return
        if self.mode == "stream" or self.started:
            try:
                _http_json(self.base + "/api/camstream/stop", timeout=3.0)
            except Exception:
                pass
        self.started = False

    def _read_stream(self):
        meta_p = os.path.join(self.dir, "latest.json")
        try:
            with open(meta_p, "r") as f:
                meta = json.load(f)
        except Exception:
            return None
        seq = meta.get("seq")
        if seq == self.last_seq:
            return None
        for name in ("latest.bmp", "latest.jpg"):
            p = os.path.join(self.dir, name)
            try:
                with open(p, "rb") as f:
                    data = f.read()
            except Exception:
                continue
            if len(data) < 100:
                continue
            if name.endswith(".bmp") and data[:2] != b"BM":
                continue
            self.last_seq = seq
            age = max(0.0, time.time() - float(meta.get("t_unix", 0.0)))
            return {"data": data, "seq": seq, "age_s": age, "source": "stream",
                    "stream_fps": meta.get("fps")}
        return None

    def _read_snapshot(self):
        now = time.monotonic()
        if now - self.last_snapshot_t < self.snapshot_period_s:
            return None
        self.last_snapshot_t = now
        uid = "auto"
        try:
            st = self.status()
            uid = st.get("head_uid") or "auto"
        except Exception:
            pass
        fd, out = tempfile.mkstemp(prefix="et_fg_snap_", suffix=".jpg")
        os.close(fd)
        try:
            r = subprocess.run(["/tmp/et_cam_snap", uid, out], stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, timeout=8)
            if r.returncode != 0:
                self.errors.append("snapshot rc=%s" % r.returncode)
                return None
            with open(out, "rb") as f:
                data = f.read()
        except Exception as e:
            self.errors.append("snapshot: %s" % e)
            return None
        finally:
            try:
                os.unlink(out)
            except OSError:
                pass
        self.last_seq = (self.last_seq or 0) + 1
        return {"data": data, "seq": self.last_seq, "age_s": 0.0, "source": "snapshot"}

    def _read_depth_server_color(self):
        """Colour JPEG from the root D415 depth server, if it is running (UVC is blocked then)."""
        now = time.monotonic()
        if now - getattr(self, "_ds_check_t", -99) > 2.0 or getattr(self, "_ds_up", False):
            pass
        try:
            req = urllib.request.Request("http://127.0.0.1:8769/api/color/latest",
                                         headers={"Host": "127.0.0.1:8769"})
            with urllib.request.urlopen(req, timeout=0.6) as r:
                if r.status != 200:
                    return None
                age = float(r.headers.get("X-Age") or 0)
                seq = int(r.headers.get("X-Seq") or 0)
                data = r.read()
            if age > 2.0 or len(data) < 100:
                return None
            if seq == getattr(self, "_ds_seq", None):
                return None
            self._ds_seq = seq
            return {"data": data, "seq": seq, "age_s": age, "source": "depth_server_color"}
        except Exception:
            return None

    def read_new(self):
        fr = self._read_depth_server_color()
        if fr is not None:
            self._ds_last_ok = time.monotonic()
            return fr
        if self.mode == "depth_server_color":
            if time.monotonic() - getattr(self, "_ds_last_ok", 0.0) < 1.0:
                return None
            # Depth server went away: fall back to the usual snapshot source.
            if self.allow_snapshot_fallback and os.access("/tmp/et_cam_snap", os.X_OK):
                self.mode = "snapshot"
                self.errors.append("depth server colour unavailable; switched to snapshot")
            else:
                return None
        if self.mode == "stream":
            fr = self._read_stream()
            if fr is None:
                # stream died? check status occasionally
                return None
            return fr
        if self.mode == "snapshot":
            return self._read_snapshot()
        return None


class LiveFloorGuard(object):
    """Background worker: polls the latest head-camera frame at ~poll_hz, analyses it
    locally and keeps the newest decision. The control loop only calls decide()."""

    def __init__(self, config=None, source=None, log_dir=None, clock=None):
        self.cfg = dict(LIVE_DEFAULTS)
        self.cfg.update(config or load_live_config())
        det = dict(self.cfg.get("detector") or {})
        det.setdefault("stop_distance_m", self.cfg["stop_distance_m"])
        det.setdefault("slow_distance_m", self.cfg["slow_distance_m"])
        self.guard = FloorGuard(det)
        self.source = source if source is not None else StreamFrameSource()
        self.log_dir = log_dir or LIVE_LOG_DIR
        self.clock = clock or time.monotonic
        self.lock = threading.Lock()
        self.latest = None          # dict(result, t_frame, seq)
        self.thread = None
        self.stop_evt = threading.Event()
        self.started_ok = False
        self.start_error = None
        self.stats = {"frames_processed": 0, "latency_ms_sum": 0.0, "latency_ms_max": 0.0,
                      "raw_counts": {"floor_clear": 0, "slow": 0, "stop": 0},
                      "errors": 0, "decisions": {}, "logged_frames": 0}
        self.last_signal = None
        self.t_started = None
        self.first_frame_t = None

    # ---- lifecycle ----
    def start(self):
        self.t_started = self.clock()
        if self.cfg.get("log_frames"):
            try:
                if os.path.isdir(self.log_dir):
                    shutil.rmtree(self.log_dir)
                os.makedirs(self.log_dir)
            except Exception:
                pass
        try:
            self.started_ok = bool(self.source.start())
        except Exception as e:
            self.started_ok = False
            self.start_error = str(e)
        if not self.started_ok and self.start_error is None:
            self.start_error = "; ".join(getattr(self.source, "errors", []) or ["no frame source"])[:200]
        self.thread = threading.Thread(target=self._run, name="et-floor-guard", daemon=True)
        self.thread.start()
        return self.started_ok

    def stop(self):
        self.stop_evt.set()
        if self.thread is not None:
            self.thread.join(timeout=3.0)
        try:
            self.source.stop()
        except Exception:
            pass

    def _run(self):
        period = 1.0 / max(1.0, float(self.cfg.get("poll_hz", 5.0)))
        while not self.stop_evt.is_set():
            t0 = self.clock()
            try:
                fr = self.source.read_new()
            except Exception:
                fr = None
            if fr is not None:
                self._process(fr)
            dt = self.clock() - t0
            self.stop_evt.wait(max(0.005, period - dt))

    def _process(self, fr):
        dbg = None
        if self.cfg.get("log_frames") and self.stats["logged_frames"] < int(self.cfg.get("log_max_frames", 400)):
            dbg = os.path.join(self.log_dir, "f%04d.png" % (self.stats["frames_processed"] + 1))
        try:
            apply_live_head_geometry(self.guard.cfg)   # HETX-99: follow live head tilt
        except Exception:
            pass
        t0 = time.perf_counter()
        res = floor_guard_hook(image=fr["data"], guard=self.guard, debug_path=dbg)
        lat = (time.perf_counter() - t0) * 1000.0
        now = self.clock()
        t_frame = now - float(fr.get("age_s", 0.0))
        with self.lock:
            self.latest = {"res": res, "t_frame": t_frame, "seq": fr.get("seq"),
                           "source": fr.get("source"), "latency_ms": lat}
            s = self.stats
            s["frames_processed"] += 1
            s["latency_ms_sum"] += lat
            s["latency_ms_max"] = max(s["latency_ms_max"], lat)
            raw = res.get("raw_signal", res.get("signal", "slow"))
            if res.get("error"):
                s["errors"] += 1
            s["raw_counts"][raw] = s["raw_counts"].get(raw, 0) + 1
            if dbg and res.get("debug_png"):
                s["logged_frames"] += 1
            if self.first_frame_t is None:
                self.first_frame_t = now
        if dbg and res.get("debug_png"):
            try:
                with open(os.path.join(self.log_dir, "f%04d.json" % self.stats["frames_processed"]), "w") as f:
                    json.dump({k: res.get(k) for k in ("signal", "raw_signal", "nearest_m", "obstacles", "reason")}, f)
            except Exception:
                pass

    # ---- decision for the control loop (never blocks on camera/analysis) ----
    def decide(self, guard_dir, near_home=False, goal_dist_m=None):
        out = self._decide_rgb(guard_dir, near_home=near_home, goal_dist_m=goal_dist_m)
        if guard_dir == "forward":
            try:
                out = self._apply_depth(out, near_home=near_home, goal_dist_m=goal_dist_m)
            except Exception:
                pass
        if out.get("action") == "slow":
            try:
                sc = float(out.get("speed_scale", 0.5))
            except (TypeError, ValueError):
                sc = 0.5
            floor = 0.35 if out.get("depth_slow") or str(out.get("reason") or "").startswith("depth_") else 0.5
            if not math.isfinite(sc) or sc < floor:
                out["speed_scale"] = floor
        return out

    def _decide_rgb(self, guard_dir, near_home=False, goal_dist_m=None):
        out = {"action": "none", "speed_scale": 1.0, "steer_deg": 0.0}
        if guard_dir != "forward":
            out["reason"] = "ignored_" + str(guard_dir)
            return out
        now = self.clock()
        with self.lock:
            latest = dict(self.latest) if self.latest else None
        if latest is None:
            ref = self.first_frame_t or self.t_started or now
            if now - ref > float(self.cfg["stale_slow_s"]):
                out.update(action="slow", speed_scale=float(self.cfg["slow_scale"]), reason="camera_no_frames")
            else:
                out["reason"] = "camera_warming_up"
            self._count(out)
            return out
        age = now - latest["t_frame"]
        res = latest["res"]
        out["age_s"] = round(age, 3)
        out["frame_seq"] = latest.get("seq")
        if age > float(self.cfg["stale_unknown_s"]):
            if age > float(self.cfg["stale_slow_s"]):
                out.update(action="slow", speed_scale=float(self.cfg["slow_scale"]), reason="camera_stale")
            else:
                out["reason"] = "camera_frame_old"
            self._count(out)
            return out
        sig = res.get("signal", "slow")
        obs = list(res.get("obstacles") or [])
        center = [o for o in obs if o.get("lane") == "center"]
        side = [o for o in obs if o.get("lane") == "side" and o.get("kind") != "floor_edge_region"]
        dock = bool(near_home and goal_dist_m is not None
                    and goal_dist_m <= float(self.cfg["home_dock_radius_m"]))
        stop_d = float(self.cfg["stop_distance_m"])
        slow_d = float(self.cfg["slow_distance_m"])
        if dock:
            # near home (glass wall / shelf): only centre-lane floor obstacles count
            nc = min([o["distance_m"] for o in center], default=None)
            if nc is not None and nc <= stop_d and res.get("raw_signal") == "stop":
                sig = "stop"
            elif nc is not None and nc <= slow_d:
                sig = "slow"
            else:
                sig = "floor_clear"
            out["home_dock_center_only"] = True
        out["signal"] = sig
        out["nearest_m"] = res.get("nearest_m")
        if sig == "stop":
            out.update(action="stop", reason="camera_floor_obstacle",
                       obstacles=[{k: o.get(k) for k in ("lane", "side", "distance_m", "center_x", "bbox", "kind")}
                                  for o in obs[:4]])
            self._count(out)
            return out
        if sig == "slow":
            out.update(action="slow", speed_scale=float(self.cfg["slow_scale"]),
                       reason=res.get("reason") or "camera_slow")
        # side lanes: something E.T. could brush -> slow + steer away
        if not dock:
            brush = float(self.cfg["side_brush_m"])
            close = [o for o in side if o.get("distance_m", 9) <= brush]
            if close:
                o = min(close, key=lambda o: o["distance_m"])
                steer = float(self.cfg["side_steer_deg"])
                if o.get("side") == "left":
                    steer = -steer
                elif o.get("side") != "right":
                    steer = 0.0
                out["speed_scale"] = min(out["speed_scale"], float(self.cfg["side_speed_scale"]))
                out["steer_deg"] = steer
                if out["action"] == "none":
                    out["action"] = "slow"
                out["side_obstacle"] = {"side": o.get("side"), "distance_m": o.get("distance_m")}
                out["reason"] = "camera_side_obstacle"
        self._count(out)
        return out

    def _count(self, out):
        key = out.get("action", "none")
        if key == "none":
            key = "clear" if out.get("signal") == "floor_clear" else out.get("reason", "none")
        d = self.stats["decisions"]
        d[key] = d.get(key, 0) + 1
        self.last_signal = out.get("signal") or out.get("reason")

    def note_motion(self, s9, s10):
        """Record wheel commands so remembered obstacles move with the robot."""
        mem = getattr(self, "_depth_memory", None)
        if mem is None:
            import et_depth_corridor
            mem = et_depth_corridor.Memory(clock=self.clock if hasattr(self, "clock") else time.monotonic)
            self._depth_memory = mem
        mem.advance()

    def set_applied_motion(self, s9, s10):
        mem = getattr(self, "_depth_memory", None)
        if mem is not None:
            mem.cmd = (float(s9), float(s10))

    def _apply_depth(self, out, near_home=False, goal_dist_m=None):
        """Fuse D415 depth into the camera decision using a robot-width 3D corridor.
        Depth may add stop/slow, never relaxes an RGB stop."""
        try:
            import et_realsense
            try:
                import et_depth_corridor
            except ImportError:
                import sys as _sys
                _here = os.path.dirname(os.path.abspath(__file__))
                if _here not in _sys.path:
                    _sys.path.insert(0, _here)
                import et_depth_corridor
        except Exception:
            return out
        cfg = et_realsense.load_camera_config()
        dcfg = cfg.get("depth") or {}
        if not dcfg.get("enabled", False):
            return out
        mem = getattr(self, "_depth_memory", None)
        if mem is None:
            mem = et_depth_corridor.Memory(clock=getattr(self, "clock", time.monotonic))
            self._depth_memory = mem
        latest, legacy = et_depth_corridor.fetch(cfg)
        age = None
        valid = None
        if legacy is not None:
            dd = et_realsense.depth_decision(legacy, stop_m=float(dcfg.get("stop_m", 0.60)),
                                             slow_m=float(dcfg.get("slow_m", 1.00)))
            age = legacy.get("age_s")
            valid = legacy.get("valid_fraction")
        elif latest is not None:
            key = (latest.get("seq"), latest.get("t_unix"))
            if key[0] is not None and key == mem.last_key and mem.last_analysis is not None:
                analysis = mem.last_analysis
            else:
                analysis = et_depth_corridor.analyze(latest, cfg)
                analysis["t_unix"] = latest.get("t_unix")
                mem.update(analysis)
            dd = mem.decide(analysis["settings"], frame_available=True)
            if analysis["valid_fraction"] < 0.15 and dd["action"] == "none":
                dd = dict(dd, reason="depth_low_coverage")
            if analysis.get("close_unknown") and dd.get("action") != "stop":
                dd = dict(dd, action="slow", reason="depth_unknown_close",
                          close_invalid_fraction=analysis.get("close_invalid_fraction"))
            dd["floor_fitted"] = analysis.get("floor_fitted")
            dd["pitch_correction_deg"] = analysis.get("pitch_correction_deg")
            dd["self_masked_points"] = analysis.get("self_masked_points")
            age = latest.get("age_s")
            valid = analysis.get("valid_fraction")
        else:
            if mem.cells:
                # Keep protecting the robot with previously seen obstacles if depth drops out.
                dd = mem.decide(et_depth_corridor.settings(cfg), frame_available=False)
            else:
                self.depth_stop_count = 0
                out["depth"] = {"available": False}
                return out
        if dd is None:
            return out
        available = latest is not None or legacy is not None
        out["depth"] = dict(dd, available=available, age_s=age, valid_fraction=valid)
        stats = getattr(self, "stats", None)
        if isinstance(stats, dict):
            dc = stats.setdefault("depth_counts", {})
            dc[dd["action"]] = dc.get(dd["action"], 0) + 1
            stats["depth_last"] = {k: dd.get(k) for k in (
                "action", "reason", "nearest_m", "lateral_m", "height_m", "side", "remembered")
                if k in dd}
        dock = bool(near_home and goal_dist_m is not None
                    and goal_dist_m <= float(self.cfg["home_dock_radius_m"]))
        if dd["action"] == "stop":
            self.depth_stop_count = getattr(self, "depth_stop_count", 0) + 1
        else:
            self.depth_stop_count = 0
        if out.get("action") == "stop":
            return out
        if dd["action"] == "stop" and (self.depth_stop_count >= 2 or dd.get("remembered")) and not dock:
            nd = dd.get("nearest_m")
            out.update(action="stop", signal="stop", reason="depth_obstacle_stop",
                       nearest_m=nd,
                       obstacles=[{"lane": "center", "side": dd.get("side", "center"),
                                   "distance_m": nd, "lateral_m": dd.get("lateral_m"),
                                   "kind": "depth_obstacle",
                                   "confirmed": bool(dd.get("confirmed", True)),
                                   "hits": dd.get("hits"),
                                   "remembered": dd.get("remembered"),
                                   "height_m": dd.get("height_m")}])
            return out
        if dd["action"] in ("stop", "slow"):
            if out.get("action") != "slow":
                out.update(action="slow", reason="depth_obstacle_slow")
            out["speed_scale"] = min(float(out.get("speed_scale", 1.0)), 0.35)
            out["depth_slow"] = True
            if dd["action"] == "stop" and dock:
                out["depth"]["dock_stop_relaxed"] = True
        return out

    def summary(self):
        s = self.stats
        n = s["frames_processed"]
        return {
            "version": LIVE_VERSION,
            "enabled": True,
            "source": getattr(self.source, "mode", None),
            "started_ok": self.started_ok,
            "start_error": self.start_error,
            "frames_processed": n,
            "avg_latency_ms": round(s["latency_ms_sum"] / n, 1) if n else None,
            "max_latency_ms": round(s["latency_ms_max"], 1) if n else None,
            "raw_counts": dict(s["raw_counts"]),
            "decision_counts": dict(s["decisions"]),
            "errors": s["errors"],
            "last_signal": self.last_signal,
            "logged_frames": s["logged_frames"],
            "depth_counts": dict(s.get("depth_counts", {})),
            "depth_last": s.get("depth_last"),
            "log_dir": self.log_dir if self.cfg.get("log_frames") else None,
        }


def apply_camera_decision_to_wheels(s9, s10, dec, clamp=None):
    """Scale forward speed and add a steering bias (forward: wheel 9 negative, 10 positive)."""
    if not dec or dec.get("action") != "slow":
        return s9, s10
    try:
        scale = float(dec.get("speed_scale", 1.0))
    except (TypeError, ValueError):
        scale = 0.5
    if not math.isfinite(scale):
        scale = 0.5
    # Depth slow may go below 50 % so the stop distance is still respected.
    floor = 0.35 if dec.get("depth_slow") or str(dec.get("reason") or "").startswith("depth_") else 0.5
    scale = max(floor, min(1.0, scale))
    steer = float(dec.get("steer_deg", 0.0))
    fwd9 = -float(s9)
    fwd10 = float(s10)
    base = 0.5 * (fwd9 + fwd10)
    diff = 0.5 * (fwd10 - fwd9)
    base *= scale
    diff += 14.0 * steer * 0.5
    n9 = int(round(-(base - diff)))
    n10 = int(round(base + diff))
    if clamp:
        n9, n10 = clamp(n9), clamp(n10)
    return n9, n10


def camera_stop_reason_de(dec):
    obs = (dec or {}).get("obstacles") or []
    if obs:
        o = obs[0]
        where = {"left": "links", "right": "rechts", "center": "mittig"}.get(o.get("side"), "vorne")
        return ("Die Kopfkamera sieht ein Hindernis auf dem Boden vor E.T. (%s, ca. %.2f m). "
                "Ich habe angehalten." % (where, float(o.get("distance_m") or 0.0)))
    return "Die Kopfkamera sieht ein Hindernis auf dem Boden vor E.T. Ich habe angehalten."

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
