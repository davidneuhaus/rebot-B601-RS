#!/usr/bin/env python3
"""E.T. D415 hand-eye calibration and local RGB-D pink-cup localisation (stdlib)."""
from __future__ import annotations

import base64
import datetime
import json
import math
import os
import shutil
import statistics
import struct
import subprocess
import tempfile
import time
import urllib.request

CAL_PATH = os.path.expanduser("~/.et_hand_eye_d415.json")
DATA_PATH = os.path.expanduser("~/et_d415_calibration_data.json")
BASE = "http://127.0.0.1:8769"
TPD = 4096.0 / 360.0
HEAD = {7: 2048, 8: 2140}
SPEED = 0.25
ARM_BASE_Y = {"left": 0.1425, "right": -0.1425}


def _get(path, timeout=2.0):
    req = urllib.request.Request(BASE + path, headers={"Host": "127.0.0.1:8769"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read(), dict(r.headers.items())


def capture(adapter=None):
    raw, headers = _get("/api/color/latest")
    t_color = time.time() - float(headers.get("X-Age") or headers.get("x-age") or 0)
    draw, _ = _get("/api/depth/latest")
    d = json.loads(draw.decode("utf-8"))
    if not d.get("ok"):
        raise RuntimeError("D415 liefert keine Tiefe: %s" % d.get("error"))
    now = time.time()
    td = float(d.get("t_unix") or 0)
    if abs(now - td) > 1.5 or abs(now - t_color) > 1.5:
        raise RuntimeError("D415-Aufnahme ist veraltet.")
    if abs(td - t_color) > 1.0:
        raise RuntimeError("D415-Farbe und -Tiefe sind zeitlich zu weit auseinander.")
    if d.get("rotate_180"):
        raise RuntimeError("D415-Greiflokalisierung unterstützt keine um 180 Grad gedrehte Aufnahme.")
    w, h = int(d["width"]), int(d["height"])
    dec = base64.b64decode(d["data"])
    if d.get("encoding") == "zlib+base64":
        import zlib
        dec = zlib.decompress(dec)
    vals = struct.unpack("<%dH" % (w * h), dec)
    scale = float(d.get("depth_scale_m", 0.001))
    intr = d.get("intrinsics_src") or {}
    for k in ("fx", "fy", "ppx", "ppy"):
        if k not in intr:
            raise RuntimeError("D415-Intrinsics fehlen.")
    if float(intr["fx"]) <= 0 or float(intr["fy"]) <= 0:
        raise RuntimeError("Ungültige D415-Intrinsics.")
    # The running root server reports depth-stream intrinsics. Prefer colour
    # intrinsics if a server version publishes them.
    cintr = d.get("color_intrinsics") or intr
    if adapter is not None:
        hp = adapter.read_head_positions()
        head = {"pan": int(hp[7]), "tilt": int(hp[8]), "source": "live_servo"}
    else:
        hh = d.get("head") or {}
        if hh.get("pan") is None or hh.get("tilt") is None:
            raise RuntimeError("Live-Kopfposition fehlt.")
        head = {"pan": int(hh["pan"]), "tilt": int(hh["tilt"]), "source": str(hh.get("source", ""))}
    return {
        "jpeg": raw, "w": w, "h": h, "depth": [v * scale for v in vals],
        "intr": intr, "cintr": cintr,
        "sw": float(d.get("src_width", 640)), "sh": float(d.get("src_height", 480)),
        "head": head, "seq": d.get("seq"), "t": td,
        "aligned_by_server": bool(d.get("aligned_to_color", False)),
    }


def deproject(f, cx, cy, z):
    i = f["cintr"]
    u, v = cx * f["sw"], cy * f["sh"]
    return ((u - float(i["ppx"])) * z / float(i["fx"]),
            (v - float(i["ppy"])) * z / float(i["fy"]), z)


def level(p, head):
    """Nominal head-compensated axes: +X forward, +Y left, +Z up."""
    xc, yc, zc = p
    a = math.radians((float(head["tilt"]) - 1850.0) / TPD)
    yaw = math.radians(-(float(head["pan"]) - 2048.0) / TPD)
    ca, sa = math.cos(a), math.sin(a)
    x = zc * ca - yc * sa
    y = -xc
    z = -(zc * sa + yc * ca)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # Small camera displacement around the tilt axis.
    ox = 0.02 * ca + 0.058 * sa
    oz = 0.058 * ca - 0.02 * sa
    x += ox
    z += oz
    return (cy * x - sy * y, sy * x + cy * y, z)


def rot(pitch_deg=0.0, yaw_deg=0.0, roll_deg=0.0):
    a, b, c = [math.radians(v) for v in (pitch_deg, yaw_deg, roll_deg)]
    # positive pitch tilts further down
    rp = [[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]]
    ry = [[math.cos(b), -math.sin(b), 0], [math.sin(b), math.cos(b), 0], [0, 0, 1]]
    rr = [[1, 0, 0], [0, math.cos(c), -math.sin(c)], [0, math.sin(c), math.cos(c)]]
    return mm(ry, mm(rp, rr))


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(a, p):
    return tuple(a[i][0] * p[0] + a[i][1] * p[1] + a[i][2] * p[2] for i in range(3))


def apply(cal, p):
    q = mv(cal["R"], p)
    return tuple(q[i] + cal["t"][i] for i in range(3))


def to_robot(cal, f, cx, cy, z):
    return apply(cal, level(deproject(f, cx, cy, z), f["head"]))


def nominal_cal(extra_pitch=16.0, x=-0.12, z=0.25):
    # The depth-fitted floor on 2026-12-30 indicated roughly 16 deg more downward
    # pitch than the nominal mount model. This is only an initial estimate.
    return {"R": rot(extra_pitch), "t": [x, 0.0, z]}


def load_cal():
    try:
        with open(CAL_PATH, "r", encoding="utf-8") as fh:
            d = json.load(fh)
        if d.get("camera") == "realsense_d415" and d.get("calibrated") is True:
            return d
    except (OSError, ValueError):
        pass
    return None


def save_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def decode_rgb(jpg, size=160):
    try:
        from PIL import Image
    except ImportError:
        import sys
        user_site = "/Users/david.neuhaus/Library/Python/3.9/lib/python/site-packages"
        if user_site not in sys.path:
            sys.path.append(user_site)
        try:
            from PIL import Image
        except ImportError:
            Image = None
    if Image is not None:
        import io
        im = Image.open(io.BytesIO(jpg)).convert("RGB")
        w, h = im.size
        nw = size
        nh = max(1, int(round(h * size / float(w))))
        im = im.resize((nw, nh))
        return nw, nh, list(im.getdata())
    if os.path.exists("/usr/bin/sips"):
        with tempfile.TemporaryDirectory(prefix="et_d415_") as td:
            src, dst = os.path.join(td, "i.jpg"), os.path.join(td, "o.bmp")
            with open(src, "wb") as fh:
                fh.write(jpg)
            subprocess.run(["/usr/bin/sips", "-s", "format", "bmp", "-Z", str(size), src, "--out", dst],
                           check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=5)
            with open(dst, "rb") as fh:
                b = fh.read()
        off = struct.unpack_from("<I", b, 10)[0]
        w, hh = struct.unpack_from("<ii", b, 18)
        bpp = struct.unpack_from("<H", b, 28)[0]
        st = bpp // 8
        stride = ((w * bpp + 31) // 32) * 4
        h = abs(hh)
        px = []
        for y in range(h):
            row = h - 1 - y if hh > 0 else y
            for x in range(w):
                i = off + row * stride + x * st
                px.append((b[i + 2], b[i + 1], b[i]))
        return w, h, px
    raise RuntimeError("Kein lokaler JPEG-Decoder verfügbar.")


def components(mask, w, h):
    seen = set()
    out = []
    for start in mask:
        if start in seen:
            continue
        seen.add(start)
        stack = [start]
        comp = []
        while stack:
            x, y = stack.pop()
            comp.append((x, y))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    q = (x + dx, y + dy)
                    if q in mask and q not in seen:
                        seen.add(q)
                        stack.append(q)
        out.append(comp)
    return sorted(out, key=len, reverse=True)


def depth_at(f, cx, cy):
    x = min(f["w"] - 1, max(0, int(cx * f["w"])))
    y = min(f["h"] - 1, max(0, int(cy * f["h"])))
    return f["depth"][y * f["w"] + x]


# Empirical horizontal parallax: depth features appear to the left of the same
# features in the colour image. Measured on the pink cup at ~0.5 m (about 25 px).
COLOR_DEPTH_BASELINE_M = 0.020


def color_parallax(f, z):
    """Normalized horizontal shift from depth coordinates to colour coordinates."""
    if f.get("aligned_by_server") or z <= 0:
        return 0.0
    return float(f["intr"]["fx"]) * COLOR_DEPTH_BASELINE_M / float(z) / float(f["sw"])


def depth_deproject(f, cx, cy, z):
    i = f["intr"]
    return ((cx * f["sw"] - float(i["ppx"])) * z / float(i["fx"]),
            (cy * f["sh"] - float(i["ppy"])) * z / float(i["fy"]), z)


def color_depth_at(f, cx, cy):
    """Depth-camera coordinates corresponding to a colour pixel."""
    if f.get("aligned_by_server"):
        return cx, cy, depth_at(f, cx, cy)
    # Search nearby depth cells for the one projecting closest to this colour pixel.
    best = None
    z0 = 0.5
    for _ in range(3):
        dx = cx - color_parallax(f, z0)
        gx = int(dx * f["w"])
        gy = int(cy * f["h"])
        for yy in range(gy - 1, gy + 2):
            for xx in range(gx - 2, gx + 3):
                if 0 <= xx < f["w"] and 0 <= yy < f["h"]:
                    z = f["depth"][yy * f["w"] + xx]
                    if z <= 0:
                        continue
                    u = (xx + .5) / f["w"]
                    v = (yy + .5) / f["h"]
                    e = ((u + color_parallax(f, z) - cx) * f["w"]) ** 2 + ((v - cy) * f["h"]) ** 2
                    if best is None or e < best[0]:
                        best = (e, z)
        if best is None:
            break
        z0 = best[1]
    if best is None:
        return cx, cy, 0.0
    z = best[1]
    return cx - color_parallax(f, z), cy, z


def med3(points):
    return tuple(statistics.median([p[i] for p in points]) for i in range(3))


def locate_pink(f, cal=None):
    w, h, px = decode_rgb(f["jpeg"])
    mask = set()
    for idx, (r, g, b) in enumerate(px):
        # Magenta/pink cup; exclude reddish clothing.
        if r > 145 and r - g > 45 and b > 90 and b > g + 15:
            mask.add((idx % w, idx // w))
    cands = []
    for comp in components(mask, w, h)[:12]:
        if len(comp) < max(6, int(w * h * 0.0015)):
            continue
        # Collect depth cells that project into this colour component.
        ccomp = set(comp)
        cxs = [x for x, _ in comp]
        cys = [y for _, y in comp]
        minx, maxx = min(cxs) / float(w), (max(cxs) + 1) / float(w)
        miny, maxy = min(cys) / float(h), (max(cys) + 1) / float(h)
        valid = []
        for gy in range(max(0, int(miny * f["h"]) - 1), min(f["h"], int(maxy * f["h"]) + 2)):
            for gx in range(max(0, int((minx - .16) * f["w"]) - 1), min(f["w"], int(maxx * f["w"]) + 2)):
                z = f["depth"][gy * f["w"] + gx]
                if not (0.15 <= z <= 1.3):
                    continue
                u = (gx + .5) / f["w"] + color_parallax(f, z)
                v = (gy + .5) / f["h"]
                if 0 <= u < 1 and (int(u * w), min(h - 1, int(v * h))) in ccomp:
                    valid.append(z)
        ratio = (f["w"] / float(w)) * (f["h"] / float(h))
        if len(valid) >= max(4, 0.25 * len(comp) * ratio):
            cands.append((len(valid), comp))
    if not cands:
        return {"ok": True, "found": False, "label": "pink cup", "cx": 0.5, "cy": 0.5,
                "bbox": [0.0, 0.0, 0.0, 0.0], "confidence": 0.0,
                "model": "d415-local-rgbd", "note": "Kein naher pinker Becher im D415-Bild."}
    cands.sort(key=lambda c: c[0], reverse=True)
    comp = cands[0][1]
    xs = sorted(x for x, y in comp)
    ys = sorted(y for x, y in comp)
    n = len(comp)
    lo, hi = int(0.02 * (n - 1)), int(0.98 * (n - 1))
    x0, x1 = xs[lo] / float(w), (xs[hi] + 1) / float(w)
    y0, y1 = ys[lo] / float(h), (ys[hi] + 1) / float(h)

    # Project depth cells into colour coordinates with the D415 parallax correction.
    cset = set(comp)
    upper = []
    allp = []
    for gy in range(f["h"]):
        cy = (gy + 0.5) / f["h"]
        if cy < y0 or cy > y1:
            continue
        for gx in range(f["w"]):
            z = f["depth"][gy * f["w"] + gx]
            if not (0.15 <= z <= 1.3):
                continue
            dx0 = (gx + 0.5) / f["w"]
            cx = dx0 + color_parallax(f, z)
            if cx < x0 or cx > x1:
                continue
            key = (min(w - 1, max(0, int(cx * w))), min(h - 1, int(cy * h)))
            if key in cset:
                p = level(depth_deproject(f, dx0, cy, z), f["head"])
                allp.append((cx, cy, z, p))
                if cy <= y0 + 0.50 * (y1 - y0):
                    upper.append((cx, cy, z, p))
    if len(upper) < 3:
        upper = allp
    if not upper:
        return {"ok": True, "found": False, "label": "pink cup", "cx": 0.5, "cy": 0.5,
                "bbox": [x0, y0, x1, y1], "confidence": 0.0,
                "model": "d415-local-rgbd", "note": "Keine gültige Tiefe am pinken Becher."}
    zm = statistics.median(p[2] for p in upper)
    upper = [p for p in upper if abs(p[2] - zm) < 0.12] or upper
    upx = [x for x, y in comp if y / float(h) <= y0 + 0.35 * (y1 - y0)]
    upx.sort()
    if upx:
        ucx = ((upx[int(.05 * (len(upx) - 1))] + upx[int(.95 * (len(upx) - 1))] + 1) / 2.0) / w
    else:
        ucx = (x0 + x1) / 2.0

    active = cal or nominal_cal()
    pts = [apply(active, p[3]) for p in upper]
    surface = med3(pts)
    depths = [p[2] for p in upper]
    # Construct the cup centre from the middle of the opening in the colour image.
    # Use the horizontal centre of the visible opening; shift the near surface
    # away from the camera toward the cup centre.
    origin = apply(active, level((0.0, 0.0, 0.0), f["head"]))
    mid_cy = y0 + 0.28 * (y1 - y0)
    if f.get("aligned_by_server"):
        center_cam = deproject(f, ucx, mid_cy, zm)
    else:
        center_cam = depth_deproject(f, ucx - color_parallax(f, zm), mid_cy, zm)
    center_ray = apply(active, level(center_cam, f["head"]))
    dx, dy = center_ray[0] - origin[0], center_ray[1] - origin[1]
    norm = math.hypot(dx, dy) or 1.0
    shift = 0.010
    center = (center_ray[0] + shift * dx / norm, center_ray[1] + shift * dy / norm, center_ray[2])

    allpts = [apply(active, p[3]) for p in allp]
    zs = sorted(p[2] for p in allpts)
    cx = sum(x for x, y in comp) / float(n) / w
    cy = sum(y for x, y in comp) / float(n) / h
    return {
        "ok": True, "found": True, "label": "pink cup",
        "cx": round(cx, 4), "cy": round(cy, 4),
        "bbox": [round(x0, 4), round(y0, 4), round(x1, 4), round(y1, 4)],
        "confidence": 0.9, "model": "d415-local-rgbd",
        "note": "Lokale Erkennung auf D415-Farbbild mit Tiefenwerten; kein Cloud-Upload.",
        "depth_m": round(zm, 4),
        "camera_source": BASE + "/api/color/latest",
        "depth_source": BASE + "/api/depth/latest",
        "head_live": dict(f["head"]),
        "intrinsics": dict(f["cintr"]),
        "intrinsics_source": "color" if f["cintr"] is not f["intr"] else "depth_stream_approximate",
        "aligned_by_server": f["aligned_by_server"],
        "alignment": "server" if f["aligned_by_server"] else "empirical_horizontal_parallax_20mm",
        "calibrated": cal is not None,
        "robot_xyz_m": [round(v, 4) for v in center],
        "surface_xyz_m": [round(v, 4) for v in surface],
        "robot_frame": "+X forward, +Y left, +Z up; origin between arm shoulders",
        "z_range_m": [round(zs[int(.05 * (len(zs) - 1))], 4), round(zs[int(.95 * (len(zs) - 1))], 4)],
        "depth_points": len(allp),
        "right_arm_xy_m": [round(v, 4) for v in robot_to_arm("right", center)],
        "left_arm_xy_m": [round(v, 4) for v in robot_to_arm("left", center)],
    }


def robot_to_arm(arm, p):
    return (float(p[0]), ARM_BASE_Y[arm] - float(p[1]))


def is_pink_target(target):
    t = str(target).lower()
    return any(k in t for k in ("pink", "rosa", "becher", "cup"))


def arm_segments(m, ex, arm, ticks):
    model = ex._body_model()
    if model is None:
        raise RuntimeError("Körpermodell fehlt.")
    g = model.fk(arm, {int(k): int(v) for k, v in ticks.items()})

    def conv(p):
        b = model.arm_base[arm]
        return [float(p[0] - b[0]), ARM_BASE_Y[arm] - float(p[1] - b[1]), float(p[2] - b[2])]
    return [[conv(g.elbow), conv(g.wrist)], [conv(g.wrist), conv(g.tip)]]


def closest(p, a, b):
    ab = [b[i] - a[i] for i in range(3)]
    den = sum(v * v for v in ab)
    if den < 1e-12:
        return tuple(a)
    t = sum((p[i] - a[i]) * ab[i] for i in range(3)) / den
    t = max(0.0, min(1.0, t))
    return tuple(a[i] + t * ab[i] for i in range(3))


def dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def foreground(f, bg, arm=None):
    w, h = f["w"], f["h"]
    mask = set()
    for y in range(h):
        for x in range(w):
            z = f["depth"][y * w + x]
            z0 = bg[y * w + x]
            if not (0.12 <= z <= 0.95):
                continue
            # Only accept cells with a valid background, or near-camera changes.
            if (z0 > 0 and z < z0 - 0.045) or (z0 <= 0 and z < 0.50):
                mask.add((x, y))
    pts = []
    comps = [c for c in components(mask, w, h) if len(c) >= 6]
    # Keep substantial components; the moving arm normally dominates.
    if comps:
        largest = len(comps[0])
        comps = [c for c in comps if len(c) >= max(6, 0.20 * largest)]
    for c in comps:
        for x, y in c:
            z = f["depth"][y * w + x]
            pts.append(level(deproject(f, (x + .5) / w, (y + .5) / h, z), f["head"]))
    return pts


def sample(points, n):
    if len(points) <= n:
        return list(points)
    step = len(points) / float(n)
    return [points[int(i * step)] for i in range(n)]


def solve(a, b):
    n = len(b)
    m = [list(map(float, a[i])) + [float(b[i])] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            raise RuntimeError("Kalibrierungsmatrix ist singulär.")
        m[c], m[p] = m[p], m[c]
        d = m[c][c]
        m[c] = [v / d for v in m[c]]
        for r in range(n):
            if r != c:
                k = m[r][c]
                if k:
                    m[r] = [m[r][j] - k * m[c][j] for j in range(n + 1)]
    return [m[i][n] for i in range(n)]


def match(cal, s, p):
    q = apply(cal, p)
    best = None
    bd = 1e9
    for a, b in s["segments"]:
        c = closest(q, a, b)
        d = dist(q, c)
        if d < bd:
            bd, best = d, c
    return q, best, bd, bd


def fit(samples):
    # Depth measures the near surface of the arm. Move observations along the
    # viewing ray toward the approximate centre line before registering.
    adjusted = []
    for s in samples:
        origin = level((0.0, 0.0, 0.0), s["head"])
        pts2 = []
        for p in s["points"]:
            ray = [p[i] - origin[i] for i in range(3)]
            n = math.sqrt(sum(v * v for v in ray)) or 1.0
            pts2.append(tuple(p[i] + 0.026 * ray[i] / n for i in range(3)))
        d = dict(s)
        d["points"] = pts2
        adjusted.append(d)
    samples = adjusted
    data = []
    for s in samples:
        pts = sample(s["points"], 45)
        if pts:
            data.append((s, pts))
    if len(data) < 4:
        raise RuntimeError("Zu wenige sichtbare Kalibrierposen.")

    initials = []
    for pitch in (0.0, 8.0, 16.0, 24.0):
        for x in (-0.20, -0.10, 0.0):
            for z in (0.05, 0.16, 0.27):
                initials.append(nominal_cal(pitch, x, z))

    small = [(s, sample(pts, 12)) for s, pts in data]

    def coarse_score(c):
        total = 0.0
        n = 0
        for s, pts in small:
            for p in pts:
                q = apply(c, p)
                d = min(dist(q, closest(q, a, b)) for a, b in s["segments"])
                total += min(d, 0.15) ** 2
                n += 1
        return total / max(1, n)

    ranked = sorted(initials, key=coarse_score)[:4]

    def iterate(c, iterations, dataset):
        c = {"R": [list(r) for r in c["R"]], "t": list(c["t"])}
        for it in range(iterations):
            pairs = []
            for s, pts in dataset:
                local = []
                for p in pts:
                    q, target, err, _ = match(c, s, p)
                    local.append((err, q, target))
                local.sort(key=lambda e: e[0])
                local = local[:max(3, int(math.ceil(.85 * len(local))))]
                weight = 1.0 / max(1, len(local))
                for err, q, target in local:
                    pairs.append((q, target, weight))
            # q_new = q + omega x (q-center? ) + translation.
            # Rotate about the current camera origin.
            A = [[0.0] * 6 for _ in range(6)]
            B = [0.0] * 6
            for q, target, wt in pairs:
                x, y, z = q
                # omega x q
                rows = [
                    [0.0, z, -y, 1.0, 0.0, 0.0],
                    [-z, 0.0, x, 0.0, 1.0, 0.0],
                    [y, -x, 0.0, 0.0, 0.0, 1.0],
                ]
                for k in range(3):
                    row = rows[k]
                    rhs = target[k] - q[k]
                    for i in range(6):
                        if row[i]:
                            B[i] += wt * row[i] * rhs
                            for j in range(6):
                                A[i][j] += wt * row[i] * row[j]
            for i in range(6):
                A[i][i] += 0.002 if i < 3 else 0.0005
            delta = solve(A, B)
            wx, wy, wz = delta[:3]
            ang = math.sqrt(wx * wx + wy * wy + wz * wz)
            if ang > 0.25:
                fct = .25 / ang
                delta = [v * fct for v in delta]
                wx, wy, wz = delta[:3]
                ang = .25
            if ang > 1e-12:
                kx, ky, kz = wx / ang, wy / ang, wz / ang
                K = [[0, -kz, ky], [kz, 0, -kx], [-ky, kx, 0]]
                K2 = mm(K, K)
                D = [[(1.0 if i == j else 0.0) + math.sin(ang) * K[i][j] + (1 - math.cos(ang)) * K2[i][j]
                      for j in range(3)] for i in range(3)]
            else:
                D = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
            c["R"] = mm(D, c["R"])
            tt = mv(D, c["t"])
            c["t"] = [tt[i] + delta[3 + i] for i in range(3)]
            if sum(abs(v) for v in delta) < 1e-5:
                break
        return c

    best = None
    for init in ranked:
        c = iterate(init, 18, data)
        errs = []
        for s, pts in data:
            es = sorted(match(c, s, p)[2] for p in pts)
            es = es[:max(1, int(.85 * len(es)))]
            errs.extend(es)
        score = math.sqrt(sum(e * e for e in errs) / max(1, len(errs)))
        t = c["t"]
        plausible = -0.40 <= t[0] <= 0.20 and abs(t[1]) <= 0.20 and -0.10 <= t[2] <= 0.55
        if plausible and (best is None or score < best[0]):
            best = (score, c)
    if best is None:
        raise RuntimeError("Keine plausible D415-Kalibrierung gefunden.")
    score, c = best
    per = []
    by_arm = {"left": [], "right": []}
    for s in samples:
        es = sorted(match(c, s, p)[2] for p in sample(s["points"], 80))
        if not es:
            continue
        trimmed = es[:max(1, int(.85 * len(es)))]
        rms = math.sqrt(sum(e * e for e in trimmed) / len(trimmed))
        by_arm[s["arm"]].extend(trimmed)
        per.append({"arm": s["arm"], "pose": s["pose"], "points": len(s["points"]),
                    "rms_mm": round(rms * 1000, 1)})
    arms = {}
    for arm, es in by_arm.items():
        if es:
            arms[arm] = {"rms_mm": round(math.sqrt(sum(e * e for e in es) / len(es)) * 1000, 1),
                         "poses": sum(1 for p in per if p["arm"] == arm)}
    c.update({"rms_mm": round(score * 1000, 1), "arms": arms, "samples": per})
    return c


def set_head(m, ex, target=None):
    target = dict(target or HEAD)
    ex._move_head_interpolated(target, speed=0.30, hold_after=True)
    stable = 0
    last = None
    for _ in range(12):
        ex._interruptible_pause(0.35)
        hp = ex.adapter.read_head_positions()
        if all(abs(int(hp[s]) - int(v)) <= 18 for s, v in target.items()):
            break
        ex.adapter.set_torque_enable("left", [7, 8], True)
        ex.adapter.write_head_positions(dict(target))
        if last is not None and all(abs(int(hp[s]) - int(last[s])) <= 2 for s in target):
            stable += 1
        else:
            stable = 0
        last = dict(hp)
        if stable >= 3:
            break
    hp = ex.adapter.read_head_positions()
    if any(abs(int(hp[s]) - int(v)) > 65 for s, v in target.items()):
        raise m.SafetyViolation("Kopf hat die D415-Kalibrierpose nicht erreicht: %s" % hp)
    return hp


def plan_poses(m, ex, arm):
    # Wrist positions in arm coordinates; outward is positive for the right arm
    # and negative for the left arm. All poses keep the gripper well above the cup.
    specs = [
        (0.220, -0.060, 0.060),
        (0.220, -0.100, 0.020),
        (0.220, -0.020, 0.020),
        (0.240, -0.020, 0.060),
        (0.180, -0.100, 0.020),
    ]
    out = []
    for x, outward, z in specs:
        y = outward if arm == "right" else -outward
        chosen = None
        for elev in (-30.0, -15.0, 0.0, -45.0):
            try:
                pitch = m.rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=elev)
                t = m.compute_so101_ik(arm, x, y, z, wrist_pitch_deg=pitch,
                                       wrist_roll_deg=-90.0, elbow_branch=1)
                t = {int(k): int(v) for k, v in t.items()}
                if any(v < 200 or v > 3900 for v in t.values()):
                    continue
                m.validate_arm_ticks(arm, t)
                if t[4] > 3100:
                    continue
                segs = arm_segments(m, ex, arm, t)
                if min(p[2] for seg in segs[1:] for p in seg) < -0.040:
                    continue
                chosen = t
                break
            except m.SafetyViolation:
                continue
        if chosen is not None:
            out.append(chosen)
    if len(out) < 4:
        raise m.SafetyViolation("Nicht genügend sichere Kalibrierposen für %s." % arm)
    return out


def median_depth(ex, count=3):
    frames = [capture(ex.adapter)]
    for _ in range(count - 1):
        time.sleep(0.06)
        frames.append(capture(ex.adapter))
    f = frames[-1]
    cols = zip(*(fr["depth"] for fr in frames))
    f["depth"] = [statistics.median(c) for c in cols]
    return f


def calibrate(m, ex):
    started = time.time()
    result = {"ok": False, "camera": "realsense_d415"}
    samples = []
    moved = False
    try:
        volts = {}
        for side in ("left", "right"):
            try:
                v = float(ex.adapter.read_voltage(side))
            except Exception as exc:
                raise m.SafetyViolation("Keine Spannung lesbar: %s. Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten." % exc)
            if v < m.UNLOAD_MIN_VOLTAGE_V:
                raise m.SafetyViolation("Spannung %s zu niedrig (%.2f V). Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten." % (side, v))
            volts[side] = round(v, 2)
        result["voltage_v"] = volts
        for arm in ("left", "right"):
            other = ex._other_arm_parked(arm)
            if not other.get("parked"):
                raise m.SafetyViolation("Kalibrierung abgelehnt: ein Arm ist nicht mit abgeschaltetem Drehmoment geparkt: %s" % other)
        plans = {arm: plan_poses(m, ex, arm) for arm in ("right", "left")}
        capture(ex.adapter)  # ensure camera works before enabling motion

        moved = True
        ex.adapter.zero_wheels()
        hp = set_head(m, ex)
        result["head_start"] = {str(k): int(v) for k, v in hp.items()}
        initial = median_depth(ex)
        bg = initial["depth"]
        background_jpeg = initial.get("jpeg", b"")
        for arm in ("right", "left"):
            other = ex._other_arm_parked(arm)
            if not other.get("parked"):
                raise m.SafetyViolation("Der andere Arm ist nicht geparkt.")
            current = {int(k): int(v) for k, v in ex.adapter.read_arm_positions(arm).items()}
            park = dict(m.ARM_START_POSE)
            park[6] = int(current.get(6, park[6]))
            via = dict(ex._rim_approach_via(arm, 0.10, 0.0))
            via.pop(6, None)
            try:
                ex._move_arm_synchronized(arm, via, speed=SPEED, hold_after=True)
                for idx, target in enumerate(plans[arm], 1):
                    ex._move_arm_synchronized(arm, target, speed=SPEED, hold_after=True)
                    ex._interruptible_pause(0.65)
                    for _ in range(4):
                        actual = {int(k): int(v) for k, v in ex.adapter.read_arm_positions(arm).items()}
                        bad = {k: (actual.get(k), v) for k, v in target.items() if abs(int(actual.get(k, -9999)) - v) > 110}
                        if not bad:
                            break
                        ex._interruptible_pause(0.40)
                    if bad:
                        raise m.SafetyViolation("Kalibrierpose nicht erreicht (%s): %s" % (arm, bad))
                    f = median_depth(ex)
                    try:
                        imdir = os.path.expanduser("~/et_d415_grasp_stage")
                        if os.path.isdir(imdir):
                            raw = {k: v for k, v in f.items() if k not in ("jpeg",)}
                            save_json(os.path.join(imdir, "raw_%s_%d.json" % (arm, idx)), raw)
                            if arm == "right" and idx == 1:
                                back = dict(raw)
                                back["depth"] = bg
                                save_json(os.path.join(imdir, "raw_background.json"), back)
                                if background_jpeg:
                                    with open(os.path.join(imdir, "cal_background.jpg"), "wb") as imf:
                                        imf.write(background_jpeg)
                    except OSError:
                        pass
                    try:
                        imdir = os.path.expanduser("~/et_d415_grasp_stage")
                        if os.path.isdir(imdir):
                            with open(os.path.join(imdir, "cal_%s_%d.jpg" % (arm, idx)), "wb") as imf:
                                imf.write(f["jpeg"])
                    except OSError:
                        pass
                    pts = foreground(f, bg, arm)
                    samples.append({
                        "arm": arm, "pose": idx, "ticks": actual,
                        "segments": arm_segments(m, ex, arm, actual),
                        "head": f["head"], "points": sample(pts, 300),
                    })
                    print("[D415-cal] %s pose %d: %d depth points" % (arm, idx, len(pts)), flush=True)
            finally:
                # Return through the high via pose unless an emergency stop occurred.
                if not ex.abort_event.is_set():
                    try:
                        ex._move_arm_synchronized(arm, via, speed=SPEED, hold_after=True)
                        ex._move_arm_synchronized(arm, {k: v for k, v in park.items()}, speed=SPEED, hold_after=False)
                    finally:
                        ex.adapter.set_torque_enable(arm, [1, 2, 3, 4, 5, 6], False)
                else:
                    ex.adapter.set_torque_enable(arm, [1, 2, 3, 4, 5, 6], False)
    finally:
        if moved:
            ex._cancel_watchdog()
            ex._all_torque_off()
        try:
            save_json(DATA_PATH, {"samples": samples, "time": time.time()})
        except Exception:
            pass

    usable = [s for s in samples if len(s["points"]) >= 12]
    counts = {arm: sum(1 for s in usable if s["arm"] == arm) for arm in ("right", "left")}
    result["visible_poses"] = counts
    if counts["right"] < 3 or counts["left"] < 3:
        result["error"] = "Zu wenige Armposen in der D415-Tiefe sichtbar; keine neue Kalibrierung gespeichert."
        result["torque_disabled"] = True
        return result

    cal = fit(usable)
    result.update({"rms_mm": cal["rms_mm"], "arms": cal["arms"], "samples": cal["samples"],
                   "R": cal["R"], "t": cal["t"]})
    worst = max(v["rms_mm"] for v in cal["arms"].values())
    if cal["rms_mm"] > 35.0 or worst > 40.0:
        result["error"] = "Kalibrierfehler zu groß; keine neue Kalibrierung gespeichert."
    else:
        cal.update({
            "version": 1, "camera": "realsense_d415", "calibrated": True,
            "head_pan": HEAD[7], "head_tilt": HEAD[8],
            "camera_uid": "0x20000080860ad3",
            "robot_frame": "+X forward, +Y left, +Z up",
            "updated_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        })
        if os.path.exists(CAL_PATH):
            shutil.copy2(CAL_PATH, CAL_PATH + ".bak")
        save_json(CAL_PATH, cal)
        result["ok"] = True
    result["torque_disabled"] = True
    result["elapsed_sec"] = round(time.time() - started, 2)
    return result


def status(ex):
    cal = load_cal()
    cam = {}
    try:
        cam = ex.adapter.list_cameras()
    except Exception:
        pass
    old = ex.calibration.status()
    out = {
        "ok": True,
        "calibrated": cal is not None,
        "camera": "realsense_d415",
        "calibration_required": cal is None,
        "num_points": len(cal.get("samples", [])) if cal else 0,
        "rms_error_mm": cal.get("rms_mm") if cal else None,
        "method": "3D depth registration of both arms" if cal else "none",
        "z_table_m": old.get("z_table_m"),
        "z_hover_m": old.get("z_hover_m"),
        "head_pan": HEAD[7], "head_tilt": HEAD[8],
        "head_pose_source": "live_during_measurement",
        "cal_path": CAL_PATH,
        "arms": cal.get("arms") if cal else {},
        "cameras": cam,
        "legacy_calibration": {
            "cal_path": old.get("cal_path"), "outdated": True,
            "num_points": old.get("num_points"),
            "note": "Alte 2D-Homographie der vorherigen Kopfkamera; wird für D415 nicht verwendet.",
        },
    }
    try:
        h = ex.adapter.read_head_positions()
        out["head_live"] = {"pan": int(h[7]), "tilt": int(h[8])}
    except Exception:
        pass
    return out


def plan_wrist_probe(m, ex):
    """High right-arm observation poses; no descent and no gripping."""
    arm = "right"
    # wrist x, wrist y in right-arm coordinates
    specs = [
        (0.140, -0.080),
        (0.175, -0.100),
        (0.175, -0.050),
        (0.135, -0.130),
        (0.190, -0.140),
    ]
    out = []
    for x, y in specs:
        chosen = None
        for z in (0.090, 0.080):
            try:
                pitch = m.rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=-90.0)
                t = m.compute_so101_ik(arm, x, y, z, wrist_pitch_deg=pitch,
                                       wrist_roll_deg=m.RIGHT_V25B_ROLL_DEG, elbow_branch=1)
                t = {int(k): int(v) for k, v in t.items()}
                if any(v < 200 or v > 3900 for v in t.values()) or t[4] > 3250:
                    continue
                m.validate_arm_ticks(arm, t)
                if ex._rim_body_violation(arm, t):
                    continue
                segs = arm_segments(m, ex, arm, t)
                if min(p[2] for p in segs[1]) < -0.080:
                    continue
                chosen = {"cup_candidate_xy_m": [x - 0.020, y], "wrist_xyz_m": [x, y, z], "ticks": t}
                break
            except m.SafetyViolation:
                continue
        if chosen is not None:
            out.append(chosen)
    if len(out) < 3:
        raise m.SafetyViolation("Nicht genügend sichere Beobachtungsposen.")
    return out


def _wrist_estimate(m, candidate, wrist):
    if not wrist or wrist.get("cx") is None or float(wrist.get("pink_ratio") or 0) < 0.015:
        return None
    dcx = m.RIGHT_V25B_WRIST_TARGET_CX - float(wrist["cx"])
    dcy = m.RIGHT_V25B_WRIST_TARGET_CY - float(wrist["cy"])
    dx = m.RIGHT_V25B_WRIST_DX_DCX * dcx + m.RIGHT_V25B_WRIST_DX_DCY * dcy
    dy = m.RIGHT_V25B_WRIST_DY_DCX * dcx + m.RIGHT_V25B_WRIST_DY_DCY * dcy
    return [round(candidate[0] + dx, 4), round(candidate[1] + dy, 4)]


def wrist_probe(m, ex):
    """Locate the pink cup from high wrist-camera views for D415 calibration.
    This never saves a calibration and never descends to the cup."""
    arm = "right"
    stage = os.path.expanduser("~/et_d415_grasp_stage/probe")
    os.makedirs(stage, exist_ok=True)
    result = {"ok": False, "samples": [], "started": time.time()}
    moved = False

    def save_frame(name, f):
        raw = {k: v for k, v in f.items() if k != "jpeg"}
        save_json(os.path.join(stage, name + ".json"), raw)
        with open(os.path.join(stage, name + ".jpg"), "wb") as fh:
            fh.write(f["jpeg"])

    try:
        volts = {}
        for side in ("left", "right"):
            try:
                v = float(ex.adapter.read_voltage(side))
            except Exception as exc:
                raise m.SafetyViolation("Keine Spannung lesbar: %s. Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten." % exc)
            if v < m.UNLOAD_MIN_VOLTAGE_V:
                raise m.SafetyViolation("Spannung %s zu niedrig (%.2f V). Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten." % (side, v))
            volts[side] = round(v, 2)
        result["voltage_v"] = volts
        for a in ("left", "right"):
            other = ex._other_arm_parked(a)
            if not other.get("parked"):
                raise m.SafetyViolation("Beobachtung abgelehnt: ein Arm ist nicht mit abgeschaltetem Drehmoment geparkt: %s" % other)
        plans = plan_wrist_probe(m, ex)
        capture(ex.adapter)
        via = {int(k): int(v) for k, v in dict(ex._rim_approach_via(arm, 0.14, -0.08)).items() if int(k) != 6}
        m.validate_arm_ticks(arm, via)
        current = {int(k): int(v) for k, v in ex.adapter.read_arm_positions(arm).items()}
        park = {k: v for k, v in dict(m.ARM_START_POSE).items() if k != 6}
        park[6] = int(current.get(6, 2053))

        moved = True
        ex.adapter.zero_wheels()
        set_head(m, ex)
        bg = median_depth(ex)
        save_frame("background", bg)
        result["head_cup"] = locate_pink(bg)
        try:
            ex._move_arm_synchronized(arm, via, speed=SPEED, hold_after=True)
            for idx, pl in enumerate(plans, 1):
                target = dict(pl["ticks"])
                ex._move_arm_synchronized(arm, target, speed=SPEED, hold_after=True)
                ex._interruptible_pause(0.8)
                actual = {int(k): int(v) for k, v in ex.adapter.read_arm_positions(arm).items()}
                bad = {k: (actual.get(k), v) for k, v in target.items() if abs(int(actual.get(k, -9999)) - v) > 110}
                if bad:
                    ex._interruptible_pause(0.6)
                    actual = {int(k): int(v) for k, v in ex.adapter.read_arm_positions(arm).items()}
                    bad = {k: (actual.get(k), v) for k, v in target.items() if abs(int(actual.get(k, -9999)) - v) > 110}
                if bad:
                    raise m.SafetyViolation("Beobachtungspose nicht erreicht: %s" % bad)
                f = median_depth(ex)
                save_frame("head_%d" % idx, f)
                snap = ex._snap_with_retry("wrist_right")
                b64 = snap.get("image_base64") or ""
                if not b64:
                    raise RuntimeError("wrist_right camera returned no image")
                jpg = base64.b64decode(b64)
                with open(os.path.join(stage, "wrist_%d.jpg" % idx), "wb") as fh:
                    fh.write(jpg)
                wrist = ex._detect_pink_local(jpg, largest_component=True, min_ratio=0.003)
                result["samples"].append({
                    "pose": idx, "ticks": actual, "target": target,
                    "wrist_xyz_m": pl["wrist_xyz_m"],
                    "cup_candidate_xy_m": pl["cup_candidate_xy_m"],
                    "segments": arm_segments(m, ex, arm, actual),
                    "head": f["head"], "wrist": wrist,
                    "wrist_cup_estimate_xy_m": _wrist_estimate(m, pl["cup_candidate_xy_m"], wrist),
                })
                print("[D415-probe] pose %d wrist pink %.4f at %s,%s" % (
                    idx, float(wrist.get("pink_ratio") or 0), wrist.get("cx"), wrist.get("cy")), flush=True)
            result["ok"] = True
        finally:
            if not ex.abort_event.is_set():
                try:
                    ex._move_arm_synchronized(arm, via, speed=SPEED, hold_after=True)
                    ex._move_arm_synchronized(arm, park, speed=SPEED, hold_after=False)
                finally:
                    ex.adapter.set_torque_enable(arm, [1, 2, 3, 4, 5, 6], False)
            else:
                ex.adapter.set_torque_enable(arm, [1, 2, 3, 4, 5, 6], False)
    except Exception as exc:
        result["ok"] = False
        result["error"] = str(exc)
        raise
    finally:
        if moved:
            ex._cancel_watchdog()
            ex._all_torque_off()
        result["finished"] = time.time()
        result["torque_disabled"] = bool(moved)
        save_json(os.path.join(stage, "result.json"), result)
    return result
