#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D415 depth -> robot-frame corridor obstacle check with short-term obstacle memory.
Pure standard library. Robot frame: +x forward, +y left, +z up from floor.
Origin is the head tilt axis; distances are reported from the front edge of the base."""
import json
import math
import os
import random
import time

TICKS_PER_DEG = 4096.0 / 360.0
# Latest observed drive (22:02): speed 600, 8 s, about 1 m.
DEFAULT_MPS_AT_600 = 0.125
TURN_DEG_PER_SEC_AT_1050 = 19.0

_BODY_CACHE = {}


def _body_path():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, "et_body.json"), os.path.join(os.path.expanduser("~"), "et_body.json")):
        if os.path.isfile(p):
            return p
    return None


def body_geometry(path=None):
    """Half-width, front offset and height derived from et_body.json."""
    p = path or _body_path()
    default = {"half_width_m": 0.20, "front_offset_m": 0.20, "height_m": 1.25, "source": "default"}
    if not p:
        return dict(default)
    try:
        mt = os.path.getmtime(p)
        hit = _BODY_CACHE.get(p)
        if hit and hit[0] == mt:
            return dict(hit[1])
        with open(p, "r", encoding="utf-8") as f:
            b = json.load(f)
        boxes = {x.get("name"): x for x in b.get("static_boxes", [])}
        base = [x for n, x in boxes.items() if n and n.startswith("raskog_")]
        if not base:
            return dict(default)
        half = max(max(abs(float(x["min"][1])), abs(float(x["max"][1]))) for x in base)
        front = max(float(x["max"][0]) for x in base)
        mast = boxes.get("head_mast_and_phone")
        # The head tilt axis is not measured separately; use the centre of the head mast.
        head_x = (float(mast["min"][0]) + float(mast["max"][0])) / 2.0 if mast else 0.0
        out = {"half_width_m": round(half, 4), "front_offset_m": round(max(0.0, front - head_x), 4),
               "height_m": 1.25, "source": os.path.basename(p)}
        _BODY_CACHE[p] = (mt, out)
        return dict(out)
    except Exception:
        return dict(default)


def settings(cfg=None):
    c = cfg if isinstance(cfg, dict) else {}
    d = c.get("depth") or {}
    b = body_geometry()
    mount = c.get("mount") or {}
    for k in ("front_offset_m",):
        if k in d:
            b[k] = float(d[k])
    if "front_offset_m" in mount:
        b["front_offset_m"] = float(mount["front_offset_m"])
    margin = float(d.get("corridor_margin_m", 0.15))
    b.update({
        "margin_m": margin,
        "corridor_half_width_m": b["half_width_m"] + margin,
        "stop_m": float(d.get("corridor_stop_m", 0.40)),
        "slow_m": float(d.get("corridor_slow_m", 0.90)),
        "floor_min_m": float(d.get("floor_min_m", 0.03)),
        "mps_at_600": float(d.get("odometry_mps_at_600", DEFAULT_MPS_AT_600)),
    })
    return b


def _solve3(m, v):
    a = [list(map(float, m[i])) + [float(v[i])] for i in range(3)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-10:
            return None
        a[col], a[piv] = a[piv], a[col]
        div = a[col][col]
        a[col] = [x / div for x in a[col]]
        for r in range(3):
            if r != col:
                f = a[r][col]
                if f:
                    a[r] = [a[r][k] - f * a[col][k] for k in range(4)]
    return [a[i][3] for i in range(3)]


def _ls_plane(pts):
    # z = A*x + B*y + C
    sxx = sxy = sx = syy = sy = sxz = syz = sz = 0.0
    for x, y, z in pts:
        sxx += x * x
        sxy += x * y
        sx += x
        syy += y * y
        sy += y
        sxz += x * z
        syz += y * z
        sz += z
    n = float(len(pts))
    return _solve3([[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]], [sxz, syz, sz])


def fit_floor(points):
    """Robust floor fit z = A*x + B*y + C for camera-relative points in head orientation.
    Returns plane coefficients or None when too little floor is visible."""
    low = [p for p in points if -1.6 < p[2] < -0.35 and p[0] > 0.1]
    if len(low) < 30:
        return None
    step = max(1, len(low) // 400)
    sample = low[::step]
    rnd = random.Random(1337)
    best = None
    best_n = 0

    def plausible(pl):
        if pl is None:
            return False
        a, b, c = pl
        return abs(a) <= 0.50 and abs(b) <= 0.20 and 0.45 <= -c <= 1.55

    for _ in range(28):
        p0, p1, p2 = rnd.sample(sample, 3)
        pl = _solve3([[p0[0], p0[1], 1.0], [p1[0], p1[1], 1.0], [p2[0], p2[1], 1.0]],
                     [p0[2], p1[2], p2[2]])
        if not plausible(pl):
            continue
        a, b, c = pl
        n = sum(1 for x, y, z in sample if abs(z - (a * x + b * y + c)) < 0.025)
        if n > best_n:
            best, best_n = pl, n
    if best is None or best_n < max(20, 0.25 * len(sample)):
        return None
    for _ in range(2):
        a, b, c = best
        inl = [p for p in sample if abs(p[2] - (a * p[0] + b * p[1] + c)) < 0.025]
        if len(inl) < 20:
            break
        refit = _ls_plane(inl)
        if not plausible(refit):
            break
        best = refit
    return tuple(best)


def is_self_image(x, y, w, h, z):
    """Own grippers/arms in the lower image corners."""
    if z <= 0 or z > 0.50:
        return False
    u = x / float(max(1, w - 1))
    v = y / float(max(1, h - 1))
    return v >= 0.66 and (u <= 0.28 or u >= 0.78)


def analyze(latest, cfg=None, live_head=None):
    """Deproject a depth grid and return supported obstacle points in the robot frame."""
    import base64
    import zlib
    c = cfg if isinstance(cfg, dict) else {}
    st = settings(c)
    mount = c.get("mount") or {}
    w, h = int(latest["width"]), int(latest["height"])
    raw = zlib.decompress(base64.b64decode(latest["data"]))
    if len(raw) != w * h * 2:
        raise ValueError("unexpected depth grid size")

    head = latest.get("head") or live_head or {}
    drive = mount.get("drive_pose") or {}
    tilt = head.get("tilt", drive.get("tilt", 2140))
    pan = head.get("pan", 2048)
    if pan is None:
        pan = 2048
    zero = float(mount.get("tilt_zero_ticks", 1850))
    down = (float(tilt) - zero) / TICKS_PER_DEG - float(mount.get("mount_pitch_offset_deg", 0.0))
    a = math.radians(down)
    ca, sa = math.cos(a), math.sin(a)
    pan_zero = float(mount.get("pan_zero_ticks", 2048))
    # ID 7: higher ticks = right (verified). Positive yaw = left.
    yaw = - (float(pan) - pan_zero) / TICKS_PER_DEG
    pr = math.radians(yaw)
    cp, sp = math.cos(pr), math.sin(pr)
    above = float(mount.get("camera_above_tilt_axis_m", 0.058))
    forward = float(mount.get("camera_forward_of_tilt_axis_m", 0.02))
    cam_h = float(mount.get("tilt_axis_height_m", 0.79)) + above * ca - forward * sa
    shift = forward * ca + above * sa

    intr = latest.get("intrinsics_src") or {}
    sw = float(latest.get("src_width") or 640)
    sh = float(latest.get("src_height") or 480)
    fx = float(intr.get("fx") or sw / 1.6)
    fy = float(intr.get("fy") or fx)
    ppx = float(intr.get("ppx") or sw / 2.0)
    ppy = float(intr.get("ppy") or sh / 2.0)
    scale = float(latest.get("depth_scale_m") or 0.001)
    rot = bool(latest.get("rotate_180", False))

    cols = [(((x + 0.5) * sw / w) - ppx) / fx for x in range(w)]
    pts = []
    valid = masked = 0
    for y in range(h):
        yn = (((y + 0.5) * sh / h) - ppy) / fy
        kx = ca - yn * sa
        kz = -(sa + yn * ca)
        for x in range(w):
            sx, sy = (w - 1 - x, h - 1 - y) if rot else (x, y)
            i = 2 * (sy * w + sx)
            v = raw[i] | (raw[i + 1] << 8)
            if not v:
                continue
            z = v * scale
            if z < 0.15 or z > 3.5:
                continue
            valid += 1
            if is_self_image(x, y, w, h, z):
                masked += 1
                continue
            pts.append((z * kx, -cols[x] * z, z * kz, x, y))

    plane = fit_floor([(p[0], p[1], p[2]) for p in pts])
    if plane is not None:
        # Level the point cloud on the observed floor. The D415 mount can add a
        # fixed pitch offset that the nominal head geometry does not include.
        fa, fb, fc = plane
        delta = math.atan(fa)
    else:
        delta = 0.0
        fb = 0.0
    cd, sd = math.cos(delta), math.sin(delta)

    front = st["front_offset_m"]
    half = st["half_width_m"]
    max_h = st["height_m"]
    floor_min = st["floor_min_m"]
    keep_y = st["corridor_half_width_m"] + 0.35

    # Recompute floor in the corrected frame for the residual roll.
    if plane is not None:
        # Transform two plane references through the pitch correction.
        def corr(x, y, z):
            return x * cd + z * sd, -x * sd + z * cd
        # camera-to-floor: at x=0 plane z = fc; use intercept at corrected origin approximately.
        floor_samples = []
        for xx in (0.8, 1.2, 1.6, 2.0):
            for yy in (-0.3, 0.0, 0.3):
                zz = plane[0] * xx + plane[1] * yy + plane[2]
                xx2, zz2 = corr(xx, yy, zz)
                floor_samples.append((xx2, yy, zz2))
        corrected_plane = _ls_plane(floor_samples) or (0.0, 0.0, -cam_h)
    else:
        corrected_plane = (0.0, 0.0, -cam_h)
    qa, qb, qc = corrected_plane
    effective_h = -qc
    delta_eff = down + math.degrees(delta)

    cells = {}
    for xh, yh, zh, px, py in pts:
        x1 = xh * cd + zh * sd
        z1 = -xh * sd + zh * cd
        height = z1 - (qa * x1 + qb * yh + qc)
        if height <= floor_min or height > max_h:
            continue
        x1 += shift
        rx = cp * x1 - sp * yh
        ry = sp * x1 + cp * yh
        fwd = rx - front
        # Robot body itself: everything above the base footprint and below/at the arms.
        if fwd <= 0.0 and abs(ry) <= half + 0.05 and height >= 0.30:
            masked += 1
            continue
        # Outer arms/grippers: elevated, close to the robot and beside its centre line.
        # Low objects on the floor (shoes) are not removed by this mask.
        if height >= 0.35 and rx <= front + 0.25 and abs(ry) >= half - 0.10 and abs(ry) <= half + 0.25:
            masked += 1
            continue
        # Grippers can sit farther than the close-depth image mask (about 1.1 m
        # camera depth) and only about 20 cm above the floor. They are fixed to
        # the robot, so remembering them creates ghosts after driving or turning.
        u = px / float(max(1, w - 1))
        v = py / float(max(1, h - 1))
        if (v >= 0.72 and (u <= 0.22 or u >= 0.78)
                and 0.12 <= height <= 0.45
                and -0.05 <= fwd <= 0.55
                and 0.30 <= abs(ry) <= 0.70):
            masked += 1
            continue
        if fwd < -0.05 or fwd > 3.0 or abs(ry) > keep_y:
            continue
        key = (int(math.floor(rx / 0.08)), int(math.floor(ry / 0.08)))
        cell = cells.get(key)
        if cell is None:
            cells[key] = [rx, ry, height, 1, rx]
        else:
            cell[0] += rx
            cell[1] += ry
            cell[2] = max(cell[2], height)
            cell[3] += 1
            cell[4] = min(cell[4], rx)

    obstacles = []
    for (ix, iy), cell in cells.items():
        n = cell[3]
        support = n
        if n < 3:
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx or dy:
                        nb = cells.get((ix + dx, iy + dy))
                        if nb is not None:
                            support += nb[3]
        if support >= 3:
            obstacles.append((cell[4], cell[1] / n, cell[2]))

    # Invalid depth inside the corridor at close range is unknown, not free.
    close_total = close_invalid = 0
    slow_m = float(st["slow_m"])
    width = float(st["corridor_half_width_m"])
    for y in range(h):
        yn = (((y + 0.5) * sh / h) - ppy) / fy
        kx = ca - yn * sa
        kz = -(sa + yn * ca)
        dx1 = kx * cd + kz * sd
        dz1 = -kx * sd + kz * cd
        for x in range(w):
            dy = -cols[x]
            denom = dz1 - qa * dx1 - qb * dy
            if abs(denom) < 1e-6:
                continue
            t = qc / denom
            if t <= 0.05:
                continue
            x1 = t * dx1 + shift
            yh = t * dy
            rx = cp * x1 - sp * yh
            ry = sp * x1 + cp * yh
            fwd = rx - front
            if fwd < 0.0 or fwd > slow_m or abs(ry) > width:
                continue
            close_total += 1
            sx, sy = (w - 1 - x, h - 1 - y) if rot else (x, y)
            i = 2 * (sy * w + sx)
            v = raw[i] | (raw[i + 1] << 8)
            if not v:
                close_invalid += 1
            else:
                zz = v * scale
                if zz < 0.15 or zz > 3.5:
                    close_invalid += 1
    close_frac = (close_invalid / float(close_total)) if close_total else 0.0
    close_unknown = close_total >= 12 and close_frac >= 0.15

    # Distance from front edge at which the bottom image row sees the floor.
    bottom = ((sh - 0.5) - ppy) / fy
    ray = math.radians(delta_eff) + math.atan(bottom)
    if ray > math.radians(1.0):
        blind = effective_h / math.tan(ray) + shift - front
    else:
        blind = 3.0
    return {
        "ok": True,
        "seq": latest.get("seq"),
        "age_s": float(latest.get("age_s") or 0.0),
        "valid_fraction": round(valid / float(w * h), 3) if w * h else 0.0,
        "obstacles": obstacles,
        "self_masked_points": masked,
        "blind_until_m": round(max(0.0, blind), 3),
        "floor_fitted": plane is not None,
        "pitch_correction_deg": round(math.degrees(delta), 2),
        "camera_height_m": round(effective_h, 3),
        "pan_deg": round(yaw, 2),
        "tilt_down_deg": round(down, 2),
        "close_invalid_fraction": round(close_frac, 3),
        "close_unknown": bool(close_unknown),
        "settings": st,
    }


def fetch(cfg, timeout=0.35):
    """Return (analysis, legacy_payload_or_None). Both None if depth is unavailable."""
    import et_realsense as er
    d = (cfg or {}).get("depth") or {}
    if not d.get("enabled", False):
        return None, None
    base = er.depth_server_url(cfg)
    max_age = float(d.get("max_age_s", 1.0))
    try:
        res = er._get_json(base + "/api/depth/latest", timeout)
    except Exception:
        return None, None
    if not isinstance(res, dict):
        return None, None
    if res.get("ok") and res.get("data"):
        if float(res.get("age_s") or 0.0) > max_age:
            return None, None
        return res, None
    # Compatibility with a server that only provides angular sectors.
    if res.get("ok") and "sectors" in res:
        if float(res.get("age_s") or 0.0) > max_age:
            return None, None
        return None, res
    return None, er.fetch_depth_obstacles(cfg, timeout=timeout)


SWEEP_MEMORY_TTL_S = 5.0
SWEEP_MEMORY_UNCONFIRMED_TTL_S = 1.5


class Memory(object):
    """Short-term obstacle memory. Stores points in an odometry frame local to one drive."""

    def __init__(self, clock=None):
        self.clock = clock or time.monotonic
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_t = None
        self.cmd = (0.0, 0.0)
        self.cells = {}          # world cell -> dict
        self.last_analysis = None
        self.last_key = None
        self.body_hist = []      # recent robot-frame observations for body-fixed rejection
        self.body_fixed = []     # robot-frame positions classified as attached to E.T.
        self.traveled_m = 0.0
        self.mps_at_600 = DEFAULT_MPS_AT_600

    def advance(self):
        now = self.clock()
        if self.last_t is None:
            self.last_t = now
            return
        dt = max(0.0, min(2.0, now - self.last_t))
        self.last_t = now
        s9, s10 = self.cmd
        lin = (-float(s9) + float(s10)) / 2.0
        turn = (float(s9) + float(s10)) / 2.0
        ds = lin / 600.0 * self.mps_at_600 * dt
        dth = math.radians(turn / 1050.0 * TURN_DEG_PER_SEC_AT_1050) * dt
        mid = self.th + dth / 2.0
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.th += dth
        self.traveled_m += ds

    def set_command(self, s9, s10):
        self.advance()
        self.cmd = (float(s9), float(s10))

    def _world(self, x, y):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + c * x - s * y, self.y + s * x + c * y

    def _robot(self, x, y):
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.th), math.sin(self.th)
        return c * dx + s * dy, -s * dx + c * dy

    def update(self, analysis):
        now = self.clock()
        key = (analysis.get("seq"), analysis.get("t_unix"))
        # A repeated fetch of the same frame must not reinsert old points at a new pose.
        if key[0] is not None and key == self.last_key:
            return
        self.last_key = key
        self.last_analysis = analysis
        self.mps_at_600 = analysis["settings"]["mps_at_600"]
        if analysis["valid_fraction"] < 0.15:
            return
        observed = []
        for x, y, z in analysis["obstacles"]:
            observed.append((x, y, z))
        self._classify_body_fixed(observed, now)
        for x, y, z in observed:
            if self._is_body_fixed(x, y):
                continue
            wx, wy = self._world(x, y)
            k = (int(math.floor(wx / 0.08)), int(math.floor(wy / 0.08)))
            prev = self.cells.get(k)
            hits = 1
            if prev is not None:
                hits = int(prev.get("hits", 1))
                if prev.get("frame") != key:
                    hits += 1
            else:
                # Same object can straddle a cell boundary between frames.
                for (ox, oy), other in self.cells.items():
                    if math.hypot(other["x"] - wx, other["y"] - wy) <= 0.12:
                        hits = max(hits, int(other.get("hits", 1)) + (0 if other.get("frame") == key else 1))
            self.cells[k] = {"x": wx, "y": wy, "z": z, "t": now, "frame": key,
                             "rx": self.x, "ry": self.y, "hits": hits,
                             "bx": x, "by": y}
        self._drop_body_fixed_cells()

    def _pose_changed(self, px, py, pth):
        dist = math.hypot(self.x - px, self.y - py)
        dth = abs((self.th - pth + math.pi) % (2 * math.pi) - math.pi)
        return dist >= 0.06 or dth >= math.radians(12.0)

    def _classify_body_fixed(self, observed, now):
        """A point that stays put in the robot frame while the robot moves or turns
        is attached to E.T. (gripper, cable) and must not be remembered as a world obstacle.

        A world obstacle moves in the robot frame by about the robot's own motion.
        After only a few centimetres that shift is still within 10 cm, so a small
        robot-frame displacement is not enough: the observation must stay near the
        old robot-frame position and clearly away from where a world-fixed point
        would now appear.
        """
        for x, y, z in observed:
            for hx, hy, px, py, pth, ht in self.body_hist:
                if now - ht > 8.0:
                    continue
                if not self._pose_changed(px, py, pth):
                    continue
                c, s = math.cos(pth), math.sin(pth)
                wx = px + c * hx - s * hy
                wy = py + s * hx + c * hy
                ex, ey = self._robot(wx, wy)
                sep = math.hypot(ex - hx, ey - hy)
                # Too little motion to tell a body-fixed point from a world obstacle.
                if sep < 0.08:
                    continue
                d_body = math.hypot(x - hx, y - hy)
                d_world = math.hypot(x - ex, y - ey)
                if d_body <= 0.06 and d_body + 0.04 < d_world:
                    if not any(math.hypot(x - bx, y - by) <= 0.08 for bx, by in self.body_fixed):
                        self.body_fixed.append((x, y))
                    break
        for x, y, z in observed:
            self.body_hist.append((x, y, self.x, self.y, self.th, now))
        self.body_hist = [h for h in self.body_hist if now - h[5] <= 8.0][-400:]
        if len(self.body_fixed) > 40:
            self.body_fixed = self.body_fixed[-40:]

    def _is_body_fixed(self, x, y):
        return any(math.hypot(x - bx, y - by) <= 0.10 for bx, by in self.body_fixed)

    def _drop_body_fixed_cells(self):
        if not self.body_fixed:
            return
        for k, cell in list(self.cells.items()):
            x, y = self._robot(cell["x"], cell["y"])
            bx, by = cell.get("bx"), cell.get("by")
            if self._is_body_fixed(x, y) or (bx is not None and self._is_body_fixed(bx, by)):
                del self.cells[k]

    def robot_points(self):
        """Remembered obstacles in the current robot frame, for footprint sweep checks."""
        pts = []
        for cell in self.cells.values():
            x, y = self._robot(cell["x"], cell["y"])
            pts.append((x, y, int(cell.get("hits", 1)), float(cell.get("z", 0.0))))
        return pts

    def sweep_points(self):
        """Depth points used for rotation checks only.

        Old side observations expire quickly. Confirmed obstacles directly in
        front of E.T. in the camera's near/blind zone are retained until passed,
        because turning or curving must not forget a cup. Forward corridor
        decisions continue to use the unchanged Memory.decide().
        """
        now = self.clock()
        pts = []
        for cell in self.cells.values():
            x, y = self._robot(cell["x"], cell["y"])
            hits = int(cell.get("hits", 1))
            age = now - cell["t"]
            ttl = SWEEP_MEMORY_TTL_S if hits >= 2 else SWEEP_MEMORY_UNCONFIRMED_TTL_S
            blind_front = (
                hits >= 2 and age <= 30.0
                and 0.0 < x <= 0.85
                and abs(y) <= 0.274
            )
            if age <= ttl or blind_front:
                pts.append((x, y, hits, float(cell.get("z", 0.0))))
        return pts

    def decide(self, st, frame_available=True):
        now = self.clock()
        front = st["front_offset_m"]
        width = st["corridor_half_width_m"]
        last = self.last_analysis or {}
        blind = float(last.get("blind_until_m", 0.8))
        current_key = self.last_key if frame_available else None
        best = None
        kept = 0
        for k, cell in list(self.cells.items()):
            x, y = self._robot(cell["x"], cell["y"])
            fwd = x - front
            age = now - cell["t"]
            if fwd < -0.10 or age > 30.0:
                del self.cells[k]
                continue
            current = current_key is not None and cell["frame"] == current_key
            # The nearest floor rows are unreliable in depth, especially around
            # the grippers. If the robot approached an obstacle since last seeing
            # it, keep that obstacle throughout the near zone until it is passed.
            moved = math.hypot(self.x - cell.get("rx", self.x), self.y - cell.get("ry", self.y))
            near = max(blind + 0.10, st.get("slow_m", 0.90) + 0.10)
            retain = fwd <= blind + 0.10 or (fwd <= near and (moved > 0.01 or not frame_available))
            confirmed_mem = int(cell.get("hits", 1)) >= 2
            if not current and not retain and not confirmed_mem and age > 1.0:
                # Object moved away or was noise. An obstacle confirmed in >= 2
                # frames stays in the world frame until it is passed or expires.
                del self.cells[k]
                continue
            kept += 1
            if abs(y) > width:
                continue
            if best is None or fwd < best[0]:
                best = (fwd, y, cell["z"], not current, int(cell.get("hits", 1)))
        base = {
            "corridor_half_width_m": round(width, 3),
            "front_offset_m": round(front, 3),
            "memory_cells": kept,
        }
        if best is None:
            return dict(base, action="none", reason="depth_clear", nearest_m=None)
        d, y, z, remembered, hits = best
        side = "left" if y > 0.08 else ("right" if y < -0.08 else "center")
        confirmed = hits >= 2
        out = dict(base, nearest_m=round(max(0.0, d), 3), lateral_m=round(y, 3),
                   height_m=round(z, 3), side=side, remembered=remembered,
                   hits=hits, confirmed=confirmed,
                   reference="front_edge")
        if d <= st["stop_m"] and confirmed:
            out.update(action="stop", reason="depth_obstacle_stop")
        elif d <= st["stop_m"]:
            # Seen in only one frame: slow down, do not stop or replan yet.
            out.update(action="slow", reason="depth_obstacle_unconfirmed")
        elif d <= st["slow_m"]:
            out.update(action="slow", reason="depth_obstacle_slow")
        else:
            out.update(action="none", reason="depth_clear")
        return out
