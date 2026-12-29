#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
et_realsense.py - Optional Intel RealSense D415 depth + aligned RGB module for E.T. (XLeRobot).

Designed to run behind the `depth.enabled` flag in `~/.et_camera.json` with graceful
automatic fallback to UVC RGB-only (AVFoundation) whenever `pyrealsense2` is missing or
cannot open the USB interface (e.g. macOS non-root `failed to set power state`).

Features:
  1. Aligned depth + color pipeline (rs.align(rs.stream.color))
  2. Auto-exposure ROI on the lower half of the RGB image (ignores bright windows)
  3. Depth -> robot-frame obstacle points for et_nav dynamic obstacle layer & et_floor_guard
  4. 3D grasp target deprojection (cx, cy -> median depth -> camera & robot 3D coordinates)
"""
import json
import math
import os
import statistics
import time
from typing import Any, Dict, List, Optional, Tuple

CAMERA_CONFIG_PATH = os.path.expanduser("~/.et_camera.json")


def load_camera_config(path: Optional[str] = None) -> Dict[str, Any]:
    p = path or CAMERA_CONFIG_PATH
    try:
        with open(p, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            return data
    except Exception:
        pass
    return {}


def is_depth_enabled(cfg: Optional[Dict[str, Any]] = None) -> bool:
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    return bool((c.get("depth") or {}).get("enabled", False))


def _import_rs():
    try:
        import pyrealsense2 as rs  # type: ignore
        return rs, None
    except Exception as e:
        return None, f"pyrealsense2 import failed: {e}"


def camera_point_to_robot(xc: float, yc: float, zc: float, mount: Dict[str, Any]) -> Tuple[float, float, float]:
    """Convert RealSense camera-frame 3D point (x=right, y=down, z=forward) to
    robot frame (x=forward, y=left, z=up from floor), given mount height_m and pitch_deg
    (negative pitch_deg means tilted downward, e.g. -35.0)."""
    h = float(mount.get("height_m", 0.85))
    pitch_rad = math.radians(float(mount.get("pitch_deg", 0.0)))
    # In camera frame: forward = zc, down = yc, right = xc.
    # Pitch down by alpha = -pitch_rad (>0 when looking down):
    alpha = -pitch_rad
    cos_a = math.cos(alpha)
    sin_a = math.sin(alpha)
    x_fwd = zc * cos_a - yc * sin_a
    z_up_rel = -(zc * sin_a + yc * cos_a)
    y_left = -xc
    z_floor = h + z_up_rel
    return (x_fwd, y_left, z_floor)


def deproject_pixel_pinhole(u: float, v: float, depth_m: float,
                            fx: float, fy: float, ppx: float, ppy: float) -> Tuple[float, float, float]:
    """Standard pinhole deprojection (pure Python, works even without rs2_deproject_pixel_to_point)."""
    xc = (u - ppx) * depth_m / fx
    yc = (v - ppy) * depth_m / fy
    zc = depth_m
    return (xc, yc, zc)


class RealSenseD415:
    """Managed D415 aligned RGB+Depth session with lower-half AE ROI and safe fallback."""

    def __init__(self, cfg: Optional[Dict[str, Any]] = None):
        self.cfg = cfg if isinstance(cfg, dict) else load_camera_config()
        self.pipe = None
        self.align = None
        self.intrinsics = None
        self.last_error: Optional[str] = None
        self._rs = None

    def start(self) -> Tuple[bool, str]:
        if not is_depth_enabled(self.cfg):
            self.last_error = "depth.enabled is false in ~/.et_camera.json"
            return False, self.last_error
        rs, err = _import_rs()
        if rs is None:
            self.last_error = err
            return False, str(err)
        self._rs = rs
        dcfg = self.cfg.get("depth") or {}
        w = int(dcfg.get("width", 640))
        h = int(dcfg.get("height", 480))
        fps = int(dcfg.get("fps", 15))
        try:
            pipe = rs.pipeline()
            rcfg = rs.config()
            rcfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps)
            rcfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            prof = pipe.start(rcfg)
            self.pipe = pipe
            self.align = rs.align(rs.stream.color)
            # Configure lower-half AE ROI + backlight compensation on RGB sensor
            if dcfg.get("ae_roi_lower_half", True):
                self._apply_ae_roi(prof, w, h)
            # Warmup frames for AE settle
            for _ in range(10):
                fs = pipe.wait_for_frames(3000)
            afs = self.align.process(fs)
            cf = afs.get_color_frame()
            if cf:
                self.intrinsics = cf.profile.as_video_stream_profile().get_intrinsics()
            self.last_error = None
            return True, "ok"
        except Exception as e:
            self.last_error = f"RealSense start failed (fallback to UVC RGB): {e}"
            self.stop()
            return False, self.last_error

    def _apply_ae_roi(self, prof, w: int, h: int) -> None:
        rs = self._rs
        if rs is None:
            return
        try:
            dev = prof.get_device()
            for sensor in dev.query_sensors():
                sname = sensor.get_info(rs.camera_info.name)
                if "rgb" in sname.lower():
                    if sensor.supports(rs.option.backlight_compensation):
                        sensor.set_option(rs.option.backlight_compensation, 1.0)
                    if sensor.supports(rs.option.power_line_frequency):
                        sensor.set_option(rs.option.power_line_frequency, 1.0)  # 50 Hz Europe
                    if sensor.is_roi_sensor():
                        roi_s = sensor.as_roi_sensor()
                        roi = rs.region_of_interest()
                        roi.min_x = int(w * 0.10)
                        roi.max_x = int(w * 0.90)
                        roi.min_y = int(h * 0.45)  # lower half: floor & table, ignore windows
                        roi.max_y = int(h * 0.95)
                        roi_s.set_region_of_interest(roi)
        except Exception:
            pass

    def stop(self) -> None:
        if self.pipe is not None:
            try:
                self.pipe.stop()
            except Exception:
                pass
        self.pipe = None
        self.align = None

    def get_aligned_frames(self, timeout_ms: int = 3000):
        if self.pipe is None or self.align is None:
            ok, err = self.start()
            if not ok:
                return None, None, err
        try:
            fs = self.pipe.wait_for_frames(timeout_ms)
            afs = self.align.process(fs)
            cf = afs.get_color_frame()
            df = afs.get_depth_frame()
            if not cf or not df:
                return None, None, "missing color or depth frame"
            return cf, df, None
        except Exception as e:
            self.last_error = str(e)
            return None, None, self.last_error

    def depth_obstacles(self, depth_frame, step_px: int = 16,
                        min_z_m: float = 0.05, max_z_m: float = 1.10,
                        max_range_m: float = 2.0) -> List[Dict[str, float]]:
        """Sample aligned depth frame and return obstacle points in robot frame
        (x_m forward, y_m left, z_m above floor) for et_nav dynamic layer & floor guard."""
        if depth_frame is None or self.intrinsics is None:
            return []
        mount = self.cfg.get("mount") or {}
        rotate_180 = bool(self.cfg.get("rotate_180", False))
        w = depth_frame.get_width()
        h = depth_frame.get_height()
        fx, fy = self.intrinsics.fx, self.intrinsics.fy
        ppx, ppy = self.intrinsics.ppx, self.intrinsics.ppy
        pts: List[Dict[str, float]] = []
        for v in range(step_px // 2, h, step_px):
            for u in range(step_px // 2, w, step_px):
                su = (w - 1 - u) if rotate_180 else u
                sv = (h - 1 - v) if rotate_180 else v
                d = float(depth_frame.get_distance(su, sv))
                if d < 0.20 or d > max_range_m:
                    continue
                xc, yc, zc = deproject_pixel_pinhole(u, v, d, fx, fy, ppx, ppy)
                xf, yl, zf = camera_point_to_robot(xc, yc, zc, mount)
                if min_z_m <= zf <= max_z_m and 0.15 <= xf <= max_range_m and abs(yl) <= 0.65:
                    pts.append({
                        "x_m": round(xf, 3),
                        "y_m": round(yl, 3),
                        "z_m": round(zf, 3),
                        "dist_m": round(math.hypot(xf, yl), 3),
                    })
        pts.sort(key=lambda p: p["dist_m"])
        return pts

    def locate_target_3d(self, cx: float, cy: float, depth_frame,
                         window_px: int = 5) -> Optional[Dict[str, Any]]:
        """Deproject normalized image target (cx, cy in 0..1) using median depth in a
        small window around the pixel. Returns camera-frame and robot-frame 3D coordinates."""
        if depth_frame is None or self.intrinsics is None:
            return None
        rotate_180 = bool(self.cfg.get("rotate_180", False))
        w = depth_frame.get_width()
        h = depth_frame.get_height()
        u = max(0, min(w - 1, int(round(cx * (w - 1)))))
        v = max(0, min(h - 1, int(round(cy * (h - 1)))))
        samples: List[float] = []
        r = max(1, int(window_px))
        for dv in range(-r, r + 1):
            for du in range(-r, r + 1):
                uu = max(0, min(w - 1, u + du))
                vv = max(0, min(h - 1, v + dv))
                su = (w - 1 - uu) if rotate_180 else uu
                sv = (h - 1 - vv) if rotate_180 else vv
                d = float(depth_frame.get_distance(su, sv))
                if 0.15 <= d <= 4.0:
                    samples.append(d)
        if not samples:
            return None
        med_d = float(statistics.median(samples))
        xc, yc, zc = deproject_pixel_pinhole(
            float(u), float(v), med_d,
            self.intrinsics.fx, self.intrinsics.fy,
            self.intrinsics.ppx, self.intrinsics.ppy,
        )
        xf, yl, zf = camera_point_to_robot(xc, yc, zc, self.cfg.get("mount") or {})
        return {
            "depth_m": round(med_d, 4),
            "samples": len(samples),
            "point_3d_cam_m": [round(xc, 4), round(yc, 4), round(zc, 4)],
            "point_3d_robot_m": [round(xf, 4), round(yl, 4), round(zf, 4)],
        }


def try_locate_3d(cx: float, cy: float, cfg: Optional[Dict[str, Any]] = None) -> Optional[Dict[str, Any]]:
    """One-shot helper for et_mcp_client._tool_locate_object. Never raises; returns None
    if depth is disabled or unavailable (caller keeps RGB-only behaviour)."""
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    if not is_depth_enabled(c):
        return None
    if (c.get("depth") or {}).get("server_url") or os.geteuid() != 0:
        # Never open pyrealsense2 in the bridge process: without root it segfaults on macOS.
        return locate_3d_from_server(cx, cy, c)
    rs_cam = RealSenseD415(c)
    try:
        cf, df, err = rs_cam.get_aligned_frames(timeout_ms=2500)
        if df is None:
            return None
        return rs_cam.locate_target_3d(cx, cy, df)
    except Exception:
        return None
    finally:
        rs_cam.stop()


def probe_status(cfg: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """Read-only status check for et_status / CLI diagnostics."""
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    rs, err = _import_rs()
    return {
        "depth_enabled": is_depth_enabled(c),
        "pyrealsense2_installed": rs is not None,
        "import_error": err,
        "fallback_to_uvc": bool((c.get("depth") or {}).get("fallback_to_uvc", True)),
    }


if __name__ == "__main__":
    print(json.dumps(probe_status(), indent=2))


# --------------------------------------------------------------------------
# Depth server client (et_depth_server.py, root, 127.0.0.1:8769)
# --------------------------------------------------------------------------
import urllib.request

DEPTH_SERVER_URL = "http://127.0.0.1:8769"


def _depth_cfg(cfg=None):
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    return c.get("depth") or {}


def depth_server_url(cfg=None):
    return str(_depth_cfg(cfg).get("server_url") or DEPTH_SERVER_URL).rstrip("/")


def _get_json(url, timeout):
    req = urllib.request.Request(url, headers={"Host": "127.0.0.1:8769"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def fetch_depth_obstacles(cfg=None, timeout=0.35):
    """Obstacle sectors from the root depth server, or None if depth is disabled or the
    server is unreachable / has no fresh frame (caller keeps RGB-only behaviour)."""
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    d = _depth_cfg(c)
    if not d.get("enabled", False):
        return None
    base = depth_server_url(c)
    max_age = float(d.get("max_age_s", 1.0))
    try:
        # Use the downsampled grid on the live server: smaller computation and a
        # self-mask that also applies while the old root daemon is still running.
        if base == DEPTH_SERVER_URL:
            latest = _get_json(base + "/api/depth/latest", timeout)
            if not isinstance(latest, dict) or not latest.get("ok"):
                return None
            if float(latest.get("age_s") or 0.0) > max_age:
                return None
            return obstacles_from_masked_grid(latest, c)
        res = _get_json(base + "/api/depth/obstacles", timeout)
    except Exception:
        return None
    if not isinstance(res, dict) or not res.get("ok"):
        return None
    if float(res.get("age_s") or 0.0) > max_age:
        return None
    return res


def fetch_depth_latest(cfg=None, timeout=1.0):
    d = _depth_cfg(cfg)
    if not d.get("enabled", False):
        return None
    try:
        res = _get_json(depth_server_url(cfg) + "/api/depth/latest", timeout)
    except Exception:
        return None
    return res if isinstance(res, dict) and res.get("ok") else None


def decode_depth_grid(latest):
    """Decode /api/depth/latest into (width, height, list of uint16 raw values)."""
    import base64
    import zlib
    raw = zlib.decompress(base64.b64decode(latest["data"]))
    w, h = int(latest["width"]), int(latest["height"])
    vals = [raw[2 * i] | (raw[2 * i + 1] << 8) for i in range(w * h)]
    return w, h, vals


def depth_server_health(cfg=None, timeout=0.35):
    try:
        return _get_json(depth_server_url(cfg) + "/health", timeout)
    except Exception:
        return None


def obstacles_from_masked_grid(latest, cfg=None):
    """Recompute obstacle sectors from the depth grid, ignoring the robot's own grippers.
    Also works with an already running root server that predates the server-side mask."""
    w, h, vals = decode_depth_grid(latest)
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    mount = c.get("mount") or {}
    geom = latest.get("geometry")
    if not geom:
        zero = float(mount.get("tilt_zero_ticks", 1850))
        tilt = float((mount.get("drive_pose") or {}).get("tilt", 2140))
        down = (tilt - zero) / (4096.0 / 360.0) - float(mount.get("mount_pitch_offset_deg", 0.0))
        a0 = math.radians(down)
        above = float(mount.get("camera_above_tilt_axis_m", 0.058))
        forward = float(mount.get("camera_forward_of_tilt_axis_m", 0.02))
        geom = {
            "down_deg": down,
            "height_m": float(mount.get("tilt_axis_height_m", 0.79)) + above * math.cos(a0) - forward * math.sin(a0),
            "forward_of_axis_m": forward * math.cos(a0) + above * math.sin(a0),
        }
    intr = latest.get("intrinsics_src") or {}
    sw = float(latest.get("src_width") or 640)
    sh = float(latest.get("src_height") or 480)
    fx = float(intr.get("fx") or sw / 1.6)
    fy = float(intr.get("fy") or fx)
    ppx = float(intr.get("ppx") or sw / 2.0)
    ppy = float(intr.get("ppy") or sh / 2.0)
    scale = float(latest.get("depth_scale_m") or 0.001)
    a = math.radians(float(geom["down_deg"]))
    ca, sa = math.cos(a), math.sin(a)
    cam_h = float(geom["height_m"])
    shift = float(geom.get("forward_of_axis_m", 0.0))
    n = 9
    width = 64.0 / n
    data = [[] for _ in range(n)]
    floors = [0] * n
    valid = masked = band = 0
    xcols = [(((x + 0.5) * sw / w) - ppx) / fx for x in range(w)]
    for y in range(h):
        yn = (((y + 0.5) * sh / h) - ppy) / fy
        fy_part = ca - yn * sa
        fz_part = sa + yn * ca
        lower = y >= 0.68 * (h - 1)
        row = y * w
        for x in range(w):
            raw = vals[row + x]
            if not raw:
                continue
            z = raw * scale
            if z < 0.15 or z > 3.5:
                continue
            valid += 1
            if lower and z <= 0.45 and (x <= 0.25 * (w - 1) or x >= 0.80 * (w - 1)):
                masked += 1
                continue
            xf = z * fy_part + shift
            if xf < 0.18 or xf > 3.0:
                continue
            yl = -xcols[x] * z
            ang = math.degrees(math.atan2(yl, xf))
            if abs(ang) > 32.0:
                continue
            si = min(n - 1, int((ang + 32.0) / width))
            zf = cam_h - z * fz_part
            if zf < 0.06:
                floors[si] += 1
                continue
            if zf > 1.10:
                continue
            band += 1
            data[si].append(math.hypot(xf, yl))
    sectors = []
    for i in range(n):
        d = sorted(data[i])
        sectors.append({
            "from_deg": round(-32.0 + i * width, 1),
            "to_deg": round(-32.0 + (i + 1) * width, 1),
            "nearest_m": round(d[int(len(d) * 0.10)], 3) if len(d) >= 2 else None,
            "points": len(d),
            "floor_points": floors[i],
        })
    cn = [s["nearest_m"] for s in sectors
          if s["from_deg"] < 12.0 and s["to_deg"] > -12.0 and s["nearest_m"] is not None]
    an = [s["nearest_m"] for s in sectors if s["nearest_m"] is not None]
    return {
        "ok": True,
        "self_mask": True,
        "self_masked_points": masked,
        "seq": latest.get("seq"),
        "age_s": latest.get("age_s", 0.0),
        "head": latest.get("head"),
        "head_known": latest.get("head") is not None,
        "geometry": geom,
        "valid_fraction": round(valid / float(w * h), 3) if w * h else 0.0,
        "obstacle_points": band,
        "sectors": sectors,
        "nearest_center_m": min(cn) if cn else None,
        "nearest_any_m": min(an) if an else None,
    }


def depth_decision(obs, stop_m=0.60, slow_m=1.00, min_valid_fraction=0.15):
    """Conservative depth decision from obstacle sectors.
    Returns dict(action='stop'|'slow'|'none', nearest_m, side, reason) or None if unusable."""
    if not obs or not obs.get("ok"):
        return None
    if float(obs.get("valid_fraction") or 0.0) < min_valid_fraction:
        return {"action": "none", "reason": "depth_low_coverage", "nearest_m": None}
    sectors = obs.get("sectors") or []
    centre = [s for s in sectors if s.get("from_deg", 0) < 12.0 and s.get("to_deg", 0) > -12.0
              and s.get("nearest_m") is not None]
    if not centre:
        return {"action": "none", "reason": "depth_clear", "nearest_m": None}
    best = min(centre, key=lambda s: s["nearest_m"])
    nd = float(best["nearest_m"])
    mid = (float(best["from_deg"]) + float(best["to_deg"])) / 2.0
    side = "left" if mid > 4.0 else ("right" if mid < -4.0 else "center")
    if nd <= stop_m:
        return {"action": "stop", "reason": "depth_obstacle_stop", "nearest_m": nd, "side": side}
    if nd <= slow_m:
        return {"action": "slow", "reason": "depth_obstacle_slow", "nearest_m": nd, "side": side}
    return {"action": "none", "reason": "depth_clear", "nearest_m": nd, "side": side}


def locate_3d_from_server(cx, cy, cfg=None):
    """3D target from the depth server's downsampled grid. Approximate (grid + depth intrinsics).
    Returns None if the server is unavailable."""
    c = cfg if isinstance(cfg, dict) else load_camera_config()
    latest = fetch_depth_latest(c)
    if not latest:
        return None
    try:
        w, h, vals = decode_depth_grid(latest)
        scale = float(latest.get("depth_scale_m") or 0.001)
        intr = latest.get("intrinsics_src") or {}
        sw = float(latest.get("src_width") or 640)
        sh = float(latest.get("src_height") or 480)
        fx = float(intr.get("fx") or sw / 1.6) * w / sw
        fy = float(intr.get("fy") or sw / 1.6) * h / sh
        ppx = float(intr.get("ppx") or sw / 2.0) * w / sw
        ppy = float(intr.get("ppy") or sh / 2.0) * h / sh
        u = max(0, min(w - 1, int(round(float(cx) * (w - 1)))))
        v = max(0, min(h - 1, int(round(float(cy) * (h - 1)))))
        samples = []
        for dv in (-1, 0, 1):
            for du in (-1, 0, 1):
                uu, vv = max(0, min(w - 1, u + du)), max(0, min(h - 1, v + dv))
                d = vals[vv * w + uu] * scale
                if 0.15 <= d <= 4.0:
                    samples.append(d)
        if not samples:
            return None
        med = float(statistics.median(samples))
        xc, yc, zc = deproject_pixel_pinhole(float(u), float(v), med, fx, fy, ppx, ppy)
        mount = dict(c.get("mount") or {})
        g = latest.get("geometry") or {}
        if g:
            mount["height_m"] = g.get("height_m", mount.get("height_m", 0.85))
            mount["pitch_deg"] = -float(g.get("down_deg", 0.0))
        xf, yl, zf = camera_point_to_robot(xc, yc, zc, mount)
        if g.get("forward_of_axis_m") is not None:
            xf += float(g["forward_of_axis_m"])
        return {
            "source": "depth_server",
            "depth_m": round(med, 4),
            "samples": len(samples),
            "point_3d_cam_m": [round(xc, 4), round(yc, 4), round(zc, 4)],
            "point_3d_robot_m": [round(xf, 4), round(yl, 4), round(zf, 4)],
            "approx": True,
        }
    except Exception:
        return None
