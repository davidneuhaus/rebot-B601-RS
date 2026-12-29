#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
et_depth_server.py - Intel RealSense D415 depth server for E.T. (XLeRobot).

Runs as root on macOS (librealsense needs root for USB access there), started via the
macOS administrator dialog (et_depth_start.command). Opens ONLY the depth stream
(z16), so the bridge keeps the D415 colour image via UVC/AVFoundation.

Serves on 127.0.0.1 only (default port 8769):
  GET /health               status, fps, frame age, last error
  GET /api/depth/latest     metadata + zlib-compressed base64 uint16 depth (downsampled grid)
  GET /api/depth/obstacles  nearest obstacle per angular sector, floor-clipped band,
                            using the live head tilt from 127.0.0.1:8767/api/head

Robust: reconnects automatically, clean shutdown on Ctrl-C / SIGTERM.
Pure stdlib apart from pyrealsense2.
"""
import base64
import faulthandler
import atexit
import json
import math
import os
import signal
import struct
import sys
import threading
import time
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

USER_SITE = "/Users/david.neuhaus/Library/Python/3.9/lib/python/site-packages"
if USER_SITE not in sys.path:
    sys.path.insert(0, USER_SITE)

HOST = "127.0.0.1"
PORT = int(os.environ.get("ET_DEPTH_PORT", "8769"))
PIDFILE = "/Users/david.neuhaus/et_depth_server.pid"
CAMERA_CONFIG_PATH = "/Users/david.neuhaus/.et_camera.json"
HEAD_URL = "http://127.0.0.1:8767/api/head"
TICKS_PER_DEG = 4096.0 / 360.0
VERSION = "et_depth_server_v1"

STREAM_CANDIDATES = [(640, 480, 30), (640, 480, 15), (848, 480, 30), (848, 480, 15), (480, 270, 30)]
GRID_W = 80  # downsampled output grid width

# obstacle band (metres above floor)
BAND_MIN_Z_M = 0.06
BAND_MAX_Z_M = 1.10
MIN_FORWARD_M = 0.18     # ignore points closer than this (own body / noise)
MAX_RANGE_M = 3.0
SECTOR_HALF_FOV_DEG = 32.0
N_SECTORS = 9
MIN_POINTS_PER_SECTOR = 4


def is_self_body(u, v, w, h, z):
    # Own grippers appear in the lower image corners, very close to the camera.
    if z <= 0 or z > 0.45:
        return False
    x = u / float(max(1, w - 1))
    y = v / float(max(1, h - 1))
    return y >= 0.68 and (x <= 0.25 or x >= 0.80)


def log(msg):
    print("[et-depth %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def load_mount():
    try:
        with open(CAMERA_CONFIG_PATH, "r", encoding="utf-8") as f:
            cfg = json.load(f)
        return cfg.get("mount") or {}, bool(cfg.get("rotate_180", False))
    except Exception:
        return {}, False


def read_head():
    try:
        req = urllib.request.Request(HEAD_URL, headers={"Host": "127.0.0.1:8767"})
        with urllib.request.urlopen(req, timeout=0.6) as r:
            d = json.loads(r.read().decode("utf-8"))
        if d.get("tilt") is not None:
            return d
    except Exception:
        pass
    try:
        with open("/Users/david.neuhaus/.et_head_pose.json") as f:
            d = json.load(f)
        if d.get("tilt") is not None:
            d["source"] = "cache_file"
            return d
    except Exception:
        pass
    return None


def head_geometry(mount, tilt):
    zero = float(mount.get("tilt_zero_ticks", 1850))
    off = float(mount.get("mount_pitch_offset_deg", 0.0))
    down = (float(tilt) - zero) / TICKS_PER_DEG - off
    axis_h = float(mount.get("tilt_axis_height_m", 0.79))
    up = float(mount.get("camera_above_tilt_axis_m", 0.058))
    fwd = float(mount.get("camera_forward_of_tilt_axis_m", 0.02))
    th = math.radians(down)
    return {
        "tilt_ticks": int(tilt),
        "down_deg": down,
        "height_m": axis_h + up * math.cos(th) - fwd * math.sin(th),
        "forward_of_axis_m": fwd * math.cos(th) + up * math.sin(th),
    }



COLOR_ENABLED = os.environ.get("ET_DEPTH_COLOR", "1") == "1"


def _enhance_jpeg(img):
    """Same kind of brightening as the bridge UVC helper: lift shadows."""
    try:
        from PIL import ImageEnhance
        img = ImageEnhance.Brightness(img).enhance(1.08)
    except Exception:
        pass
    return img

class DepthWorker(threading.Thread):
    def __init__(self):
        super().__init__(name="et-depth-worker", daemon=True)
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.rs = None
        self.pipe = None
        self.profile_info = {}
        self.scale = 0.001
        self.intr = None
        self.latest = None       # dict(w,h,data(bytes z16),t,seq)
        self.seq = 0
        self.frames = 0
        self.last_error = None
        self.connected = False
        self.reconnects = 0
        self.started_t = time.time()
        self.fps = 0.0
        self.color_jpeg = None
        self.color_t = 0.0
        self.color_seq = 0
        self.color_error = None
        self.align = None
        self._fps_t = time.time()
        self._fps_n = 0

    def _import(self):
        if self.rs is None:
            import pyrealsense2 as rs  # noqa
            self.rs = rs
        return self.rs

    def _open(self):
        rs = self._import()
        last = None
        for (w, h, fps) in STREAM_CANDIDATES:
            pipe = rs.pipeline()
            cfg = rs.config()
            try:
                cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
                if COLOR_ENABLED:
                    cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps)
                prof = pipe.start(cfg)
                ds = prof.get_device().first_depth_sensor()
                self.scale = float(ds.get_depth_scale())
                vp = prof.get_stream(rs.stream.depth).as_video_stream_profile()
                i = vp.get_intrinsics()
                self.intr = {"fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
                             "width": i.width, "height": i.height, "model": str(i.model)}
                self.profile_info = {"width": w, "height": h, "fps": fps}
                self.pipe = pipe
                for _ in range(5):
                    pipe.wait_for_frames(5000)
                log("depth stream started %dx%d @ %d fps, scale %.6f m" % (w, h, fps, self.scale))
                return True
            except Exception as e:
                last = "%dx%d@%d: %s" % (w, h, fps, e)
                try:
                    pipe.stop()
                except Exception:
                    pass
        self.last_error = "cannot start depth stream: %s" % last
        return False

    def _close(self):
        if self.pipe is not None:
            try:
                self.pipe.stop()
            except Exception:
                pass
        self.pipe = None
        self.connected = False

    def run(self):
        if os.geteuid() != 0 and os.environ.get("ET_DEPTH_ALLOW_NONROOT") != "1":
            # pyrealsense2/libusb segfaults on macOS without root (crash in libusb_get_device_list),
            # so never touch the camera unless root. HTTP stays up and reports the problem.
            self.last_error = ("not running as root (uid %d): depth needs root on macOS; camera not opened "
                               "to avoid a pyrealsense2 crash. Start via et_depth_start.command.") % os.geteuid()
            log("ERROR: " + self.last_error)
            self.stop_evt.wait()
            return
        if os.geteuid() != 0:
            log("WARNING: not running as root (uid %d). On macOS librealsense usually fails with "
                "'failed to set power state'. Start via et_depth_start.command (admin dialog)." % os.geteuid())
        backoff = 1.0
        while not self.stop_evt.is_set():
            if self.pipe is None:
                try:
                    ok = self._open()
                except Exception as e:
                    ok = False
                    self.last_error = "pyrealsense2 error: %s" % e
                if not ok:
                    if os.geteuid() != 0 and self.last_error and "power state" in self.last_error:
                        self.last_error += " (needs root on macOS)"
                    log(self.last_error or "open failed")
                    self.stop_evt.wait(backoff)
                    backoff = min(10.0, backoff * 1.5)
                    continue
                backoff = 1.0
                self.connected = True
                self.last_error = None
            try:
                fs = self.pipe.wait_for_frames(3000)
                df = fs.get_depth_frame()
                if COLOR_ENABLED:
                    try:
                        cf = fs.get_color_frame()
                        if cf:
                            self._store_color(cf)
                    except Exception as e:
                        self.color_error = str(e)[:200]
                if not df:
                    continue
                w, h = df.get_width(), df.get_height()
                data = bytes(df.get_data())
                now = time.time()
                self.seq += 1
                with self.lock:
                    self.latest = {"w": w, "h": h, "data": data, "t": now, "seq": self.seq}
                self.frames += 1
                self._fps_n += 1
                if now - self._fps_t >= 2.0:
                    self.fps = self._fps_n / (now - self._fps_t)
                    self._fps_t, self._fps_n = now, 0
            except Exception as e:
                self.last_error = "frame error: %s" % e
                log(self.last_error + " -> reconnecting")
                self._close()
                self.reconnects += 1
                self.stop_evt.wait(1.0)
        self._close()

    def _store_color(self, cf):
        import io
        sys.path.insert(0, USER_SITE)
        from PIL import Image
        w, h = cf.get_width(), cf.get_height()
        img = Image.frombytes("RGB", (w, h), bytes(cf.get_data()))
        _, rot = load_mount()
        if rot:
            img = img.rotate(180)
        img = _enhance_jpeg(img)
        bio = io.BytesIO()
        img.save(bio, format="JPEG", quality=85)
        self.color_jpeg = bio.getvalue()
        self.color_t = time.time()
        self.color_seq += 1

    def snapshot(self):
        with self.lock:
            return dict(self.latest) if self.latest else None

    def health(self):
        snap = self.snapshot()
        age = round(time.time() - snap["t"], 3) if snap else None
        return {
            "ok": bool(self.connected and snap and age is not None and age < 2.0),
            "version": VERSION,
            "pid": os.getpid(),
            "uid": os.geteuid(),
            "root": os.geteuid() == 0,
            "connected": self.connected,
            "stream": self.profile_info,
            "depth_scale_m": self.scale,
            "intrinsics": self.intr,
            "frames": self.frames,
            "fps": round(self.fps, 1),
            "frame_age_s": age,
            "reconnects": self.reconnects,
            "uptime_s": round(time.time() - self.started_t, 1),
            "last_error": self.last_error,
            "color_enabled": COLOR_ENABLED,
            "color_seq": self.color_seq,
            "color_age_s": round(time.time() - self.color_t, 3) if self.color_t else None,
            "color_error": self.color_error,
        }


WORKER = DepthWorker()


def _grid(snap, gw=GRID_W):
    w, h = snap["w"], snap["h"]
    gh = max(1, int(round(gw * h / float(w))))
    src = snap["data"]
    out = bytearray()
    for gy in range(gh):
        y0 = gy * h // gh
        y1 = max(y0 + 1, (gy + 1) * h // gh)
        for gx in range(gw):
            x0 = gx * w // gw
            x1 = max(x0 + 1, (gx + 1) * w // gw)
            vals = []
            for y in range(y0, y1, max(1, (y1 - y0) // 3)):
                base = y * w
                for x in range(x0, x1, max(1, (x1 - x0) // 3)):
                    v = src[2 * (base + x)] | (src[2 * (base + x) + 1] << 8)
                    if v:
                        vals.append(v)
            if vals:
                vals.sort()
                m = vals[len(vals) // 2]
            else:
                m = 0
            out += struct.pack("<H", m)
    return gw, gh, bytes(out)


def latest_payload():
    snap = WORKER.snapshot()
    if not snap:
        return {"ok": False, "error": WORKER.last_error or "no depth frame yet", "health": WORKER.health()}
    gw, gh, data = _grid(snap)
    head = read_head()
    mount, rot = load_mount()
    geom = head_geometry(mount, head["tilt"]) if head else None
    return {
        "ok": True,
        "seq": snap["seq"],
        "t_unix": snap["t"],
        "age_s": round(time.time() - snap["t"], 3),
        "src_width": snap["w"],
        "src_height": snap["h"],
        "width": gw,
        "height": gh,
        "dtype": "uint16_le",
        "depth_scale_m": WORKER.scale,
        "encoding": "zlib+base64",
        "rotate_180": rot,
        "intrinsics_src": WORKER.intr,
        "head": head,
        "geometry": geom,
        "data": base64.b64encode(zlib.compress(data, 6)).decode("ascii"),
    }


def compute_obstacles(snap, head, mount, rotate_180=False, step=4):
    """Floor-clipped obstacle sectors. Returns dict."""
    w, h = snap["w"], snap["h"]
    src = snap["data"]
    intr = WORKER.intr or {}
    fx = float(intr.get("fx") or w / (2 * math.tan(math.radians(43.0))))
    fy = float(intr.get("fy") or fx)
    ppx = float(intr.get("ppx") or w / 2.0)
    ppy = float(intr.get("ppy") or h / 2.0)
    scale = WORKER.scale
    if head:
        g = head_geometry(mount, head["tilt"])
    else:
        g = head_geometry(mount, (mount.get("drive_pose") or {}).get("tilt", 2140))
    alpha = math.radians(g["down_deg"])
    ca, sa = math.cos(alpha), math.sin(alpha)
    cam_h = g["height_m"]
    shift = g["forward_of_axis_m"]
    sectors = []
    width_deg = 2 * SECTOR_HALF_FOV_DEG / N_SECTORS
    for i in range(N_SECTORS):
        lo = -SECTOR_HALF_FOV_DEG + i * width_deg
        sectors.append({"from_deg": round(lo, 1), "to_deg": round(lo + width_deg, 1),
                        "nearest_m": None, "_d": [], "points": 0, "floor_points": 0})
    valid = 0
    total = 0
    band_pts = 0
    for v in range(step // 2, h, step):
        for u in range(step // 2, w, step):
            su = (w - 1 - u) if rotate_180 else u
            sv = (h - 1 - v) if rotate_180 else v
            idx = 2 * (sv * w + su)
            raw = src[idx] | (src[idx + 1] << 8)
            total += 1
            if raw == 0:
                continue
            z = raw * scale
            if z < 0.15 or z > MAX_RANGE_M + 0.5:
                continue
            valid += 1
            if is_self_body(u, v, w, h, z):
                continue
            xc = (u - ppx) * z / fx
            yc = (v - ppy) * z / fy
            x_fwd = z * ca - yc * sa + shift
            z_floor = cam_h - (z * sa + yc * ca)
            y_left = -xc
            if x_fwd < MIN_FORWARD_M or x_fwd > MAX_RANGE_M:
                continue
            ang = math.degrees(math.atan2(y_left, x_fwd))
            if abs(ang) > SECTOR_HALF_FOV_DEG:
                continue
            si = min(N_SECTORS - 1, int((ang + SECTOR_HALF_FOV_DEG) / width_deg))
            sec = sectors[si]
            if z_floor < BAND_MIN_Z_M:
                sec["floor_points"] += 1
                continue
            if z_floor > BAND_MAX_Z_M:
                continue
            band_pts += 1
            sec["points"] += 1
            sec["_d"].append(math.hypot(x_fwd, y_left))
    for sec in sectors:
        d = sorted(sec.pop("_d"))
        if len(d) >= MIN_POINTS_PER_SECTOR:
            # robust nearest: a low percentile instead of the single minimum
            sec["nearest_m"] = round(d[max(0, int(len(d) * 0.10) - 0)], 3)
    centre = [s for s in sectors if s["from_deg"] < 12.0 and s["to_deg"] > -12.0]
    cn = [s["nearest_m"] for s in centre if s["nearest_m"] is not None]
    alln = [s["nearest_m"] for s in sectors if s["nearest_m"] is not None]
    return {
        "ok": True,
        "self_mask": True,
        "seq": snap["seq"],
        "age_s": round(time.time() - snap["t"], 3),
        "head": head,
        "head_known": head is not None,
        "geometry": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in g.items()},
        "band_m": [BAND_MIN_Z_M, BAND_MAX_Z_M],
        "valid_fraction": round(valid / float(total), 3) if total else 0.0,
        "obstacle_points": band_pts,
        "sectors": sectors,
        "nearest_center_m": min(cn) if cn else None,
        "nearest_any_m": min(alln) if alln else None,
        "convention": "sector angle: + = left, - = right (robot view); distances from tilt axis",
    }


def obstacles_payload():
    snap = WORKER.snapshot()
    if not snap:
        return {"ok": False, "error": WORKER.last_error or "no depth frame yet"}
    head = read_head()
    mount, rot = load_mount()
    return compute_obstacles(snap, head, mount, rot)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _local_ok(self):
        host = (self.headers.get("Host") or "").split(":")[0]
        return self.client_address[0] == "127.0.0.1" and host in ("127.0.0.1", "localhost")

    def _reply(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not self._local_ok():
            self._reply(403, {"ok": False, "error": "local only"})
            return
        p = self.path.split("?")[0]
        try:
            if p == "/health":
                self._reply(200, WORKER.health())
            elif p == "/api/depth/latest":
                self._reply(200, latest_payload())
            elif p == "/api/color/latest":
                jpg = WORKER.color_jpeg
                if not jpg:
                    self._reply(503, {"ok": False, "error": WORKER.color_error or "no color frame"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.send_header("X-Seq", str(WORKER.color_seq))
                self.send_header("X-Age", "%.3f" % (time.time() - WORKER.color_t))
                self.end_headers()
                self.wfile.write(jpg)
                return
            elif p == "/api/depth/obstacles":
                self._reply(200, obstacles_payload())
            else:
                self._reply(404, {"ok": False, "error": "not found"})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as e:
            self._reply(500, {"ok": False, "error": "%s: %s" % (type(e).__name__, e)})


def _daemonize(log_path):
    """Detach from the launching shell (osascript has no tty, so nohup fails there)."""
    if os.fork() > 0:
        os._exit(0)
    os.setsid()
    if os.fork() > 0:
        os._exit(0)
    try:
        fd = os.open(log_path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    except OSError:
        fd = os.open("/tmp/et_depth_server.log", os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    devnull = os.open(os.devnull, os.O_RDONLY)
    os.dup2(devnull, 0)
    os.dup2(fd, 1)
    os.dup2(fd, 2)
    sys.stdout = os.fdopen(1, "w", buffering=1)
    sys.stderr = sys.stdout


def main():
    if "--daemon" in sys.argv[1:]:
        _daemonize("/Users/david.neuhaus/et_depth_server.log")
    try:
        _fh = open("/Users/david.neuhaus/et_depth_fault.log", "a")
        faulthandler.enable(_fh)
    except Exception:
        faulthandler.enable()
    def _bye():
        log("process exiting (atexit)")
    atexit.register(_bye)
    for _sg in (signal.SIGHUP, signal.SIGPIPE):
        try:
            signal.signal(_sg, signal.SIG_IGN)
        except Exception:
            pass
    try:
        httpd = ThreadingHTTPServer((HOST, PORT), Handler)
    except OSError as e:
        log("cannot bind %s:%d: %s" % (HOST, PORT, e))
        return 2
    httpd.daemon_threads = True
    try:
        with open(PIDFILE, "w") as f:
            f.write(str(os.getpid()))
    except Exception:
        pass
    stop = threading.Event()

    def _sig(signum, frame):
        stop.set()
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    WORKER.start()
    threading.Thread(target=httpd.serve_forever, name="et-depth-http", daemon=True).start()
    log("listening on http://%s:%d (pid %d, uid %d)" % (HOST, PORT, os.getpid(), os.geteuid()))
    try:
        while not stop.is_set():
            stop.wait(0.5)
    finally:
        log("shutting down")
        WORKER.stop_evt.set()
        httpd.shutdown()
        WORKER.join(timeout=4.0)
        try:
            if os.path.exists(PIDFILE) and open(PIDFILE).read().strip() == str(os.getpid()):
                os.unlink(PIDFILE)
        except Exception:
            pass
        log("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
