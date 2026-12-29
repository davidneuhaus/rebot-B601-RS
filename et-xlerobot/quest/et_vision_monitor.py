#!/usr/bin/env python3
"""E.T. Vision Monitor — local-only live camera view with object boxes.

Binds strictly to 127.0.0.1:8766. Pure Python 3.9 stdlib.
Reads the bridge token from ~/.et_mcp_bridge_token at runtime.
Does not move any servo.
"""

import base64
import fcntl
import json
import os
import re
import subprocess
import tempfile
import threading
import time
import http.client
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HOST = "127.0.0.1"
PORT = 8766
CAM_SNAP_BIN = "/tmp/et_cam_snap"
CAPTURE_LOCK_PATH = "/tmp/et_cam_capture.lock"
TOKEN_PATH = os.path.expanduser("~/.et_mcp_bridge_token")
CALIB_PATH = os.path.expanduser("~/.et_hand_eye_cal.json")
DETECT_URL = "https://et-mcp.david-neuhaus.workers.dev/api/vision-detect"
BUILTIN_MACBOOK_CAM_UID = "6C707041-05AC-0011-0002-000000000001"
CAMERA_ROLES = ("head", "wrist_left", "wrist_right", "room")
ROLE_LABELS = {
    "head": "Kopf",
    "wrist_left": "Handgelenk Links",
    "wrist_right": "Handgelenk Rechts",
    "room": "Raum-C920",
}
FRAME_MAX_AGE = 0.7
CLIENT_ACTIVE_SEC = 4.0


def parse_system_profiler_cameras(text):
    cameras = []
    cur = None
    for raw_line in (text or "").splitlines():
        line = raw_line.rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if indent == 0 and stripped.endswith(":"):
            continue
        if indent <= 6 and stripped.endswith(":") and ":" not in stripped[:-1]:
            if cur and cur.get("uid"):
                cameras.append(cur)
            cur = {"name": stripped[:-1].strip(), "model_id": "", "uid": ""}
            continue
        if cur is None:
            continue
        if ":" in stripped:
            k, v = stripped.split(":", 1)
            key = k.strip().lower()
            val = v.strip()
            if key in ("model id", "modell-id"):
                cur["model_id"] = val
            elif key in ("unique id", "eindeutige id"):
                cur["uid"] = val
    if cur and cur.get("uid"):
        cameras.append(cur)
    return cameras


def _is_et_usb_cam(cam):
    name = (cam.get("name") or "").lower()
    model = (cam.get("model_id") or "").lower()
    return ("usb2.0_cam1" in name) or ("vendorid_1443" in model and "productid_37424" in model)


def _is_builtin_or_virtual_cam(cam):
    name = (cam.get("name") or "").lower()
    model = (cam.get("model_id") or "").lower()
    uid = (cam.get("uid") or "").upper()
    if uid == BUILTIN_MACBOOK_CAM_UID or uid.startswith("6C707041-05AC-"):
        return True
    for kw in ("macbook", "facetime", "appleh13", "continuity", "iphone", "ipad", "desk view", "schreibtischansicht", "obs ", "virtual"):
        if kw in name or kw in model:
            return True
    return False


def _uid_sort_key(cam):
    uid = (cam.get("uid") or "").strip().lower()
    try:
        return (0, int(uid, 16), uid)
    except ValueError:
        return (1, 0, uid)


def discover_cameras(profiler_output=None):
    if profiler_output is None:
        try:
            res = subprocess.run(
                ["/usr/sbin/system_profiler", "SPCameraDataType"],
                capture_output=True, text=True, timeout=8,
            )
            profiler_output = res.stdout or ""
        except Exception:
            profiler_output = ""
    def _is_rs(c):
        n = (c.get("name") or "").lower()
        m = (c.get("model_id") or "").lower()
        u = (c.get("uid") or "").lower()
        return ("realsense" in n) or ("vendorid_32902" in m and "productid_2771" in m) or ("80860ad3" in u)
    cams = parse_system_profiler_cameras(profiler_output)
    rs_cams = sorted([c for c in cams if _is_rs(c)], key=_uid_sort_key)
    et_cams = sorted([c for c in cams if _is_et_usb_cam(c)], key=_uid_sort_key)
    other_cams = [c for c in cams if not _is_et_usb_cam(c) and not _is_rs(c)]
    uids = {role: None for role in CAMERA_ROLES}
    details = {}
    if rs_cams:
        uids["head"] = rs_cams[0]["uid"]
        details["head"] = dict(rs_cams[0], source="realsense_d415")
        wrist_cams = et_cams[-2:] if len(et_cams) >= 2 else et_cams
        if len(wrist_cams) >= 1:
            uids["wrist_left"] = wrist_cams[0]["uid"]
            details["wrist_left"] = wrist_cams[0]
        if len(wrist_cams) >= 2:
            uids["wrist_right"] = wrist_cams[1]["uid"]
            details["wrist_right"] = wrist_cams[1]
    else:
        if len(et_cams) >= 1:
            uids["head"] = et_cams[0]["uid"]
            details["head"] = et_cams[0]
        if len(et_cams) >= 2:
            uids["wrist_left"] = et_cams[1]["uid"]
            details["wrist_left"] = et_cams[1]
        if len(et_cams) >= 3:
            uids["wrist_right"] = et_cams[2]["uid"]
            details["wrist_right"] = et_cams[2]
    external_cams = [c for c in other_cams if not _is_builtin_or_virtual_cam(c)]
    builtin_cams = [
        c for c in other_cams
        if (c.get("uid", "").upper() == BUILTIN_MACBOOK_CAM_UID)
        or ("macbook" in (c.get("name") or "").lower())
        or ("facetime" in (c.get("name") or "").lower())
    ]
    if external_cams:
        uids["room"] = external_cams[0]["uid"]
        details["room"] = dict(external_cams[0], source="external_usb")
    elif builtin_cams:
        uids["room"] = builtin_cams[0]["uid"]
        details["room"] = dict(builtin_cams[0], source="builtin_macbook")
    elif other_cams:
        uids["room"] = other_cams[0]["uid"]
        details["room"] = dict(other_cams[0], source="other")
    return {"uids": uids, "details": details, "all": cams}


class CaptureLock(object):
    """Cross-process lock so monitor snapshots do not pile onto the camera helper."""

    def __enter__(self):
        self.fd = os.open(CAPTURE_LOCK_PATH, os.O_CREAT | os.O_RDWR, 0o666)
        fcntl.flock(self.fd, fcntl.LOCK_EX)
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            fcntl.flock(self.fd, fcntl.LOCK_UN)
        finally:
            os.close(self.fd)
        return False


def normalize_role(camera):
    role = (camera or "head").strip().lower()
    role = {"left_wrist": "wrist_left", "right_wrist": "wrist_right", "kopf": "head"}.get(role, role)
    if role not in CAMERA_ROLES:
        return "head"
    return role


def apply_homography(H, u, v):
    x = H[0][0] * u + H[0][1] * v + H[0][2]
    y = H[1][0] * u + H[1][1] * v + H[1][2]
    w = H[2][0] * u + H[2][1] * v + H[2][2]
    if abs(w) < 1e-9:
        w = 1e-9
    return x / w, y / w


def image_to_table(cx, cy):
    u = max(0.0, min(1.0, float(cx)))
    v = max(0.0, min(1.0, float(cy)))
    try:
        if os.path.isfile(CALIB_PATH):
            with open(CALIB_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)
            H = data.get("homography")
            if isinstance(H, list) and len(H) == 3:
                x_m, y_m = apply_homography(H, u, v)
                return round(x_m, 3), round(y_m, 3), True
    except Exception:
        pass
    x_m = 0.21 - 0.11 * v
    y_m = 0.14 * (1.0 - 2.0 * u)
    return round(x_m, 3), round(y_m, 3), False


def read_token():
    try:
        with open(TOKEN_PATH, "r", encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


class MonitorState(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.cameras = discover_cameras()
        self.cameras_at = time.time()
        self.frames = {}
        self.errors = {}
        self.wanted = {}
        self.fps = {}
        self.frame_times = {role: [] for role in CAMERA_ROLES}
        self.detect_lock = threading.Lock()
        self.last_detect = {}
        self.stop = threading.Event()
        self.live_enabled = False
        self.live_epoch = 0
        self.active_conns = []

    def refresh_cameras(self, force=False):
        with self.lock:
            age = time.time() - self.cameras_at
        if force or age > 20:
            disc = discover_cameras()
            with self.lock:
                self.cameras = disc
                self.cameras_at = time.time()
        with self.lock:
            return {
                "uids": dict(self.cameras["uids"]),
                "details": dict(self.cameras["details"]),
            }

    def client_watching_locked(self):
        now = time.time()
        return any(now - ts <= CLIENT_ACTIVE_SEC for ts in self.wanted.values())

    def cancel_active_detects(self):
        with self.lock:
            conns = list(self.active_conns)
            self.active_conns = []
        for conn in conns:
            try:
                conn.close()
            except Exception:
                pass

    def note_want(self, role):
        with self.lock:
            self.wanted[role] = time.time()

    def get_frame(self, role, wait=True):
        self.note_want(role)
        deadline = time.time() + (6.0 if wait else 0.0)
        while True:
            with self.lock:
                item = self.frames.get(role)
                err = self.errors.get(role)
            if item and (time.time() - item["ts"]) <= 2.5:
                return item, None
            if time.time() >= deadline:
                if item:
                    return item, None
                return None, err or "noch kein Kamerabild"
            time.sleep(0.08)

    def capture_one(self, role):
        disc = self.refresh_cameras()
        uid = disc["uids"].get(role)
        if not uid:
            with self.lock:
                self.errors[role] = "Kamera '%s' nicht gefunden" % role
            return
        if not (os.path.isfile(CAM_SNAP_BIN) and os.access(CAM_SNAP_BIN, os.X_OK)):
            with self.lock:
                self.errors[role] = "Kamera-Helfer /tmp/et_cam_snap fehlt"
            return
        fd, out_path = tempfile.mkstemp(prefix="et_monitor_%s_" % role, suffix=".jpg")
        os.close(fd)
        try:
            with CaptureLock():
                res = subprocess.run(
                    [CAM_SNAP_BIN, uid, out_path],
                    capture_output=True, text=True, timeout=10,
                )
            if res.returncode != 0:
                err = (res.stderr or res.stdout or "exit %s" % res.returncode).strip()
                if "CAMERA_NOT_FOUND" in err:
                    self.refresh_cameras(force=True)
                with self.lock:
                    self.errors[role] = err[:180]
                return
            with open(out_path, "rb") as f:
                raw = f.read()
            if len(raw) < 100 or raw[:2] != b"\xff\xd8":
                with self.lock:
                    self.errors[role] = "Kamerabild leer oder kein JPEG"
                return
            now = time.time()
            with self.lock:
                self.frames[role] = {"jpeg": raw, "ts": now, "uid": uid}
                self.errors.pop(role, None)
                times = self.frame_times.setdefault(role, [])
                times.append(now)
                self.frame_times[role] = [t for t in times if now - t <= 5.0]
                span = self.frame_times[role]
                if len(span) >= 2 and span[-1] > span[0]:
                    self.fps[role] = (len(span) - 1) / (span[-1] - span[0])
                else:
                    self.fps[role] = 0.0
        except Exception as e:
            with self.lock:
                self.errors[role] = str(e)[:180]
        finally:
            try:
                os.unlink(out_path)
            except OSError:
                pass

    def loop(self):
        while not self.stop.is_set():
            now = time.time()
            with self.lock:
                wanted = [r for r, ts in self.wanted.items() if now - ts <= CLIENT_ACTIVE_SEC]
            if not wanted:
                self.stop.wait(0.25)
                continue
            order = [r for r in CAMERA_ROLES if r in wanted]
            for role in order:
                if self.stop.is_set():
                    break
                with self.lock:
                    item = self.frames.get(role)
                if item and (time.time() - item["ts"]) < FRAME_MAX_AGE:
                    continue
                self.capture_one(role)
            self.stop.wait(0.05)


STATE = None



# --- LD19 LiDAR: et_bridge.py is the only serial port owner -------------------
BRIDGE_LIDAR_URL = "http://127.0.0.1:8767"


class _NoLidarRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def bridge_lidar_request(path="/api/lidar", body=None):
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(
        BRIDGE_LIDAR_URL + path,
        data=data,
        headers={"Content-Type": "application/json"} if data is not None else {},
        method="POST" if data is not None else "GET",
    )
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoLidarRedirect())
    try:
        response = opener.open(req, timeout=1.5)
    except urllib.error.HTTPError as exc:
        response = exc
    with response:
        code = response.getcode()
        result = json.loads(response.read().decode("utf-8"))
    if not isinstance(result, dict):
        raise ValueError("Ungueltige LiDAR-Antwort der Bridge")
    return code, result


def lidar_snapshot():
    try:
        code, snap = bridge_lidar_request()
        if code != 200:
            raise RuntimeError(snap.get("error") or snap.get("message") or ("HTTP %d" % code))
        if not isinstance(snap.get("points"), list):
            raise ValueError("LiDAR-Punkte fehlen in der Bridge-Antwort")
        return snap
    except Exception as exc:
        return {
            "ok": False, "connected": False, "serial_open": False, "available": False,
            "port": None, "rpm_hz": None, "speed_dps": None, "point_count": 0,
            "age_sec": None, "min_obstacle_m": None,
            "message": "LiDAR nicht verfügbar: et_bridge.py nicht erreichbar oder ohne LiDAR-Daten",
            "error": str(exc)[:200], "points": [],
            "clearances_m": {"front": None, "left": None, "right": None, "back": None},
            "config": {},
        }


QUEST_SCRIPT = os.path.expanduser("~/et_quest_usb.sh")
QUEST_ACTION_LOCK = threading.Lock()
QUEST_STATUS_LOCK = threading.Lock()


def run_quest_script(action):
    args, timeout = {
        "status": (["--status"], 5),
        "start": ([], 15),
        "stop": (["--stop"], 10),
    }[action]
    ok = False
    output = ""
    try:
        # Use a file so background teleop/ADB processes cannot keep a pipe open.
        with tempfile.TemporaryFile() as buf:
            proc = subprocess.Popen(
                ["/bin/bash", QUEST_SCRIPT] + args,
                stdin=subprocess.DEVNULL, stdout=buf, stderr=subprocess.STDOUT,
                cwd=os.path.expanduser("~"),
            )
            timed_out = False
            try:
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                timed_out = True
                # Terminate only the launcher, never the detached teleop server.
                proc.terminate()
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            buf.seek(0)
            output = buf.read().decode("utf-8", errors="replace").strip()
            ok = not timed_out and proc.returncode == 0
            if timed_out:
                output = (output + "\n" if output else "") + "Zeitüberschreitung nach %d s." % timeout
    except Exception as exc:
        output = "Quest-Skript konnte nicht ausgeführt werden: %s" % exc
    result = {"ok": ok, "output": output}
    if action == "status":
        result["running"] = bool(re.search(r"(?m)^et_quest_teleop\.py: läuft \(", output))
        result["quest_connected"] = bool(re.search(r"(?m)^Quest: verbunden über USB \(", output))
    return result


INDEX_HTML = r"""<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>E.T. Vision Monitor</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; background: #0b0f14; color: #e7eef7; }
  header { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; padding: 12px 16px; background: #121821; border-bottom: 1px solid #243041; }
  h1 { font-size: 18px; margin: 0 12px 0 0; font-weight: 650; }
  .tabs { display: flex; flex-wrap: wrap; gap: 6px; }
  button, .tab { background: #1b2533; color: #d7e3f4; border: 1px solid #314158; border-radius: 999px; padding: 7px 12px; cursor: pointer; font-size: 13px; }
  .tab.active { background: #0e3a46; border-color: #22d3ee; color: #a5f3fc; }
  button.primary { background: #123d2a; border-color: #34d399; color: #bbf7d0; }
  button.live { font-size: 15px; font-weight: 700; padding: 9px 18px; border-radius: 10px; }
  button.live.stopped { background: #3f1d1d; border-color: #f87171; color: #fecaca; }
  button.live.running { background: #123d2a; border-color: #34d399; color: #bbf7d0; }
  #liveState { font-size: 13px; font-weight: 650; }
  #liveState.paused { color: #fca5a5; }
  #liveState.on { color: #86efac; }
  label.toggle { display: flex; align-items: center; gap: 6px; font-size: 13px; color: #cbd5e1; }
  input[type=text] { background: #0b1220; color: #f8fafc; border: 1px solid #334155; border-radius: 8px; padding: 7px 10px; min-width: 180px; }
  main { padding: 12px; }
  .stage { position: relative; background: #05070a; border: 1px solid #243041; border-radius: 12px; overflow: hidden; }
  canvas { width: 100%; height: auto; display: block; background: #000; }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .tile { position: relative; }
  .tile .cap { position: absolute; left: 8px; top: 8px; background: rgba(0,0,0,.55); padding: 2px 8px; border-radius: 6px; font-size: 12px; }
  #status { display: flex; flex-wrap: wrap; gap: 14px; padding: 10px 16px 16px; color: #9fb0c5; font-size: 12px; }
  #status b { color: #e2e8f0; font-weight: 600; }
  #focusInfo { color: #86efac; }
  .hint { color: #7dd3fc; font-size: 12px; }
  #questCard { margin: 10px 12px 0; padding: 10px 12px; background: #121821; border: 1px solid #243041; border-radius: 12px; }
  .questRow { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; font-size: 13px; }
  #questCard h2 { font-size: 14px; font-weight: 650; margin: 0 4px 0 0; }
  .questPill { border: 1px solid #314158; border-radius: 999px; padding: 4px 10px; font-size: 12px; color: #9fb0c5; }
  .questPill.on { background: #123d2a; border-color: #34d399; color: #bbf7d0; }
  #questStop { background: #3f1d1d; border-color: #f87171; color: #fecaca; }
  #questCard button:disabled { opacity: .5; cursor: default; }
  #questOutput { margin-top: 7px; color: #9fb0c5; font-size: 12px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  #questOutput.error { color: #fca5a5; }
  #lidarCard { margin: 10px 12px 0; padding: 10px 12px; background: #121821; border: 1px solid #243041; border-radius: 12px; }
  #lidarCard h2 { font-size: 14px; font-weight: 650; margin: 0 8px 0 0; }
  .lidarWrap { display: flex; flex-wrap: wrap; gap: 14px; align-items: flex-start; margin-top: 8px; }
  #lidarCanvas { width: 420px; max-width: 100%; height: auto; background: #05070a; border: 1px solid #243041; border-radius: 12px; }
  .lidarSide { display: flex; flex-direction: column; gap: 8px; min-width: 220px; flex: 1; }
  .lidarBadges { display: flex; flex-wrap: wrap; gap: 6px; }
  .lidarBadge { border: 1px solid #314158; border-radius: 10px; padding: 6px 10px; font-size: 12px; color: #9fb0c5; min-width: 92px; }
  .lidarBadge b { display: block; font-size: 16px; color: #e2e8f0; }
  .lidarBadge.red { border-color: #f87171; } .lidarBadge.red b { color: #fca5a5; }
  .lidarBadge.amber { border-color: #fbbf24; } .lidarBadge.amber b { color: #fde68a; }
  .lidarBadge.green b { color: #86efac; }
  #lidarMsg { font-size: 13px; color: #fde68a; }
  #lidarMsg.ok { color: #86efac; }
</style>
</head>
<body>
<header>
  <h1>E.T. Vision Monitor</h1>
  <div class="tabs" id="tabs"></div>
  <button type="button" class="live stopped" id="liveToggle" aria-pressed="false">Start</button>
  <span id="liveState" class="paused">Gestoppt</span>
  <button type="button" class="primary" id="detectNow">Scan jetzt</button>
  <input type="text" id="focus" placeholder="Fokus, z. B. weiße Schachtel">
  <span class="hint">Nur lokal</span>
</header>
<section id="questCard" aria-label="Quest Teleop (USB)">
  <div class="questRow">
    <h2>Quest Teleop (USB)</h2>
    <button type="button" class="primary" id="questStart">Start</button>
    <button type="button" id="questStop">Stop</button>
    <span class="questPill" id="questUsb">Quest USB: –</span>
    <span class="questPill" id="questRunning">Teleop: –</span>
  </div>
  <div id="questOutput" role="status">Status wird geladen …</div>
</section>
<section id="lidarCard" aria-label="Live 2D LiDAR Radar">
  <div class="questRow">
    <h2>Live 2D LiDAR Radar (FHL-LD19)</h2>
    <span class="questPill" id="lidarPort">Port: –</span>
    <span class="questPill" id="lidarHz">Hz: –</span>
    <span class="questPill" id="lidarPts">Punkte: –</span>
  </div>
  <div class="lidarWrap">
    <canvas id="lidarCanvas" width="420" height="420"></canvas>
    <div class="lidarSide">
      <div id="lidarMsg">Warte auf FHL-LD19 (/dev/cu.usbserial-*)</div>
      <div class="lidarBadges">
        <span class="lidarBadge" id="lbFront">Vorne<b>–</b></span>
        <span class="lidarBadge" id="lbLeft">Links<b>–</b></span>
        <span class="lidarBadge" id="lbRight">Rechts<b>–</b></span>
        <span class="lidarBadge" id="lbBack">Hinten<b>–</b></span>
      </div>
      <div class="hint">Oben = vorne (+X), links im Bild = links (+Y). Rot &lt; Stoppabstand, Gelb &lt; 0,6 m. Graue Sektoren = ausgeblendete RÅSKOG-Pfosten/Arme.</div>
    </div>
  </div>
</section>
<main>
  <div id="single" class="stage"><canvas id="view"></canvas></div>
  <div id="grid" class="grid" hidden></div>
</main>
<div id="status">
  <span>Kamera: <b id="stCam">–</b></span>
  <span>UID: <b id="stUid">–</b></span>
  <span>FPS: <b id="stFps">–</b></span>
  <span>Objekte: <b id="stCount">0</b></span>
  <span>Modell: <b id="stModel">–</b></span>
  <span>Erkennung: <b id="stLat">–</b></span>
  <span id="focusInfo"></span>
  <span><b>Nur lokal: 127.0.0.1:8766</b></span>
</div>
<script>
const ROLES = [
  ["head", "Kopf (head)"],
  ["wrist_left", "Handgelenk Links (wrist_left)"],
  ["wrist_right", "Handgelenk Rechts (wrist_right)"],
  ["room", "Raum-C920 (room, Trainingsblick)"],
  ["grid", "Alle 4 (Grid)"]
];
const COLORS = ["#22d3ee", "#a3e635", "#f472b6", "#fbbf24", "#c084fc", "#fb7185", "#38bdf8", "#f97316"];
let mode = "head";
let cameras = {};
let detections = {};
let images = {};
let detecting = false;
let lastDetectAt = 0;

const tabs = document.getElementById("tabs");
ROLES.forEach(([id, label]) => {
  const b = document.createElement("button");
  b.className = "tab" + (id === mode ? " active" : "");
  b.textContent = label;
  b.dataset.role = id;
  b.onclick = () => setMode(id);
  tabs.appendChild(b);
});

function setMode(id) {
  mode = id;
  document.querySelectorAll(".tab").forEach(el => el.classList.toggle("active", el.dataset.role === id));
  document.getElementById("single").hidden = id === "grid";
  document.getElementById("grid").hidden = id !== "grid";
  if (id === "grid") buildGrid();
}
function buildGrid() {
  const grid = document.getElementById("grid");
  if (grid.childElementCount) return;
  ["head","wrist_left","wrist_right","room"].forEach(role => {
    const tile = document.createElement("div");
    tile.className = "tile stage";
    const c = document.createElement("canvas");
    c.id = "cv_" + role;
    const cap = document.createElement("div");
    cap.className = "cap";
    cap.textContent = role;
    tile.appendChild(c);
    tile.appendChild(cap);
    grid.appendChild(tile);
  });
}

function fold(s) {
  return (s || "").toLowerCase().replace(/ä/g,"ae").replace(/ö/g,"oe").replace(/ü/g,"ue").replace(/ß/g,"ss");
}
function focusScore(query, label) {
  const t = fold(query);
  const l = fold(label).replace(/_/g, " ");
  if (!t) return 0;
  const groups = [
    ["schachtel","karton","kiste","paket","box","carton"],
    ["stift","pen"],
    ["becher","tasse","cup","mug"],
    ["buch","book"],
    ["stuhl","chair"],
    ["tisch","table"],
    ["baum","tree","christmas"],
    ["notenstaender","notenstander","musicstand","music stand","stand","noten"]
  ];
  let score = 0;
  groups.forEach(g => {
    if (g.some(w => t.includes(w)) && g.some(w => l.includes(w))) score += 3;
  });
  t.split(/[^a-z0-9]+/).filter(w => w.length >= 3).forEach(w => { if (l.includes(w)) score += 2; });
  if ((t.includes("weiss") || t.includes("white")) && (l.includes("white") || l.includes("weiss"))) score += 2;
  return score;
}

function sameFocus(query, det) {
  const a = fold(query).replace(/[^a-z0-9]+/g, " ").trim();
  const b = fold((det && (det.target || det.focus)) || "").replace(/[^a-z0-9]+/g, " ").trim();
  return Boolean(a) && a === b;
}

function drawBoxes(ctx, w, h, objs, query, det) {
  let bestIdx = -1, bestScore = 0;
  const backendFocus = Boolean(query) && sameFocus(query, det) && objs.some(o => o.is_focus === true);
  if (backendFocus) {
    bestIdx = objs.findIndex(o => o.is_focus === true);
  } else if (query) {
    objs.forEach((o, i) => {
      const s = focusScore(query, o.label);
      if (s > bestScore) { bestScore = s; bestIdx = i; }
    });
    if (bestScore < 3) bestIdx = -1;
  }
  objs.forEach((o, i) => {
    const [x1,y1,x2,y2] = o.bbox;
    const px = x1 * w, py = y1 * h, pw = (x2-x1) * w, ph = (y2-y1) * h;
    const focused = i === bestIdx;
    const color = focused ? "#39ff14" : COLORS[i % COLORS.length];
    ctx.lineWidth = focused ? 4 : 2;
    ctx.strokeStyle = color;
    ctx.strokeRect(px, py, pw, ph);
    const pct = Math.round((o.confidence || 0) * 100);
    const text = o.label + " " + pct + "%";
    ctx.font = "600 16px -apple-system, sans-serif";
    const tw = ctx.measureText(text).width + 10;
    const ty = Math.max(18, py);
    ctx.fillStyle = "rgba(0,0,0,0.62)";
    ctx.fillRect(px, ty - 18, tw, 20);
    ctx.fillStyle = color;
    ctx.fillText(text, px + 5, ty - 3);
    const cx = (o.cx != null ? o.cx : (x1+x2)/2) * w;
    const cy = (o.cy != null ? o.cy : (y1+y2)/2) * h;
    ctx.beginPath();
    ctx.moveTo(cx - 8, cy); ctx.lineTo(cx + 8, cy);
    ctx.moveTo(cx, cy - 8); ctx.lineTo(cx, cy + 8);
    ctx.stroke();
  });
  return bestIdx >= 0 ? objs[bestIdx] : null;
}

function paint(canvas, role) {
  const img = images[role];
  if (!img || !canvas) return;
  const w = img.naturalWidth || 1024;
  const h = img.naturalHeight || 576;
  if (canvas.width !== w) canvas.width = w;
  if (canvas.height !== h) canvas.height = h;
  const ctx = canvas.getContext("2d");
  ctx.drawImage(img, 0, 0, w, h);
  const det = detections[role];
  const objs = det && det.objects ? det.objects : [];
  const query = document.getElementById("focus").value.trim();
  const hit = drawBoxes(ctx, w, h, objs, query, det);
  if (role === (mode === "grid" ? "head" : mode)) {
    const info = document.getElementById("focusInfo");
    if (hit) {
      const tx = hit.table_x, ty = hit.table_y;
      const cal = hit.calibrated ? "kalibriert" : "geschätzt, unkalibriert";
      info.textContent = "Fokus: " + hit.label + "  Bild (" + Number(hit.cx).toFixed(2) + ", " + Number(hit.cy).toFixed(2) + ")  Tisch x=" + tx + " m, y=" + ty + " m (" + cal + ")";
    } else if (query) {
      info.textContent = "Fokus nicht erkannt: " + query;
    } else {
      info.textContent = "";
    }
    document.getElementById("stCount").textContent = String(objs.length);
    document.getElementById("stModel").textContent = det && det.model ? String(det.model).replace("@cf/", "") : "-";
    document.getElementById("stLat").textContent = det && det.latency_ms != null ? (det.latency_ms/1000).toFixed(1) + " s" : "-";
  }
}

async function loadFrame(role) {
  const res = await fetch("/api/frame?camera=" + encodeURIComponent(role) + "&t=" + Date.now());
  if (!res.ok) return;
  const blob = await res.blob();
  const url = URL.createObjectURL(blob);
  const img = new Image();
  await new Promise((resolve, reject) => { img.onload = resolve; img.onerror = reject; img.src = url; });
  const prev = images[role];
  images[role] = img;
  if (prev && prev.src) URL.revokeObjectURL(prev.src);
  const uid = res.headers.get("X-Camera-Uid") || "";
  const fps = res.headers.get("X-Camera-Fps") || "";
  if (role === (mode === "grid" ? "head" : mode)) {
    document.getElementById("stCam").textContent = role;
    document.getElementById("stUid").textContent = uid || (cameras[role] || "-");
    document.getElementById("stFps").textContent = fps || "-";
  }
  if (mode === "grid") paint(document.getElementById("cv_" + role), role);
  else if (mode === role) paint(document.getElementById("view"), role);
}

async function refreshFrames() {
  try {
    if (mode === "grid") {
      for (const role of ["head","wrist_left","wrist_right","room"]) await loadFrame(role);
    } else {
      await loadFrame(mode);
    }
  } catch (e) {}
  setTimeout(refreshFrames, mode === "grid" ? 900 : 550);
}

let liveOn = false;
let detectAbort = null;
let detectSeq = 0;

function setLiveUi(on) {
  liveOn = Boolean(on);
  const btn = document.getElementById("liveToggle");
  const st = document.getElementById("liveState");
  btn.textContent = liveOn ? "Stop" : "Start";
  btn.classList.toggle("running", liveOn);
  btn.classList.toggle("stopped", !liveOn);
  btn.setAttribute("aria-pressed", liveOn ? "true" : "false");
  st.textContent = liveOn ? "Live" : "Gestoppt";
  st.classList.toggle("on", liveOn);
  st.classList.toggle("paused", !liveOn);
}

async function setServerLive(on) {
  try {
    await fetch("/api/live", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({enabled: Boolean(on)})
    });
  } catch (e) {}
}

function stopDetectNow() {
  detectSeq += 1;
  if (detectAbort) {
    try { detectAbort.abort(); } catch (e) {}
    detectAbort = null;
  }
  detecting = false;
}

async function runDetect(kind) {
  const auto = kind === "auto";
  if (auto && (!liveOn || document.hidden)) return;
  if (detecting) return;
  detecting = true;
  const seq = ++detectSeq;
  detectAbort = new AbortController();
  const roles = mode === "grid" ? ["head","wrist_left","wrist_right","room"] : [mode];
  const target = document.getElementById("focus").value.trim();
  try {
    for (const role of roles) {
      if (seq !== detectSeq) break;
      if (auto && (!liveOn || document.hidden)) break;
      const res = await fetch("/api/detect", {
        method: "POST",
        headers: {"Content-Type": "application/json"},
        body: JSON.stringify({camera: role, target: target, focus: target, max_objects: 15, mode: auto ? "auto" : "manual"}),
        signal: detectAbort.signal
      });
      const data = await res.json();
      if (seq !== detectSeq) break;
      if (data && data.ok) detections[role] = data;
      if (mode === "grid") paint(document.getElementById("cv_" + role), role);
      else paint(document.getElementById("view"), role);
    }
    lastDetectAt = Date.now();
  } catch (e) {
    if (!(e && e.name === "AbortError")) {
      document.getElementById("stLat").textContent = "Fehler";
    }
  }
  if (seq === detectSeq) detecting = false;
}

async function autoLoop() {
  if (liveOn && !document.hidden && !detecting && Date.now() - lastDetectAt > 3000) runDetect("auto");
  setTimeout(autoLoop, 800);
}

document.getElementById("detectNow").onclick = () => runDetect("manual");
document.getElementById("liveToggle").onclick = async () => {
  if (liveOn) {
    setLiveUi(false);
    stopDetectNow();
    await setServerLive(false);
  } else {
    await setServerLive(true);
    setLiveUi(true);
    lastDetectAt = 0;
    runDetect("auto");
  }
};
document.addEventListener("visibilitychange", () => {
  if (document.hidden && liveOn) {
    stopDetectNow();
    setServerLive(false);
  } else if (!document.hidden && liveOn) {
    setServerLive(true);
  }
});
document.getElementById("focus").addEventListener("input", () => {
  if (mode === "grid") ["head","wrist_left","wrist_right","room"].forEach(r => paint(document.getElementById("cv_" + r), r));
  else paint(document.getElementById("view"), mode);
});

setLiveUi(false);
setServerLive(false);
fetch("/api/cameras").then(r => r.json()).then(d => { cameras = d.uids || {}; }).catch(() => {});
refreshFrames();
autoLoop();

(() => {
  const start = document.getElementById("questStart");
  const stop = document.getElementById("questStop");
  const usb = document.getElementById("questUsb");
  const running = document.getElementById("questRunning");
  const out = document.getElementById("questOutput");
  let busy = false;
  let polling = false;
  let timer = null;
  let generation = 0;
  let holdUntil = 0;

  function show(text, error) {
    const lines = String(text || "").split(/\r?\n/).map(x => x.trim()).filter(Boolean);
    let line = lines.join(" · ");
    if (error) {
      const errors = lines.filter(x => /^(Fehler:|Hinweis:|Zeitüberschreitung|Quest-Skript)/.test(x));
      if (errors.length) line = errors.join(" · ");
    }
    out.textContent = line || "Keine Ausgabe.";
    out.title = String(text || "");
    out.classList.toggle("error", Boolean(error));
  }

  function pill(el, on, text) {
    el.textContent = text;
    el.classList.toggle("on", Boolean(on));
  }

  async function request(action) {
    const opts = action === "status" ? {cache: "no-store"} : {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: "{}"
    };
    const res = await fetch("/api/quest/" + action, opts);
    return await res.json();
  }

  async function refresh() {
    clearTimeout(timer);
    if (busy || polling) {
      timer = setTimeout(refresh, 1000);
      return;
    }
    if (document.hidden) {
      timer = setTimeout(refresh, 3000);
      return;
    }
    polling = true;
    const gen = generation;
    try {
      const d = await request("status");
      if (gen !== generation) return;
      pill(usb, d.quest_connected, d.quest_connected ? "Quest USB verbunden" :
        (/^Quest: verbunden über WLAN/m.test(d.output || "") ? "Quest über WLAN verbunden" : "Quest USB nicht verbunden"));
      pill(running, d.running, d.running ? "Teleop läuft" : "Teleop gestoppt");
      if (Date.now() >= holdUntil) {
        const lines = String(d.output || "").split(/\r?\n/).map(x => x.trim()).filter(Boolean);
        const summary = lines.filter(x => /^(Quest:|et_quest_teleop\.py:|Fehler:|Hinweis:|Zeitüberschreitung|Quest-Skript|ADB: nicht)/.test(x));
        show((d.ok && summary.length ? summary : lines).join("\n"), !d.ok);
      }
    } catch (e) {
      if (gen === generation) {
        pill(usb, false, "Quest USB: unbekannt");
        pill(running, false, "Teleop: unbekannt");
        show("Quest-Status nicht verfügbar: " + e.message, true);
      }
    } finally {
      polling = false;
      clearTimeout(timer);
      timer = setTimeout(refresh, 3000);
    }
  }

  async function act(action) {
    if (busy) return;
    busy = true;
    generation += 1;
    start.disabled = true;
    stop.disabled = true;
    show(action === "start" ? "Quest Teleop wird gestartet …" : "Quest Teleop wird gestoppt …", false);
    try {
      const d = await request(action);
      show(d.output, !d.ok);
    } catch (e) {
      show("Quest-Aktion fehlgeschlagen: " + e.message, true);
    } finally {
      busy = false;
      start.disabled = false;
      stop.disabled = false;
      holdUntil = Date.now() + 10000;
      generation += 1;
      refresh();
    }
  }

  start.addEventListener("click", () => act("start"));
  stop.addEventListener("click", () => act("stop"));
  document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
  refresh();
})();


(function lidarRadar() {
  const cv = document.getElementById("lidarCanvas");
  if (!cv) return;
  const ctx = cv.getContext("2d");
  const RANGE_M = 3.0;
  function fmt(v) { return (v === null || v === undefined) ? "–" : Number(v).toFixed(2) + " m"; }
  function badge(id, v, stop) {
    const el = document.getElementById(id);
    el.querySelector("b").textContent = fmt(v);
    el.classList.remove("red", "amber", "green");
    if (v === null || v === undefined) return;
    if (v < stop) el.classList.add("red");
    else if (v < 0.6) el.classList.add("amber");
    else el.classList.add("green");
  }
  function draw(d) {
    const W = cv.width, H = cv.height, cx = W / 2, cy = H / 2;
    const scale = (Math.min(W, H) / 2 - 18) / RANGE_M;
    const cfg = d.config || {};
    const stop = Number(cfg.stop_distance_m || d.stop_distance_m || 0.30);
    ctx.fillStyle = "#05070a";
    ctx.fillRect(0, 0, W, H);
    // masked sectors (base_link degrees, CCW from forward)
    const sectors = cfg.masked_sectors_deg || [];
    ctx.fillStyle = "rgba(148,163,184,0.18)";
    for (const sec of sectors) {
      const a0 = Number(sec[0]), a1 = Number(sec[1]);
      const span = ((a1 - a0) % 360 + 360) % 360;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      const steps = Math.max(2, Math.ceil(span / 3));
      for (let i = 0; i <= steps; i++) {
        const a = (a0 + span * i / steps) * Math.PI / 180;
        ctx.lineTo(cx - Math.sin(a) * RANGE_M * scale, cy - Math.cos(a) * RANGE_M * scale);
      }
      ctx.closePath();
      ctx.fill();
    }
    // range rings
    ctx.strokeStyle = "#1f2a3a";
    ctx.fillStyle = "#64748b";
    ctx.font = "11px -apple-system, sans-serif";
    ctx.lineWidth = 1;
    for (const r of [0.5, 1, 2, 3]) {
      ctx.beginPath();
      ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillText(r + " m", cx + 4, cy - r * scale + 12);
    }
    // axes
    ctx.beginPath();
    ctx.moveTo(cx, cy - RANGE_M * scale); ctx.lineTo(cx, cy + RANGE_M * scale);
    ctx.moveTo(cx - RANGE_M * scale, cy); ctx.lineTo(cx + RANGE_M * scale, cy);
    ctx.stroke();
    ctx.fillStyle = "#94a3b8";
    ctx.fillText("vorne", cx + 6, cy - RANGE_M * scale + 12 + 12);
    // stop ring
    ctx.strokeStyle = "rgba(248,113,113,0.55)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.arc(cx, cy, stop * scale, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
    // robot footprint (RASKOG cart approx 0.45 x 0.35 m)
    const fw = 0.35 * scale, fl = 0.45 * scale;
    ctx.strokeStyle = "#22d3ee";
    ctx.lineWidth = 2;
    ctx.strokeRect(cx - fw / 2, cy - fl / 2, fw, fl);
    ctx.beginPath();
    ctx.moveTo(cx, cy - fl / 2);
    ctx.lineTo(cx, cy - fl / 2 - 10);
    ctx.stroke();
    ctx.lineWidth = 1;
    // points
    const pts = d.points || [];
    for (const p of pts) {
      const a = Number(p[0]) * Math.PI / 180, r = Number(p[1]);
      if (!isFinite(a) || !isFinite(r) || r > RANGE_M) continue;
      const x = cx - Math.sin(a) * r * scale;
      const y = cy - Math.cos(a) * r * scale;
      ctx.fillStyle = r < stop ? "#f87171" : (r < 0.6 ? "#fbbf24" : "#4ade80");
      ctx.beginPath();
      ctx.arc(x, y, 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
    if (!d.connected) {
      ctx.fillStyle = "rgba(5,7,10,0.55)";
      ctx.fillRect(0, H / 2 - 22, W, 44);
      ctx.fillStyle = "#fde68a";
      ctx.font = "14px -apple-system, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("Warte auf FHL-LD19 (/dev/cu.usbserial-*)", cx, cy + 5);
      ctx.textAlign = "start";
    }
  }
  async function tick() {
    try {
      const res = await fetch("/api/lidar?t=" + Date.now());
      const d = await res.json();
      draw(d);
      const c = d.clearances_m || {};
      const stop = Number((d.config || {}).stop_distance_m || d.stop_distance_m || 0.30);
      badge("lbFront", c.front, stop); badge("lbLeft", c.left, stop);
      badge("lbRight", c.right, stop); badge("lbBack", c.back, stop);
      document.getElementById("lidarPort").textContent = "Port: " + (d.port || "–");
      document.getElementById("lidarHz").textContent = "Hz: " + (d.rpm_hz === null || d.rpm_hz === undefined ? "–" : d.rpm_hz);
      document.getElementById("lidarPts").textContent = "Punkte: " + (d.point_count || 0);
      const msg = document.getElementById("lidarMsg");
      if (d.connected) {
        msg.textContent = "LiDAR verbunden" + (d.age_sec !== null && d.age_sec !== undefined ? " · Scan vor " + d.age_sec + " s" : "");
        msg.className = "ok";
      } else {
        msg.textContent = d.message || "Warte auf FHL-LD19 (/dev/cu.usbserial-*)";
        msg.className = "";
      }
    } catch (e) {
      // keep last drawing
    }
    setTimeout(tick, document.hidden ? 2000 : 250);
  }
  tick();
})();

</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    server_version = "ETVisionMonitor/1.0"

    def log_message(self, fmt, *args):
        msg = fmt % args
        if "token" in msg.lower() or "authorization" in msg.lower():
            return
        print("[monitor] " + msg, flush=True)

    def _send(self, code, body, content_type, extra=None):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if extra:
            for k, v in extra.items():
                self.send_header(k, str(v))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj, ensure_ascii=False), "application/json; charset=utf-8")

    def _quest_local(self, mutation=False):
        port = self.server.server_address[1]
        allowed = {"127.0.0.1:%d" % port, "localhost:%d" % port}
        host = (self.headers.get("Host") or "").lower()
        origin = self.headers.get("Origin")
        site = (self.headers.get("Sec-Fetch-Site") or "").lower()
        error = None
        if self.client_address[0] != "127.0.0.1" or host not in allowed:
            error = "Quest-Steuerung ist nur lokal verfügbar."
        elif origin is not None and origin not in {"http://" + h for h in allowed}:
            error = "Fremder Ursprung nicht erlaubt."
        elif site and site not in ("same-origin", "none"):
            error = "Websiteübergreifende Anfrage nicht erlaubt."
        elif mutation:
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            # Browser requests must use JSON, which requires a CORS preflight cross-origin.
            if ctype != "application/json" and (origin is not None or site or ctype):
                error = "Content-Type application/json erforderlich."
        if error:
            self.close_connection = True
            self._json(403, {"ok": False, "output": error})
            return False
        return True

    def _quest_action(self, action):
        if not self._quest_local(mutation=True):
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = -1
        if length < 0 or length > 4096 or self.headers.get("Transfer-Encoding"):
            self.close_connection = True
            self._json(400, {"ok": False, "output": "Ungültige Anfrage."})
            return
        if length:
            self.rfile.read(length)
        if action == "stop":
            acquired = QUEST_ACTION_LOCK.acquire(timeout=2)
        else:
            acquired = QUEST_ACTION_LOCK.acquire(blocking=False)
        if not acquired:
            self._json(409, {"ok": False, "output": "Eine andere Quest-Aktion läuft bereits. Bitte kurz warten."})
            return
        try:
            result = run_quest_script(action)
        finally:
            QUEST_ACTION_LOCK.release()
        self._json(200, result)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/lidar":
            self._json(200, lidar_snapshot())
            return
        if parsed.path == "/api/lidar/config":
            snap = lidar_snapshot()
            self._json(200, {"ok": bool(snap.get("available")), "config": snap.get("config") or {}})
            return
        if parsed.path == "/api/quest/status":
            if not self._quest_local():
                return
            with QUEST_STATUS_LOCK:
                result = run_quest_script("status")
            self._json(200, result)
            return
        if parsed.path == "/":
            self._send(200, INDEX_HTML, "text/html; charset=utf-8")
            return
        if parsed.path == "/api/cameras":
            disc = STATE.refresh_cameras()
            cams = []
            for role in CAMERA_ROLES:
                detail = disc["details"].get(role) or {}
                cams.append({
                    "role": role,
                    "label": ROLE_LABELS[role],
                    "uid": disc["uids"].get(role),
                    "name": detail.get("name"),
                    "training_only": role == "room",
                })
            self._json(200, {
                "ok": True,
                "bind": "127.0.0.1:8766",
                "uids": disc["uids"],
                "cameras": cams,
            })
            return
        if parsed.path == "/api/frame":
            qs = parse_qs(parsed.query)
            role = normalize_role((qs.get("camera") or ["head"])[0])
            item, err = STATE.get_frame(role, wait=True)
            if not item:
                self._json(503, {"ok": False, "error": err or "kein Bild", "camera": role})
                return
            with STATE.lock:
                fps = STATE.fps.get(role, 0.0)
            self._send(200, item["jpeg"], "image/jpeg", {
                "X-Camera-Role": role,
                "X-Camera-Uid": item.get("uid") or "",
                "X-Camera-Fps": "%.2f" % fps,
            })
            return
        if parsed.path == "/api/status":
            with STATE.lock:
                payload = {
                    "ok": True,
                    "fps": dict(STATE.fps),
                    "errors": dict(STATE.errors),
                    "last_detect": dict(STATE.last_detect),
                    "live_enabled": bool(STATE.live_enabled),
                    "watching": STATE.client_watching_locked(),
                }
            self._json(200, payload)
            return
        self._json(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/lidar/config":
            if not self._quest_local(mutation=True):
                return
            try:
                length = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                length = -1
            if length < 0 or length > 8192:
                self._json(400, {"ok": False, "error": "Ungueltige Anfrage."})
                return
            raw = self.rfile.read(length) if length else b"{}"
            try:
                body = json.loads(raw.decode("utf-8") or "{}")
                if not isinstance(body, dict):
                    raise ValueError("JSON-Objekt erwartet")
                allowed = {k: body[k] for k in (
                    "yaw_offset_deg", "masked_sectors_deg", "stop_distance_m",
                    "collision_stop_enabled", "mount_x_m", "mount_y_m", "travel_cone_deg", "port",
                ) if k in body}
            except Exception as exc:
                self._json(400, {"ok": False, "error": str(exc)[:200]})
                return
            try:
                code, result = bridge_lidar_request("/api/lidar/config", allowed)
            except Exception as exc:
                self._json(503, {"ok": False, "error": "et_bridge.py nicht erreichbar: " + str(exc)[:200]})
                return
            self._json(code, result)
            return
        if parsed.path in ("/api/quest/start", "/api/quest/stop"):
            self._quest_action(parsed.path.rsplit("/", 1)[1])
            return
        if parsed.path == "/api/live":
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8") or "{}")
            except Exception:
                self._json(400, {"ok": False, "error": "invalid json"})
                return
            enabled = bool(body.get("enabled"))
            with STATE.lock:
                STATE.live_enabled = enabled
                if not enabled:
                    STATE.live_epoch += 1
            if not enabled:
                STATE.cancel_active_detects()
            self._json(200, {"ok": True, "live_enabled": enabled})
            return
        if parsed.path != "/api/detect":
            self._json(404, {"ok": False, "error": "not found"})
            return
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            self._json(400, {"ok": False, "error": "invalid json"})
            return
        role = normalize_role(body.get("camera") or "head")
        target = str(body.get("target") or body.get("focus") or "").strip()[:120]
        mode = str(body.get("mode") or "auto").strip().lower()
        auto = mode == "auto"
        try:
            max_objects = int(body.get("max_objects") or 15)
        except Exception:
            max_objects = 15
        max_objects = max(1, min(30, max_objects))

        with STATE.lock:
            watching = STATE.client_watching_locked()
            live = bool(STATE.live_enabled)
            epoch = STATE.live_epoch
        if auto and (not live or not watching):
            self._json(409, {
                "ok": False,
                "error": "live detection paused",
                "live_enabled": live,
                "watching": watching,
                "camera": role,
            })
            return

        item, err = STATE.get_frame(role, wait=True)
        if not item:
            self._json(503, {"ok": False, "error": err or "kein Kamerabild", "camera": role})
            return
        token = read_token()
        if not token:
            self._json(500, {"ok": False, "error": "bridge token missing"})
            return
        payload = {
            "image_base64": base64.b64encode(item["jpeg"]).decode("ascii"),
            "max_objects": max_objects,
        }
        if target:
            payload["target"] = target
            payload["focus"] = target

        t0 = time.time()
        if not STATE.detect_lock.acquire(timeout=90):
            self._json(429, {"ok": False, "error": "detection busy"})
            return
        conn = None
        cancelled = False
        try:
            with STATE.lock:
                if auto and (not STATE.live_enabled or STATE.live_epoch != epoch):
                    cancelled = True
            if cancelled:
                self._json(409, {"ok": False, "error": "live detection paused", "camera": role})
                return
            url = urlparse(DETECT_URL)
            conn = http.client.HTTPSConnection(url.hostname, url.port or 443, timeout=90)
            with STATE.lock:
                STATE.active_conns.append(conn)
            conn.request(
                "POST",
                url.path,
                body=json.dumps(payload).encode("utf-8"),
                headers={
                    "Authorization": "Bearer " + token,
                    "Content-Type": "application/json",
                    "User-Agent": "et-vision-monitor",
                },
            )
            resp = conn.getresponse()
            raw_resp = resp.read()
            if resp.status >= 400:
                detail = raw_resp.decode("utf-8", "replace")[:300]
                self._json(502, {"ok": False, "error": "vision-detect http %s" % resp.status, "details": detail, "camera": role})
                return
            data = json.loads(raw_resp.decode("utf-8"))
        except Exception as e:
            with STATE.lock:
                stopped = auto and (not STATE.live_enabled or STATE.live_epoch != epoch)
            if stopped:
                self._json(409, {"ok": False, "error": "live detection stopped", "camera": role})
            else:
                self._json(502, {"ok": False, "error": str(e)[:200], "camera": role})
            return
        finally:
            if conn is not None:
                with STATE.lock:
                    if conn in STATE.active_conns:
                        STATE.active_conns.remove(conn)
                try:
                    conn.close()
                except Exception:
                    pass
            STATE.detect_lock.release()

        with STATE.lock:
            if auto and (not STATE.live_enabled or STATE.live_epoch != epoch):
                self._json(409, {"ok": False, "error": "live detection stopped", "camera": role})
                return

        latency_ms = int((time.time() - t0) * 1000)
        objects = data.get("objects") or []
        for obj in objects:
            try:
                tx, ty, calibrated = image_to_table(obj.get("cx", 0.5), obj.get("cy", 0.5))
            except Exception:
                tx, ty, calibrated = None, None, False
            obj["table_x"] = tx
            obj["table_y"] = ty
            obj["calibrated"] = calibrated
        out = {
            "ok": bool(data.get("ok")),
            "camera": role,
            "camera_uid": item.get("uid"),
            "model": data.get("model"),
            "objects": objects,
            "count": len(objects),
            "latency_ms": latency_ms,
            "target": target or None,
            "focus": data.get("focus") or target or None,
            "focus_found": data.get("focus_found"),
            "focus_source": data.get("focus_source"),
        }
        if not out["ok"]:
            out["error"] = data.get("error") or "detect failed"
            out["details"] = data.get("details")
        with STATE.lock:
            STATE.last_detect[role] = {"count": len(objects), "model": data.get("model"), "latency_ms": latency_ms}
        self._json(200 if out["ok"] else 502, out)



def main():
    global STATE
    if HOST != "127.0.0.1":
        raise SystemExit("refusing to bind outside localhost")
    STATE = MonitorState()
    thread = threading.Thread(target=STATE.loop, name="capture", daemon=True)
    thread.start()
    httpd = ThreadingHTTPServer((HOST, PORT), Handler)
    print("[monitor] E.T. Vision Monitor on http://%s:%d" % (HOST, PORT), flush=True)
    print("[monitor] cameras: %s" % json.dumps(STATE.cameras["uids"]), flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        STATE.stop.set()
        httpd.server_close()


if __name__ == "__main__":
    main()
