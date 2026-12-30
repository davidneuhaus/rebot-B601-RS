#!/usr/bin/env python3
"""
E.T. (XLeRobot) Phase-2 Multi-Room LiDAR SLAM & Navigation Module (pure Python 3.9+ stdlib).

Provides:
  1. Unified ~/.et_map_graph.json storage (rooms, doors, waypoints) with
     auto-import of ~/.et_home_scan.json as waypoint "home", German umlaut
     name normalization, and atomic writes.
  2. 2D Occupancy-Grid SLAM (FloorMap + thread-safe MappingSession, persisted
     to ~/.et_floor_map.json) with 5 cm sparse log-odds grid, Bresenham
     raycasting, local correlative + ICP scan-to-map matching (with wider
     fallback), and automatic alignment to E.T.'s saved "home" frame (0,0,0).
  3. Fast pure-Python 2D global & local relocalization against both single
     reference scans and multi-room FloorMaps (< 250 ms).
  4. A* path planner with 0.25 m hard wall clearance, 0.45 m soft doorway-
     centering cost, line-of-sight path simplification, and narrow-passage
     (doorway, width < 1.1 m) tagging.
  5. Closed-loop multi-room navigation controller (go_to_waypoint / et_go_to /
     et_go_home) with smooth single-sweep 180-deg turn (up to 9.0 s), scan-jump
     outlier rejection (> 0.80 m jump triggers fresh re-scan), and cautious
     doorway speed (550).
  6. Pure-stdlib 2D floor map PNG renderer (zlib + struct, zero Pillow/numpy)
     with built-in 5x7 bitmap labels for rooms, waypoints, A* path, and pose.

Zero external dependencies (stdlib only) so it runs identically on SH-0000-0223
(work laptop, Python 3.9.6) and SH-0000-0052 (robot MacBook).
"""

from array import array
import heapq
import json
import math
import os
import struct
import tempfile
import threading
import time
import urllib.request
import zlib
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

NAV_VERSION = "nav_phase2_continuous"
STALL_WINDOW_S = 3.0      # stall guard: rolling window of active drive commands
STALL_MIN_MOVE_M = 0.04   # stall guard: pose must move at least this far within the window
STALL_MIN_YAW_DEG = 4.0   # stall guard: ... or heading must change at least this much (in-place turns)
MAP_GRAPH_VERSION = "1.1"
FLOOR_MAP_VERSION = "2.0"

DEFAULT_MAP_GRAPH_PATH = os.path.expanduser("~/.et_map_graph.json")
DEFAULT_HOME_SCAN_PATH = os.path.expanduser("~/.et_home_scan.json")
DEFAULT_FLOOR_MAP_PATH = os.path.expanduser("~/.et_floor_map.json")
DEFAULT_FLOOR_MAP_PNG_PATH = os.path.expanduser("~/.et_floor_map.png")
DEFAULT_LIDAR_API_URL = "http://127.0.0.1:8767/api/lidar"

# Range filter & downsampling
MIN_RANGE_M = 0.18
MAX_RANGE_M = 6.00
COARSE_MAX_PTS = 56
MEDIUM_MAX_PTS = 88
FINE_MAX_PTS = 160

# Occupancy-grid SLAM parameters (5 cm resolution)
FLOOR_MAP_RES_M = 0.05
LOG_ODDS_HIT = 1.25
LOG_ODDS_FREE = -0.45
LOG_ODDS_MIN = -4.0
LOG_ODDS_MAX = 6.0
LOG_ODDS_OCC_THRESH = 0.80
LOG_ODDS_FREE_THRESH = -0.25

# A* path planning & doorway parameters
WALL_CLEARANCE_HARD_M = 0.42  # HETX-96: robot half-width ~0.30 m incl. wheels + margin
WALL_CLEARANCE_FALLBACKS_M = (0.42, 0.36, 0.30, 0.25)  # tried in order if no path exists
WALL_CLEARANCE_SOFT_M = 0.60
# Distance-transform clearance cost: below CLEARANCE_COST_RANGE_M the step cost grows
# quadratically, so A* follows the max-clearance centerline through doorways.
CLEARANCE_COST_RANGE_M = 0.65
CLEARANCE_COST_GAIN = 6.0
DOORWAY_CENTER_CLEARANCE_M = 0.62   # path samples below this are treated as passages
DOORWAY_APPROACH_M = 0.50          # approach / exit waypoint distance before & after the passage
DOORWAY_PASSAGE_MAX_CLEARANCE_M = 0.56  # narrowest point must be below this (< ~1.1 m wide)
DOORWAY_MAX_LATERAL_SHIFT_M = 0.25
NARROW_PASSAGE_CLEARANCE_M = 0.55  # < 0.55 m to wall on either side -> passage < 1.1 m

# Confidence & outlier thresholds
MIN_CONFIDENCE_TO_DRIVE = 0.28
OUTLIER_JUMP_M = 0.80

# Calibrated wheel primitives (verified 2026-12-20 / 2026-12-28 on E.T.)
DRIVE_SPEED_LINEAR = 1200  # HETX-96b: +50 % (was 800)
DRIVE_SPEED_DOORWAY = 700  # HETX-96b: ~+27 % (was 550), cautious but not slow
LINEAR_M_PER_SEC_AT_600 = 0.065  # measured ~0.046 m/s @ 600 -> ~0.065 m/s @ 800
LINEAR_SPEED_REF = 800.0  # command units at which LINEAR_M_PER_SEC_AT_600 was calibrated
WHEEL_ACCEL_UNITS_PER_S = 2400.0  # moderate accel ramp (~0.5 s from 0 to 1200)
DRIVE_SPEED_TURN = 1050
TURN_DEG_PER_SEC_AT_1050 = 19.0  # measured ~16.6 deg/s @ 950 -> ~19 deg/s @ 1050
TURN_DEG_PER_SEC = TURN_DEG_PER_SEC_AT_1050 * (DRIVE_SPEED_TURN / 1050.0)
MAX_SINGLE_TURN_S = 9.0  # allows a smooth single-sweep 180-deg turn (~8.7 s)
DRIVE_SPEED_WHEEL_MAX = 1400  # HETX-96b: headroom for 1200 + steering delta
CONTINUOUS_CONTROL_PERIOD_S = 0.20   # ~5 Hz closed-loop localization + steering
CONTINUOUS_SAFETY_POLL_S = 0.04      # ~25 Hz LiDAR collision & et_stop check
CONTINUOUS_STEER_KP = 14.0           # differential wheel delta per deg bearing
CONTINUOUS_STEER_MAX_DELTA = 350     # max differential steering delta
CONTINUOUS_BACK_KP = 12.0            # differential trim during backward docking
CONTINUOUS_BACK_MAX_DELTA = 250
LOCAL_TRACK_XY_M = 0.90              # local floor-map tracking window (+/- 0.9 m)
LOCAL_TRACK_YAW_DEG = 45.0           # local floor-map tracking window (+/- 45 deg)



# ---------------------------------------------------------------------------
# HETX-88: persistent local tracking, strict global double-check, wall clearance
# ---------------------------------------------------------------------------
LOCAL_MIN_INLIER_RATIO = 0.35
GLOBAL_MIN_CONFIDENCE = 0.55
GLOBAL_MIN_INLIER_RATIO = 0.48
GLOBAL_MIN_SECTORS = 7
GLOBAL_TIGHT_MIN_CONFIDENCE = 0.50
GLOBAL_TIGHT_AGREE_M = 0.20
GLOBAL_TIGHT_AGREE_YAW_DEG = 10.0
GLOBAL_AGREE_M = 0.25
GLOBAL_AGREE_YAW_DEG = 12.0
GLOBAL_SECOND_SCAN_DELAY_S = 0.20
LAST_POSE_MAX_AGE_S = 2.0 * 3600.0
WALL_CLEARANCE_WARN_M = 0.35
# HETX-89: home dock is parked ~18 cm beside a wall by design.
HOME_DOCK_RADIUS_M = 0.45
HOME_DOCK_AGREE_M = 0.10
HOME_DOCK_AGREE_YAW_DEG = 5.0
HOME_DOCK_MIN_CONFIDENCE = 0.42
HOME_DOCK_MIN_INLIER_RATIO = 0.42
HOME_DOCK_MIN_SECTORS = 5
WALL_MIN_SECTORS = 5
HOME_DOCK_APPROACH_RADIUS_M = 0.60
HOME_DOCK_FRONT_STOP_M = 0.15
HOME_DOCK_MAX_SPEED = 800
HOME_DEPARTURE_RADIUS_M = 0.40
HOME_DEPARTURE_EXIT_M = 0.55
KITCHEN_DOORWAY_X_OFFSET_M = 0.10
DYNAMIC_OBS_TTL_S = 90.0
DYNAMIC_OBS_MAX_REPLANS = 5
DYNAMIC_OBS_REPLAN_COOLDOWN_S = 1.5      # path_blocked replan allowed again after >= 1.5 s ...
DYNAMIC_OBS_REPLAN_COOLDOWN_M = 0.30     # ... OR >= 0.30 m travelled since the last one
DYNAMIC_OBS_CLUSTER_MERGE_M = 0.30       # detections within this distance belong to one obstacle cluster
DYNAMIC_OBS_CLUSTER_PROGRESS_M = 0.50    # same cluster may count again only after this much progress
DYNAMIC_OBS_SAME_PATH_M = 0.12           # replanned path within this of the old one = identical
DYNAMIC_OBS_MAX_UNCOUNTED_REPLANS = 15   # safety cap on free (same-cluster) replans per drive
LIDAR_SELF_HIT_SECTORS = ((-96.0, -86.0, 0.28),)  # right-side self reflection 0.19-0.25 m at ~-89 deg (live /api/lidar 12:07 and later)
NEAR_WALL_START_M = 0.35
NEAR_WALL_ESCAPE_REVERSE_M = 0.18
STALE_POSE_DISAGREE_M = 0.50
STALE_POSE_DISAGREE_YAW_DEG = 30.0
ODOM_BRIDGE_MAX_S = 2.5
ODOM_BRIDGE_MAX_M = 0.35
DRIVE_LOCAL_TIGHT_XY_M = 0.20
DRIVE_LOCAL_TIGHT_YAW_DEG = 15.0
DRIVE_LOCAL_MAX_XY_M = 0.45
DRIVE_LOCAL_MAX_YAW_DEG = 25.0
WALL_TOO_CLOSE_WARNING_DE = (
    "E.T. steht zu nah an einer Wand/einem M\u00f6belst\u00fcck (< 35 cm) oder sieht zu wenige freie "
    "Sektoren f\u00fcr eine sichere globale Lokalisierung. Bitte 30\u201350 cm von der Wand wegstellen."
)

_LAST_POSE_MEM: Dict[str, Any] = {"pose": None}


def last_pose_path() -> str:
    return os.environ.get("ET_LAST_POSE_PATH") or os.path.expanduser("~/.et_last_pose.json")


def load_last_pose(max_age_s: float = LAST_POSE_MAX_AGE_S) -> Optional[Dict[str, Any]]:
    """Return last verified pose dict if present and younger than max_age_s; ignore corrupt/missing.

    If the persisted file is missing, clear and ignore the in-memory copy so deleting
    ~/.et_last_pose.json reliably resets pose memory.
    """
    p = last_pose_path()
    if not os.path.exists(p):
        _LAST_POSE_MEM["pose"] = None
        return None
    cand: Optional[Dict[str, Any]] = None
    mem = _LAST_POSE_MEM.get("pose")
    if isinstance(mem, dict):
        cand = dict(mem)
    try:
        with open(p, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
        if isinstance(raw, dict):
            if cand is None or float(raw.get("timestamp", 0.0)) >= float(cand.get("timestamp", 0.0)):
                cand = raw
    except Exception:
        pass
    if not isinstance(cand, dict):
        return None
    try:
        x = float(cand["x_m"])
        y = float(cand["y_m"])
        yaw = float(cand["yaw_deg"])
        ts = float(cand["timestamp"])
        conf = float(cand.get("confidence", 0.0))
    except Exception:
        return None
    if not all(math.isfinite(v) for v in (x, y, yaw, ts, conf)):
        return None
    age = time.time() - ts
    if age < -60.0 or age > float(max_age_s):
        return None
    _LAST_POSE_MEM["pose"] = {"x_m": x, "y_m": y, "yaw_deg": yaw, "timestamp": ts, "confidence": conf}
    return {"x_m": x, "y_m": y, "yaw_deg": yaw, "timestamp": ts, "confidence": conf, "age_s": round(age, 1)}


def save_last_pose(x_m: float, y_m: float, yaw_deg: float, confidence: float) -> None:
    """Persist a verified high-confidence pose in memory and atomically in ~/.et_last_pose.json."""
    payload = {
        "x_m": round(float(x_m), 4),
        "y_m": round(float(y_m), 4),
        "yaw_deg": round(float(yaw_deg), 2),
        "timestamp": time.time(),
        "confidence": round(float(confidence), 4),
    }
    _LAST_POSE_MEM["pose"] = dict(payload)
    try:
        _atomic_write_json(last_pose_path(), payload, compact=True)
    except Exception:
        pass


def _load_masked_sectors() -> List[Tuple[float, float]]:
    for p in (os.path.expanduser("~/.et_lidar_config.json"),):
        try:
            with open(p, "r", encoding="utf-8") as fh:
                raw = json.load(fh)
            out = []
            for s in raw.get("masked_sectors_deg") or []:
                out.append((float(s[0]), float(s[1])))
            return out
        except Exception:
            continue
    return []


def _angle_in_sector(ang: float, start: float, end: float) -> bool:
    a = normalize_deg(ang)
    if start <= end:
        return start <= a <= end
    return a >= start or a <= end  # sector wraps across +/-180


def scan_clearance_info(
    polar_pts: Sequence[Sequence[float]],
    masked_sectors: Optional[Sequence[Tuple[float, float]]] = None,
) -> Dict[str, Any]:
    """Minimum clearance + occupied 30-deg angular sectors of a live scan (masked sectors ignored)."""
    masked = list(masked_sectors) if masked_sectors is not None else _load_masked_sectors()
    min_d: Optional[float] = None
    bins = set()
    for p in polar_pts or []:
        try:
            ang = float(p[0])
            dist = float(p[1])
        except Exception:
            continue
        if not (math.isfinite(ang) and math.isfinite(dist)):
            continue
        if dist < 0.03 or dist > MAX_RANGE_M:
            continue
        if any(_angle_in_sector(ang, s0, s1) for s0, s1 in masked):
            continue
        if min_d is None or dist < min_d:
            min_d = dist
        bins.add(int((normalize_deg(ang) + 180.0) // 30.0) % 12)
    return {
        "min_clearance_m": None if min_d is None else round(min_d, 3),
        "scan_angular_sectors": len(bins),
    }


def wall_clearance_warning(clear_info: Dict[str, Any], angular_sectors: Optional[int] = None) -> Dict[str, Any]:
    mc = clear_info.get("min_clearance_m")
    sectors = int(clear_info.get("scan_angular_sectors", 0))
    if angular_sectors is not None:
        sectors = min(sectors, int(angular_sectors)) if sectors > 0 else int(angular_sectors)
    too_close = (mc is not None and float(mc) < WALL_CLEARANCE_WARN_M) or sectors < WALL_MIN_SECTORS
    out: Dict[str, Any] = {
        "min_clearance_m": mc,
        "clearance_angular_sectors": sectors,
        "wall_too_close": bool(too_close),
    }
    if too_close:
        out["warning"] = WALL_TOO_CLOSE_WARNING_DE
    return out


def _global_quality_ok(loc: Dict[str, Any], min_conf: float) -> bool:
    try:
        return (
            float(loc.get("confidence", 0.0)) >= min_conf
            and float(loc.get("inlier_ratio", 0.0)) >= GLOBAL_MIN_INLIER_RATIO
            and int(loc.get("angular_sectors", 0)) >= GLOBAL_MIN_SECTORS
        )
    except Exception:
        return False



def _pose_near_home(loc: Dict[str, Any], radius_m: float = HOME_DOCK_RADIUS_M) -> bool:
    try:
        return math.hypot(float(loc.get("robot_x_m", 99.0)), float(loc.get("robot_y_m", 99.0))) <= radius_m
    except Exception:
        return False


def _home_dock_quality_ok(loc: Dict[str, Any]) -> bool:
    try:
        return (
            _pose_near_home(loc)
            and float(loc.get("confidence", 0.0)) >= HOME_DOCK_MIN_CONFIDENCE
            and float(loc.get("inlier_ratio", 0.0)) >= HOME_DOCK_MIN_INLIER_RATIO
            and int(loc.get("angular_sectors", 0)) >= HOME_DOCK_MIN_SECTORS
        )
    except Exception:
        return False


def clear_home_dock_wall_warning(loc: Dict[str, Any]) -> Dict[str, Any]:
    """At the home dock the 18 cm side wall is normal; do not warn the voice agent."""
    near = _pose_near_home(loc)
    verified = bool(loc.get("high_confidence")) and not loc.get("pose_rejected_reason")
    if near and (loc.get("home_dock_exempt") or verified):
        loc["wall_too_close"] = False
        loc["warning"] = None
        loc["home_dock_wall_cleared"] = True
    return loc


def evaluate_global_double_check(
    loc1: Dict[str, Any],
    loc2: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Strict global relocalization check. loc2=None -> single-scan fallback (offline tests)."""
    res: Dict[str, Any] = {}
    if loc2 is None:
        ok = _global_quality_ok(loc1, GLOBAL_MIN_CONFIDENCE)
        res["global_double_check_mode"] = "single_scan_fallback"
    else:
        d = math.hypot(
            float(loc1.get("robot_x_m", 0.0)) - float(loc2.get("robot_x_m", 0.0)),
            float(loc1.get("robot_y_m", 0.0)) - float(loc2.get("robot_y_m", 0.0)),
        )
        dyaw = abs(normalize_deg(float(loc1.get("robot_yaw_deg", 0.0)) - float(loc2.get("robot_yaw_deg", 0.0))))
        agree = d <= GLOBAL_AGREE_M and dyaw <= GLOBAL_AGREE_YAW_DEG
        tight = d <= GLOBAL_TIGHT_AGREE_M and dyaw <= GLOBAL_TIGHT_AGREE_YAW_DEG
        min_conf = GLOBAL_TIGHT_MIN_CONFIDENCE if tight else GLOBAL_MIN_CONFIDENCE
        ok = agree and _global_quality_ok(loc1, min_conf) and _global_quality_ok(loc2, min_conf)
        res["global_double_check_mode"] = "two_scan"
        res["global_second_pose"] = {
            "x_m": loc2.get("robot_x_m"),
            "y_m": loc2.get("robot_y_m"),
            "yaw_deg": loc2.get("robot_yaw_deg"),
            "confidence": loc2.get("confidence"),
            "inlier_ratio": loc2.get("inlier_ratio"),
            "angular_sectors": loc2.get("angular_sectors"),
        }
        res["global_agreement_m"] = round(d, 3)
        res["global_agreement_yaw_deg"] = round(dyaw, 2)
        if (
            not ok
            and d <= HOME_DOCK_AGREE_M
            and dyaw <= HOME_DOCK_AGREE_YAW_DEG
            and _home_dock_quality_ok(loc1)
            and _home_dock_quality_ok(loc2)
        ):
            ok = True
            res["home_dock_exempt"] = True
    res["global_double_check_ok"] = bool(ok)
    if not ok:
        res["pose_rejected_reason"] = "global_match_uncertain_or_inconsistent"
    return res


def normalize_deg(angle_deg: float) -> float:
    """Wrap angle to (-180.0, 180.0]."""
    a = (float(angle_deg) + 180.0) % 360.0 - 180.0
    if a <= -180.0:
        a += 360.0
    return a


def normalize_waypoint_name(name: str) -> str:
    """Normalize room/waypoint names (case-insensitive + German umlaut folding)."""
    s = (name or "").strip().lower()
    for src, dst in (
        ("ä", "ae"),
        ("ö", "oe"),
        ("ü", "ue"),
        ("ß", "ss"),
    ):
        s = s.replace(src, dst)
    out_chars: List[str] = []
    prev_sep = False
    for ch in s:
        if ch.isalnum():
            out_chars.append(ch)
            prev_sep = False
        elif ch in (" ", "-", "_", "/"):
            if not prev_sep and out_chars:
                out_chars.append("_")
                prev_sep = True
    return "".join(out_chars).strip("_")


def resolve_waypoint_name(name: str, waypoints: Dict[str, Any]) -> str:
    """Resolve user-provided target name against saved waypoints (exact, umlaut-folded, German alias)."""
    raw = (name or "home").strip().lower()
    if raw in waypoints:
        return raw
    norm = normalize_waypoint_name(raw)
    if norm in waypoints:
        return norm
    for k in waypoints.keys():
        if normalize_waypoint_name(k) == norm:
            return k
    if norm in ("zuhause", "start", "home_base", "basis") and "home" in waypoints:
        return "home"
    return norm or "home"


def _iso_now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime())


def _atomic_write_json(path: str, payload: Dict[str, Any], compact: bool = False) -> None:
    path = os.path.expanduser(path)
    parent = os.path.dirname(os.path.abspath(path)) or "."
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".et_nav_", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            if compact:
                json.dump(payload, fh, separators=(",", ":"), ensure_ascii=False)
            else:
                json.dump(payload, fh, indent=2, ensure_ascii=False)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


def _atomic_write_bytes(path: str, data: bytes) -> None:
    path = os.path.expanduser(path)
    parent = os.path.dirname(os.path.abspath(path)) or "."
    os.makedirs(parent, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".et_nav_", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


# ---------------------------------------------------------------------------
# Map Graph Storage (~/.et_map_graph.json)
# ---------------------------------------------------------------------------

def _empty_map_graph() -> Dict[str, Any]:
    return {
        "version": MAP_GRAPH_VERSION,
        "updated_at": _iso_now(),
        "map_file": None,
        "resolution_m": FLOOR_MAP_RES_M,
        "origin_xy_yaw": [0.0, 0.0, 0.0],
        "rooms": {
            "start_room": {
                "id": "start_room",
                "name": "Startraum",
                "polygon_m": [],
                "tags": [],
            }
        },
        "doors": [],
        "waypoints": {},
    }


def _import_home_scan_if_present(
    graph: Dict[str, Any],
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
) -> bool:
    """Import ~/.et_home_scan.json as waypoint 'home' if not already present."""
    wps = graph.setdefault("waypoints", {})
    if "home" in wps and wps["home"].get("points"):
        return False
    hp = os.path.expanduser(home_scan_path)
    if not os.path.isfile(hp):
        return False
    try:
        with open(hp, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
    except Exception:
        return False
    pts = raw.get("points")
    if not isinstance(pts, list) or len(pts) < 20:
        return False
    rooms = graph.setdefault("rooms", {})
    if "start_room" not in rooms:
        rooms["start_room"] = {
            "id": "start_room",
            "name": "Startraum",
            "polygon_m": [],
            "tags": [],
        }
    wps["home"] = {
        "id": "home",
        "name": "home",
        "room_id": "start_room",
        "pose": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0},
        "pose_xy_yaw": [0.0, 0.0, 0.0],
        "reference_scan": "~/.et_home_scan.json",
        "apriltag_id": None,
        "dock_tolerance_m": 0.06,
        "saved_at": raw.get("saved_at") or _iso_now(),
        "scan_count": int(raw.get("scan_count") or 1),
        "points": pts,
    }
    graph["updated_at"] = _iso_now()
    return True


def load_map_graph(
    path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    auto_save: bool = True,
) -> Dict[str, Any]:
    """Load ~/.et_map_graph.json, auto-importing ~/.et_home_scan.json if needed."""
    p = os.path.expanduser(path)
    dirty = False
    if os.path.isfile(p):
        with open(p, "r", encoding="utf-8") as fh:
            graph = json.load(fh)
        if not isinstance(graph, dict):
            graph = _empty_map_graph()
            dirty = True
    else:
        graph = _empty_map_graph()
        dirty = True

    graph.setdefault("version", MAP_GRAPH_VERSION)
    graph.setdefault("map_file", None)
    graph.setdefault("resolution_m", FLOOR_MAP_RES_M)
    graph.setdefault("origin_xy_yaw", [0.0, 0.0, 0.0])
    graph.setdefault("rooms", {})
    graph.setdefault("doors", [])
    graph.setdefault("waypoints", {})

    if _import_home_scan_if_present(graph, home_scan_path=home_scan_path):
        dirty = True

    if dirty and auto_save:
        _atomic_write_json(p, graph)
    return graph


def save_map_graph(graph: Dict[str, Any], path: str = DEFAULT_MAP_GRAPH_PATH) -> None:
    graph["updated_at"] = _iso_now()
    _atomic_write_json(path, graph)


def list_waypoints(
    path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
) -> List[str]:
    try:
        g = load_map_graph(path=path, home_scan_path=home_scan_path, auto_save=True)
        return sorted(list((g.get("waypoints") or {}).keys()))
    except Exception:
        return []


def list_rooms(
    path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
) -> List[str]:
    try:
        g = load_map_graph(path=path, home_scan_path=home_scan_path, auto_save=True)
        return sorted(list((g.get("rooms") or {}).keys()))
    except Exception:
        return []


# ---------------------------------------------------------------------------
# LiDAR HTTP fetch & multi-scan averaging
# ---------------------------------------------------------------------------

def fetch_lidar_scan(url: str = DEFAULT_LIDAR_API_URL, timeout_s: float = 1.0) -> Dict[str, Any]:
    req = urllib.request.Request(url, headers={"Host": "127.0.0.1:8767"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    if not isinstance(data, dict):
        raise RuntimeError("Invalid LiDAR API response")
    if data.get("connected") is not True:
        raise RuntimeError(f"LiDAR not connected ({data.get('message') or data.get('last_error')})")
    age = data.get("age_sec")
    if age is not None and float(age) > 1.5:
        raise RuntimeError(f"LiDAR scan too stale (age={float(age):.2f}s)")
    pts = data.get("points")
    if not isinstance(pts, list) or len(pts) < 20:
        raise RuntimeError(f"LiDAR scan has too few points ({len(pts) if isinstance(pts, list) else 0})")
    return data


def merge_polar_scans(scans: Sequence[Sequence[Sequence[float]]], bin_deg: float = 0.5) -> List[List[float]]:
    """Merge multiple polar scans into one denoised scan by angular binning + median distance."""
    bins: Dict[int, List[Tuple[float, float, float]]] = {}
    inv = 1.0 / bin_deg
    for scan in scans:
        for p in scan:
            try:
                ang = normalize_deg(float(p[0]))
                dist = float(p[1])
                inten = float(p[2]) if len(p) > 2 else 100.0
            except Exception:
                continue
            if not (MIN_RANGE_M <= dist <= MAX_RANGE_M):
                continue
            key = int(round(ang * inv))
            bins.setdefault(key, []).append((ang, dist, inten))
    merged: List[List[float]] = []
    for key in sorted(bins.keys()):
        items = bins[key]
        items.sort(key=lambda t: t[1])
        mid = items[len(items) // 2]
        merged.append([round(mid[0], 2), round(mid[1], 3), int(round(mid[2]))])
    return merged


# ---------------------------------------------------------------------------
# Pure-Python 2D Global Relocalization + Fine ICP
# ---------------------------------------------------------------------------

def polar_to_xy(points: Sequence[Sequence[float]]) -> List[Tuple[float, float]]:
    """Convert [angle_deg, dist_m, ...] in base_link (0=fwd, +CCW=left) to (x, y) meters."""
    out: List[Tuple[float, float]] = []
    rad = math.radians
    cos = math.cos
    sin = math.sin
    for p in points:
        try:
            ang = float(p[0])
            dist = float(p[1])
        except Exception:
            continue
        if MIN_RANGE_M <= dist <= MAX_RANGE_M and math.isfinite(ang) and math.isfinite(dist):
            th = rad(ang)
            out.append((dist * cos(th), dist * sin(th)))
    return out


def voxel_downsample(pts: Sequence[Tuple[float, float]], voxel_m: float, max_pts: int) -> List[Tuple[float, float]]:
    """Spatial voxel grid downsample + uniform stride cap to keep geometry evenly represented."""
    if not pts:
        return []
    inv = 1.0 / voxel_m
    cells: Dict[Tuple[int, int], Tuple[float, float, int]] = {}
    for x, y in pts:
        key = (int(math.floor(x * inv)), int(math.floor(y * inv)))
        cur = cells.get(key)
        if cur is None:
            cells[key] = (x, y, 1)
        else:
            cells[key] = (cur[0] + x, cur[1] + y, cur[2] + 1)
    reduced = [(sx / c, sy / c) for (sx, sy, c) in cells.values()]
    reduced.sort(key=lambda p: math.atan2(p[1], p[0]))
    if len(reduced) <= max_pts:
        return reduced
    step = len(reduced) / float(max_pts)
    return [reduced[int(i * step)] for i in range(max_pts)]


class _LikelihoodGrid:
    """Fast 2D blurred likelihood field backed by a flat bytearray (zero bounds checks in inner loop)."""

    def __init__(
        self,
        ref_xy: Sequence[Tuple[float, float]],
        res_m: float,
        sigma_m: float,
        half_extent_m: float = 6.5,
        center_x: float = 0.0,
        center_y: float = 0.0,
        pad_m: float = 6.5,
    ):
        self.res = float(res_m)
        self.inv_res = 1.0 / self.res
        self.center_x = float(center_x)
        self.center_y = float(center_y)
        self.pad = int(math.ceil(pad_m * self.inv_res))
        self.core_half = int(math.ceil(half_extent_m * self.inv_res))
        self.stride = 2 * (self.core_half + self.pad) + 1
        self.origin = self.core_half + self.pad
        size = self.stride * self.stride
        grid = bytearray(size)

        rad_cells = max(1, int(math.ceil(3.0 * sigma_m * self.inv_res)))
        inv_2s2 = 1.0 / (2.0 * sigma_m * sigma_m)
        kernel: List[Tuple[int, int]] = []
        stride = self.stride
        for dy in range(-rad_cells, rad_cells + 1):
            for dx in range(-rad_cells, rad_cells + 1):
                d2 = (dx * dx + dy * dy) * (self.res * self.res)
                val = int(round(255.0 * math.exp(-d2 * inv_2s2)))
                if val >= 4:
                    kernel.append((dy * stride + dx, val))

        origin = self.origin
        max_c = self.core_half
        inv_r = self.inv_res
        cx0 = self.center_x
        cy0 = self.center_y
        for x, y in ref_xy:
            cx = int(round((x - cx0) * inv_r))
            cy = int(round((y - cy0) * inv_r))
            if -max_c <= cx <= max_c and -max_c <= cy <= max_c:
                center = (cy + origin) * stride + (cx + origin)
                for off, val in kernel:
                    idx = center + off
                    if val > grid[idx]:
                        grid[idx] = val
        self.grid = grid


class _SpatialHash:
    """O(1) nearest-neighbor lookup for 2D reference points during ICP."""

    def __init__(self, ref_xy: Sequence[Tuple[float, float]], cell_m: float = 0.16):
        self.cell = float(cell_m)
        self.inv = 1.0 / self.cell
        buckets: Dict[Tuple[int, int], List[Tuple[float, float]]] = {}
        inv = self.inv
        fl = math.floor
        for x, y in ref_xy:
            k = (fl(x * inv), fl(y * inv))
            buckets.setdefault(k, []).append((x, y))
        self.buckets = buckets

    def nearest(self, x: float, y: float, max_dist_sq: float) -> Optional[Tuple[float, float, float]]:
        inv = self.inv
        gx = math.floor(x * inv)
        gy = math.floor(y * inv)
        buckets = self.buckets
        best_d2 = max_dist_sq
        best_pt: Optional[Tuple[float, float]] = None
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                pts = buckets.get((gx + dx, gy + dy))
                if pts is None:
                    continue
                for rx, ry in pts:
                    ddx = rx - x
                    ddy = ry - y
                    d2 = ddx * ddx + ddy * ddy
                    if d2 < best_d2:
                        best_d2 = d2
                        best_pt = (rx, ry)
        if best_pt is None:
            return None
        return (best_pt[0], best_pt[1], best_d2)


def _coarse_search(
    live_pts: Sequence[Tuple[float, float]],
    lgrid: _LikelihoodGrid,
    search_radius_m: float = 2.6,
    trans_step_m: float = 0.24,
    yaw_step_deg: int = 10,
    top_k: int = 8,
    candidate_xy: Optional[Sequence[Tuple[float, float]]] = None,
    yaw_center_deg: Optional[float] = None,
    yaw_half_window_deg: float = 180.0,
) -> List[Tuple[float, float, float, float]]:
    """Stage A: Global or windowed correlative search over yaw and 2D translation."""
    inv_r = lgrid.inv_res
    stride = lgrid.stride
    origin = lgrid.origin
    grid = lgrid.grid
    res = lgrid.res
    cx0 = lgrid.center_x
    cy0 = lgrid.center_y
    max_c = lgrid.core_half

    t_bases: List[Tuple[int, float, float]] = []
    if candidate_xy is not None:
        seen_cells = set()
        for wx, wy in candidate_xy:
            tx = int(round((wx - cx0) * inv_r))
            ty = int(round((wy - cy0) * inv_r))
            if -max_c <= tx <= max_c and -max_c <= ty <= max_c:
                key = (tx, ty)
                if key not in seen_cells:
                    seen_cells.add(key)
                    t_bases.append(((ty + origin) * stride + (tx + origin), cx0 + tx * res, cy0 + ty * res))
    else:
        t_step_cells = max(1, int(round(trans_step_m * inv_r)))
        t_max_cells = min(max_c, int(math.ceil(search_radius_m * inv_r)))
        t_cells = list(range(-t_max_cells, t_max_cells + 1, t_step_cells))
        for ty in t_cells:
            row = (ty + origin) * stride + origin
            ry = cy0 + ty * res
            for tx in t_cells:
                t_bases.append((row + tx, cx0 + tx * res, ry))

    if not t_bases or not live_pts:
        return []

    if yaw_center_deg is not None and yaw_half_window_deg < 179.0:
        n_steps = int(math.ceil(yaw_half_window_deg / float(yaw_step_deg)))
        yaws = [normalize_deg(yaw_center_deg + i * yaw_step_deg) for i in range(-n_steps, n_steps + 1)]
    else:
        yaws = [normalize_deg(y) for y in range(0, 360, yaw_step_deg)]

    candidates: List[Tuple[float, float, float, float]] = []
    rad = math.radians
    cos = math.cos
    sin = math.sin
    inv_norm = 1.0 / (255.0 * len(live_pts))

    for yaw_deg in yaws:
        th = rad(yaw_deg)
        c = cos(th)
        s = sin(th)
        offs = [
            int(round((s * lx + c * ly) * inv_r)) * stride + int(round((c * lx - s * ly) * inv_r))
            for lx, ly in live_pts
        ]
        best1_s = -1
        best1 = (cx0, cy0)
        best2_s = -1
        best2 = (cx0, cy0)
        for base, rx, ry in t_bases:
            sc = 0
            for o in offs:
                sc += grid[base + o]
            if sc > best1_s:
                if abs(rx - best1[0]) > 0.35 or abs(ry - best1[1]) > 0.35:
                    best2_s = best1_s
                    best2 = best1
                best1_s = sc
                best1 = (rx, ry)
            elif sc > best2_s and (abs(rx - best1[0]) > 0.35 or abs(ry - best1[1]) > 0.35):
                best2_s = sc
                best2 = (rx, ry)
        candidates.append((best1_s * inv_norm, best1[0], best1[1], yaw_deg))
        if best2_s > 0:
            candidates.append((best2_s * inv_norm, best2[0], best2[1], yaw_deg))

    candidates.sort(key=lambda t: t[0], reverse=True)
    picked: List[Tuple[float, float, float, float]] = []
    for cand in candidates:
        _, rx, ry, yaw = cand
        dup = False
        for _, px, py, pyaw in picked:
            if abs(rx - px) < 0.35 and abs(ry - py) < 0.35 and abs(normalize_deg(yaw - pyaw)) < 18.0:
                dup = True
                break
        if not dup:
            picked.append(cand)
            if len(picked) >= top_k:
                break
    return picked


def _medium_refine(
    live_pts: Sequence[Tuple[float, float]],
    lgrid: _LikelihoodGrid,
    seeds: Sequence[Tuple[float, float, float, float]],
    top_k: int = 3,
    radius_m: float = 0.25,
    yaw_half_deg: int = 8,
    yaw_step_deg: int = 2,
) -> List[Tuple[float, float, float, float]]:
    """Stage B: Refine top coarse hypotheses over +-8 deg (2 deg steps) and +-0.25 m (0.05 m steps)."""
    inv_r = lgrid.inv_res
    stride = lgrid.stride
    origin = lgrid.origin
    grid = lgrid.grid
    res = lgrid.res
    cx_grid = lgrid.center_x
    cy_grid = lgrid.center_y
    max_c = lgrid.core_half
    n_pts = len(live_pts)
    inv_norm = 1.0 / (255.0 * max(1, n_pts))
    rad = math.radians
    cos = math.cos
    sin = math.sin

    refined: List[Tuple[float, float, float, float]] = []
    for _, sx, sy, syaw in seeds:
        best_sc = -1
        best_pose = (sx, sy, syaw)
        cx0 = int(round((sx - cx_grid) * inv_r))
        cy0 = int(round((sy - cy_grid) * inv_r))
        rad_t = int(round(radius_m * inv_r))
        t_bases = []
        for dy in range(-rad_t, rad_t + 1):
            cy = cy0 + dy
            if not (-max_c <= cy <= max_c):
                continue
            row = (cy + origin) * stride + origin
            ry = cy_grid + cy * res
            for dx in range(-rad_t, rad_t + 1):
                cx = cx0 + dx
                if -max_c <= cx <= max_c:
                    t_bases.append((row + cx, cx_grid + cx * res, ry))
        if not t_bases:
            refined.append((0.0, sx, sy, syaw))
            continue

        for dyaw in range(-yaw_half_deg, yaw_half_deg + 1, yaw_step_deg):
            yaw = normalize_deg(syaw + dyaw)
            th = rad(yaw)
            c = cos(th)
            s = sin(th)
            offs = [
                int(round((s * lx + c * ly) * inv_r)) * stride + int(round((c * lx - s * ly) * inv_r))
                for lx, ly in live_pts
            ]
            for base, rx, ry in t_bases:
                sc = 0
                for o in offs:
                    sc += grid[base + o]
                if sc > best_sc:
                    best_sc = sc
                    best_pose = (rx, ry, yaw)
        refined.append((best_sc * inv_norm, best_pose[0], best_pose[1], best_pose[2]))

    refined.sort(key=lambda t: t[0], reverse=True)
    picked: List[Tuple[float, float, float, float]] = []
    for cand in refined:
        _, rx, ry, yaw = cand
        dup = False
        for _, px, py, pyaw in picked:
            if abs(rx - px) < 0.15 and abs(ry - py) < 0.15 and abs(normalize_deg(yaw - pyaw)) < 8.0:
                dup = True
                break
        if not dup:
            picked.append(cand)
            if len(picked) >= top_k:
                break
    return picked


def _icp_2d(
    live_pts: Sequence[Tuple[float, float]],
    shash: _SpatialHash,
    init_rx: float,
    init_ry: float,
    init_yaw_deg: float,
    max_iters: int = 22,
) -> Dict[str, Any]:
    """Stage C: Exact closed-form 2D point-to-point ICP (Kabsch rotation + translation)."""
    rx = float(init_rx)
    ry = float(init_ry)
    yaw = math.radians(float(init_yaw_deg))
    n_live = len(live_pts)
    nearest = shash.nearest
    cos = math.cos
    sin = math.sin

    for it in range(max_iters):
        if it < 5:
            max_d2 = 0.30 * 0.30
        elif it < 11:
            max_d2 = 0.18 * 0.18
        else:
            max_d2 = 0.12 * 0.12

        c = cos(yaw)
        s = sin(yaw)
        matched_p: List[Tuple[float, float]] = []
        matched_q: List[Tuple[float, float]] = []
        sum_px = 0.0
        sum_py = 0.0
        sum_qx = 0.0
        sum_qy = 0.0

        for lx, ly in live_pts:
            wx = c * lx - s * ly + rx
            wy = s * lx + c * ly + ry
            hit = nearest(wx, wy, max_d2)
            if hit is not None:
                qx, qy, _ = hit
                matched_p.append((wx, wy))
                matched_q.append((qx, qy))
                sum_px += wx
                sum_py += wy
                sum_qx += qx
                sum_qy += qy

        m = len(matched_p)
        if m < 10:
            break
        inv_m = 1.0 / m
        pmx = sum_px * inv_m
        pmy = sum_py * inv_m
        qmx = sum_qx * inv_m
        qmy = sum_qy * inv_m

        s_xx = 0.0
        s_xy = 0.0
        for (px, py), (qx, qy) in zip(matched_p, matched_q):
            dpx = px - pmx
            dpy = py - pmy
            dqx = qx - qmx
            dqy = qy - qmy
            s_xx += dpx * dqx + dpy * dqy
            s_xy += dpx * dqy - dpy * dqx

        d_th = math.atan2(s_xy, s_xx)
        cd = cos(d_th)
        sd = sin(d_th)
        # Apply incremental rigid update around origin to (rx, ry, yaw)
        new_rx = cd * rx - sd * ry + (qmx - (cd * pmx - sd * pmy))
        new_ry = sd * rx + cd * ry + (qmy - (sd * pmx + cd * pmy))
        step_pos = math.hypot(new_rx - rx, new_ry - ry)
        rx = new_rx
        ry = new_ry
        yaw += d_th
        if step_pos < 1e-4 and abs(d_th) < 1e-4 and it >= 12:
            break

    c = cos(yaw)
    s = sin(yaw)
    inliers_10 = 0
    inliers_15 = 0
    sq_err_10 = 0.0
    ang_bins = set()
    for lx, ly in live_pts:
        wx = c * lx - s * ly + rx
        wy = s * lx + c * ly + ry
        hit = nearest(wx, wy, 0.15 * 0.15)
        if hit is not None:
            d2 = hit[2]
            inliers_15 += 1
            if d2 <= 0.10 * 0.10:
                inliers_10 += 1
                sq_err_10 += d2
                ang_bins.add(int((math.atan2(ly, lx) + math.pi) / (math.pi / 6.0)))

    inlier_ratio_10 = inliers_10 / float(max(1, n_live))
    inlier_ratio_15 = inliers_15 / float(max(1, n_live))
    rms_m = math.sqrt(sq_err_10 / float(inliers_10)) if inliers_10 > 0 else 0.15
    ang_cov = min(1.0, len(ang_bins) / 6.0)

    rms_score = max(0.0, 1.0 - (rms_m / 0.075))
    confidence = (0.55 * inlier_ratio_10 + 0.20 * inlier_ratio_15 + 0.25 * rms_score) * (0.35 + 0.65 * ang_cov)
    if inlier_ratio_10 < 0.25:
        confidence *= 0.5
    confidence = max(0.0, min(1.0, confidence))

    return {
        "rx": rx,
        "ry": ry,
        "yaw_deg": normalize_deg(math.degrees(yaw)),
        "inlier_ratio": round(inlier_ratio_10, 4),
        "inlier_ratio_15cm": round(inlier_ratio_15, 4),
        "inlier_count": inliers_10,
        "total_points": n_live,
        "rms_m": round(rms_m, 4),
        "angular_sectors": len(ang_bins),
        "confidence": round(confidence, 4),
    }


def compute_goal_deltas(
    rx: float,
    ry: float,
    yaw_deg: float,
    goal_x: float = 0.0,
    goal_y: float = 0.0,
    goal_yaw_deg: float = 0.0,
) -> Tuple[float, float, float]:
    """Compute (dist_to_goal_m, bearing_to_goal_deg, final_turn_deg) in robot's current base_link frame."""
    dx = goal_x - rx
    dy = goal_y - ry
    dist = math.hypot(dx, dy)
    if dist > 1e-6:
        yaw_rad = math.radians(yaw_deg)
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        gx = c * dx + s * dy
        gy = -s * dx + c * dy
        bearing_deg = normalize_deg(math.degrees(math.atan2(gy, gx)))
    else:
        bearing_deg = 0.0
    final_turn_deg = normalize_deg(goal_yaw_deg - yaw_deg)
    return dist, bearing_deg, final_turn_deg


def localize_scan(
    live_pts: Sequence[Sequence[float]],
    ref_pts: Sequence[Sequence[float]],
    search_radius_m: float = 2.6,
) -> Dict[str, Any]:
    """Globally relocalize live_pts against ref_pts in the reference waypoint's base_link frame."""
    t0 = time.monotonic()
    ref_xy_all = polar_to_xy(ref_pts)
    live_xy_all = polar_to_xy(live_pts)
    if len(ref_xy_all) < 20 or len(live_xy_all) < 20:
        raise ValueError(
            f"Not enough valid points for localization (live={len(live_xy_all)}, ref={len(ref_xy_all)})."
        )

    ref_fine = voxel_downsample(ref_xy_all, voxel_m=0.03, max_pts=400)
    live_coarse = voxel_downsample(live_xy_all, voxel_m=0.10, max_pts=COARSE_MAX_PTS)
    live_medium = voxel_downsample(live_xy_all, voxel_m=0.06, max_pts=MEDIUM_MAX_PTS)
    live_fine = voxel_downsample(live_xy_all, voxel_m=0.04, max_pts=FINE_MAX_PTS)

    coarse_grid = _LikelihoodGrid(ref_fine, res_m=0.08, sigma_m=0.18, half_extent_m=6.5)
    coarse_seeds = _coarse_search(
        live_coarse,
        coarse_grid,
        search_radius_m=search_radius_m,
        trans_step_m=0.24,
        yaw_step_deg=10,
        top_k=8,
    )
    if not coarse_seeds:
        coarse_seeds = [(0.0, 0.0, 0.0, 0.0)]

    med_grid = _LikelihoodGrid(ref_fine, res_m=0.05, sigma_m=0.09, half_extent_m=6.5)
    med_seeds = _medium_refine(live_medium, med_grid, coarse_seeds, top_k=3)

    shash = _SpatialHash(ref_fine, cell_m=0.16)
    best: Optional[Dict[str, Any]] = None
    for _, sx, sy, syaw in med_seeds:
        res = _icp_2d(live_fine, shash, sx, sy, syaw, max_iters=22)
        if best is None or res["confidence"] > best["confidence"]:
            best = res

    assert best is not None
    rx = best["rx"]
    ry = best["ry"]
    yaw_deg = best["yaw_deg"]
    dist_to_goal, bearing_deg, final_turn_deg = compute_goal_deltas(rx, ry, yaw_deg, 0.0, 0.0, 0.0)
    elapsed_ms = (time.monotonic() - t0) * 1000.0

    return {
        "ok": True,
        "source": "waypoint_scan",
        "robot_x_m": round(rx, 4),
        "robot_y_m": round(ry, 4),
        "robot_yaw_deg": round(yaw_deg, 2),
        "dist_to_goal_m": round(dist_to_goal, 4),
        "bearing_to_goal_deg": round(bearing_deg, 2),
        "final_turn_deg": round(final_turn_deg, 2),
        "inlier_ratio": best["inlier_ratio"],
        "inlier_ratio_15cm": best["inlier_ratio_15cm"],
        "inlier_count": best["inlier_count"],
        "total_points": best["total_points"],
        "rms_m": best["rms_m"],
        "angular_sectors": best["angular_sectors"],
        "confidence": best["confidence"],
        "high_confidence": best["confidence"] >= MIN_CONFIDENCE_TO_DRIVE,
        "elapsed_ms": round(elapsed_ms, 1),
    }


# ---------------------------------------------------------------------------
# Phase-2: 2D Occupancy-Grid SLAM (FloorMap + MappingSession)
# ---------------------------------------------------------------------------

def _bresenham_line(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """Integer Bresenham line from (x0, y0) to (x1, y1) inclusive."""
    pts: List[Tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        pts.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return pts


class FloorMap:
    """Sparse 5-cm 2D log-odds occupancy grid persisted to ~/.et_floor_map.json."""

    def __init__(self, res_m: float = FLOOR_MAP_RES_M):
        self.res_m = float(res_m)
        self.inv_res = 1.0 / self.res_m
        self.grid: Dict[Tuple[int, int], float] = {}
        self.scans_integrated: int = 0
        self.origin_xy_yaw: List[float] = [0.0, 0.0, 0.0]
        self.created_at: str = _iso_now()
        self.updated_at: str = self.created_at
        self._cache_sig: Optional[Tuple[int, int]] = None
        self._cache_occ: Optional[List[Tuple[float, float]]] = None
        self._cache_shash: Optional[_SpatialHash] = None
        self._cache_lgrid: Optional[_LikelihoodGrid] = None

    def world_to_cell(self, x_m: float, y_m: float) -> Tuple[int, int]:
        return (int(math.floor(x_m * self.inv_res)), int(math.floor(y_m * self.inv_res)))

    def cell_to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return ((ix + 0.5) * self.res_m, (iy + 0.5) * self.res_m)

    def integrate_scan(
        self,
        polar_pts: Sequence[Sequence[float]],
        rx: float,
        ry: float,
        yaw_deg: float,
        max_rays: int = 220,
    ) -> int:
        """Raycast a polar scan from pose (rx, ry, yaw_deg) into the log-odds grid."""
        xy_local = polar_to_xy(polar_pts)
        if not xy_local:
            return 0
        if len(xy_local) > max_rays:
            step = len(xy_local) / float(max_rays)
            xy_local = [xy_local[int(i * step)] for i in range(max_rays)]

        th = math.radians(yaw_deg)
        c = math.cos(th)
        s = math.sin(th)
        inv_r = self.inv_res
        fl = math.floor
        rx_i = fl(rx * inv_r)
        ry_i = fl(ry * inv_r)
        grid = self.grid
        lo_free = LOG_ODDS_FREE
        lo_hit = LOG_ODDS_HIT
        lo_min = LOG_ODDS_MIN
        lo_max = LOG_ODDS_MAX

        hit_cells = set()
        for lx, ly in xy_local:
            wx = c * lx - s * ly + rx
            wy = s * lx + c * ly + ry
            hx_i = fl(wx * inv_r)
            hy_i = fl(wy * inv_r)
            line = _bresenham_line(rx_i, ry_i, hx_i, hy_i)
            # Mark interior cells as free
            for k in range(len(line) - 1):
                cell = line[k]
                val = grid.get(cell, 0.0) + lo_free
                if val < lo_min:
                    val = lo_min
                grid[cell] = val
            hit_cells.add((hx_i, hy_i))

        for cell in hit_cells:
            val = grid.get(cell, 0.0) + lo_hit
            if val > lo_max:
                val = lo_max
            grid[cell] = val

        self.scans_integrated += 1
        self.updated_at = _iso_now()
        return len(hit_cells)

    def occupied_points_xy(self, min_lo: float = LOG_ODDS_OCC_THRESH) -> List[Tuple[float, float]]:
        res = self.res_m
        return [((ix + 0.5) * res, (iy + 0.5) * res) for (ix, iy), lo in self.grid.items() if lo >= min_lo]

    def occupied_points_near(
        self,
        cx: float,
        cy: float,
        radius_m: float = 7.0,
        min_lo: float = LOG_ODDS_OCC_THRESH,
    ) -> List[Tuple[float, float]]:
        res = self.res_m
        r2 = radius_m * radius_m
        out: List[Tuple[float, float]] = []
        for (ix, iy), lo in self.grid.items():
            if lo < min_lo:
                continue
            wx = (ix + 0.5) * res
            wy = (iy + 0.5) * res
            dx = wx - cx
            dy = wy - cy
            if dx * dx + dy * dy <= r2:
                out.append((wx, wy))
        return out

    def free_points_xy(self, step_m: float = 0.28, max_lo: float = LOG_ODDS_FREE_THRESH) -> List[Tuple[float, float]]:
        """Downsampled free-space world coordinates (ideal candidate poses for global relocalization)."""
        res = self.res_m
        stride = max(1, int(round(step_m / res)))
        seen = set()
        out: List[Tuple[float, float]] = []
        for (ix, iy), lo in self.grid.items():
            if lo <= max_lo:
                key = (ix // stride, iy // stride)
                if key not in seen:
                    seen.add(key)
                    out.append(((ix + 0.5) * res, (iy + 0.5) * res))
        return out

    def bounds_cells(self) -> Optional[Tuple[int, int, int, int]]:
        if not self.grid:
            return None
        xs = [k[0] for k in self.grid.keys()]
        ys = [k[1] for k in self.grid.keys()]
        return (min(xs), max(xs), min(ys), max(ys))

    def stats(self) -> Dict[str, Any]:
        occ = 0
        free = 0
        for lo in self.grid.values():
            if lo >= LOG_ODDS_OCC_THRESH:
                occ += 1
            elif lo <= LOG_ODDS_FREE_THRESH:
                free += 1
        cell_area = self.res_m * self.res_m
        return {
            "res_m": self.res_m,
            "scans_integrated": self.scans_integrated,
            "mapped_cells": len(self.grid),
            "occupied_cells": occ,
            "free_cells": free,
            "mapped_area_m2": round((occ + free) * cell_area, 2),
            "updated_at": self.updated_at,
        }

    def match_scan_local(
        self,
        polar_pts: Sequence[Sequence[float]],
        init_x: float,
        init_y: float,
        init_yaw_deg: float,
        search_xy_m: float = 0.45,
        search_yaw_deg: float = 28.0,
    ) -> Dict[str, Any]:
        """Fast local scan-to-map correlative match + ICP around (init_x, init_y, init_yaw_deg)."""
        t0 = time.monotonic()
        live_xy = polar_to_xy(polar_pts)
        if len(live_xy) < 20:
            raise ValueError(f"Not enough live points for SLAM match ({len(live_xy)}).")

        local_occ = self.occupied_points_near(init_x, init_y, radius_m=max(6.8, search_xy_m + 6.2))
        if len(local_occ) < 15:
            return {
                "rx": init_x,
                "ry": init_y,
                "yaw_deg": normalize_deg(init_yaw_deg),
                "confidence": 0.0,
                "rms_m": 0.15,
                "inlier_ratio": 0.0,
                "angular_sectors": 0,
                "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }

        live_coarse = voxel_downsample(live_xy, voxel_m=0.10, max_pts=48)
        live_fine = voxel_downsample(live_xy, voxel_m=0.05, max_pts=120)

        def _search_window(xy_rad: float, xy_step: float, yaw_half: float, yaw_step: int) -> Dict[str, Any]:
            lgrid = _LikelihoodGrid(
                local_occ,
                res_m=0.06,
                sigma_m=0.12,
                half_extent_m=max(6.5, xy_rad + 6.2),
                center_x=init_x,
                center_y=init_y,
                pad_m=6.5,
            )
            seeds = _coarse_search(
                live_coarse,
                lgrid,
                search_radius_m=xy_rad,
                trans_step_m=xy_step,
                yaw_step_deg=yaw_step,
                top_k=3,
                yaw_center_deg=init_yaw_deg,
                yaw_half_window_deg=yaw_half,
            )
            if not seeds:
                seeds = [(0.0, init_x, init_y, init_yaw_deg)]
            shash = _SpatialHash(local_occ, cell_m=0.16)
            best_icp: Optional[Dict[str, Any]] = None
            for _, sx, sy, syaw in seeds[:2]:
                r = _icp_2d(live_fine, shash, sx, sy, syaw, max_iters=16)
                if best_icp is None or r["confidence"] > best_icp["confidence"]:
                    best_icp = r
            assert best_icp is not None
            return best_icp

        # Primary tight window (walking push speed ~0.4-0.6 m/s @ 2 Hz)
        best = _search_window(search_xy_m, 0.08, search_yaw_deg, 4)

        # Wider fallback if pushed faster or turned briskly
        if best["confidence"] < 0.38:
            local_occ = self.occupied_points_near(init_x, init_y, radius_m=8.0)
            wider = _search_window(max(0.95, search_xy_m * 2.0), 0.14, max(66.0, search_yaw_deg * 2.2), 6)
            if wider["confidence"] > best["confidence"]:
                best = wider

        best["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        return best

    def _ensure_local_cache(self) -> Tuple[List[Tuple[float, float]], _SpatialHash, _LikelihoodGrid]:
        """Cache occupied points, SpatialHash, and LikelihoodGrid for <25 ms local tracking."""
        sig = (self.scans_integrated, len(self.grid))
        if (
            self._cache_sig == sig
            and self._cache_occ is not None
            and self._cache_shash is not None
            and self._cache_lgrid is not None
        ):
            return (self._cache_occ, self._cache_shash, self._cache_lgrid)
        occ = self.occupied_points_xy()
        shash = _SpatialHash(occ, cell_m=0.16)
        if occ:
            xs = [p[0] for p in occ]
            ys = [p[1] for p in occ]
            cx = 0.5 * (min(xs) + max(xs))
            cy = 0.5 * (min(ys) + max(ys))
            half_ext = max(0.5 * (max(xs) - min(xs)), 0.5 * (max(ys) - min(ys))) + 1.0
        else:
            cx, cy, half_ext = 0.0, 0.0, 2.0
        lgrid = _LikelihoodGrid(
            occ,
            res_m=0.06,
            sigma_m=0.12,
            half_extent_m=half_ext,
            center_x=cx,
            center_y=cy,
            pad_m=6.5,
        )
        self._cache_sig = sig
        self._cache_occ = occ
        self._cache_shash = shash
        self._cache_lgrid = lgrid
        return (occ, shash, lgrid)

    def match_scan_fast_local(
        self,
        polar_pts: Sequence[Sequence[float]],
        init_x: float,
        init_y: float,
        init_yaw_deg: float,
        search_xy_m: float = LOCAL_TRACK_XY_M,
        search_yaw_deg: float = LOCAL_TRACK_YAW_DEG,
        tight_first: bool = True,
    ) -> Dict[str, Any]:
        """Fast (<25 ms) cached local scan-to-map tracker around (init_x, init_y, init_yaw_deg)."""
        t0 = time.monotonic()
        live_xy = polar_to_xy(polar_pts)
        if len(live_xy) < 20:
            raise ValueError(f"Not enough live points for local tracking ({len(live_xy)}).")

        occ_all, shash, lgrid = self._ensure_local_cache()
        if len(occ_all) < 15:
            return {
                "rx": init_x,
                "ry": init_y,
                "yaw_deg": normalize_deg(init_yaw_deg),
                "confidence": 0.0,
                "rms_m": 0.15,
                "inlier_ratio": 0.0,
                "inlier_ratio_15cm": 0.0,
                "inlier_count": 0,
                "total_points": len(live_xy),
                "angular_sectors": 0,
                "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }

        live_coarse = voxel_downsample(live_xy, voxel_m=0.11, max_pts=40)
        live_fine = voxel_downsample(live_xy, voxel_m=0.05, max_pts=100)

        best: Optional[Dict[str, Any]] = None

        # Tier 0 (5 Hz continuous driving): micro yaw sweep on cached lgrid (<0.5 ms) + direct ICP (~3-6 ms)
        if tight_first:
            best_yaw0 = init_yaw_deg
            best_sc0 = -1.0
            lg_arr = lgrid.grid
            lg_inv = lgrid.inv_res
            lg_cx = lgrid.center_x
            lg_cy = lgrid.center_y
            lg_orig = lgrid.origin
            lg_stride = lgrid.stride
            lg_max = len(lg_arr)
            for dyaw in (-18.0, -12.0, -6.0, 0.0, 6.0, 12.0, 18.0):
                th = math.radians(init_yaw_deg + dyaw)
                ct = math.cos(th)
                st = math.sin(th)
                sc = 0
                for lx, ly in live_coarse:
                    wx = init_x + ct * lx - st * ly
                    wy = init_y + st * lx + ct * ly
                    ix = int(round((wx - lg_cx) * lg_inv)) + lg_orig
                    iy = int(round((wy - lg_cy) * lg_inv)) + lg_orig
                    idx = iy * lg_stride + ix
                    if 0 <= idx < lg_max:
                        sc += lg_arr[idx]
                if sc > best_sc0:
                    best_sc0 = sc
                    best_yaw0 = normalize_deg(init_yaw_deg + dyaw)
            direct = _icp_2d(live_fine, shash, init_x, init_y, best_yaw0, max_iters=12)
            best = direct
            if (
                direct["confidence"] >= 0.55
                and direct["rms_m"] <= 0.045
                and math.hypot(direct["rx"] - init_x, direct["ry"] - init_y) <= 0.25
                and abs(normalize_deg(direct["yaw_deg"] - init_yaw_deg)) <= 24.0
            ):
                direct["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                return direct

        def _local_window(xy_rad: float, xy_step: float, yaw_half: float, yaw_step: int, top_k: int) -> Dict[str, Any]:
            seeds = _coarse_search(
                live_coarse,
                lgrid,
                search_radius_m=xy_rad,
                trans_step_m=xy_step,
                yaw_step_deg=yaw_step,
                top_k=top_k,
                yaw_center_deg=init_yaw_deg,
                yaw_half_window_deg=yaw_half,
            )
            if not seeds:
                seeds = [(0.0, init_x, init_y, init_yaw_deg)]
            best_icp: Optional[Dict[str, Any]] = None
            for _, sx, sy, syaw in seeds[:top_k]:
                r = _icp_2d(live_fine, shash, sx, sy, syaw, max_iters=14)
                if best_icp is None or r["confidence"] > best_icp["confidence"]:
                    best_icp = r
            assert best_icp is not None
            return best_icp

        # Tier 1: tight local window (+/- 0.30 m, +/- 20 deg) when fast-tracking
        if tight_first:
            cand_tight = _local_window(min(0.30, search_xy_m), 0.08, min(20.0, search_yaw_deg), 5, top_k=2)
            if best is None or cand_tight["confidence"] > best["confidence"]:
                best = cand_tight
            if best["confidence"] >= 0.40:
                best["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                return best

        # Tier 2: full local window (+/- 0.90 m, +/- 45 deg)
        cand_full = _local_window(search_xy_m, 0.15, search_yaw_deg, 6, top_k=2)
        if best is None or cand_full["confidence"] > best["confidence"]:
            best = cand_full

        best["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        return best

    def match_scan_drive_local(
        self,
        polar_pts: Sequence[Sequence[float]],
        init_x: float,
        init_y: float,
        init_yaw_deg: float,
        min_conf: float = MIN_CONFIDENCE_TO_DRIVE,
    ) -> Dict[str, Any]:
        """Strict tracking during continuous driving, centered on the predicted pose.

        Tight window first, then at most +/-0.45 m and +/-25 deg. Never searches globally.
        """
        t0 = time.monotonic()
        live_xy = polar_to_xy(polar_pts)
        fallback = {
            "rx": float(init_x),
            "ry": float(init_y),
            "yaw_deg": normalize_deg(init_yaw_deg),
            "confidence": 0.0,
            "rms_m": 0.15,
            "inlier_ratio": 0.0,
            "inlier_ratio_15cm": 0.0,
            "inlier_count": 0,
            "total_points": len(live_xy),
            "angular_sectors": 0,
        }
        occ_all, shash, lgrid = self._ensure_local_cache()
        if len(live_xy) < 20 or len(occ_all) < 15:
            fallback["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
            return fallback

        live_coarse = voxel_downsample(live_xy, voxel_m=0.11, max_pts=40)
        live_fine = voxel_downsample(live_xy, voxel_m=0.05, max_pts=100)
        best: Optional[Dict[str, Any]] = None

        def good(r: Optional[Dict[str, Any]]) -> bool:
            return (
                r is not None
                and r["confidence"] >= min_conf
                and float(r.get("inlier_ratio", 0.0)) >= LOCAL_MIN_INLIER_RATIO
            )

        def consider(r: Dict[str, Any]) -> None:
            nonlocal best
            dx = float(r["rx"]) - init_x
            dy = float(r["ry"]) - init_y
            dyaw = abs(normalize_deg(float(r["yaw_deg"]) - init_yaw_deg))
            if not (math.hypot(dx, dy) <= DRIVE_LOCAL_MAX_XY_M and dyaw <= DRIVE_LOCAL_MAX_YAW_DEG):
                return  # ICP drifted outside the permitted local window
            if best is None or (good(r), r["confidence"]) > (good(best), best["confidence"]):
                best = r

        direct = _icp_2d(live_fine, shash, init_x, init_y, init_yaw_deg, max_iters=12)
        consider(direct)
        direct_locked = (
            good(best)
            and best is direct
            and direct["confidence"] >= 0.55
            and direct["rms_m"] <= 0.045
        )

        if not direct_locked:
            for xy_rad, xy_step, yaw_half in (
                (DRIVE_LOCAL_TIGHT_XY_M, 0.10, DRIVE_LOCAL_TIGHT_YAW_DEG),
                (DRIVE_LOCAL_MAX_XY_M, 0.15, DRIVE_LOCAL_MAX_YAW_DEG),
            ):
                n = int(math.floor(xy_rad / xy_step + 1e-9))
                candidates = [
                    (init_x + i * xy_step, init_y + j * xy_step)
                    for i in range(-n, n + 1)
                    for j in range(-n, n + 1)
                    if math.hypot(i * xy_step, j * xy_step) <= xy_rad + 1e-9
                ]
                seeds = _coarse_search(
                    live_coarse,
                    lgrid,
                    search_radius_m=xy_rad,
                    trans_step_m=xy_step,
                    yaw_step_deg=5,
                    top_k=3,
                    candidate_xy=candidates,
                    yaw_center_deg=init_yaw_deg,
                    yaw_half_window_deg=yaw_half,
                )
                for _, sx, sy, syaw in seeds:
                    consider(_icp_2d(live_fine, shash, sx, sy, syaw, max_iters=14))
                if good(best):
                    break

        if best is None:
            best = fallback
        best["elapsed_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
        return best

    def to_dict(self) -> Dict[str, Any]:
        cells = [[ix, iy, round(lo, 2)] for (ix, iy), lo in self.grid.items() if abs(lo) >= 0.05]
        return {
            "version": FLOOR_MAP_VERSION,
            "res_m": self.res_m,
            "origin_xy_yaw": self.origin_xy_yaw,
            "scans_integrated": self.scans_integrated,
            "created_at": self.created_at,
            "updated_at": self.updated_at,
            "cells": cells,
        }

    def save(self, path: str = DEFAULT_FLOOR_MAP_PATH) -> str:
        p = os.path.expanduser(path)
        _atomic_write_json(p, self.to_dict(), compact=True)
        return p

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "FloorMap":
        fm = cls(res_m=float(raw.get("res_m") or FLOOR_MAP_RES_M))
        fm.origin_xy_yaw = list(raw.get("origin_xy_yaw") or [0.0, 0.0, 0.0])
        fm.scans_integrated = int(raw.get("scans_integrated") or 0)
        fm.created_at = str(raw.get("created_at") or _iso_now())
        fm.updated_at = str(raw.get("updated_at") or fm.created_at)
        for item in raw.get("cells") or []:
            if len(item) >= 3:
                fm.grid[(int(item[0]), int(item[1]))] = float(item[2])
        return fm

    @classmethod
    def load(cls, path: str = DEFAULT_FLOOR_MAP_PATH) -> Optional["FloorMap"]:
        p = os.path.expanduser(path)
        if not os.path.isfile(p):
            return None
        try:
            with open(p, "r", encoding="utf-8") as fh:
                raw = json.load(fh)
            if not isinstance(raw, dict):
                return None
            return cls.from_dict(raw)
        except Exception:
            return None


GLOBAL_GATE_TOP_K = 6
GLOBAL_GATE_MIN_LIKELIHOOD = 0.55
GLOBAL_GATE_AMBIGUITY_MARGIN = 0.05
GLOBAL_GATE_DISTINCT_M = 0.40
GLOBAL_GATE_DISTINCT_YAW_DEG = 25.0
SAVED_POSE_MIN_LIKELIHOOD = 0.55
GLOBAL_GATE_ERROR_DE = (
    "E.T. kann seine Position gerade nicht eindeutig bestimmen (globale Lokalisierung unsicher "
    "oder mehrdeutig). Ich fahre deshalb nicht los. Bitte E.T. 30–50 cm von Wänden wegstellen "
    "und die Lokalisierung erneut ausführen."
)


def evaluate_global_likelihood_gate(
    floor_map: "FloorMap",
    live_pts: Sequence[Sequence[float]],
    candidates: Sequence[Dict[str, Any]],
    chosen: Dict[str, Any],
) -> Dict[str, Any]:
    """HETX-96: score global-search candidates with the likelihood field.

    Refuses when the best likelihood confidence is < 0.55 or a distinct second-best
    candidate is within 0.05 of the best (ambiguous, e.g. 180-deg flipped pose).
    """
    res: Dict[str, Any] = {"global_gate_ok": True}
    try:
        lf = floor_map.likelihood_field()
        xy = subsample_scan_xy(live_pts)
    except Exception as exc:
        res["global_gate_error"] = repr(exc)
        return res
    scored: List[Dict[str, Any]] = []
    for c in candidates:
        try:
            cx, cy, cyaw = float(c["rx"]), float(c["ry"]), float(c["yaw_deg"])
        except Exception:
            continue
        ml, inl, _ = lf.score_and_inliers(xy, cx, cy, math.radians(cyaw))
        scored.append({"x_m": cx, "y_m": cy, "yaw_deg": cyaw, "lf": float(lf.normalized(ml)),
                       "icp_conf": float(c.get("confidence", 0.0))})
    # include the chosen pose itself
    try:
        qx, qy, qyaw = float(chosen["robot_x_m"]), float(chosen["robot_y_m"]), float(chosen["robot_yaw_deg"])
        ml, _, _ = lf.score_and_inliers(xy, qx, qy, math.radians(qyaw))
        scored.append({"x_m": qx, "y_m": qy, "yaw_deg": qyaw, "lf": float(lf.normalized(ml)),
                       "icp_conf": float(chosen.get("confidence", 0.0))})
    except Exception:
        pass
    if not scored:
        return res
    # cluster distinct candidates, keep best lf per cluster
    clusters: List[Dict[str, Any]] = []
    for c in sorted(scored, key=lambda d: -d["lf"]):
        placed = False
        for k in clusters:
            if (math.hypot(c["x_m"] - k["x_m"], c["y_m"] - k["y_m"]) <= GLOBAL_GATE_DISTINCT_M
                    and abs(normalize_deg(c["yaw_deg"] - k["yaw_deg"])) <= GLOBAL_GATE_DISTINCT_YAW_DEG):
                placed = True
                break
        if not placed:
            clusters.append(c)
    best_c = clusters[0]
    second = clusters[1] if len(clusters) > 1 else None
    chosen_lf = float(chosen.get("likelihood_score", best_c["lf"]) or 0.0)
    res["global_gate_best_likelihood"] = round(best_c["lf"], 4)
    res["global_gate_chosen_likelihood"] = round(chosen_lf, 4)
    res["global_gate_candidates"] = [
        {"x_m": round(k["x_m"], 3), "y_m": round(k["y_m"], 3), "yaw_deg": round(k["yaw_deg"], 1),
         "likelihood": round(k["lf"], 4)} for k in clusters[:4]
    ]
    if second is not None:
        res["global_gate_second_likelihood"] = round(second["lf"], 4)
    if chosen_lf < GLOBAL_GATE_MIN_LIKELIHOOD:
        res["global_gate_ok"] = False
        res["global_gate_reason"] = "global_likelihood_below_0.55"
    elif second is not None and (best_c["lf"] - second["lf"]) <= GLOBAL_GATE_AMBIGUITY_MARGIN and \
            not (math.hypot(second["x_m"] - qx, second["y_m"] - qy) <= GLOBAL_GATE_DISTINCT_M and
                 abs(normalize_deg(second["yaw_deg"] - qyaw)) <= GLOBAL_GATE_DISTINCT_YAW_DEG):
        res["global_gate_ok"] = False
        res["global_gate_reason"] = "global_candidates_ambiguous"
    return res


def localize_on_floor_map(
    live_pts: Sequence[Sequence[float]],
    floor_map: FloorMap,
    goal_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    prior_pose: Optional[Tuple[float, float, float]] = None,
    local_search_xy_m: float = LOCAL_TRACK_XY_M,
    local_search_yaw_deg: float = LOCAL_TRACK_YAW_DEG,
    local_min_conf: float = MIN_CONFIDENCE_TO_DRIVE,
    fast_track: bool = False,
    use_saved_pose: bool = False,
    persist_pose: bool = False,
    global_check: bool = True,
    allow_global_fallback: bool = True,
) -> Dict[str, Any]:
    """Global (or local-window prior-assisted) 2D localization of live_pts on a multi-room FloorMap.

    HETX-88: if no prior_pose is given, the last verified pose (~/.et_last_pose.json, < 2 h)
    is used as local-tracking hint first. Global results get the strict single-scan quality
    check here; the live two-scan double-check is applied by localize_against_waypoint().
    """
    t0 = time.monotonic()
    live_xy = polar_to_xy(live_pts)
    if len(live_xy) < 20 and allow_global_fallback:
        raise ValueError(f"Not enough live points for floor-map localization ({len(live_xy)}).")

    occ_all = floor_map.occupied_points_xy()
    if len(occ_all) < 25:
        raise ValueError(f"Floor map has too few occupied cells ({len(occ_all)}).")

    # Fast local-window tracking (+/- 0.9 m, +/- 45 deg, < 25 ms) around prior_pose FIRST.
    # Only fall back to global search if local confidence drops below local_min_conf (0.28).
    best: Optional[Dict[str, Any]] = None
    local_tracked = False
    saved_pose_used = False
    global_candidates: List[Dict[str, Any]] = []
    if prior_pose is None and use_saved_pose:
        _saved = load_last_pose()
        if _saved is not None:
            prior_pose = (float(_saved["x_m"]), float(_saved["y_m"]), float(_saved["yaw_deg"]))
            saved_pose_used = True
    if not allow_global_fallback:
        if prior_pose is None:
            raise ValueError("Local-only localization requires a prior pose.")
        best = floor_map.match_scan_drive_local(
            live_pts,
            prior_pose[0],
            prior_pose[1],
            prior_pose[2],
            min_conf=local_min_conf,
        )
        local_tracked = (
            best["confidence"] >= local_min_conf
            and float(best.get("inlier_ratio", 0.0)) >= LOCAL_MIN_INLIER_RATIO
        )
    elif prior_pose is not None:
        loc_try = floor_map.match_scan_fast_local(
            live_pts,
            prior_pose[0],
            prior_pose[1],
            prior_pose[2],
            search_xy_m=local_search_xy_m,
            search_yaw_deg=local_search_yaw_deg,
            tight_first=True,  # HETX-88: tight local lock first (non-tight drifted ~0.45 m)
        )
        if (
            loc_try["confidence"] >= local_min_conf
            and float(loc_try.get("inlier_ratio", 0.0)) >= LOCAL_MIN_INLIER_RATIO
        ):
            best = loc_try
            local_tracked = True
        else:
            try:
                loc_try2 = floor_map.match_scan_local(
                    live_pts,
                    prior_pose[0],
                    prior_pose[1],
                    prior_pose[2],
                    search_xy_m=local_search_xy_m,
                    search_yaw_deg=local_search_yaw_deg,
                )
                if (
                    loc_try2["confidence"] >= local_min_conf
                    and float(loc_try2.get("inlier_ratio", 0.0)) >= LOCAL_MIN_INLIER_RATIO
                ):
                    best = loc_try2
                    local_tracked = True
            except Exception:
                pass

    if best is None and allow_global_fallback:
        xs = [p[0] for p in occ_all]
        ys = [p[1] for p in occ_all]
        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))
        half_ext = max(0.5 * (max(xs) - min(xs)), 0.5 * (max(ys) - min(ys))) + 1.0

        live_coarse = voxel_downsample(live_xy, voxel_m=0.12, max_pts=48)
        live_medium = voxel_downsample(live_xy, voxel_m=0.07, max_pts=76)
        live_fine = voxel_downsample(live_xy, voxel_m=0.05, max_pts=140)

        free_cands = floor_map.free_points_xy(step_m=0.30)
        if not free_cands:
            free_cands = [(cx, cy)]

        coarse_grid = _LikelihoodGrid(
            occ_all,
            res_m=0.10,
            sigma_m=0.22,
            half_extent_m=half_ext,
            center_x=cx,
            center_y=cy,
            pad_m=6.5,
        )
        coarse_seeds = _coarse_search(
            live_coarse,
            coarse_grid,
            yaw_step_deg=10,
            top_k=6,
            candidate_xy=free_cands,
        )
        if not coarse_seeds:
            coarse_seeds = [(0.0, cx, cy, 0.0)]

        med_grid = _LikelihoodGrid(
            occ_all,
            res_m=0.05,
            sigma_m=0.10,
            half_extent_m=half_ext,
            center_x=cx,
            center_y=cy,
            pad_m=6.5,
        )
        med_seeds = _medium_refine(live_medium, med_grid, coarse_seeds, top_k=GLOBAL_GATE_TOP_K, radius_m=0.25)

        global_candidates: List[Dict[str, Any]] = []
        for _, sx, sy, syaw in med_seeds:
            local_occ = floor_map.occupied_points_near(sx, sy, radius_m=7.0)
            if len(local_occ) < 15:
                continue
            shash = _SpatialHash(local_occ, cell_m=0.16)
            res = _icp_2d(live_fine, shash, sx, sy, syaw, max_iters=20)
            global_candidates.append(res)
            if best is None or res["confidence"] > best["confidence"]:
                best = res

    if best is None:
        raise RuntimeError("Floor-map localization failed to find a valid pose.")

    rx = best["rx"]
    ry = best["ry"]
    yaw_deg = best["yaw_deg"]
    dist_to_goal, bearing_deg, final_turn_deg = compute_goal_deltas(
        rx, ry, yaw_deg, goal_pose[0], goal_pose[1], goal_pose[2]
    )
    elapsed_ms = (time.monotonic() - t0) * 1000.0

    out = {
        "ok": True,
        "source": "floor_map",
        "robot_x_m": round(rx, 4),
        "robot_y_m": round(ry, 4),
        "robot_yaw_deg": round(yaw_deg, 2),
        "dist_to_goal_m": round(dist_to_goal, 4),
        "bearing_to_goal_deg": round(bearing_deg, 2),
        "final_turn_deg": round(final_turn_deg, 2),
        "inlier_ratio": best["inlier_ratio"],
        "inlier_ratio_15cm": best["inlier_ratio_15cm"],
        "inlier_count": best["inlier_count"],
        "total_points": best["total_points"],
        "rms_m": best["rms_m"],
        "angular_sectors": best["angular_sectors"],
        "confidence": best["confidence"],
        "high_confidence": best["confidence"] >= MIN_CONFIDENCE_TO_DRIVE,
        "local_tracked": local_tracked,
        "saved_pose_used": saved_pose_used,
        "elapsed_ms": round(elapsed_ms, 1),
    }
    out.update(wall_clearance_warning(scan_clearance_info(live_pts), best.get("angular_sectors")))
    try:
        _lf = floor_map.likelihood_field()
        _lf_xy = subsample_scan_xy(live_pts)
        _ml, _inl, _ = _lf.score_and_inliers(_lf_xy, rx, ry, math.radians(yaw_deg))
        out["likelihood_score"] = round(_lf.normalized(_ml), 4)
        out["likelihood_inlier_ratio"] = round(_inl, 4)
        out["likelihood_field_build_ms"] = round(_lf.build_ms, 1)
    except Exception:
        pass
    if not allow_global_fallback:
        out["local_only"] = True
        if not local_tracked:
            out["high_confidence"] = False
            return out
    if local_tracked:
        # HETX-96: a stale saved pose (E.T. was lifted / moved) must not count as
        # high confidence when the likelihood field disagrees with the scan.
        if saved_pose_used and out.get("likelihood_score") is not None and \
                float(out["likelihood_score"]) < SAVED_POSE_MIN_LIKELIHOOD:
            out["high_confidence"] = False
            out["local_tracked"] = False
            out["pose_rejected_reason"] = "saved_pose_low_likelihood"
            out["start_gate_error_de"] = GLOBAL_GATE_ERROR_DE
        elif persist_pose:
            save_last_pose(rx, ry, yaw_deg, best["confidence"])
    elif global_check:
        chk = evaluate_global_double_check(out, None)
        out.update(chk)
        if chk["global_double_check_ok"]:
            if persist_pose:
                save_last_pose(rx, ry, yaw_deg, best["confidence"])
        else:
            out["high_confidence"] = False
    if not local_tracked and global_candidates:
        gate = evaluate_global_likelihood_gate(floor_map, live_pts, global_candidates, out)
        out.update(gate)
        if not gate.get("global_gate_ok", True):
            out["high_confidence"] = False
            out["pose_rejected_reason"] = gate.get("global_gate_reason", "global_gate_failed")
            out["start_gate_error_de"] = GLOBAL_GATE_ERROR_DE
    return out


# ---------------------------------------------------------------------------
# A* Path Planner & Doorway Awareness
# ---------------------------------------------------------------------------

def _distance_transform_m(
    floor_map: FloorMap,
    min_x: int,
    max_x: int,
    min_y: int,
    max_y: int,
) -> Tuple[array, int, int]:
    """Fast 2-pass Chamfer Euclidean distance transform (in meters) from occupied cells."""
    w = max_x - min_x + 1
    h = max_y - min_y + 1
    inf = 99.0
    dist = array("f", [inf]) * (w * h)
    res = floor_map.res_m
    diag = res * 1.41421356

    for (ix, iy), lo in floor_map.grid.items():
        if lo >= LOG_ODDS_OCC_THRESH and min_x <= ix <= max_x and min_y <= iy <= max_y:
            dist[(iy - min_y) * w + (ix - min_x)] = 0.0

    # Forward pass
    for y in range(h):
        row = y * w
        prev_row = (y - 1) * w
        for x in range(w):
            idx = row + x
            d = dist[idx]
            if d == 0.0:
                continue
            if x > 0:
                cand = dist[idx - 1] + res
                if cand < d:
                    d = cand
            if y > 0:
                cand = dist[prev_row + x] + res
                if cand < d:
                    d = cand
                if x > 0:
                    cand = dist[prev_row + x - 1] + diag
                    if cand < d:
                        d = cand
                if x + 1 < w:
                    cand = dist[prev_row + x + 1] + diag
                    if cand < d:
                        d = cand
            dist[idx] = d

    # Backward pass
    for y in range(h - 1, -1, -1):
        row = y * w
        next_row = (y + 1) * w
        for x in range(w - 1, -1, -1):
            idx = row + x
            d = dist[idx]
            if d == 0.0:
                continue
            if x + 1 < w:
                cand = dist[idx + 1] + res
                if cand < d:
                    d = cand
            if y + 1 < h:
                cand = dist[next_row + x] + res
                if cand < d:
                    d = cand
                if x > 0:
                    cand = dist[next_row + x - 1] + diag
                    if cand < d:
                        d = cand
                if x + 1 < w:
                    cand = dist[next_row + x + 1] + diag
                    if cand < d:
                        d = cand
            dist[idx] = d

    return dist, w, h


RAW_PATH_CELLS_WORLD: List[Optional[List[Tuple[float, float]]]] = [None]


def _plan_path_astar_once(
    floor_map: FloorMap,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    hard_clearance_m: Optional[float] = None,
    soft_clearance_m: float = WALL_CLEARANCE_SOFT_M,
    narrow_clearance_m: float = NARROW_PASSAGE_CLEARANCE_M,
) -> Dict[str, Any]:
    """
    8-connected A* path planner on FloorMap with:
      - hard wall inflation (0.25 m)
      - soft wall penalty (0.45 m + gentle centering up to 0.65 m) to center E.T. in doorways
      - line-of-sight path simplification
      - narrow-passage / doorway detection (< 0.55 m clearance -> width < 1.1 m)
    """
    t0 = time.monotonic()
    bounds = floor_map.bounds_cells()
    if bounds is None:
        return {"ok": False, "error": "FloorMap is empty."}

    res = floor_map.res_m
    sx_i, sy_i = floor_map.world_to_cell(start_xy[0], start_xy[1])
    gx_i, gy_i = floor_map.world_to_cell(goal_xy[0], goal_xy[1])

    margin = 4
    min_x = min(bounds[0], sx_i, gx_i) - margin
    max_x = max(bounds[1], sx_i, gx_i) + margin
    min_y = min(bounds[2], sy_i, gy_i) - margin
    max_y = max(bounds[3], sy_i, gy_i) + margin

    dt, w, h = _distance_transform_m(floor_map, min_x, max_x, min_y, max_y)
    grid = floor_map.grid

    def _clearance(ix: int, iy: int) -> float:
        if min_x <= ix <= max_x and min_y <= iy <= max_y:
            return dt[(iy - min_y) * w + (ix - min_x)]
        return 0.0

    def _is_traversable(ix: int, iy: int, allow_unknown: bool = False) -> bool:
        if not (min_x <= ix <= max_x and min_y <= iy <= max_y):
            return False
        if dt[(iy - min_y) * w + (ix - min_x)] < hard_clearance_m:
            return False
        lo = grid.get((ix, iy), 0.0)
        if lo >= LOG_ODDS_OCC_THRESH:
            return False
        if not allow_unknown and lo > -0.05:
            return False
        return True

    def _snap_to_clear(ix: int, iy: int) -> Optional[Tuple[int, int]]:
        if _is_traversable(ix, iy, allow_unknown=True):
            return (ix, iy)
        max_r = int(math.ceil(0.45 / res))
        best_c: Optional[Tuple[int, int]] = None
        best_d2 = 1e9
        for r in range(1, max_r + 1):
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    cx, cy = ix + dx, iy + dy
                    if _is_traversable(cx, cy, allow_unknown=True):
                        d2 = dx * dx + dy * dy
                        if d2 < best_d2:
                            best_d2 = d2
                            best_c = (cx, cy)
            if best_c is not None:
                return best_c
        return None

    start_cell = _snap_to_clear(sx_i, sy_i)
    goal_cell = _snap_to_clear(gx_i, gy_i)
    if start_cell is None or goal_cell is None:
        return {
            "ok": False,
            "error": "Start or goal is blocked by obstacles within hard clearance.",
        }

    # 8-connected neighbors: (dx, dy, base_step_m)
    neighbors = (
        (1, 0, res),
        (-1, 0, res),
        (0, 1, res),
        (0, -1, res),
        (1, 1, res * 1.41421356),
        (1, -1, res * 1.41421356),
        (-1, 1, res * 1.41421356),
        (-1, -1, res * 1.41421356),
    )

    def _run_astar(allow_unknown: bool) -> Optional[List[Tuple[int, int]]]:
        g_score: Dict[Tuple[int, int], float] = {start_cell: 0.0}
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        heap: List[Tuple[float, Tuple[int, int]]] = [
            (math.hypot(goal_cell[0] - start_cell[0], goal_cell[1] - start_cell[1]) * res, start_cell)
        ]
        closed = set()
        span_soft = max(0.05, soft_clearance_m - hard_clearance_m)
        center_zone = max(soft_clearance_m + 0.20, 0.65)
        span_center = max(0.10, center_zone - hard_clearance_m)

        while heap:
            _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            if cur == goal_cell:
                path = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path
            closed.add(cur)
            cx, cy = cur
            cg = g_score[cur]

            for dx, dy, step_m in neighbors:
                nx, ny = cx + dx, cy + dy
                nxt = (nx, ny)
                if nxt in closed:
                    continue
                if nxt != goal_cell and not _is_traversable(nx, ny, allow_unknown=allow_unknown):
                    continue
                d_wall = _clearance(nx, ny)
                # Soft wall-clearance & doorway-centering cost (distance transform).
                # HETX-96: strong quadratic penalty below ~0.65 m clearance pulls the
                # path onto the max-clearance centerline of doorways.
                mult = 1.0
                if d_wall < soft_clearance_m:
                    frac = max(0.0, (soft_clearance_m - d_wall) / span_soft)
                    mult += 4.5 * frac * frac
                if d_wall < center_zone:
                    frac2 = max(0.0, (center_zone - d_wall) / span_center)
                    mult += 0.8 * frac2 * frac2
                if d_wall < CLEARANCE_COST_RANGE_M:
                    frac3 = max(0.0, (CLEARANCE_COST_RANGE_M - d_wall) / CLEARANCE_COST_RANGE_M)
                    mult += CLEARANCE_COST_GAIN * frac3 * frac3 * (CLEARANCE_COST_RANGE_M / 0.65)
                if allow_unknown and grid.get(nxt, 0.0) > -0.05:
                    mult += 1.5

                ng = cg + step_m * mult
                if ng < g_score.get(nxt, 1e18):
                    g_score[nxt] = ng
                    came_from[nxt] = cur
                    h_val = math.hypot(goal_cell[0] - nx, goal_cell[1] - ny) * res
                    heapq.heappush(heap, (ng + h_val, nxt))
        return None

    raw_path = _run_astar(allow_unknown=False)
    if raw_path is None:
        raw_path = _run_astar(allow_unknown=True)
    if raw_path is None:
        return {"ok": False, "error": "No collision-free A* path found between start and goal."}
    RAW_PATH_CELLS_WORLD[0] = [floor_map.cell_to_world(c[0], c[1]) for c in raw_path]
    if RAW_PATH_CELLS_WORLD[0]:
        RAW_PATH_CELLS_WORLD[0][0] = (float(start_xy[0]), float(start_xy[1]))
        RAW_PATH_CELLS_WORLD[0][-1] = (float(goal_xy[0]), float(goal_xy[1]))

    # Line-of-sight simplification (preserving doorway centering!)
    def _los_ok(a: Tuple[int, int], b: Tuple[int, int], min_req_clear: float) -> bool:
        for cell in _bresenham_line(a[0], a[1], b[0], b[1]):
            if _clearance(cell[0], cell[1]) < min_req_clear:
                return False
            if grid.get(cell, 0.0) >= LOG_ODDS_OCC_THRESH:
                return False
        return True

    simp_cells: List[Tuple[int, int]] = [raw_path[0]]
    i = 0
    n_raw = len(raw_path)
    while i < n_raw - 1:
        best_j = i + 1
        sub_min_clear = _clearance(raw_path[i][0], raw_path[i][1])
        for j in range(i + 1, n_raw):
            c_j = _clearance(raw_path[j][0], raw_path[j][1])
            if c_j < sub_min_clear:
                sub_min_clear = c_j
            # HETX-96: never let smoothing drop below the clearance the raw A* path had
            # (minus half a cell), so shortcuts cannot cut corners back toward walls.
            req_clear = max(hard_clearance_m, sub_min_clear - 0.026)
            if _los_ok(raw_path[i], raw_path[j], req_clear):
                best_j = j
            else:
                break
        simp_cells.append(raw_path[best_j])
        i = best_j

    # Build world sub-waypoints & tag narrow passages (doorways)
    waypoints_out: List[Dict[str, Any]] = []
    total_len = 0.0
    has_doorway = False
    for idx, cell in enumerate(simp_cells):
        wx, wy = floor_map.cell_to_world(cell[0], cell[1])
        if idx == 0:
            wx, wy = start_xy[0], start_xy[1]
            min_seg_clear = _clearance(cell[0], cell[1])
            narrow = False
        else:
            prev_cell = simp_cells[idx - 1]
            if idx == len(simp_cells) - 1:
                wx, wy = goal_xy[0], goal_xy[1]
            prev_wx = waypoints_out[-1]["x_m"]
            prev_wy = waypoints_out[-1]["y_m"]
            total_len += math.hypot(wx - prev_wx, wy - prev_wy)
            seg_cells = _bresenham_line(prev_cell[0], prev_cell[1], cell[0], cell[1])
            min_seg_clear = min(_clearance(c[0], c[1]) for c in seg_cells)
            narrow = min_seg_clear < narrow_clearance_m
            if narrow:
                has_doorway = True
        waypoints_out.append({
            "x_m": round(wx, 4),
            "y_m": round(wy, 4),
            "narrow_passage": narrow,
            "min_clearance_m": round(min_seg_clear, 3),
        })

    return {
        "ok": True,
        "waypoints": waypoints_out,
        "total_length_m": round(total_len, 3),
        "has_doorway": has_doorway,
        "raw_cells_count": len(raw_path),
        "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
    }


def _clearance_lookup(floor_map: FloorMap) -> Callable[[float, float], float]:
    """Distance-transform clearance (m) to the nearest occupied cell, for world coordinates."""
    b = floor_map.bounds_cells()
    if b is None:
        return lambda x, y: 0.0
    m = 30
    min_x, max_x, min_y, max_y = b[0] - m, b[1] + m, b[2] - m, b[3] + m
    dt, w, h = _distance_transform_m(floor_map, min_x, max_x, min_y, max_y)

    def _c(x: float, y: float) -> float:
        ix, iy = floor_map.world_to_cell(x, y)
        if min_x <= ix <= max_x and min_y <= iy <= max_y:
            return float(dt[(iy - min_y) * w + (ix - min_x)])
        return 0.0

    return _c


def path_min_clearance(
    floor_map: FloorMap,
    waypoints: Sequence[Dict[str, Any]],
    y_range: Optional[Tuple[float, float]] = None,
    step_m: float = 0.01,
    clearance_fn: Optional[Callable[[float, float], float]] = None,
) -> Optional[float]:
    """Minimum obstacle clearance sampled densely along a polyline of waypoints."""
    clr = clearance_fn or _clearance_lookup(floor_map)
    best: Optional[float] = None
    pts = [(float(w["x_m"]), float(w["y_m"])) for w in waypoints]
    for i in range(len(pts) - 1):
        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(L / step_m)))
        for k in range(n + 1):
            t = k / float(n)
            x, y = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            if y_range is not None and not (y_range[0] <= y <= y_range[1]):
                continue
            c = clr(x, y)
            if best is None or c < best:
                best = c
    return best


def _segment_min_clearance(clr: Callable[[float, float], float], a: Tuple[float, float],
                           b: Tuple[float, float], step_m: float = 0.01) -> float:
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(math.ceil(L / step_m)))
    return min(clr(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1))


def _side_obstacle(clr: Callable[[float, float], float], px: float, py: float,
                   nx_: float, ny_: float, reach_m: float = 0.95) -> bool:
    """True if clearance drops to a wall/obstacle within reach_m along the normal."""
    d = 0.05
    while d <= reach_m:
        if clr(px + d * nx_, py + d * ny_) <= 0.12:
            return True
        d += 0.05
    return False


def insert_doorway_center_waypoints(
    floor_map: FloorMap,
    waypoints: List[Dict[str, Any]],
    raw_pts: Sequence[Tuple[float, float]],
    hard_clearance_m: float,
    clearance_fn: Optional[Callable[[float, float], float]] = None,
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    """HETX-96: add passage-center + aligned approach/exit waypoints.

    Passages = contiguous raw-path samples whose clearance is below
    DOORWAY_CENTER_CLEARANCE_M. At the narrowest sample the max-clearance point is
    searched perpendicular to the raw-path tangent (= passage axis). An approach
    waypoint ~0.5 m before and an exit waypoint ~0.5 m after the center, both on the
    passage axis, make E.T. enter straight-on (also helps crossing threshold strips).
    Inserted points are only kept if the connecting segments do not lose clearance.
    """
    clr = clearance_fn or _clearance_lookup(floor_map)
    info: List[Dict[str, Any]] = []
    if len(waypoints) < 2 or len(raw_pts) < 3:
        return waypoints, info

    # cumulative arc length of raw path
    arc = [0.0]
    for i in range(1, len(raw_pts)):
        arc.append(arc[-1] + math.hypot(raw_pts[i][0] - raw_pts[i - 1][0], raw_pts[i][1] - raw_pts[i - 1][1]))
    low = [clr(x, y) < DOORWAY_CENTER_CLEARANCE_M for (x, y) in raw_pts]
    runs: List[Tuple[int, int]] = []
    i = 0
    n = len(raw_pts)
    while i < n:
        if low[i]:
            j = i
            while j + 1 < n and (low[j + 1] or (j + 2 < n and low[j + 2] and arc[j + 2] - arc[j] < 0.25)):
                j += 1
            runs.append((i, j))
            i = j + 1
        else:
            i += 1

    inserts: List[Tuple[float, List[Dict[str, Any]], Dict[str, Any]]] = []
    for (i0, i1) in runs:
        if arc[i1] - arc[i0] < 0.10:
            continue
        # Ignore low clearance right at the start / goal pose (parking spots next to walls).
        inner = [q for q in range(i0, i1 + 1) if arc[q] >= 0.35 and arc[-1] - arc[q] >= 0.35]
        if not inner:
            continue
        k = min(inner, key=lambda q: clr(*raw_pts[q]))
        # Only real passages: a local clearance minimum with obstacles on BOTH sides.
        if clr(*raw_pts[k]) > DOORWAY_PASSAGE_MAX_CLEARANCE_M:
            continue
        px, py = raw_pts[k]
        a = raw_pts[max(0, k - 3)]
        b = raw_pts[min(n - 1, k + 3)]
        tx, ty = b[0] - a[0], b[1] - a[1]
        tl = math.hypot(tx, ty)
        if tl < 1e-6:
            continue
        tx, ty = tx / tl, ty / tl
        nx_, ny_ = -ty, tx  # left normal
        best = (clr(px, py), 0.0)
        off = -0.45
        while off <= 0.45 + 1e-9:
            c = clr(px + off * nx_, py + off * ny_)
            if c > best[0] + 1e-6:
                best = (c, off)
            off += 0.01
        if abs(best[1]) > DOORWAY_MAX_LATERAL_SHIFT_M:
            continue
        if not (_side_obstacle(clr, px, py, nx_, ny_) and _side_obstacle(clr, px, py, -nx_, -ny_)):
            continue
        cx, cy = px + best[1] * nx_, py + best[1] * ny_
        doorway_offset_x = 0.0
        if (
            KITCHEN_DOORWAY_X_OFFSET_M != 0.0
            and 2.90 <= cx <= 3.60
            and 2.80 <= cy <= 4.00
        ):
            cand_x = cx + KITCHEN_DOORWAY_X_OFFSET_M
            if clr(cand_x, cy) >= 0.40:
                cx = cand_x
                doorway_offset_x = KITCHEN_DOORWAY_X_OFFSET_M
        s_c = arc[k]
        rec = {
            "passage_center": [round(cx, 3), round(cy, 3)],
            "raw_point": [round(px, 3), round(py, 3)],
            "center_clearance_m": round(clr(cx, cy), 3),
            "lateral_shift_m": round(best[1] + doorway_offset_x, 3),
            "axis_deg": round(math.degrees(math.atan2(ty, tx)), 1),
        }
        if doorway_offset_x != 0.0:
            rec["kitchen_x_offset_m"] = round(doorway_offset_x, 3)
        pts_new: List[Dict[str, Any]] = []
        s_app = s_c - DOORWAY_APPROACH_M
        s_exit = s_c + DOORWAY_APPROACH_M
        if s_app > 0.15:
            pts_new.append({"x_m": cx - DOORWAY_APPROACH_M * tx, "y_m": cy - DOORWAY_APPROACH_M * ty,
                            "doorway_role": "approach", "_s": s_app})
        pts_new.append({"x_m": cx, "y_m": cy, "doorway_role": "center", "_s": s_c})
        if s_exit < arc[-1] - 0.15:
            pts_new.append({"x_m": cx + DOORWAY_APPROACH_M * tx, "y_m": cy + DOORWAY_APPROACH_M * ty,
                            "doorway_role": "exit", "_s": s_exit})
        inserts.append((s_c, pts_new, rec))

    if not inserts:
        return waypoints, info

    # arc position of each simplified waypoint (nearest raw sample)
    def _s_of(wx: float, wy: float) -> float:
        q = min(range(n), key=lambda i: (raw_pts[i][0] - wx) ** 2 + (raw_pts[i][1] - wy) ** 2)
        return arc[q]

    out: List[Dict[str, Any]] = [dict(waypoints[0])]
    pending = []
    for (_sc, pts_new, rec) in inserts:
        for pnt in pts_new:
            pending.append((pnt, rec))
    pending.sort(key=lambda pr: pr[0]["_s"])
    wp_s = [_s_of(float(w["x_m"]), float(w["y_m"])) for w in waypoints]
    idx_pending = 0
    for wi in range(1, len(waypoints)):
        while idx_pending < len(pending) and pending[idx_pending][0]["_s"] < wp_s[wi] - 0.05:
            pnt, rec = pending[idx_pending]
            idx_pending += 1
            prev = out[-1]
            nxt = waypoints[wi]
            # skip if too close to neighbours
            if math.hypot(pnt["x_m"] - prev["x_m"], pnt["y_m"] - prev["y_m"]) < 0.12:
                continue
            if math.hypot(pnt["x_m"] - nxt["x_m"], pnt["y_m"] - nxt["y_m"]) < 0.12:
                continue
            base_clear = _segment_min_clearance(clr, (prev["x_m"], prev["y_m"]), (nxt["x_m"], nxt["y_m"]))
            c1 = _segment_min_clearance(clr, (prev["x_m"], prev["y_m"]), (pnt["x_m"], pnt["y_m"]))
            c2 = _segment_min_clearance(clr, (pnt["x_m"], pnt["y_m"]), (nxt["x_m"], nxt["y_m"]))
            tol_drop = 0.08 if rec.get("kitchen_x_offset_m") else 0.03
            if min(c1, c2) < max(hard_clearance_m * 0.8, min(base_clear, 9.0) - tol_drop):
                rec.setdefault("skipped", []).append(pnt["doorway_role"])
                continue
            out.append({
                "x_m": round(pnt["x_m"], 4),
                "y_m": round(pnt["y_m"], 4),
                "narrow_passage": True,
                "doorway_role": pnt["doorway_role"],
                "min_clearance_m": round(c1, 3),
            })
        out.append(dict(waypoints[wi]))
    # Align existing waypoints that play the role of an approach/exit point (skipped
    # because they were too close) with the passage axis, if clearance does not suffer.
    for (s_c, pts_new, rec) in inserts:
        for pnt in pts_new:
            if pnt["doorway_role"] == "center":
                continue
            for wi in range(1, len(out) - 1):
                w = out[wi]
                if w.get("doorway_role"):
                    continue
                d = math.hypot(w["x_m"] - pnt["x_m"], w["y_m"] - pnt["y_m"])
                if d > 0.22 or d < 0.02:
                    continue
                prv, nxt = out[wi - 1], out[wi + 1]
                before = min(_segment_min_clearance(clr, (prv["x_m"], prv["y_m"]), (w["x_m"], w["y_m"])),
                             _segment_min_clearance(clr, (w["x_m"], w["y_m"]), (nxt["x_m"], nxt["y_m"])))
                after = min(_segment_min_clearance(clr, (prv["x_m"], prv["y_m"]), (pnt["x_m"], pnt["y_m"])),
                            _segment_min_clearance(clr, (pnt["x_m"], pnt["y_m"]), (nxt["x_m"], nxt["y_m"])))
                align_drop = 0.08 if rec.get("kitchen_x_offset_m") else 0.01
                if after >= before - align_drop and after >= hard_clearance_m * 0.8:
                    w["x_m"], w["y_m"] = round(pnt["x_m"], 4), round(pnt["y_m"], 4)
                    w["doorway_role"] = pnt["doorway_role"]
                    w["narrow_passage"] = True
                    rec.setdefault("aligned", []).append(pnt["doorway_role"])
                break
    dedup: List[Dict[str, Any]] = []
    for w in out:
        if dedup and math.hypot(w["x_m"] - dedup[-1]["x_m"], w["y_m"] - dedup[-1]["y_m"]) < 0.03:
            if w.get("doorway_role") and not dedup[-1].get("doorway_role"):
                dedup[-1]["doorway_role"] = w["doorway_role"]
            continue
        dedup.append(w)
    out = dedup
    for (_sc, _pts, rec) in inserts:
        info.append(rec)
    return out, info


def _polyline_length(waypoints: Sequence[Dict[str, Any]]) -> float:
    tot = 0.0
    for i in range(1, len(waypoints)):
        tot += math.hypot(float(waypoints[i]["x_m"]) - float(waypoints[i - 1]["x_m"]),
                          float(waypoints[i]["y_m"]) - float(waypoints[i - 1]["y_m"]))
    return tot


def _load_masked_near_sectors() -> List[Tuple[float, float, float]]:
    try:
        with open(os.path.expanduser("~/.et_lidar_config.json"), "r", encoding="utf-8") as fh:
            raw = json.load(fh)
        out = []
        for sec in raw.get("masked_near_sectors") or []:
            out.append((float(sec[0]), float(sec[1]), float(sec[2])))
        return out
    except Exception:
        return []


_MASKED_NEAR_CACHE: Dict[str, Any] = {"v": None}


def is_lidar_self_hit(ang_deg: float, dist_m: float) -> bool:
    """True for persistent self reflections close to the LiDAR (robot body / posts).

    Uses the configured masked_near_sectors plus LIDAR_SELF_HIT_SECTORS, which covers the
    right-side reflection at about -89 deg / 0.19 m that leaked past the -95..-90 mask and
    showed up as corridor front_x_m ~= 0.006 and as a 'dynamic obstacle' moving with E.T.
    """
    if _MASKED_NEAR_CACHE["v"] is None:
        _MASKED_NEAR_CACHE["v"] = _load_masked_near_sectors()
    for s0, s1, mx in list(_MASKED_NEAR_CACHE["v"]) + list(LIDAR_SELF_HIT_SECTORS):
        if dist_m <= mx and _angle_in_sector(ang_deg, s0, s1):
            return True
    return False


class DynamicObstacleLayer:
    """Temporary decaying obstacle layer on top of a static FloorMap for agile replanning.

    Stores occupied grid cells with expiry timestamps (default ~90 s). Fed by novel LiDAR
    points (not in the static map) and projected head-camera floor obstacles. Rays passing
    through free space clear expired/moved dynamic obstacles.
    """

    def __init__(self, floor_map: FloorMap, ttl_s: float = DYNAMIC_OBS_TTL_S) -> None:
        self.floor_map = floor_map
        self.res_m = float(floor_map.res_m)
        self.ttl_s = float(ttl_s)
        self.cells: Dict[Tuple[int, int], float] = {}  # (gx, gy) -> expiry_ts
        self.obstacles_log: List[Dict[str, Any]] = []
        # Obstacle clusters: dicts with x, y, pts [(x, y)...], counted_at (rx, ry) or None
        self.clusters: List[Dict[str, Any]] = []
        # Precompute static occupied cells (inflated by 3 cells = 15 cm) to ignore static walls
        self._static_occ: set = set()
        for (gx, gy), val in floor_map.grid.items():
            if val >= LOG_ODDS_OCC_THRESH:
                for dx in range(-3, 4):
                    for dy in range(-3, 4):
                        self._static_occ.add((gx + dx, gy + dy))

    def _w2g(self, wx: float, wy: float) -> Tuple[int, int]:
        return (int(math.floor(wx / self.res_m)), int(math.floor(wy / self.res_m)))

    def _g2w(self, gx: int, gy: int) -> Tuple[float, float]:
        return ((gx + 0.5) * self.res_m, (gy + 0.5) * self.res_m)

    def clear(self) -> None:
        self.cells.clear()
        self.obstacles_log.clear()

    def prune(self, now: float) -> None:
        expired = [k for k, exp in self.cells.items() if exp <= now]
        for k in expired:
            del self.cells[k]

    def add_obstacle_world(
        self,
        wx: float,
        wy: float,
        radius_m: float,
        now: float,
        ttl_s: Optional[float] = None,
        source: str = "dynamic",
        record: bool = True,
    ) -> int:
        self.prune(now)
        exp = now + float(self.ttl_s if ttl_s is None else ttl_s)
        r_cells = max(1, int(math.ceil(radius_m / self.res_m)))
        cgx, cgy = self._w2g(wx, wy)
        r2 = (radius_m / self.res_m) ** 2 + 0.25
        added = 0
        for dx in range(-r_cells, r_cells + 1):
            for dy in range(-r_cells, r_cells + 1):
                if dx * dx + dy * dy <= r2:
                    key = (cgx + dx, cgy + dy)
                    prev = self.cells.get(key, 0.0)
                    if exp > prev:
                        self.cells[key] = exp
                        added += 1
        if record:
            self.obstacles_log.append({
                "x_m": round(float(wx), 3),
                "y_m": round(float(wy), 3),
                "radius_m": round(float(radius_m), 3),
                "source": source,
                "t": round(float(now), 2),
            })
            if len(self.obstacles_log) > 64:
                self.obstacles_log = self.obstacles_log[-64:]
        return added

    def update_from_lidar(
        self,
        polar_pts: Sequence[Sequence[float]],
        rx: float,
        ry: float,
        ryaw_deg: float,
        now: float,
        max_range_m: float = 2.4,
        ignore_near_xy: Optional[Tuple[float, float]] = None,
        ignore_radius_m: float = 0.22,
    ) -> int:
        """Ingest novel LiDAR obstacle points and clear cells traversed by free rays."""
        self.prune(now)
        if not polar_pts:
            return 0
        ryaw = math.radians(ryaw_deg)
        c_yaw, s_yaw = math.cos(ryaw), math.sin(ryaw)
        rgx, rgy = self._w2g(rx, ry)
        novel_pts: List[Tuple[float, float]] = []
        free_clear_cells: set = set()
        for p in polar_pts:
            try:
                ang = math.radians(float(p[0]))
                d = float(p[1])
            except Exception:
                continue
            if not (math.isfinite(ang) and math.isfinite(d)) or d < MIN_RANGE_M:
                continue
            # Ray clearing up to just short of the hit
            clear_d = min(d - 0.18, max_range_m)
            if clear_d > 0.25 and self.cells:
                ex = rx + clear_d * (c_yaw * math.cos(ang) - s_yaw * math.sin(ang))
                ey = ry + clear_d * (s_yaw * math.cos(ang) + c_yaw * math.sin(ang))
                egx, egy = self._w2g(ex, ey)
                for cell in _bresenham_line(rgx, rgy, egx, egy)[:-1]:
                    if cell in self.cells:
                        free_clear_cells.add(cell)
            if d > max_range_m:
                continue
            if is_lidar_self_hit(math.degrees(ang), d):
                continue
            lx = d * math.cos(ang)
            ly = d * math.sin(ang)
            wx = rx + c_yaw * lx - s_yaw * ly
            wy = ry + s_yaw * lx + c_yaw * ly
            if ignore_near_xy is not None:
                if math.hypot(wx - ignore_near_xy[0], wy - ignore_near_xy[1]) <= ignore_radius_m:
                    continue
            gx, gy = self._w2g(wx, wy)
            if (gx, gy) in self._static_occ:
                continue
            novel_pts.append((wx, wy))
        for cell in free_clear_cells:
            self.cells.pop(cell, None)
        added = 0
        for wx, wy in novel_pts:
            added += self.add_obstacle_world(wx, wy, radius_m=0.08, now=now, source="lidar", record=False)
        if novel_pts:
            # Record centroid of the nearest novel cluster
            nearest = min(novel_pts, key=lambda pt: (pt[0] - rx) ** 2 + (pt[1] - ry) ** 2)
            self.obstacles_log.append({
                "x_m": round(nearest[0], 3),
                "y_m": round(nearest[1], 3),
                "radius_m": 0.15,
                "points": len(novel_pts),
                "source": "lidar",
                "t": round(float(now), 2),
            })
            if len(self.obstacles_log) > 64:
                self.obstacles_log = self.obstacles_log[-64:]
        return added

    def add_camera_obstacle(
        self,
        rx: float,
        ry: float,
        ryaw_deg: float,
        distance_m: float,
        side: str,
        now: float,
        center_x: Optional[float] = None,
        radius_m: float = 0.30,
    ) -> Tuple[float, float]:
        """Project a head-camera floor obstacle to map coordinates with generous inflation."""
        if center_x is not None and math.isfinite(float(center_x)):
            bearing_deg = (0.5 - float(center_x)) * 52.0
        else:
            bearing_deg = 15.0 if side == "left" else (-15.0 if side == "right" else 0.0)
        d = max(0.25, min(2.0, float(distance_m)))
        ang = math.radians(ryaw_deg + bearing_deg)
        wx = rx + d * math.cos(ang)
        wy = ry + d * math.sin(ang)
        self.add_obstacle_world(wx, wy, radius_m=radius_m, now=now, source="camera", record=True)
        return (round(wx, 3), round(wy, 3))

    def add_depth_obstacle(
        self,
        rx: float,
        ry: float,
        ryaw_deg: float,
        distance_m: float,
        lateral_m: Optional[float],
        now: float,
        radius_m: float = 0.22,
    ) -> Tuple[float, float]:
        """Insert a depth-corridor obstacle using its robot-frame lateral offset.

        distance_m is measured from the front edge of the base, lateral_m is +left.
        """
        front = 0.321
        try:
            import et_depth_corridor
            front = float(et_depth_corridor.settings().get("front_offset_m", front))
        except Exception:
            pass
        fwd = max(0.05, float(distance_m)) + front
        lat = 0.0 if lateral_m is None else float(lateral_m)
        yaw = math.radians(ryaw_deg)
        wx = rx + fwd * math.cos(yaw) - lat * math.sin(yaw)
        wy = ry + fwd * math.sin(yaw) + lat * math.cos(yaw)
        self.add_obstacle_world(wx, wy, radius_m=radius_m, now=now, source="depth", record=True)
        return (round(wx, 3), round(wy, 3))

    def cluster_for(self, ox: float, oy: float, merge_m: float = DYNAMIC_OBS_CLUSTER_MERGE_M) -> Dict[str, Any]:
        """Return the cluster containing (ox, oy), merging detections within merge_m of any member."""
        best = None
        best_d = None
        for cl in self.clusters:
            d = min(math.hypot(ox - px, oy - py) for px, py in cl["pts"])
            d = min(d, math.hypot(ox - cl["x"], oy - cl["y"]))
            if d <= merge_m and (best_d is None or d < best_d):
                best, best_d = cl, d
        if best is None:
            best = {"x": float(ox), "y": float(oy), "pts": [(float(ox), float(oy))], "counted_at": None}
            self.clusters.append(best)
            return best
        best["pts"].append((float(ox), float(oy)))
        if len(best["pts"]) > 40:
            best["pts"] = best["pts"][-40:]
        best["x"] = sum(p[0] for p in best["pts"]) / len(best["pts"])
        best["y"] = sum(p[1] for p in best["pts"]) / len(best["pts"])
        return best

    def make_planning_map(self, now: float) -> FloorMap:
        """Return a lightweight FloorMap overlay containing static + active dynamic cells."""
        self.prune(now)
        if not self.cells:
            return self.floor_map
        fm = FloorMap(res_m=self.res_m)
        fm.grid = dict(self.floor_map.grid)
        occ_val = max(LOG_ODDS_OCC_THRESH + 1.5, 2.5)
        for key in self.cells:
            fm.grid[key] = occ_val
        fm._occ_cache = None
        fm._free_cache = None
        fm._lf_cache = None
        return fm

    def path_blocked(
        self,
        sub_waypoints: Sequence[Dict[str, Any]],
        sub_idx: int,
        rx: float,
        ry: float,
        now: float,
        lookahead_m: float = 1.10,
        clearance_m: float = 0.28,
    ) -> Optional[Tuple[float, float]]:
        """Return (ox, oy) if any active dynamic obstacle blocks the upcoming path."""
        self.prune(now)
        if not self.cells or not sub_waypoints or sub_idx >= len(sub_waypoints):
            return None
        r_cells = max(1, int(math.ceil(clearance_m / self.res_m)))
        pts: List[Tuple[float, float]] = [(rx, ry)]
        for i in range(sub_idx, len(sub_waypoints)):
            pts.append((float(sub_waypoints[i]["x_m"]), float(sub_waypoints[i]["y_m"])))
        traveled = 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            seg_len = math.hypot(bx - ax, by - ay)
            if seg_len < 1e-4:
                continue
            steps = max(1, int(math.ceil(seg_len / 0.10)))
            for s in range(1, steps + 1):
                frac = s / float(steps)
                d_step = seg_len * frac
                if traveled + d_step > lookahead_m:
                    break
                px = ax + (bx - ax) * frac
                py = ay + (by - ay) * frac
                gx, gy = self._w2g(px, py)
                for dx in range(-r_cells, r_cells + 1):
                    for dy in range(-r_cells, r_cells + 1):
                        if (gx + dx, gy + dy) in self.cells:
                            ox, oy = self._g2w(gx + dx, gy + dy)
                            if math.hypot(ox - px, oy - py) <= clearance_m:
                                return (round(ox, 3), round(oy, 3))
            traveled += seg_len
            if traveled >= lookahead_m:
                break
        return None


def compute_home_departure_waypoint(
    floor_map: FloorMap,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    clr: Optional[Callable[[float, float], float]] = None,
    exit_dist_m: float = HOME_DEPARTURE_EXIT_M,
) -> Optional[Tuple[float, float]]:
    """When starting at/near home (0, 0), pick a straight-out max-clearance departure
    point (~0.55 m into open space) so E.T. clears the Kallax shelf corner before turning."""
    if math.hypot(start_xy[0], start_xy[1]) > HOME_DEPARTURE_RADIUS_M:
        return None
    if math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]) <= exit_dist_m + 0.15:
        return None
    if clr is None:
        clr = _clearance_lookup(floor_map)
    goal_ang = math.atan2(goal_xy[1] - start_xy[1], goal_xy[0] - start_xy[0])
    sample_rs = (0.15, 0.25, 0.35, 0.45, exit_dist_m)
    straight_min = min(
        clr(start_xy[0] + r * math.cos(goal_ang), start_xy[1] + r * math.sin(goal_ang))
        for r in sample_rs
    )
    best_score = -1.0
    best_xy: Optional[Tuple[float, float]] = None
    best_min_c = 0.0
    for deg in range(-60, 75, 5):
        rad = math.radians(deg)
        min_c = min(
            clr(start_xy[0] + r * math.cos(rad), start_xy[1] + r * math.sin(rad))
            for r in sample_rs
        )
        ex = start_xy[0] + exit_dist_m * math.cos(rad)
        ey = start_xy[1] + exit_dist_m * math.sin(rad)
        end_c = clr(ex, ey)
        if min_c < 0.45 or end_c < 0.60:
            continue
        score = 1.5 * min_c + 1.0 * end_c - 0.002 * abs(deg)
        if score > best_score:
            best_score = score
            best_xy = (round(ex, 4), round(ey, 4))
            best_min_c = min_c
    if best_xy is None:
        return None
    # Only insert if the straight path toward the goal is noticeably tighter than the safe exit
    if straight_min >= 0.62 and straight_min >= best_min_c - 0.06:
        return None
    return best_xy


def plan_path_astar(
    floor_map: FloorMap,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    hard_clearance_m: Optional[float] = None,
    soft_clearance_m: float = WALL_CLEARANCE_SOFT_M,
    narrow_clearance_m: float = NARROW_PASSAGE_CLEARANCE_M,
    doorway_waypoints: bool = True,
    home_departure: bool = True,
) -> Dict[str, Any]:
    """A* with ~0.42 m wall inflation (fallback 0.36/0.30/0.25 m if no path), distance-
    transform centering cost, corner-safe smoothing, safe home departure, and doorway
    center/approach waypoints."""
    clr = _clearance_lookup(floor_map)
    dep_xy: Optional[Tuple[float, float]] = None
    plan_start = start_xy
    if home_departure:
        dep_xy = compute_home_departure_waypoint(floor_map, start_xy, goal_xy, clr=clr)
        if dep_xy is not None:
            plan_start = dep_xy
    if hard_clearance_m is not None:
        attempts = [float(hard_clearance_m)]
    else:
        attempts = list(WALL_CLEARANCE_FALLBACKS_M)
    plan: Dict[str, Any] = {"ok": False, "error": "no attempt"}
    used = attempts[0]
    tried: List[float] = []
    for hc in attempts:
        tried.append(hc)
        plan = _plan_path_astar_once(floor_map, plan_start, goal_xy, hard_clearance_m=hc,
                                     soft_clearance_m=max(soft_clearance_m, hc + 0.05),
                                     narrow_clearance_m=narrow_clearance_m)
        used = hc
        if plan.get("ok"):
            break
        if "empty" in str(plan.get("error", "")):
            break
    # Fallback without home_departure if departure point somehow blocked A*
    if not plan.get("ok") and dep_xy is not None:
        dep_xy = None
        plan_start = start_xy
        tried = []
        for hc in attempts:
            tried.append(hc)
            plan = _plan_path_astar_once(floor_map, start_xy, goal_xy, hard_clearance_m=hc,
                                         soft_clearance_m=max(soft_clearance_m, hc + 0.05),
                                         narrow_clearance_m=narrow_clearance_m)
            used = hc
            if plan.get("ok"):
                break
            if "empty" in str(plan.get("error", "")):
                break
    plan["hard_clearance_used_m"] = used
    plan["hard_clearance_attempts_m"] = tried
    if not plan.get("ok"):
        return plan
    raw_pts = list(RAW_PATH_CELLS_WORLD[0] or [])
    if doorway_waypoints:
        wps, dinfo = insert_doorway_center_waypoints(floor_map, list(plan["waypoints"]), raw_pts, used, clr)
        plan["waypoints"] = wps
        plan["doorway_centers"] = dinfo
        if any(w.get("narrow_passage") for w in wps):
            plan["has_doorway"] = True
    if dep_xy is not None and plan.get("waypoints"):
        plan["waypoints"][0]["home_departure"] = True
        plan["waypoints"].insert(0, {
            "x_m": round(float(start_xy[0]), 4),
            "y_m": round(float(start_xy[1]), 4),
            "narrow_passage": False,
            "min_clearance_m": round(clr(start_xy[0], start_xy[1]), 3),
        })
        plan["home_departure_xy"] = [dep_xy[0], dep_xy[1]]
    plan["total_length_m"] = round(_polyline_length(plan["waypoints"]), 3)
    mc = path_min_clearance(floor_map, plan["waypoints"], clearance_fn=clr)
    plan["min_clearance_m"] = round(mc, 3) if mc is not None else None
    return plan


# ---------------------------------------------------------------------------
# Pure-Stdlib 2D Floor Map PNG Renderer (zlib + struct, zero Pillow/numpy)
# ---------------------------------------------------------------------------

_FONT_5X7: Dict[str, Tuple[str, ...]] = {
    "A": ("01110", "10001", "10001", "11111", "10001", "10001", "10001"),
    "B": ("11110", "10001", "10001", "11110", "10001", "10001", "11110"),
    "C": ("01110", "10001", "10000", "10000", "10000", "10001", "01110"),
    "D": ("11100", "10010", "10001", "10001", "10001", "10010", "11100"),
    "E": ("11111", "10000", "10000", "11110", "10000", "10000", "11111"),
    "F": ("11111", "10000", "10000", "11110", "10000", "10000", "10000"),
    "G": ("01110", "10001", "10000", "10111", "10001", "10001", "01110"),
    "H": ("10001", "10001", "10001", "11111", "10001", "10001", "10001"),
    "I": ("01110", "00100", "00100", "00100", "00100", "00100", "01110"),
    "J": ("00111", "00010", "00010", "00010", "10010", "10010", "01100"),
    "K": ("10001", "10010", "10100", "11000", "10100", "10010", "10001"),
    "L": ("10000", "10000", "10000", "10000", "10000", "10000", "11111"),
    "M": ("10001", "11011", "10101", "10101", "10001", "10001", "10001"),
    "N": ("10001", "11001", "10101", "10011", "10001", "10001", "10001"),
    "O": ("01110", "10001", "10001", "10001", "10001", "10001", "01110"),
    "P": ("11110", "10001", "10001", "11110", "10000", "10000", "10000"),
    "Q": ("01110", "10001", "10001", "10001", "10101", "10010", "01101"),
    "R": ("11110", "10001", "10001", "11110", "10100", "10010", "10001"),
    "S": ("01111", "10000", "10000", "01110", "00001", "00001", "11110"),
    "T": ("11111", "00100", "00100", "00100", "00100", "00100", "00100"),
    "U": ("10001", "10001", "10001", "10001", "10001", "10001", "01110"),
    "V": ("10001", "10001", "10001", "10001", "10001", "01010", "00100"),
    "W": ("10001", "10001", "10001", "10101", "10101", "11011", "10001"),
    "X": ("10001", "10001", "01010", "00100", "01010", "10001", "10001"),
    "Y": ("10001", "10001", "01010", "00100", "00100", "00100", "00100"),
    "Z": ("11111", "00001", "00010", "00100", "01000", "10000", "11111"),
    "0": ("01110", "10011", "10101", "10101", "11001", "10001", "01110"),
    "1": ("00100", "01100", "00100", "00100", "00100", "00100", "01110"),
    "2": ("01110", "10001", "00001", "00110", "01000", "10000", "11111"),
    "3": ("11110", "00001", "00001", "01110", "00001", "00001", "11110"),
    "4": ("00010", "00110", "01010", "10010", "11111", "00010", "00010"),
    "5": ("11111", "10000", "11110", "00001", "00001", "10001", "01110"),
    "6": ("01110", "10000", "11110", "10001", "10001", "10001", "01110"),
    "7": ("11111", "00001", "00010", "00100", "01000", "01000", "01000"),
    "8": ("01110", "10001", "10001", "01110", "10001", "10001", "01110"),
    "9": ("01110", "10001", "10001", "01111", "00001", "00001", "01110"),
    "_": ("00000", "00000", "00000", "00000", "00000", "00000", "11111"),
    "-": ("00000", "00000", "00000", "11111", "00000", "00000", "00000"),
    ".": ("00000", "00000", "00000", "00000", "00000", "01100", "01100"),
    " ": ("00000", "00000", "00000", "00000", "00000", "00000", "00000"),
}


def _encode_png_rgb(width: int, height: int, rgb: bytearray) -> bytes:
    """Encode an RGB bytearray (width * height * 3) as a standard PNG file."""
    def _chunk(ctype: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(ctype + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + ctype + data + struct.pack(">I", crc)

    raw_rows = bytearray()
    row_bytes = width * 3
    for y in range(height):
        raw_rows.append(0)  # filter type 0 (None)
        start = y * row_bytes
        raw_rows.extend(rgb[start : start + row_bytes])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=6)
    return (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", ihdr)
        + _chunk(b"IDAT", idat)
        + _chunk(b"IEND", b"")
    )


def render_floor_map_png(
    floor_map: FloorMap,
    out_path: str = DEFAULT_FLOOR_MAP_PNG_PATH,
    waypoints: Optional[Dict[str, Any]] = None,
    robot_pose: Optional[Tuple[float, float, float]] = None,
    path_waypoints: Optional[Sequence[Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """Render FloorMap + waypoints + robot pose + optional A* path to a crisp PNG using pure stdlib."""
    bounds = floor_map.bounds_cells()
    if bounds is None:
        raise ValueError("Cannot render empty FloorMap.")

    pad_cells = 10
    min_x, max_x, min_y, max_y = bounds
    min_x -= pad_cells
    max_x += pad_cells
    min_y -= pad_cells
    max_y += pad_cells

    grid_w = max_x - min_x + 1
    grid_h = max_y - min_y + 1
    max_dim = max(grid_w, grid_h)
    scale = 4 if max_dim <= 180 else (3 if max_dim <= 280 else 2)
    img_w = grid_w * scale
    img_h = grid_h * scale

    bg_col = (24, 30, 42)
    free_col = (238, 242, 247)
    gridline_col = (220, 226, 235)
    wall_col = (30, 41, 68)

    rgb = bytearray(bg_col * (img_w * img_h))

    def _set_px(px: int, py: int, col: Tuple[int, int, int]) -> None:
        if 0 <= px < img_w and 0 <= py < img_h:
            idx = (py * img_w + px) * 3
            rgb[idx] = col[0]
            rgb[idx + 1] = col[1]
            rgb[idx + 2] = col[2]

    def _fill_rect(x0: int, y0: int, w: int, h: int, col: Tuple[int, int, int]) -> None:
        x1 = min(img_w, x0 + w)
        y1 = min(img_h, y0 + h)
        x0c = max(0, x0)
        y0c = max(0, y0)
        c0, c1, c2 = col
        for py in range(y0c, y1):
            base = (py * img_w + x0c) * 3
            for _ in range(x0c, x1):
                rgb[base] = c0
                rgb[base + 1] = c1
                rgb[base + 2] = c2
                base += 3

    def _draw_circle(cx: int, cy: int, rad: int, col: Tuple[int, int, int]) -> None:
        r2 = rad * rad
        for dy in range(-rad, rad + 1):
            for dx in range(-rad, rad + 1):
                if dx * dx + dy * dy <= r2:
                    _set_px(cx + dx, cy + dy, col)

    def _draw_line(x0: int, y0: int, x1: int, y1: int, col: Tuple[int, int, int], thickness: int = 1) -> None:
        for px, py in _bresenham_line(x0, y0, x1, y1):
            if thickness <= 1:
                _set_px(px, py, col)
            else:
                _draw_circle(px, py, thickness // 2, col)

    def _draw_text(x0: int, y0: int, text: str, col: Tuple[int, int, int], bg: Tuple[int, int, int], pscale: int = 2) -> None:
        label = normalize_waypoint_name(text).upper()[:14]
        if not label:
            return
        tw = len(label) * 6 * pscale + 4
        th = 7 * pscale + 4
        bx = max(2, min(img_w - tw - 2, x0))
        by = max(2, min(img_h - th - 2, y0))
        _fill_rect(bx, by, tw, th, bg)
        cx = bx + 2
        for ch in label:
            glyph = _FONT_5X7.get(ch, _FONT_5X7[" "])
            for gy, row_str in enumerate(glyph):
                for gx, bit in enumerate(row_str):
                    if bit == "1":
                        _fill_rect(cx + gx * pscale, by + 2 + gy * pscale, pscale, pscale, col)
            cx += 6 * pscale

    def _world_to_px(wx: float, wy: float) -> Tuple[int, int]:
        ix = int(math.floor(wx * floor_map.inv_res))
        iy = int(math.floor(wy * floor_map.inv_res))
        px = (ix - min_x) * scale + scale // 2
        py = (max_y - iy) * scale + scale // 2
        return (px, py)

    # Draw occupancy cells (1 m grid lines on free space)
    cells_per_m = max(1, int(round(1.0 / floor_map.res_m)))
    for (ix, iy), lo in floor_map.grid.items():
        if not (min_x <= ix <= max_x and min_y <= iy <= max_y):
            continue
        if lo >= LOG_ODDS_OCC_THRESH:
            col = wall_col
        elif lo <= LOG_ODDS_FREE_THRESH:
            col = gridline_col if (ix % cells_per_m == 0 or iy % cells_per_m == 0) else free_col
        else:
            continue
        px0 = (ix - min_x) * scale
        py0 = (max_y - iy) * scale
        _fill_rect(px0, py0, scale, scale, col)

    # Draw A* path if provided
    if path_waypoints and len(path_waypoints) >= 2:
        path_col = (245, 158, 11)
        for k in range(len(path_waypoints) - 1):
            p0 = _world_to_px(float(path_waypoints[k]["x_m"]), float(path_waypoints[k]["y_m"]))
            p1 = _world_to_px(float(path_waypoints[k + 1]["x_m"]), float(path_waypoints[k + 1]["y_m"]))
            _draw_line(p0[0], p0[1], p1[0], p1[1], path_col, thickness=max(2, scale))

    # Draw saved waypoints / rooms
    if waypoints:
        for wp_name, wp in waypoints.items():
            pose = wp.get("pose") or {}
            wx = float(pose.get("x_m", 0.0))
            wy = float(pose.get("y_m", 0.0))
            px, py = _world_to_px(wx, wy)
            is_home = wp_name.lower() == "home"
            pin_col = (34, 197, 94) if is_home else (249, 115, 22)
            _draw_circle(px, py, max(4, scale + 2), (255, 255, 255))
            _draw_circle(px, py, max(3, scale + 1), pin_col)
            _draw_text(px + scale + 4, py - 8, wp_name, (255, 255, 255), (15, 23, 42), pscale=2 if img_w >= 400 else 1)

    # Draw E.T.'s current pose as cyan circle + heading arrow
    if robot_pose is not None:
        rx, ry, yaw_deg = robot_pose
        px, py = _world_to_px(rx, ry)
        rad = math.radians(yaw_deg)
        arrow_len = max(14, scale * 5)
        ax = int(round(px + math.cos(rad) * arrow_len))
        ay = int(round(py - math.sin(rad) * arrow_len))
        cyan = (6, 182, 212)
        _draw_circle(px, py, max(5, scale + 2), (255, 255, 255))
        _draw_circle(px, py, max(4, scale + 1), cyan)
        _draw_line(px, py, ax, ay, cyan, thickness=max(2, scale - 1))

    png_bytes = _encode_png_rgb(img_w, img_h, rgb)
    out_abs = os.path.expanduser(out_path)
    _atomic_write_bytes(out_abs, png_bytes)
    return {
        "ok": True,
        "path": out_abs,
        "width": img_w,
        "height": img_h,
        "bytes": len(png_bytes),
    }


# ---------------------------------------------------------------------------
# Thread-safe Background MappingSession (et_map_start / et_map_stop / et_map_status)
# ---------------------------------------------------------------------------

class MappingSession:
    """Background 2 Hz 2D SLAM mapping session aligned to E.T.'s 'home' frame."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.running: bool = False
        self.floor_map: Optional[FloorMap] = None
        self.pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.scans_integrated: int = 0
        self.scans_rejected: int = 0
        self.last_confidence: float = 0.0
        self.last_error: Optional[str] = None
        self.started_mono: float = 0.0
        self.saved_waypoints: List[str] = []
        self.floor_map_path: str = DEFAULT_FLOOR_MAP_PATH
        self.map_graph_path: str = DEFAULT_MAP_GRAPH_PATH
        self.home_scan_path: str = DEFAULT_HOME_SCAN_PATH
        self.png_path: str = DEFAULT_FLOOR_MAP_PNG_PATH
        self.lidar_url: str = DEFAULT_LIDAR_API_URL

    def start(
        self,
        reset: bool = False,
        seed_home: bool = True,
        lidar_url: str = DEFAULT_LIDAR_API_URL,
        floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
        map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
        home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
        png_path: str = DEFAULT_FLOOR_MAP_PNG_PATH,
        background: bool = True,
    ) -> Dict[str, Any]:
        with self._lock:
            if self.running:
                return self._status_unlocked(render_png=False)

            self.floor_map_path = os.path.expanduser(floor_map_path)
            self.map_graph_path = os.path.expanduser(map_graph_path)
            self.home_scan_path = os.path.expanduser(home_scan_path)
            self.png_path = os.path.expanduser(png_path)
            self.lidar_url = lidar_url
            self.scans_rejected = 0
            self.last_error = None
            self.saved_waypoints = []
            self.started_mono = time.monotonic()

            fm: Optional[FloorMap] = None if reset else FloorMap.load(self.floor_map_path)
            if fm is None:
                fm = FloorMap(res_m=FLOOR_MAP_RES_M)

            graph = load_map_graph(
                path=self.map_graph_path,
                home_scan_path=self.home_scan_path,
                auto_save=True,
            )
            wps = graph.get("waypoints") or {}
            init_pose = (0.0, 0.0, 0.0)
            init_conf = 1.0

            # Seed fresh map with saved "home" scan at (0, 0, 0) so world frame == Home frame
            if fm.scans_integrated == 0 and seed_home and "home" in wps and wps["home"].get("points"):
                fm.integrate_scan(wps["home"]["points"], 0.0, 0.0, 0.0)

            # If background live mapping, fetch one live scan to align initial pose
            if background:
                try:
                    snap = fetch_lidar_scan(url=self.lidar_url, timeout_s=1.0)
                    live_pts = snap["points"]
                    if fm.scans_integrated > 0:
                        loc = localize_on_floor_map(live_pts, fm, prior_pose=(0.0, 0.0, 0.0))
                        if loc["confidence"] >= MIN_CONFIDENCE_TO_DRIVE:
                            init_pose = (loc["robot_x_m"], loc["robot_y_m"], loc["robot_yaw_deg"])
                            init_conf = loc["confidence"]
                        fm.integrate_scan(live_pts, init_pose[0], init_pose[1], init_pose[2])
                    else:
                        fm.integrate_scan(live_pts, 0.0, 0.0, 0.0)
                except Exception as exc:
                    self.last_error = str(exc)

            self.floor_map = fm
            self.pose = init_pose
            self.scans_integrated = fm.scans_integrated
            self.last_confidence = init_conf
            self.running = True
            self._stop_event.clear()

            if background:
                t = threading.Thread(target=self._loop, name="et-slam-mapper", daemon=True)
                self._thread = t
                t.start()

            return self._status_unlocked(render_png=False)

    def step_scan(self, polar_pts: Sequence[Sequence[float]]) -> Dict[str, Any]:
        """Integrate one scan synchronously (used by background thread and offline tests)."""
        with self._lock:
            if self.floor_map is None:
                self.floor_map = FloorMap(res_m=FLOOR_MAP_RES_M)
            fm = self.floor_map
            if fm.scans_integrated == 0:
                fm.integrate_scan(polar_pts, self.pose[0], self.pose[1], self.pose[2])
                self.scans_integrated = fm.scans_integrated
                self.last_confidence = 1.0
                return {"accepted": True, "pose": self.pose, "confidence": 1.0}

            res = fm.match_scan_local(polar_pts, self.pose[0], self.pose[1], self.pose[2])
            conf = float(res.get("confidence", 0.0))
            self.last_confidence = conf
            if conf >= 0.30:
                self.pose = (round(res["rx"], 4), round(res["ry"], 4), round(res["yaw_deg"], 2))
                fm.integrate_scan(polar_pts, self.pose[0], self.pose[1], self.pose[2])
                self.scans_integrated = fm.scans_integrated
                return {"accepted": True, "pose": self.pose, "confidence": conf, "rms_m": res.get("rms_m")}
            else:
                self.scans_rejected += 1
                return {"accepted": False, "pose": self.pose, "confidence": conf}

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            t_start = time.monotonic()
            try:
                snap = fetch_lidar_scan(url=self.lidar_url, timeout_s=1.0)
                out = self.step_scan(snap["points"])
                with self._lock:
                    self.last_error = None
                    if out.get("accepted") and self.floor_map is not None and (self.scans_integrated % 20 == 0):
                        try:
                            self.floor_map.save(self.floor_map_path)
                        except Exception:
                            pass
            except Exception as exc:
                with self._lock:
                    self.last_error = str(exc)
            dt = time.monotonic() - t_start
            wait_s = max(0.05, 0.45 - dt)
            self._stop_event.wait(wait_s)

    def stop(self, save: bool = True, render_png: bool = True) -> Dict[str, Any]:
        self._stop_event.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=2.5)
        with self._lock:
            self._thread = None
            self.running = False
            saved_path = None
            if save and self.floor_map is not None and len(self.floor_map.grid) > 0:
                saved_path = self.floor_map.save(self.floor_map_path)
                try:
                    g = load_map_graph(
                        path=self.map_graph_path,
                        home_scan_path=self.home_scan_path,
                        auto_save=False,
                    )
                    g["map_file"] = "~/.et_floor_map.json"
                    g["resolution_m"] = self.floor_map.res_m
                    save_map_graph(g, path=self.map_graph_path)
                except Exception:
                    pass
            st = self._status_unlocked(render_png=render_png)
            st["saved"] = saved_path is not None
            return st

    def record_waypoint(self, wp_name: str) -> None:
        with self._lock:
            if wp_name not in self.saved_waypoints:
                self.saved_waypoints.append(wp_name)

    def current_pose_if_running(self) -> Optional[Tuple[float, float, float]]:
        with self._lock:
            if self.running:
                return self.pose
            return None

    def _status_unlocked(self, render_png: bool = False) -> Dict[str, Any]:
        fm = self.floor_map
        if fm is None:
            fm = FloorMap.load(self.floor_map_path)
        map_exists = fm is not None and len(fm.grid) > 0
        fm_stats = fm.stats() if map_exists and fm is not None else {
            "res_m": FLOOR_MAP_RES_M,
            "scans_integrated": 0,
            "mapped_cells": 0,
            "occupied_cells": 0,
            "free_cells": 0,
            "mapped_area_m2": 0.0,
            "updated_at": None,
        }

        graph = load_map_graph(
            path=self.map_graph_path,
            home_scan_path=self.home_scan_path,
            auto_save=False,
        )
        wps = graph.get("waypoints") or {}
        png_info = None
        png_path_out: Optional[str] = None
        if render_png and map_exists and fm is not None:
            try:
                png_info = render_floor_map_png(
                    fm,
                    out_path=self.png_path,
                    waypoints=wps,
                    robot_pose=self.pose,
                )
                png_path_out = png_info["path"]
            except Exception as exc:
                self.last_error = f"PNG render failed: {exc}"
        elif os.path.isfile(self.png_path):
            png_path_out = self.png_path

        elapsed = round(time.monotonic() - self.started_mono, 1) if self.running and self.started_mono > 0 else 0.0
        return {
            "ok": True,
            "nav_version": NAV_VERSION,
            "running": self.running,
            "map_exists": map_exists,
            "scans_integrated": self.scans_integrated if self.running else fm_stats["scans_integrated"],
            "scans_rejected": self.scans_rejected,
            "mapped_cells": fm_stats["mapped_cells"],
            "occupied_cells": fm_stats["occupied_cells"],
            "free_cells": fm_stats["free_cells"],
            "mapped_area_m2": fm_stats["mapped_area_m2"],
            "pose": {
                "x_m": round(self.pose[0], 4),
                "y_m": round(self.pose[1], 4),
                "yaw_deg": round(self.pose[2], 2),
            },
            "last_confidence": round(self.last_confidence, 4),
            "elapsed_s": elapsed,
            "saved_waypoints": sorted(list(wps.keys())),
            "session_waypoints": list(self.saved_waypoints),
            "floor_map_path": self.floor_map_path,
            "map_png_path": png_path_out,
            "png_info": png_info,
            "last_error": self.last_error,
        }

    def status(
        self,
        render_png: bool = False,
        floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
        map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
        home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
        png_path: str = DEFAULT_FLOOR_MAP_PNG_PATH,
    ) -> Dict[str, Any]:
        with self._lock:
            if not self.running:
                self.floor_map_path = os.path.expanduser(floor_map_path)
                self.map_graph_path = os.path.expanduser(map_graph_path)
                self.home_scan_path = os.path.expanduser(home_scan_path)
                self.png_path = os.path.expanduser(png_path)
            return self._status_unlocked(render_png=render_png)


_GLOBAL_MAPPING_SESSION = MappingSession()


def map_start(
    reset: bool = False,
    seed_home: bool = True,
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    png_path: str = DEFAULT_FLOOR_MAP_PNG_PATH,
) -> Dict[str, Any]:
    return _GLOBAL_MAPPING_SESSION.start(
        reset=bool(reset),
        seed_home=bool(seed_home),
        lidar_url=lidar_url,
        floor_map_path=floor_map_path,
        map_graph_path=map_graph_path,
        home_scan_path=home_scan_path,
        png_path=png_path,
        background=True,
    )


def map_stop(save: bool = True, render_png: bool = True) -> Dict[str, Any]:
    return _GLOBAL_MAPPING_SESSION.stop(save=bool(save), render_png=bool(render_png))


def map_status(
    render_png: bool = False,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    png_path: str = DEFAULT_FLOOR_MAP_PNG_PATH,
) -> Dict[str, Any]:
    return _GLOBAL_MAPPING_SESSION.status(
        render_png=bool(render_png),
        floor_map_path=floor_map_path,
        map_graph_path=map_graph_path,
        home_scan_path=home_scan_path,
        png_path=png_path,
    )


# ---------------------------------------------------------------------------
# Waypoint Saving & Localization (Single-Room + FloorMap)
# ---------------------------------------------------------------------------

def save_waypoint(
    name: str,
    room: str = "start_room",
    scan_count: int = 5,
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    scans_override: Optional[List[List[List[float]]]] = None,
    pose_override: Optional[Tuple[float, float, float]] = None,
) -> Dict[str, Any]:
    """Capture a multi-scan LiDAR snapshot and store it as a named waypoint in ~/.et_map_graph.json."""
    wp_name = normalize_waypoint_name(name)
    if not wp_name:
        raise ValueError("Waypoint name must be non-empty.")
    room_id = normalize_waypoint_name(room) or "start_room"
    n_scans = max(1, min(10, int(scan_count)))

    if scans_override is not None:
        scans = scans_override
    else:
        scans = []
        for i in range(n_scans):
            snap = fetch_lidar_scan(url=lidar_url, timeout_s=1.0)
            scans.append(snap["points"])
            if i + 1 < n_scans:
                time.sleep(0.12)

    merged_pts = merge_polar_scans(scans, bin_deg=0.5)
    if len(merged_pts) < 30:
        raise RuntimeError(f"Too few valid LiDAR points ({len(merged_pts)}) to save waypoint '{wp_name}'.")

    graph = load_map_graph(path=map_graph_path, home_scan_path=home_scan_path, auto_save=False)
    rooms = graph.setdefault("rooms", {})
    if room_id not in rooms:
        rooms[room_id] = {
            "id": room_id,
            "name": room.strip() if room and room.strip() else room_id,
            "polygon_m": [],
            "tags": [],
        }

    pose = {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}
    pose_source = "origin"
    rel_info: Optional[Dict[str, Any]] = None
    wps = graph.setdefault("waypoints", {})

    # Priority 1: Explicit pose override
    if pose_override is not None:
        pose = {
            "x_m": round(float(pose_override[0]), 4),
            "y_m": round(float(pose_override[1]), 4),
            "yaw_deg": round(float(pose_override[2]), 2),
        }
        pose_source = "override"
    # Priority 2: Active live mapping session pose
    elif _GLOBAL_MAPPING_SESSION.current_pose_if_running() is not None:
        mp = _GLOBAL_MAPPING_SESSION.current_pose_if_running()
        assert mp is not None
        pose = {"x_m": round(mp[0], 4), "y_m": round(mp[1], 4), "yaw_deg": round(mp[2], 2)}
        pose_source = "mapping_session"
        _GLOBAL_MAPPING_SESSION.record_waypoint(wp_name)
    # Priority 3: Saved FloorMap global localization
    else:
        fm = FloorMap.load(floor_map_path)
        if fm is not None and len(fm.occupied_points_xy()) >= 40 and wp_name != "home":
            try:
                loc = localize_on_floor_map(merged_pts, fm)
                if loc.get("confidence", 0.0) >= MIN_CONFIDENCE_TO_DRIVE:
                    pose = {
                        "x_m": round(float(loc["robot_x_m"]), 4),
                        "y_m": round(float(loc["robot_y_m"]), 4),
                        "yaw_deg": round(float(loc["robot_yaw_deg"]), 2),
                    }
                    pose_source = "floor_map"
                    rel_info = {"relative_to": "floor_map", "confidence": loc["confidence"]}
            except Exception:
                pass
        # Priority 4: Relative to "home" reference scan
        if pose_source == "origin" and wp_name != "home" and "home" in wps and wps["home"].get("points"):
            try:
                loc = localize_scan(merged_pts, wps["home"]["points"])
                if loc.get("confidence", 0.0) >= MIN_CONFIDENCE_TO_DRIVE:
                    pose = {
                        "x_m": round(float(loc["robot_x_m"]), 4),
                        "y_m": round(float(loc["robot_y_m"]), 4),
                        "yaw_deg": round(float(loc["robot_yaw_deg"]), 2),
                    }
                    pose_source = "home_scan"
                    rel_info = {"relative_to": "home", "confidence": loc["confidence"]}
            except Exception:
                pass

    saved_at = _iso_now()
    wps[wp_name] = {
        "id": wp_name,
        "name": wp_name,
        "room_id": room_id,
        "pose": pose,
        "pose_xy_yaw": [pose["x_m"], pose["y_m"], pose["yaw_deg"]],
        "reference_scan": "~/.et_home_scan.json" if wp_name == "home" else None,
        "apriltag_id": None,
        "dock_tolerance_m": 0.06,
        "saved_at": saved_at,
        "scan_count": len(scans),
        "points": merged_pts,
    }
    save_map_graph(graph, path=map_graph_path)
    return {
        "ok": True,
        "waypoint": wp_name,
        "room": room_id,
        "pose": pose,
        "pose_source": pose_source,
        "scan_count": len(scans),
        "point_count": len(merged_pts),
        "saved_at": saved_at,
        "relative_to_home": rel_info,
        "waypoints": sorted(list(wps.keys())),
        "rooms": sorted(list(rooms.keys())),
    }


def localize_against_waypoint(
    reference: str = "home",
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    live_pts_override: Optional[Sequence[Sequence[float]]] = None,
    use_floor_map: Optional[bool] = None,
    prior_pose: Optional[Tuple[float, float, float]] = None,
    floor_map_override: Optional[FloorMap] = None,
    graph_override: Optional[Dict[str, Any]] = None,
    fast_track: bool = False,
    second_scan_fn: Optional[Callable[[], Sequence[Sequence[float]]]] = None,
    global_double_check: bool = True,
    allow_global_fallback: bool = True,
) -> Dict[str, Any]:
    """Read-only live localization against FloorMap (if present) or a named waypoint scan.

    HETX-88: uses the persisted last pose for local tracking when no prior_pose is given;
    a global relocalization on a live scan is verified with a second scan ~200 ms later.
    """
    graph = graph_override if graph_override is not None else load_map_graph(
        path=map_graph_path, home_scan_path=home_scan_path, auto_save=True
    )
    wps = graph.get("waypoints") or {}
    ref_name = resolve_waypoint_name(reference or "home", wps)
    if ref_name not in wps:
        raise ValueError(
            f"Waypoint '{reference}' not found in map_graph. Available waypoints: {sorted(list(wps.keys()))}"
        )
    wp = wps[ref_name]
    ref_pts = wp.get("points")
    wp_pose_d = wp.get("pose") or {}
    goal_pose = (
        float(wp_pose_d.get("x_m", 0.0)),
        float(wp_pose_d.get("y_m", 0.0)),
        float(wp_pose_d.get("yaw_deg", 0.0)),
    )

    if live_pts_override is not None:
        live_pts = live_pts_override
    else:
        snap = fetch_lidar_scan(url=lidar_url, timeout_s=1.0)
        live_pts = snap["points"]
    _LAST_LIVE_SCAN["points"] = live_pts

    # Check if FloorMap exists and should be used
    fm: Optional[FloorMap] = None
    if use_floor_map is not False:
        fm = floor_map_override if floor_map_override is not None else FloorMap.load(floor_map_path)
        if fm is not None and len(fm.occupied_points_xy()) < 40:
            fm = None

    if fm is not None:
        loc = localize_on_floor_map(
            live_pts,
            fm,
            goal_pose=goal_pose,
            prior_pose=prior_pose,
            fast_track=fast_track,
            use_saved_pose=True,
            persist_pose=False,
            allow_global_fallback=allow_global_fallback,
        )
        # --- Stale-pose defense & direct home-scan match ---
        # Whenever a saved pose was used, also run a fresh global search + direct home-scan
        # match so carrying E.T. never gets stuck on a stale saved pose.
        home_wp_entry = wps.get("home") or {}
        home_ref_pts = home_wp_entry.get("points")
        direct_home: Optional[Dict[str, Any]] = None
        if allow_global_fallback and isinstance(home_ref_pts, list) and len(home_ref_pts) >= 20:
            try:
                dh = localize_scan(live_pts, home_ref_pts)
                dh_dist = math.hypot(float(dh.get("robot_x_m", 9.0)), float(dh.get("robot_y_m", 9.0)))
                dh_yaw = abs(float(dh.get("robot_yaw_deg", 180.0)))
                if (
                    float(dh.get("confidence", 0.0)) >= 0.55
                    and float(dh.get("inlier_ratio", 0.0)) >= 0.55
                    and dh_dist <= 0.35
                    and dh_yaw <= 25.0
                ):
                    direct_home = dh
            except Exception:
                direct_home = None

        if allow_global_fallback and loc.get("saved_pose_used"):
            try:
                glob_loc = localize_on_floor_map(
                    live_pts,
                    fm,
                    goal_pose=goal_pose,
                    prior_pose=None,
                    fast_track=False,
                    use_saved_pose=False,
                    persist_pose=False,
                    allow_global_fallback=True,
                )
            except Exception:
                glob_loc = None
            if glob_loc is not None:
                d_xy = math.hypot(
                    float(glob_loc["robot_x_m"]) - float(loc["robot_x_m"]),
                    float(glob_loc["robot_y_m"]) - float(loc["robot_y_m"]),
                )
                d_yaw = abs(normalize_deg(float(glob_loc["robot_yaw_deg"]) - float(loc["robot_yaw_deg"])))
                glob_confident = (
                    glob_loc.get("global_gate_ok", True) is not False
                    and float(glob_loc.get("confidence", 0.0)) >= GLOBAL_TIGHT_MIN_CONFIDENCE
                    and float(glob_loc.get("inlier_ratio", 0.0)) >= GLOBAL_MIN_INLIER_RATIO
                )
                saved_rejected = (
                    loc.get("pose_rejected_reason") == "saved_pose_low_likelihood"
                    or not loc.get("high_confidence")
                )
                glob_better = (
                    float(glob_loc.get("likelihood_score", 0.0)) > float(loc.get("likelihood_score", 0.0)) + 0.02
                    or float(glob_loc.get("inlier_ratio", 0.0)) > float(loc.get("inlier_ratio", 0.0)) + 0.05
                )
                disagrees = d_xy > STALE_POSE_DISAGREE_M or d_yaw > STALE_POSE_DISAGREE_YAW_DEG
                if glob_confident and (saved_rejected or (disagrees and glob_better)):
                    glob_loc["saved_pose_overridden"] = True
                    glob_loc["stale_pose_disagree_m"] = round(d_xy, 3)
                    glob_loc["stale_pose_disagree_yaw_deg"] = round(d_yaw, 1)
                    loc = glob_loc

        if direct_home is not None:
            d_home_vs_loc = math.hypot(
                float(direct_home["robot_x_m"]) - float(loc["robot_x_m"]),
                float(direct_home["robot_y_m"]) - float(loc["robot_y_m"]),
            )
            yaw_home_vs_loc = abs(normalize_deg(
                float(direct_home["robot_yaw_deg"]) - float(loc["robot_yaw_deg"])
            ))
            loc_bad = not loc.get("high_confidence") or bool(loc.get("pose_rejected_reason"))
            if loc_bad or d_home_vs_loc > 0.35 or yaw_home_vs_loc > 20.0:
                hrx = float(direct_home["robot_x_m"])
                hry = float(direct_home["robot_y_m"])
                hyaw = float(direct_home["robot_yaw_deg"])
                hd, hb, ht = compute_goal_deltas(hrx, hry, hyaw, goal_pose[0], goal_pose[1], goal_pose[2])
                snapped = dict(direct_home)
                snapped.update({
                    "source": "home_scan_direct",
                    "dist_to_goal_m": round(hd, 4),
                    "bearing_to_goal_deg": round(hb, 2),
                    "final_turn_deg": round(ht, 2),
                    "high_confidence": True,
                    "local_tracked": True,
                    "home_direct_snap": True,
                    "saved_pose_overridden": bool(loc.get("saved_pose_used")),
                })
                snapped.pop("pose_rejected_reason", None)
                snapped.pop("start_gate_error_de", None)
                loc = snapped

        # If localizing near a waypoint with a local reference scan and floor-map conf is marginal, compare direct scan
        if (
            allow_global_fallback
            and not loc.get("home_direct_snap")
            and loc["confidence"] < 0.45
            and loc.get("global_gate_ok") is not False
            and loc.get("pose_rejected_reason") != "saved_pose_low_likelihood"
            and loc["dist_to_goal_m"] < 2.2
            and isinstance(ref_pts, list)
            and len(ref_pts) >= 20
        ):
            try:
                direct = localize_scan(live_pts, ref_pts)
                if direct["confidence"] > loc["confidence"] + 0.08:
                    loc = direct
            except Exception:
                pass
        # --- HETX-88: strict two-scan double-check for global relocalization ---
        if allow_global_fallback and not loc.get("local_tracked") and global_double_check:
            second_pts: Optional[Sequence[Sequence[float]]] = None
            fetch_second = second_scan_fn
            if fetch_second is None and live_pts_override is None:
                def fetch_second() -> Sequence[Sequence[float]]:
                    time.sleep(GLOBAL_SECOND_SCAN_DELAY_S)
                    return fetch_lidar_scan(url=lidar_url, timeout_s=1.0)["points"]
            if fetch_second is not None:
                try:
                    second_pts = fetch_second()
                except Exception:
                    second_pts = None
                loc2: Optional[Dict[str, Any]] = None
                if second_pts is not None and len(second_pts) >= 20:
                    try:
                        loc2 = localize_on_floor_map(
                            second_pts,
                            fm,
                            goal_pose=goal_pose,
                            prior_pose=None,
                            use_saved_pose=False,
                            persist_pose=False,
                            global_check=False,
                        )
                    except Exception:
                        loc2 = None
                if loc2 is None:
                    loc["global_double_check_ok"] = False
                    loc["global_double_check_mode"] = "second_scan_unavailable"
                    loc["pose_rejected_reason"] = "global_match_uncertain_or_inconsistent"
                    loc["high_confidence"] = False
                else:
                    loc.pop("pose_rejected_reason", None)
                    loc.update(evaluate_global_double_check(loc, loc2))
                    if not loc["global_double_check_ok"]:
                        loc["high_confidence"] = False
                    elif loc.get("home_dock_exempt"):
                        loc["high_confidence"] = True
            # else: offline single scan without fetcher -> single-scan fallback from localize_on_floor_map
        verified = bool(loc.get("high_confidence")) and not loc.get("pose_rejected_reason")
        if verified and (loc.get("local_tracked") or loc.get("global_double_check_ok")):
            save_last_pose(
                float(loc["robot_x_m"]), float(loc["robot_y_m"]), float(loc["robot_yaw_deg"]),
                float(loc.get("confidence", 0.0)),
            )
        loc["reference"] = ref_name
        loc["room_id"] = wp.get("room_id", "start_room")
        clear_home_dock_wall_warning(loc)
        return loc

    if not isinstance(ref_pts, list) or len(ref_pts) < 20:
        raise ValueError(f"Waypoint '{ref_name}' has no valid reference scan points and no floor map exists.")

    if not allow_global_fallback:
        if prior_pose is None:
            raise ValueError("Local-only localization requires a prior pose.")
        # Match the waypoint's reference scan locally instead of running global relocalization.
        ref_map = FloorMap()
        ref_map.integrate_scan(ref_pts, 0.0, 0.0, 0.0)
        best_ref = ref_map.match_scan_drive_local(live_pts, prior_pose[0], prior_pose[1], prior_pose[2])
        ok_ref = (
            best_ref["confidence"] >= MIN_CONFIDENCE_TO_DRIVE
            and float(best_ref.get("inlier_ratio", 0.0)) >= LOCAL_MIN_INLIER_RATIO
        )
        dist_ref, bearing_ref, turn_ref = compute_goal_deltas(
            best_ref["rx"], best_ref["ry"], best_ref["yaw_deg"], 0.0, 0.0, 0.0
        )
        loc = {
            "ok": True,
            "source": "waypoint_scan",
            "robot_x_m": round(best_ref["rx"], 4),
            "robot_y_m": round(best_ref["ry"], 4),
            "robot_yaw_deg": round(best_ref["yaw_deg"], 2),
            "dist_to_goal_m": round(dist_ref, 4),
            "bearing_to_goal_deg": round(bearing_ref, 2),
            "final_turn_deg": round(turn_ref, 2),
            "inlier_ratio": best_ref["inlier_ratio"],
            "inlier_ratio_15cm": best_ref["inlier_ratio_15cm"],
            "inlier_count": best_ref["inlier_count"],
            "total_points": best_ref["total_points"],
            "rms_m": best_ref["rms_m"],
            "angular_sectors": best_ref["angular_sectors"],
            "confidence": best_ref["confidence"],
            "high_confidence": bool(ok_ref),
            "local_tracked": bool(ok_ref),
            "local_only": True,
            "elapsed_ms": best_ref["elapsed_ms"],
            "reference": ref_name,
            "room_id": wp.get("room_id", "start_room"),
        }
        loc.update(wall_clearance_warning(scan_clearance_info(live_pts), best_ref.get("angular_sectors")))
        clear_home_dock_wall_warning(loc)
        return loc

    loc = localize_scan(live_pts, ref_pts)
    loc["reference"] = ref_name
    loc["room_id"] = wp.get("room_id", "start_room")
    clear_home_dock_wall_warning(loc)
    return loc


# ---------------------------------------------------------------------------
# Closed-loop Multi-Room Navigation Controller (et_go_to / et_go_home)
# ---------------------------------------------------------------------------

def go_to_waypoint(
    drive_fn: Callable[[Dict[str, Any]], Dict[str, Any]],
    waypoint: str = "home",
    max_steps: int = 12,
    pos_tol_m: float = 0.06,
    yaw_tol_deg: float = 6.0,
    wall_timeout_s: float = 48.0,
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    abort_check: Optional[Callable[[], bool]] = None,
    localize_fn: Optional[Callable[[str], Dict[str, Any]]] = None,
    settle_s: float = 0.25,
) -> Dict[str, Any]:
    """
    Closed-loop multi-room navigation to any saved waypoint/room (default 'home').

    Features:
      - Automatic A* path planning through doorways when ~/.et_floor_map.json exists
      - Cautious doorway speed (550) & tighter bearing tolerance on narrow passages
      - Smooth single-sweep 180-deg turn (up to 9.0 s in Case 1 & Case 1b)
      - Scan-jump outlier rejection (> 0.80 m pose jump triggers 1 fresh re-scan)
      - ALL wheel motion delegated to drive_fn (voltage check + 30 cm LiDAR stop + finally torque=0)
    """
    graph = load_map_graph(path=map_graph_path, home_scan_path=home_scan_path, auto_save=True)
    wps = graph.get("waypoints") or {}
    wp_name = resolve_waypoint_name(waypoint or "home", wps)
    if wp_name not in wps:
        raise ValueError(
            f"Waypoint '{waypoint}' not found in map_graph. Available waypoints: {sorted(list(wps.keys()))}"
        )
    wp_entry = wps[wp_name]
    fm = FloorMap.load(floor_map_path)
    has_floor_map = fm is not None and len(fm.occupied_points_xy()) >= 40
    if not has_floor_map and not wp_entry.get("points"):
        raise ValueError(f"Waypoint '{wp_name}' has no reference scan and no floor map exists.")

    wp_pose_d = wp_entry.get("pose") or {}
    final_goal_x = float(wp_pose_d.get("x_m", 0.0)) if has_floor_map else 0.0
    final_goal_y = float(wp_pose_d.get("y_m", 0.0)) if has_floor_map else 0.0
    final_goal_yaw = float(wp_pose_d.get("yaw_deg", 0.0)) if has_floor_map else 0.0

    max_steps = max(1, min(24, int(max_steps)))
    pos_tol_m = max(0.02, min(0.25, float(pos_tol_m)))
    yaw_tol_deg = max(2.0, min(25.0, float(yaw_tol_deg)))
    wall_timeout_s = max(5.0, min(180.0, float(wall_timeout_s)))

    prior_pose: Optional[Tuple[float, float, float]] = None

    def _do_localize() -> Dict[str, Any]:
        if localize_fn is not None:
            return localize_fn(wp_name)
        return localize_against_waypoint(
            reference=wp_name,
            lidar_url=lidar_url,
            map_graph_path=map_graph_path,
            home_scan_path=home_scan_path,
            floor_map_path=floor_map_path,
            prior_pose=prior_pose,
            floor_map_override=fm if has_floor_map else None,
            graph_override=graph,
            fast_track=prior_pose is not None,
        )

    def _is_conf_ok(loc_d: Dict[str, Any]) -> bool:
        c = float(loc_d.get("confidence", 0.0))
        if c < MIN_CONFIDENCE_TO_DRIVE:
            return False
        if c < 0.35 and (float(loc_d.get("rms_m", 9.0)) > 0.065 or int(loc_d.get("angular_sectors", 0)) < 5):
            return False
        return True

    t0 = time.monotonic()
    trace: List[Dict[str, Any]] = []
    last_loc: Optional[Dict[str, Any]] = None
    depth_stop_events: List[Tuple[float, float, bool]] = []
    depth_lidar_fallback = False
    prev_pose: Optional[Tuple[float, float, float]] = None
    stopped_by = "max_steps"
    arrived = False

    # Planned A* sub-waypoints (populated on step 1 when floor_map exists)
    sub_waypoints: List[Dict[str, Any]] = []
    path_start_xy: Tuple[float, float] = (0.0, 0.0)
    sub_idx = 0
    astar_plan_info: Optional[Dict[str, Any]] = None

    for step_idx in range(1, max_steps + 1):
        if abort_check is not None and abort_check():
            stopped_by = "et_stop"
            break
        if time.monotonic() - t0 >= wall_timeout_s:
            stopped_by = "wall_timeout"
            break

        loc = _do_localize()
        outlier_rejected = False

        # Scan-jump outlier filter: reject bogus > 0.80 m jumps with 1 fresh re-scan
        if prev_pose is not None:
            rx_raw = float(loc.get("robot_x_m", 0.0))
            ry_raw = float(loc.get("robot_y_m", 0.0))
            jump_m = math.hypot(rx_raw - prev_pose[0], ry_raw - prev_pose[1])
            if jump_m > OUTLIER_JUMP_M:
                if settle_s > 0:
                    time.sleep(min(0.25, settle_s))
                loc2 = _do_localize()
                rx2 = float(loc2.get("robot_x_m", 0.0))
                ry2 = float(loc2.get("robot_y_m", 0.0))
                jump2_m = math.hypot(rx2 - prev_pose[0], ry2 - prev_pose[1])
                if jump2_m <= OUTLIER_JUMP_M and _is_conf_ok(loc2):
                    loc = loc2
                    outlier_rejected = True
                elif jump2_m < jump_m and jump2_m <= OUTLIER_JUMP_M * 1.25 and _is_conf_ok(loc2):
                    loc = loc2
                    outlier_rejected = True
                else:
                    last_loc = loc2
                    stopped_by = "pose_jump_outlier"
                    trace.append({
                        "step": step_idx,
                        "action": "abort_pose_jump_outlier",
                        "jump1_m": round(jump_m, 3),
                        "jump2_m": round(jump2_m, 3),
                    })
                    break

        last_loc = loc
        if step_idx == 1 and (loc.get("start_gate_error_de") or loc.get("global_gate_ok") is False
                              or loc.get("pose_rejected_reason") == "saved_pose_low_likelihood"):
            stopped_by = "localization_uncertain"
            trace.append({"step": step_idx, "action": "abort_localization_uncertain", "pose": loc})
            break
        if not _is_conf_ok(loc):
            stopped_by = "low_confidence"
            trace.append({"step": step_idx, "action": "abort_low_confidence", "pose": loc})
            break

        rx = float(loc.get("robot_x_m", 0.0))
        ry = float(loc.get("robot_y_m", 0.0))
        ryaw = float(loc.get("robot_yaw_deg", 0.0))
        prev_pose = (rx, ry, ryaw)
        prior_pose = prev_pose
        conf = float(loc.get("confidence", 0.0))

        # Plan A* path on step 1 if multi-room floor map is active and goal is > 0.55 m away
        if step_idx == 1 and has_floor_map and fm is not None and localize_fn is None:
            final_dist_now = math.hypot(final_goal_x - rx, final_goal_y - ry)
            if final_dist_now > 0.55:
                plan = plan_path_astar(fm, (rx, ry), (final_goal_x, final_goal_y))
                if plan.get("ok") and len(plan.get("waypoints") or []) >= 2:
                    astar_plan_info = plan
                    # Drop index 0 (current start pose), keep intermediate + final sub-waypoints
                    sub_waypoints = list(plan["waypoints"][1:])
                    sub_idx = 0
                    path_start_xy = (rx, ry)

        # Advance through intermediate A* sub-waypoints when within 0.22 m
        narrow_seg = False
        is_final_leg = True
        if sub_waypoints:
            while sub_idx < len(sub_waypoints) - 1:
                sw = sub_waypoints[sub_idx]
                if sub_waypoint_reached(sw, _prev_sub_xy(sub_waypoints, sub_idx, path_start_xy), rx, ry):
                    sub_idx += 1
                else:
                    break
            active_sw = sub_waypoints[sub_idx]
            is_final_leg = sub_idx == len(sub_waypoints) - 1
            narrow_seg = bool(active_sw.get("narrow_passage", False))
            dist, bearing, yaw_err = compute_goal_deltas(
                rx,
                ry,
                ryaw,
                float(active_sw["x_m"]),
                float(active_sw["y_m"]),
                final_goal_yaw if is_final_leg else ryaw,
            )
        else:
            dist = float(loc.get("dist_to_goal_m", 99.0))
            bearing = float(loc.get("bearing_to_goal_deg", 0.0))
            yaw_err = float(loc.get("final_turn_deg", 0.0))

        if is_final_leg and dist <= pos_tol_m and abs(yaw_err) <= yaw_tol_deg:
            arrived = True
            stopped_by = "arrived"
            trace.append({"step": step_idx, "action": "arrived", "pose": loc})
            break

        def _turn_dir(err_deg: float) -> str:
            if abs(err_deg) >= 150.0:
                return "turn_left"
            return "turn_left" if err_deg > 0 else "turn_right"

        lin_speed = DRIVE_SPEED_DOORWAY if narrow_seg else DRIVE_SPEED_LINEAR
        lin_rate = LINEAR_M_PER_SEC_AT_600 * (lin_speed / LINEAR_SPEED_REF)
        max_fwd_step = 0.30 if narrow_seg else 0.45

        # Local offset in final goal frame for Case 1b check
        g_dx = rx - final_goal_x
        g_dy = ry - final_goal_y
        g_th = math.radians(final_goal_yaw)
        rel_x = math.cos(g_th) * g_dx + math.sin(g_th) * g_dy
        rel_y = -math.sin(g_th) * g_dx + math.cos(g_th) * g_dy

        # Case 1: Within position tolerance on final leg -> smooth single-sweep final yaw alignment
        if is_final_leg and dist <= pos_tol_m:
            direction = _turn_dir(yaw_err)
            turn_deg = abs(yaw_err) * 0.90
            dur = max(0.12, min(MAX_SINGLE_TURN_S, turn_deg / TURN_DEG_PER_SEC))
            cmd = {"direction": direction, "duration_s": round(dur, 3), "speed": DRIVE_SPEED_TURN}
        # Case 1b: Close & in front of goal, facing away -> smooth single-sweep turn FIRST, then back in
        elif is_final_leg and dist <= 0.50 and rel_x > 0.08 and abs(rel_y) <= 0.22 and abs(yaw_err) > 22.0:
            direction = _turn_dir(yaw_err)
            turn_deg = abs(yaw_err) * 0.92
            dur = max(0.12, min(MAX_SINGLE_TURN_S, turn_deg / TURN_DEG_PER_SEC))
            cmd = {"direction": direction, "duration_s": round(dur, 3), "speed": DRIVE_SPEED_TURN}
        else:
            # Case 2: Final goal is behind and close (< 0.55 m) -> dock backwards smoothly
            back_err = normalize_deg(bearing - 180.0)
            back_tol = 22.0 if dist <= 0.35 else 14.0
            if is_final_leg and abs(bearing) >= 145.0 and dist <= 0.55:
                if abs(back_err) > back_tol:
                    direction = _turn_dir(back_err)
                    dur = max(0.12, min(3.5, (abs(back_err) * 0.85) / TURN_DEG_PER_SEC))
                    cmd = {"direction": direction, "duration_s": round(dur, 3), "speed": DRIVE_SPEED_TURN}
                else:
                    step_dist = min(dist * 0.90, 0.35)
                    dur = max(0.15, min(4.5, step_dist / max(0.02, lin_rate)))
                    cmd = {"direction": "backward", "duration_s": round(dur, 3), "speed": lin_speed}
            else:
                # Case 3: Turn toward active waypoint, then drive forward
                fwd_tol = 10.0 if narrow_seg else (22.0 if dist <= 0.45 else 14.0)
                if abs(bearing) > fwd_tol:
                    direction = _turn_dir(bearing)
                    dur = max(0.12, min(MAX_SINGLE_TURN_S, (abs(bearing) * 0.88) / TURN_DEG_PER_SEC))
                    cmd = {"direction": direction, "duration_s": round(dur, 3), "speed": DRIVE_SPEED_TURN}
                else:
                    step_dist = min(dist * 0.85, max_fwd_step)
                    dur = max(0.15, min(5.0, step_dist / max(0.02, lin_rate)))
                    cmd = {"direction": "forward", "duration_s": round(dur, 3), "speed": lin_speed}

        rem_wall = wall_timeout_s - (time.monotonic() - t0)
        if rem_wall <= 0.5:
            stopped_by = "wall_timeout"
            break
        if cmd["duration_s"] > rem_wall - 0.5:
            cmd["duration_s"] = round(max(0.12, rem_wall - 0.5), 3)

        drive_res = drive_fn(cmd)
        trace_entry: Dict[str, Any] = {
            "step": step_idx,
            "cmd": cmd,
            "drive_stopped_by": drive_res.get("stopped_by"),
            "dist_before_m": round(dist, 4),
            "bearing_before_deg": round(bearing, 2),
            "yaw_err_before_deg": round(yaw_err, 2),
            "confidence": conf,
            "narrow_passage": narrow_seg,
            "sub_waypoint_idx": sub_idx if sub_waypoints else None,
        }
        if outlier_rejected:
            trace_entry["outlier_rejected"] = True
        trace.append(trace_entry)

        dsb = drive_res.get("stopped_by")
        if dsb in ("lidar_collision_stop", "lidar_lost", "et_stop"):
            stopped_by = str(dsb)
            break

        if settle_s > 0:
            time.sleep(settle_s)

    if not arrived and stopped_by not in ("low_confidence", "et_stop", "pose_jump_outlier"):
        try:
            last_loc = _do_localize()
            if (
                _is_conf_ok(last_loc)
                and float(last_loc.get("dist_to_goal_m", 99.0)) <= pos_tol_m
                and abs(float(last_loc.get("final_turn_deg", 99.0))) <= yaw_tol_deg
            ):
                arrived = True
                stopped_by = "arrived"
        except Exception:
            pass

    return {
        "ok": True,
        "nav_version": NAV_VERSION,
        "waypoint": wp_name,
        "room_id": wp_entry.get("room_id", "start_room"),
        "arrived": arrived,
        "stopped_by": stopped_by,
        "error_de": GLOBAL_GATE_ERROR_DE if stopped_by == "localization_uncertain" else None,
        "steps_executed": len(trace),
        "elapsed_s": round(time.monotonic() - t0, 2),
        "astar_plan": astar_plan_info,
        "final_pose": last_loc,
        "trace": trace,
    }



# ---------------------------------------------------------------------------
# HETX-96: rectangular footprint corridor check (in addition to the forward cone)
# ---------------------------------------------------------------------------
FOOTPRINT_HALF_WIDTH_M = 0.30     # incl. wheels
CORRIDOR_HALF_WIDTH_M = 0.32      # checked corridor half width (+-0.30 m + small margin)
CORRIDOR_AHEAD_M = 0.40           # look-ahead in front of the LiDAR / axle center
CORRIDOR_BEHIND_M = 0.05          # include the wheel axle line
CORRIDOR_SIDE_BAND_M = 0.14       # side band outside the corridor used for steering away
CORRIDOR_SIDE_SLOW_M = 0.40       # side obstacle closer than this (laterally) -> slow/steer
CORRIDOR_SELF_MIN_RANGE_M = 0.21   # nearer returns are E.T. itself (basket rim / posts ~0.16-0.19 m)
CORRIDOR_FRONT_STOP_X_M = 0.36    # obstacle straight ahead inside corridor closer than this -> stop
CORRIDOR_AHEAD_MIN_X_M = 0.08     # inside points closer to the axle line than this are beside E.T., not ahead
CORRIDOR_MIN_AHEAD_POINTS = 1     # kept at 1: a real front-corner obstacle may show as one return; near-axle self-hits are excluded by CORRIDOR_AHEAD_MIN_X_M
CORRIDOR_OPPOSE_MAX_TICKS = 3     # corridor steer opposing the path heading is dropped after this many ticks     # a single inside point is noise / self-hit    # obstacle straight ahead inside corridor closer than this -> stop


def sub_waypoint_reached(
    sw: Dict[str, Any],
    prev_xy: Tuple[float, float],
    rx: float,
    ry: float,
) -> bool:
    """HETX-96: advance to the next sub-waypoint when reached.

    Doorway / narrow-passage waypoints use a smaller radius (0.12 m) so the follower
    does not switch early to a point beyond the doorway and cut the corner. A waypoint
    that was passed laterally (robot beyond its perpendicular plane, within 0.35 m)
    also counts as reached so E.T. cannot circle around it.
    """
    d = math.hypot(float(sw["x_m"]) - rx, float(sw["y_m"]) - ry)
    tight = bool(sw.get("narrow_passage")) or bool(sw.get("doorway_role"))
    radius = 0.12 if tight else 0.22
    if d <= radius:
        return True
    sx, sy = float(sw["x_m"]) - prev_xy[0], float(sw["y_m"]) - prev_xy[1]
    seg = math.hypot(sx, sy)
    if seg > 1e-6 and d <= 0.35:
        along = ((rx - float(sw["x_m"])) * sx + (ry - float(sw["y_m"])) * sy) / seg
        if along >= 0.0:
            return True
    return False


def _prev_sub_xy(sub_waypoints: List[Dict[str, Any]], sub_idx: int,
                fallback: Tuple[float, float]) -> Tuple[float, float]:
    if sub_idx <= 0:
        return fallback
    p = sub_waypoints[sub_idx - 1]
    return (float(p["x_m"]), float(p["y_m"]))


def path_tracking_bearing(
    rx: float, ry: float, ryaw: float,
    prev_xy: Tuple[float, float],
    target_xy: Tuple[float, float],
    bearing: float,
) -> Tuple[float, float]:
    """Correct lateral drift from the planned segment.

    Returns (corrected bearing in degrees, signed cross-track error in metres;
    positive error means E.T. is left of the segment).
    """
    ax, ay = float(prev_xy[0]), float(prev_xy[1])
    bx, by = float(target_xy[0]), float(target_xy[1])
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    if length < 0.40 or abs(float(bearing)) > 35.0:
        return float(bearing), 0.0
    ux, uy = dx / length, dy / length
    along = (rx - ax) * ux + (ry - ay) * uy
    cross = -uy * (rx - ax) + ux * (ry - ay)
    if abs(cross) < 0.06 or abs(cross) > 0.60 or along < 0.0 or along >= length:
        return float(bearing), cross
    look = min(length, along + 0.50)
    tx, ty = ax + ux * look, ay + uy * look
    if math.hypot(tx - rx, ty - ry) < 0.20:
        return float(bearing), cross
    desired = normalize_deg(math.degrees(math.atan2(ty - ry, tx - rx)) - ryaw)
    if abs(desired) > 45.0:
        return float(bearing), cross
    return float(desired), cross


def near_wall_escape_decision(
    polar_pts: Sequence[Sequence[float]],
    near_m: float = NEAR_WALL_START_M,
) -> Optional[Dict[str, Any]]:
    """Decide a safe escape when E.T. starts within near_m of a wall / furniture.

    Looks at lateral sectors (+-50..130 deg) and the rear sector (|angle| >= 150 deg),
    ignoring self reflections. Returns None if no lateral side is closer than near_m.
    Prefers reversing (rear clearance >= 0.40 m), otherwise rotating away from the
    close side if the front is free (>= 0.45 m).
    """
    left_min = None
    right_min = None
    rear_min = None
    front_min = None
    for p in polar_pts or []:
        try:
            ang = normalize_deg(float(p[0]))
            d = float(p[1])
        except Exception:
            continue
        if not (math.isfinite(ang) and math.isfinite(d)) or d < 0.12 or d > 4.0:
            continue
        if is_lidar_self_hit(ang, d):
            continue
        a = abs(ang)
        if 50.0 <= ang <= 130.0:
            left_min = d if left_min is None else min(left_min, d)
        elif -130.0 <= ang <= -50.0:
            right_min = d if right_min is None else min(right_min, d)
        if a >= 150.0:
            rear_min = d if rear_min is None else min(rear_min, d)
        if a <= 35.0:
            front_min = d if front_min is None else min(front_min, d)
    sides = [v for v in (left_min, right_min) if v is not None]
    if not sides or min(sides) >= near_m:
        return None
    close_side = "left" if (right_min is None or (left_min is not None and left_min <= right_min)) else "right"
    info = {
        "close_side": close_side,
        "left_m": None if left_min is None else round(left_min, 3),
        "right_m": None if right_min is None else round(right_min, 3),
        "rear_m": None if rear_min is None else round(rear_min, 3),
        "front_m": None if front_min is None else round(front_min, 3),
    }
    if rear_min is None or rear_min >= 0.40:
        info["action"] = "reverse"
    elif front_min is None or front_min >= 0.45:
        info["action"] = "rotate_away"
        # turn away from the close side: wall on left -> turn right (CW, negative yaw)
        info["turn_deg"] = -30.0 if close_side == "left" else 30.0
    else:
        info["action"] = "none"
    return info



# Side / near-field sweep safety. Coordinates are relative to the wheel-axis centre.
SWEEP_FRONT_M = 0.34
SWEEP_REAR_M = -0.32
SWEEP_HALF_WIDTH_M = 0.234        # RASKOG outer width 46.7-46.8 cm (et_body.json)
SWEEP_MARGIN_M = 0.04
SWEEP_CORNER_RADIUS_M = max(
    math.hypot(cx, cy)
    for cx in (SWEEP_FRONT_M, SWEEP_REAR_M)
    for cy in (-SWEEP_HALF_WIDTH_M, SWEEP_HALF_WIDTH_M)
)
SWEEP_OUTER_RADIUS_M = SWEEP_CORNER_RADIUS_M + SWEEP_MARGIN_M
SWEEP_LIDAR_INNER_RADIUS_M = CORRIDOR_SELF_MIN_RANGE_M
SWEEP_ESCAPE_STEP_M = 0.15
SWEEP_ESCAPE_MAX_M = 0.60
SWEEP_ESCAPE_SPEED = 600
SWEEP_ESCAPE_MPS_AT_600 = 0.091  # profile: 600 for ~1.1 s ~= 10 cm


def _sweep_clearance(x: float, y: float) -> float:
    """Euclidean distance from a point to the physical base, including wheels."""
    dx = max(SWEEP_REAR_M - x, 0.0, x - SWEEP_FRONT_M)
    dy = max(abs(y) - SWEEP_HALF_WIDTH_M, 0.0)
    return math.hypot(dx, dy)


def _point_in_swept_footprint(x: float, y: float, margin: float = SWEEP_MARGIN_M) -> bool:
    # Rounded margin: expanding both axes as a rectangle overstates the corners.
    return _sweep_clearance(x, y) <= margin + 1e-9


_SWEEP_CFG_CACHE: Dict[str, Any] = {"key": None, "cfg": {}}


def _sweep_lidar_config() -> Dict[str, Any]:
    path = os.path.expanduser("~/.et_lidar_config.json")
    try:
        key = (path, os.path.getmtime(path))
        if _SWEEP_CFG_CACHE["key"] != key:
            with open(path, "r", encoding="utf-8") as fh:
                cfg = json.load(fh)
            _SWEEP_CFG_CACHE["cfg"] = cfg if isinstance(cfg, dict) else {}
            _SWEEP_CFG_CACHE["key"] = key
        return _SWEEP_CFG_CACHE["cfg"]
    except Exception:
        return {}


def _sweep_lidar_all(polar_pts: Optional[Sequence[Sequence[float]]]) -> List[Tuple[float, float]]:
    """LiDAR points in base coordinates, excluding all configured self-hit masks."""
    cfg = _sweep_lidar_config()
    sectors = []
    for sec in cfg.get("masked_sectors_deg") or []:
        try:
            sectors.append((float(sec[0]), float(sec[1])))
        except Exception:
            continue
    out = []
    for p in polar_pts or []:
        try:
            a = float(p[0])
            d = float(p[1])
        except Exception:
            continue
        ang = math.radians(a) if math.isfinite(a) else float("nan")
        if not (math.isfinite(ang) and math.isfinite(d)):
            continue
        if d < SWEEP_LIDAR_INNER_RADIUS_M or d > 2.5:
            continue
        if is_lidar_self_hit(a, d):
            continue
        if any(_angle_in_sector(a, s0, s1) for s0, s1 in sectors):
            continue
        # /api/lidar already returns points in base_link coordinates.
        out.append((d * math.cos(ang), d * math.sin(ang)))
    return out


def footprint_sweep_hit(
    points: Sequence[Sequence[float]],
    s9: float,
    s10: float,
    turn_deg: float = 0.0,
    lidar_points: Optional[Sequence[Sequence[float]]] = None,
    exact_angle: bool = False,
) -> Optional[Tuple[float, float]]:
    """Return a robot-frame point that the footprint would sweep, or None.

    Turn-in-place checks only the commanded heading change and direction.
    An arc checks a short curve. Straight driving is left to the corridor.
    """
    if not points and not lidar_points:
        return None
    spin = (s9 * s10) > 0 and (abs(s9) + abs(s10)) > 40
    arc = (s9 * s10) < 0 and abs(abs(s9) - abs(s10)) > 80
    if not spin and not arc:
        return None
    samples = []
    if spin:
        sign = -1.0 if s9 < 0 else 1.0
        delta = abs(float(turn_deg or 0.0))
        if delta == 0.0 and not exact_angle:
            delta = 90.0  # legacy caller without an angle
        delta = sign * min(delta, 360.0)
        if delta == 0.0:
            return None
        steps = max(1, int(math.ceil(abs(delta) / 4.0)))
        for i in range(1, steps + 1):
            samples.append((0.0, 0.0, math.radians(delta * i / steps)))
    else:
        # Positive (s9+s10) is counter-clockwise on this base.
        yaw_cmd = (float(s9) + float(s10)) / 2.0
        linear = (-float(s9) + float(s10)) / 2.0
        dist = 0.30 if linear >= 0.0 else -0.15
        total_yaw = math.radians(yaw_cmd / 700.0 * 35.0) * (0.30 / 0.45 if linear >= 0.0 else 1.0)
        # Backward prediction keeps the previous short reverse horizon.
        if linear >= 0.0 and turn_deg:
            remaining = math.radians(abs(float(turn_deg)))
            if float(turn_deg) * total_yaw > 0.0 and remaining < abs(total_yaw):
                ratio = remaining / abs(total_yaw)
                # Once aligned, the controller reduces steering. Continue the
                # remaining distance straight after the required heading change.
                steps = 9
                aligned_dist = dist * ratio
                yaw_end = math.copysign(remaining, total_yaw)
                for i in range(1, steps + 1):
                    length = dist * i / float(steps)
                    if length <= aligned_dist and abs(total_yaw) > 1e-6:
                        yaw = total_yaw * length / dist
                        px = length * math.sin(yaw) / yaw if abs(yaw) > 1e-6 else length
                        py = length * (1.0 - math.cos(yaw)) / yaw if abs(yaw) > 1e-6 else 0.0
                    else:
                        if abs(yaw_end) > 1e-6:
                            ax = aligned_dist * math.sin(yaw_end) / yaw_end
                            ay = aligned_dist * (1.0 - math.cos(yaw_end)) / yaw_end
                        else:
                            ax, ay = aligned_dist, 0.0
                        yaw = yaw_end
                        px = ax + (length - aligned_dist) * math.cos(yaw)
                        py = ay + (length - aligned_dist) * math.sin(yaw)
                    samples.append((px, py, yaw))
        if not samples:
            steps = 9
            for i in range(1, steps + 1):
                frac = i / float(steps)
                yaw = total_yaw * frac
                length = dist * frac
                if abs(yaw) > 1e-6:
                    px = length * math.sin(yaw) / yaw
                    py = length * (1.0 - math.cos(yaw)) / yaw
                else:
                    px, py = length, 0.0
                samples.append((px, py, yaw))

    candidates = []
    for source, seq in (("depth", points or []), ("lidar", lidar_points or [])):
        for p in seq:
            try:
                x, y = float(p[0]), float(p[1])
            except Exception:
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            r = math.hypot(x, y)
            if source == "lidar" and r < SWEEP_LIDAR_INNER_RADIUS_M:
                continue
            if spin and r > SWEEP_OUTER_RADIUS_M + 1e-9:
                continue
            if arc and r > SWEEP_OUTER_RADIUS_M + 0.50:
                continue
            candidates.append((x, y, source))

    hits = []
    trig = [(px, py, math.cos(yaw), math.sin(yaw)) for px, py, yaw in samples]
    for x, y, source in candidates:
        initial = _sweep_clearance(x, y)
        if initial <= 0.0:
            hits.append((0.0, x, y))
            continue
        for px, py, c, sn in trig:
            dx, dy = x - px, y - py
            xr = c * dx + sn * dy
            yr = -sn * dx + c * dy
            clearance = _sweep_clearance(xr, yr)
            if clearance <= SWEEP_MARGIN_M + 1e-9:
                # Moving farther away from an obstacle already inside the margin
                # is allowed, unless the physical base itself would touch it.
                if clearance < initial - 1e-6 or clearance <= 0.0:
                    hits.append((clearance, x, y))
                    break
    if not hits:
        return None
    hits.sort(key=lambda h: (round(_sweep_clearance(h[1], h[2]), 4), h[0]))
    return (round(hits[0][1], 3), round(hits[0][2], 3))


def depth_points_from_live(cam_live: Any) -> List[Tuple[float, float]]:
    if cam_live is None:
        return []
    # LiveFloorGuard stores its depth memory directly; older wrappers use .guard.
    mem = getattr(cam_live, "_depth_memory", None)
    if mem is None:
        guard = getattr(cam_live, "guard", None)
        mem = getattr(guard, "_depth_memory", None) if guard is not None else None
    if mem is None or not hasattr(mem, "robot_points"):
        return []
    try:
        source = getattr(mem, "sweep_points", None)
        pts = source() if callable(source) else mem.robot_points()
        return [(p[0], p[1]) for p in pts]
    except Exception:
        return []


def lidar_points_robot(polar_pts: Optional[Sequence[Sequence[float]]], arcs: bool = True) -> List[Tuple[float, float]]:
    """LiDAR points near the base. Arc checks discard points beyond their own reach."""
    outer = SWEEP_OUTER_RADIUS_M + (0.50 if arcs else 0.0)
    return [
        (x, y) for x, y in _sweep_lidar_all(polar_pts)
        if SWEEP_LIDAR_INNER_RADIUS_M <= math.hypot(x, y) <= outer + 1e-9
    ]


def sweep_straight_check(
    lidar_scan: Optional[Sequence[Sequence[float]]],
    depth_points: Sequence[Sequence[float]],
    direction: str,
    distance_m: float,
    camera_blocked: bool = False,
) -> Dict[str, Any]:
    """Check a straight escape against LiDAR and, going forward, depth obstacles."""
    if not lidar_scan:
        return {"clear": False, "reason": "lidar_unavailable", "obstacle": None}
    forward = direction == "forward"
    if forward and camera_blocked:
        return {"clear": False, "reason": "camera_obstacle", "obstacle": None}
    sign = 1.0 if forward else -1.0
    leading = SWEEP_FRONT_M if forward else -SWEEP_REAR_M
    trailing = SWEEP_REAR_M if forward else -SWEEP_FRONT_M
    sources = [("lidar", _sweep_lidar_all(lidar_scan)),
               ("depth", list(depth_points or []))]
    nearest = None
    for source, pts in sources:
        for p in pts:
            try:
                x, y = float(p[0]), float(p[1])
            except Exception:
                continue
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            u = sign * x
            # Leave 3 cm lateral clearance while allowing straight motion alongside
            # a shelf or past a shoe that is outside the wheel track.
            if abs(y) > SWEEP_HALF_WIDTH_M + 0.03:
                continue
            if u < trailing:
                continue
            if u <= leading + distance_m + SWEEP_MARGIN_M:
                gap = u - leading
                if nearest is None or abs(gap) < abs(nearest[0]):
                    nearest = (gap, x, y, source)
    if nearest is not None:
        return {"clear": False, "reason": nearest[3] + "_obstacle",
                "obstacle": [round(nearest[1], 3), round(nearest[2], 3)]}
    return {"clear": True, "reason": None, "obstacle": None}


def _sweep_shift(points: Sequence[Sequence[float]], displacement: float) -> List[Tuple[float, float]]:
    out = []
    for p in points or []:
        try:
            out.append((float(p[0]) - displacement, float(p[1])))
        except Exception:
            continue
    return out


def plan_sweep_escape(
    lidar_scan: Optional[Sequence[Sequence[float]]],
    depth_points: Sequence[Sequence[float]],
    s9: float,
    s10: float,
    turn_deg: float = 0.0,
    home_departure: bool = False,
    departure_robot: Optional[Sequence[float]] = None,
    camera_forward_blocked: bool = False,
    max_distance_m: float = SWEEP_ESCAPE_MAX_M,
) -> Dict[str, Any]:
    """Pure analysis: choose turn, straight forward, straight reverse, or abort."""
    lidar_turn = lidar_points_robot(lidar_scan)
    depth = list(depth_points or [])
    long_turn = abs(float(turn_deg or 0.0)) > 180.0
    hit = footprint_sweep_hit(depth, s9, s10, turn_deg=turn_deg, lidar_points=lidar_turn,
                              exact_angle=long_turn)
    cfg = _sweep_lidar_config()
    result: Dict[str, Any] = {
        "action": "turn",
        "hit_xy_robot": list(hit) if hit is not None else None,
        "corner_radius_m": round(SWEEP_CORNER_RADIUS_M, 3),
        "outer_radius_m": round(SWEEP_OUTER_RADIUS_M, 3),
        "lidar_mount_height_m": cfg.get("mount_height_m"),
        "lidar_points_in_annulus": len(lidar_turn),
        "home_departure": bool(home_departure),
    }
    if departure_robot is not None:
        result["home_departure_robot"] = [round(float(departure_robot[0]), 3), round(float(departure_robot[1]), 3)]
    if hit is None and not home_departure:
        return result

    limit = max(0.0, min(SWEEP_ESCAPE_MAX_M, float(max_distance_m)))
    directions: Dict[str, Any] = {}
    for direction in ("forward", "backward"):
        sign = 1.0 if direction == "forward" else -1.0
        info: Dict[str, Any] = {"clear": False, "distance_m": None}
        for i in range(1, 5):
            d = round(SWEEP_ESCAPE_STEP_M * i, 3)
            if d > limit + 1e-6:
                break
            if direction == "backward" and d > SHORT_REVERSE_MAX_M:
                break
            if direction == "backward":
                straight = safe_reverse_check(lidar_scan, depth, d)
            else:
                straight = sweep_straight_check(
                    lidar_scan, depth, direction, d,
                    camera_blocked=camera_forward_blocked,
                )
            if not straight["clear"]:
                info["blocked_reason"] = straight["reason"]
                info["obstacle"] = straight["obstacle"]
                break
            info["clear"] = True
            displacement = sign * d
            after = footprint_sweep_hit(
                _sweep_shift(depth, displacement), s9, s10, turn_deg=turn_deg,
                exact_angle=long_turn,
                lidar_points=[
                    p for p in _sweep_shift(_sweep_lidar_all(lidar_scan), displacement)
                    if SWEEP_LIDAR_INNER_RADIUS_M <= math.hypot(p[0], p[1]) <= SWEEP_OUTER_RADIUS_M + 0.50 + 1e-9
                ],
            )
            if after is None:
                info["distance_m"] = d
                break
        directions[direction] = info
    result["forward"] = directions["forward"]
    result["backward"] = directions["backward"]
    for direction in ("forward", "backward"):
        d = directions[direction]["distance_m"]
        if d is not None:
            result["action"] = direction
            result["distance_m"] = d
            result["sequence"] = [direction, "turn"]
            return result
    if hit is None:
        # An optional home departure must not prevent an otherwise clear turn.
        return result
    result["action"] = "abort"
    result["reason_de"] = side_sweep_reason_de(hit, result)
    return result


def side_sweep_reason_de(hit: Optional[Sequence[float]], details: Optional[Dict[str, Any]] = None) -> str:
    def cm(v: float) -> str:
        return "%d cm" % int(round(max(0.0, v) * 100.0))

    if hit is None:
        where = "Die Sensoren liefern keinen sicheren Weg zum Drehen."
    else:
        x, y = float(hit[0]), float(hit[1])
        lateral = _sweep_clearance(x, y)
        if abs(y) > SWEEP_HALF_WIDTH_M and SWEEP_REAR_M <= x <= SWEEP_FRONT_M:
            side = "links" if y > 0 else "rechts"
        elif x < SWEEP_REAR_M:
            side = "hinten"
            if y > SWEEP_HALF_WIDTH_M:
                side = "hinten links"
            elif y < -SWEEP_HALF_WIDTH_M:
                side = "hinten rechts"
        elif x > SWEEP_FRONT_M:
            side = "vorne"
            if y > SWEEP_HALF_WIDTH_M:
                side = "vorne links"
            elif y < -SWEEP_HALF_WIDTH_M:
                side = "vorne rechts"
        else:
            side = "links" if y > 0.05 else ("rechts" if y < -0.05 else ("vorne" if x >= 0 else "hinten"))
        where = (
            f"E.T. kann sich nicht drehen: {side} ist ein Hindernis "
            f"{cm(lateral)} vom Fahrgestell entfernt "
            f"({cm(math.hypot(x, y))} von der Radachse)."
        )
    extra = []
    details = details or {}
    for key, label in (("forward", "vorne"), ("backward", "hinten")):
        info = details.get(key)
        if not isinstance(info, dict) or info.get("distance_m") is not None:
            continue
        reason = info.get("blocked_reason")
        obs = info.get("obstacle")
        if reason == "lidar_unavailable":
            extra.append(f"{label}: keine aktuellen LiDAR-Daten")
        elif obs:
            extra.append(f"{label} blockiert nach {cm(_sweep_clearance(float(obs[0]), float(obs[1])))}")
        elif reason == "camera_obstacle":
            extra.append(f"{label}: die Kamera sieht ein Hindernis")
        elif info.get("clear"):
            checked = int(round((min(SHORT_REVERSE_MAX_M, SWEEP_ESCAPE_MAX_M)
                                  if key == "backward" else SWEEP_ESCAPE_MAX_M) * 100))
            extra.append(f"{label}: freier Fahrweg, aber innerhalb der geprüften {checked} cm "
                             f"keine freie Stelle für die ursprünglich geplante Drehung")
    suffix = (" " + "; ".join(extra) + ".") if extra else ""
    back = details.get("backward")
    if isinstance(back, dict) and back.get("clear"):
        return where + " Rückwärts wäre noch Platz, aber die bisherige Drehung war dort nicht frei." + suffix + " Ich habe angehalten."
    return where + " Kein sicherer Ausweg geradeaus oder rückwärts." + suffix + " Ich habe angehalten."


def _sweep_lidar_progress(reference: Sequence[Sequence[float]], current: Sequence[Sequence[float]],
                          direction: str) -> Optional[float]:
    """Estimate straight travel by aligning two LiDAR scans; None if unreliable."""
    ref = _sweep_lidar_all(reference)
    cur = _sweep_lidar_all(current)
    if len(ref) < 30 or len(cur) < 30:
        return None
    ref = [p for p in ref if math.hypot(p[0], p[1]) < 2.4]
    cur = [p for p in cur if math.hypot(p[0], p[1]) < 2.4]
    if len(ref) < 30 or len(cur) < 30:
        return None
    cell = 0.08
    grid: Dict[Tuple[int, int], List[Tuple[float, float]]] = {}
    for p in ref:
        grid.setdefault((int(math.floor(p[0] / cell)), int(math.floor(p[1] / cell))), []).append(p)
    stride = max(1, len(cur) // 70)
    cur = cur[::stride]
    sign = 1.0 if direction == "forward" else -1.0
    best = None
    for i in range(0, 36):
        d = i * 0.01
        cost = 0.0
        for x, y in cur:
            wx = x + sign * d
            gx, gy = int(math.floor(wx / cell)), int(math.floor(y / cell))
            nearest = 0.08 ** 2
            for ix in (gx - 1, gx, gx + 1):
                for iy in (gy - 1, gy, gy + 1):
                    for rx, ry in grid.get((ix, iy), ()):
                        q = (wx - rx) ** 2 + (y - ry) ** 2
                        if q < nearest:
                            nearest = q
            cost += math.sqrt(nearest)
        cost /= len(cur)
        if best is None or cost < best[0] - 1e-6:
            best = (cost, d)
    if best is None or best[0] > 0.035:
        return None
    return best[1]


def execute_sweep_escape(
    plan: Dict[str, Any],
    *,
    read_scan: Callable[[], Any],
    read_depth: Callable[[], Any],
    set_wheels: Callable[[int, int], None],
    integrate: Callable[[], float],
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    motion: Callable[[int, int], None],
    turn_command: Callable[[], Tuple[float, float, float]],
    abort: Optional[Callable[[], bool]] = None,
    camera: Optional[Callable[[], bool]] = None,
    guard: Optional[Callable[[str], Dict[str, Any]]] = None,
    health: Optional[Callable[[int, int], Optional[Dict[str, Any]]]] = None,
    timed_out: Optional[Callable[[], bool]] = None,
) -> Dict[str, Any]:
    """Execute a planned escape in small, sensor-checked straight steps."""
    direction = plan["action"]
    total = 0.0
    steps = []
    last_hit = plan.get("hit_xy_robot")
    current_plan = plan

    def stop() -> None:
        try:
            set_wheels(0, 0)
        finally:
            motion(0, 0)

    def result(status: str, **kw: Any) -> Dict[str, Any]:
        out = {"status": status, "direction": direction, "moved_m": round(total, 3), "steps": steps}
        out.update(kw)
        return out

    def blocked(hit: Any, details: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        chosen = list(hit) if hit is not None else (list(last_hit) if last_hit is not None else None)
        return result("blocked", hit_xy_robot=chosen, reason_de=side_sweep_reason_de(chosen, details))

    tried = {direction}
    try:
        while total < SWEEP_ESCAPE_MAX_M - 0.005:
            if abort is not None and abort():
                return result("abort", stopped_by="et_stop")
            if timed_out is not None and timed_out():
                return result("abort", stopped_by="wall_timeout")
            sign = 1 if direction == "forward" else -1
            remaining = SWEEP_ESCAPE_MAX_M - total
            step_len = min(SWEEP_ESCAPE_STEP_M, remaining)

            scan = read_scan()
            cam_blocked = bool(camera()) if (camera is not None and direction == "forward") else False
            depth = read_depth()
            if direction == "backward":
                step_len = min(step_len, max(0.0, SHORT_REVERSE_MAX_M - total))
                if step_len <= 0.005:
                    stop()
                    return blocked(last_hit, current_plan)
                straight = safe_reverse_check(scan, depth, step_len, guard=guard)
            else:
                straight = sweep_straight_check(scan, depth, direction, step_len, camera_blocked=cam_blocked)
            guard_bad = False
            if guard is not None:
                try:
                    g = guard(direction)
                    guard_bad = g.get("state") != "clear"
                except Exception:
                    guard_bad = True
            if not straight["clear"] or guard_bad:
                integrate()
                stop()
                a, b, angle = turn_command()
                hit = footprint_sweep_hit(depth, a, b, turn_deg=angle, lidar_points=lidar_points_robot(scan)) if scan else last_hit
                if scan and hit is None:
                    return result("clear")
                # Try the other direction only if the current one became blocked.
                other = "backward" if direction == "forward" else "forward"
                alt = plan_sweep_escape(
                    scan, depth, a, b, turn_deg=angle,
                    camera_forward_blocked=cam_blocked,
                    max_distance_m=SWEEP_ESCAPE_MAX_M - total,
                )
                if alt.get("action") == other and other not in tried:
                    direction = other
                    tried.add(other)
                    continue
                return blocked(hit, alt)

            moved = 0.0
            reference_scan = scan
            step_start = clock()
            integrate()
            poll = 0.05
            last_sensor = step_start
            interrupted = False
            while moved < step_len - 1e-4:
                if abort is not None and abort():
                    return result("abort", stopped_by="et_stop")
                if timed_out is not None and timed_out():
                    return result("abort", stopped_by="wall_timeout")
                elapsed = clock() - step_start
                if elapsed > 12.0:
                    integrate()
                    stop()
                    return blocked(last_hit, current_plan)
                speed = int(round(SWEEP_ESCAPE_SPEED * min(1.0, max(0.55, 0.55 + elapsed / 0.5 * 0.45))))
                w9, w10 = (-speed, speed) if sign > 0 else (speed, -speed)
                set_wheels(w9, w10)
                motion(w9, w10)
                sleep(poll)
                ds = abs(float(integrate()))
                moved += ds
                total += ds
                if health is not None:
                    fault = health(w9, w10)
                    if fault:
                        return result("abort", stopped_by="wheel_health_stop", wheel_fault=fault)
                if clock() - last_sensor >= 0.15:
                    last_sensor = clock()
                    scan = read_scan()
                    if scan:
                        measured = _sweep_lidar_progress(reference_scan, scan, direction)
                        if measured is not None and measured > moved + 0.01:
                            total += measured - moved
                            moved = measured
                    depth = read_depth()
                    ahead = max(0.0, step_len - moved)
                    if direction == "backward":
                        chk = safe_reverse_check(scan, depth, min(ahead, step_len), guard=guard)
                    else:
                        chk = sweep_straight_check(scan, depth, direction, min(ahead, step_len), camera_blocked=False)
                    if guard is not None:
                        try:
                            g = guard(direction)
                            if g.get("state") != "clear":
                                chk = {"clear": False, "reason": "lidar_guard", "obstacle": None}
                        except Exception:
                            chk = {"clear": False, "reason": "lidar_unavailable", "obstacle": None}
                    if not chk["clear"]:
                        interrupted = True
                        break
            stop()
            steps.append({"direction": direction, "moved_m": round(moved, 3)})

            scan = read_scan()
            cam_blocked = bool(camera()) if camera is not None else False
            depth = read_depth()
            if not scan:
                return blocked(last_hit, {"forward": {"clear": False, "reason": "lidar_unavailable"}})
            a, b, angle = turn_command()
            hit = footprint_sweep_hit(depth, a, b, turn_deg=angle, lidar_points=lidar_points_robot(scan))
            if hit is None:
                return result("clear")
            last_hit = list(hit)
            remaining = SWEEP_ESCAPE_MAX_M - total
            current_plan = plan_sweep_escape(
                scan, depth, a, b, turn_deg=angle,
                camera_forward_blocked=cam_blocked,
                max_distance_m=max(0.0, remaining),
            )
            if interrupted:
                other = "backward" if direction == "forward" else "forward"
                if current_plan.get("action") in (direction, other) and (
                    current_plan.get("action") == direction or other not in tried
                ):
                    direction = current_plan["action"]
                    tried.add(direction)
                    continue
                return blocked(hit, current_plan)
            # Continue in the current direction while it still leads to a clear turn.
            same = current_plan.get(direction, {})
            if same.get("distance_m") is None:
                alt_action = current_plan.get("action")
                if alt_action in ("forward", "backward") and alt_action not in tried:
                    direction = alt_action
                    tried.add(direction)
                else:
                    return blocked(hit, current_plan)
        return blocked(last_hit, current_plan)
    finally:
        try:
            set_wheels(0, 0)
        finally:
            motion(0, 0)


SHORT_REVERSE_MAX_M = 0.30


def _clean_nav_points(scan, depth=(), resolution=0.025, radius=2.5):
    cells = {}
    for p in list(_sweep_lidar_all(scan) if scan else []) + list(depth or []):
        try:
            x, y = float(p[0]), float(p[1])
        except Exception:
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if math.hypot(x, y) > radius:
            continue
        cells[(int(round(x / resolution)), int(round(y / resolution)))] = (x, y)
    return list(cells.values())


def reverse_memory_points(cam_live):
    """All remembered depth obstacles, including confirmed rear-side cells."""
    out = list(depth_points_from_live(cam_live))
    if cam_live is None:
        return out
    mem = getattr(cam_live, "_depth_memory", None)
    if mem is None:
        mem = getattr(getattr(cam_live, "guard", None), "_depth_memory", None)
    if mem is not None and hasattr(mem, "robot_points"):
        try:
            for p in mem.robot_points():
                if len(p) < 3 or int(p[2]) >= 2:
                    q = (float(p[0]), float(p[1]))
                    out.append(q)
        except Exception:
            # Caller treats an explicit failure as a blocked reverse.
            raise
    return out


def safe_reverse_check(scan, depth, distance_m=0.15, guard=None):
    """Only a short straight reverse with observed rear LiDAR and clear memory."""
    if not scan:
        return {"clear": False, "reason": "lidar_unavailable", "obstacle": None}
    cfg = _sweep_lidar_config()
    rear = 0
    for p in scan:
        try:
            a, d = float(p[0]), float(p[1])
        except Exception:
            continue
        if not (math.isfinite(a) and math.isfinite(d)) or d < SWEEP_LIDAR_INNER_RADIUS_M:
            continue
        if abs(normalize_deg(a)) < 135.0 or is_lidar_self_hit(a, d):
            continue
        masked = False
        for sec in cfg.get("masked_sectors_deg") or []:
            try:
                if _angle_in_sector(a, float(sec[0]), float(sec[1])):
                    masked = True
                    break
            except Exception:
                continue
        if not masked:
            rear += 1
    if rear < 2:
        return {"clear": False, "reason": "rear_lidar_unobserved", "obstacle": None}
    if guard is not None:
        try:
            g = guard("backward")
            if not isinstance(g, dict) or g.get("state") != "clear":
                return {"clear": False, "reason": "rear_lidar_guard", "obstacle": None}
        except Exception:
            return {"clear": False, "reason": "rear_lidar_guard", "obstacle": None}
    return sweep_straight_check(scan, list(depth or []), "backward", max(0.0, float(distance_m)))


def forward_course_length(points, angle_deg, horizon=1.20, half_width=None):
    """Free travel of the chassis along a straight heading in the robot frame."""
    hw = SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M if half_width is None else float(half_width)
    a = math.radians(float(angle_deg))
    c, s = math.cos(a), math.sin(a)
    free = float(horizon)
    for x, y in points:
        u = c * x + s * y
        v = -s * x + c * y
        if abs(v) <= hw and u > -0.05:
            # Side points that the current chassis already passes are not ahead.
            if u <= SWEEP_FRONT_M and abs(y) > SWEEP_HALF_WIDTH_M and x <= SWEEP_FRONT_M:
                # Check whether travelling in this direction actually approaches it.
                closer = _sweep_clearance(x - u * 0.0, y)
                nx = x - 0.10 * c
                ny = y - 0.10 * s
                if _sweep_clearance(nx, ny) >= closer - 1e-6:
                    continue
            free = min(free, max(0.0, u - SWEEP_FRONT_M))
    return free


def _observe_forward_gaps_radial(scan, depth=(), target_deg=0.0, min_travel=0.50,
                         extra_block=None):
    """Find forward gaps from live 360-degree LiDAR plus depth memory.

    Returns gaps ordered by observed width, widest first. No LiDAR -> no gaps.
    """
    if not scan:
        return []
    points = _clean_nav_points(scan, depth)
    if extra_block:
        points.extend(list(extra_block))
    target = normalize_deg(float(target_deg or 0.0))
    samples = []
    for ang in range(-80, 81, 5):
        # Do not choose a gap that leads away from a target which is behind;
        # large initial turns are handled by rotating in place first.
        if abs(normalize_deg(ang - target)) > 110.0:
            samples.append((ang, 0.0))
            continue
        samples.append((ang, forward_course_length(points, ang)))
    groups = []
    cur = []
    for ang, free in samples:
        if free >= min_travel:
            cur.append((ang, free))
        elif cur:
            groups.append(cur)
            cur = []
    if cur:
        groups.append(cur)

    gaps = []
    for group in groups:
        best = None
        for ang, free in group:
            a = math.radians(ang)
            c, s = math.cos(a), math.sin(a)
            reach = min(0.90, max(0.50, free + SWEEP_FRONT_M))
            left, right = 1.5, 1.5
            for x, y in points:
                u = c * x + s * y
                v = -s * x + c * y
                if 0.15 <= u <= reach + 0.15:
                    if v >= 0.0:
                        left = min(left, v)
                    else:
                        right = min(right, -v)
            width = left + right
            center = min(left, right)
            if center < SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M:
                continue
            deviation = abs(normalize_deg(ang - target))
            # Prefer width, but stay near the centre of the gap and roughly
            # toward the destination. Far-off gaps losing every route are penalized.
            # Within one gap, prefer a small correction that keeps a safe
            # distance from both sides instead of turning to the gap's edge.
            score = (0.35 * min(width, 1.2) + 2.0 * min(center, 0.75)
                     - 0.012 * deviation - 0.003 * abs(ang))
            item = {
                "angle_deg": float(ang),
                "width_m": round(float(width), 3),
                "center_clearance_m": round(float(center), 3),
                "free_m": round(float(free), 3),
                "distance_m": round(min(0.70, max(0.35, free)), 3),
                "score": round(float(score), 4),
            }
            if best is None or item["score"] > best["score"]:
                best = item
        if best is not None:
            best["from_deg"] = float(group[0][0])
            best["to_deg"] = float(group[-1][0])
            gaps.append(best)
    # Between distinct gaps, prefer the widest observed passage toward the goal.
    gaps.sort(key=lambda g: (
        min(g["width_m"], 2.0)
        + 0.5 * min(g["center_clearance_m"], 0.8)
        - 0.012 * abs(normalize_deg(g["angle_deg"] - target))
    ), reverse=True)
    return gaps


def observe_forward_gaps(scan, depth=(), target_deg=0.0, min_travel=0.50, extra_block=None):
    if not scan:
        return []
    points=_clean_nav_points(scan,depth)
    if extra_block: points.extend(list(extra_block))
    target=normalize_deg(float(target_deg or 0))
    hw=SWEEP_HALF_WIDTH_M+SWEEP_MARGIN_M

    # Examine transverse slices ahead. The reference direction follows the
    # requested route when that route is in front of the robot.
    ref=target if abs(target)<=60 else 0.0
    cr,sr=math.cos(math.radians(ref)),math.sin(math.radians(ref))
    local=[(cr*x+sr*y,-sr*x+cr*y) for x,y in points]

    best_gaps=[]
    # Start at the nearest relevant obstacles and inspect several depths.
    ahead=[u for u,v in local if .45<=u<=1.35 and abs(v)<=1.2]
    slices=[]
    if ahead:
        nearest=min(ahead)
        for d in (nearest, .8, 1.0, 1.2):
            d=max(.65,min(1.2,d))
            if all(abs(d-q)>.08 for q in slices):
                slices.append(d)
    else:
        slices=[1.0]

    def at_slice(D):
        # Obstacles around this slice and between the robot and the slice.
        band=sorted(v for u,v in local if max(.35,D-.22)<=u<=D+.22 and abs(v)<=2.5)
        intervals=[]
        lower=-2.5
        clusters=[]
        for v in band:
            if clusters and v-clusters[-1][1]<=.16:
                clusters[-1][1]=v
            else:
                clusters.append([v,v])
        upper=2.5
        for c0,c1 in clusters:
            intervals.append((lower,c0))
            lower=max(lower,c1)
        intervals.append((lower,upper))
        gaps=[]
        for lo,hi in intervals:
            vals=[]
            lat=-2.0
            while lat<=2.0001:
                if lo+hw<=lat<=hi-hw:
                    vals.append(lat)
                lat+=.05
            best=None
            for lat in vals:
                ang=normalize_deg(ref+math.degrees(math.atan2(lat,D)))
                if abs(ang)>75:continue
                free=forward_course_length(points,ang,horizon=1.6)
                if free<min_travel:continue
                # Distance to actual enclosing boundaries, capped for open sides.
                left=min(1.5,hi-lat);right=min(1.5,lat-lo)
                center=min(left,right)
                width=left+right
                deviation=abs(normalize_deg(ang-target))
                score=(2.0*min(center,.70)+.25*min(width,1.6)
                       -.012*deviation-.004*abs(ang))
                item={"angle_deg":float(round(ang,2)),"width_m":round(width,3),
                      "center_clearance_m":round(center,3),"free_m":round(min(free,1.2),3),
                      "distance_m":round(min(.7,max(.35,free)),3),"score":round(score,4)}
                if best is None or item["score"]>best["score"]:best=item
            if best:
                best["from_deg"]=float(round(max(-80,normalize_deg(ref+math.degrees(math.atan2(lo,D)))),2))
                best["to_deg"]=float(round(min(80,normalize_deg(ref+math.degrees(math.atan2(hi,D)))),2))
                gaps.append(best)
        return gaps

    # Prefer the first slice containing obstacles, where distinct openings appear.
    selected=None
    for D in slices:
        g=at_slice(D)
        if not g:continue
        if selected is None:
            selected=g
        # A slice that reveals multiple passages is more informative.
        if len(g)>len(selected):
            selected=g
        if len(g)>=2:
            break
    gaps=selected or []
    if not gaps:
        return _observe_forward_gaps_radial(scan, depth, target_deg=target_deg,
                                            min_travel=min_travel, extra_block=extra_block)
    gaps.sort(key=lambda g:(min(g["width_m"],2)+.5*min(g["center_clearance_m"],.8)
              -.012*abs(normalize_deg(g["angle_deg"]-target))),reverse=True)
    return gaps

def navigation_timeout_limit(requested_s, route_m, now, t0, last_progress_t):
    """Normal drives continue while making progress; short explicit test limits stay fixed."""
    if float(requested_s) < 120.0:
        return float(requested_s)
    return min(360.0, max(0.0, float(last_progress_t) - float(t0)) + 45.0)


def directed_turn_deg(error_deg: float, sign: int) -> float:
    """Positive angular distance from the current heading to a target, in one direction."""
    e = normalize_deg(float(error_deg))
    return (e % 360.0) if sign > 0 else ((-e) % 360.0)


def choose_sweep_alternative(
    scan: Optional[Sequence[Sequence[float]]],
    depth: Sequence[Sequence[float]],
    s9: float,
    s10: float,
    turn_deg: float,
    mode: str,
    *,
    camera_blocked: bool = False,
    guard: Optional[Callable[[str], Dict[str, Any]]] = None,
    home: Optional[Dict[str, Any]] = None,
    reverse_only: bool = False,
    allow_reverse: bool = True,
    partial_exhausted: bool = False,
) -> Optional[Dict[str, Any]]:
    """Find a safe alternative to a blocked turn without changing the goal.

    Returns wheel commands for one control tick, or an arrival for home docking.
    """
    if not scan:
        return None
    lp = lidar_points_robot(scan)
    depth = list(depth or [])

    def guard_ok(direction: str) -> bool:
        if guard is None:
            return True
        try:
            g = guard(direction)
            return isinstance(g, dict) and g.get("state") == "clear"
        except Exception:
            return False

    def motion(kind: str, a: int, b: int, direction: str,
               angle: float = 0.0, distance: float = 0.15) -> Optional[Dict[str, Any]]:
        if direction == "forward" and camera_blocked:
            return None
        if direction == "backward":
            if not allow_reverse and not (home is not None and kind == "home_reverse_straight"):
                return None
            if int(a) != -int(b) or a < 0:
                return None
            if not safe_reverse_check(scan, depth, distance, guard=guard)["clear"]:
                return None
        if direction == "forward":
            # Never use a forward alternative to close in on a low obstacle
            # directly in front of the chassis.
            for q in depth:
                try:
                    qx, qy = float(q[0]), float(q[1])
                except Exception:
                    continue
                if (abs(qy) <= SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M
                        and 0.0 < qx <= SWEEP_FRONT_M + 0.20):
                    return None
        if direction in ("forward", "backward") and not guard_ok(direction):
            return None
        if a * b > 0:
            if footprint_sweep_hit(depth, a, b, turn_deg=angle, lidar_points=lp,
                                   exact_angle=True) is not None:
                return None
        elif abs(abs(a) - abs(b)) <= 80:
            if not sweep_straight_check(scan, depth, direction, distance,
                                        camera_blocked=camera_blocked if direction == "forward" else False)["clear"]:
                return None
        else:
            if footprint_sweep_hit(depth, a, b, turn_deg=angle, lidar_points=lp,
                                   exact_angle=True) is not None:
                return None
        return {"kind": kind, "s9": int(a), "s10": int(b),
                "guard_dir": direction, "turn_deg": round(float(angle), 2)}

    if home is not None and not reverse_only:
        hd = float(home["dist"])
        hy = float(home["yaw_err"])
        hb = float(home["bearing"])
        ptol = float(home.get("pos_tol", 0.06))
        ytol = max(15.0, float(home.get("yaw_tol", 6.0)))
        if abs(hy) <= ytol and hd <= max(ptol, 0.12):
            if hd <= ptol:
                return {"kind": "home_skip_alignment", "arrived": True}
            # Close to home and facing the saved direction: finish straight.
            if abs(hb) >= 150.0:
                m = motion("home_reverse_straight", 400, -400, "backward",
                           distance=max(0.03, min(0.15, hd)))
                if m:
                    return m
            elif abs(hb) <= 30.0:
                m = motion("home_forward_straight", -400, 400, "forward",
                           distance=max(0.03, min(0.15, hd)))
                if m:
                    return m
            # Already essentially at home and facing the saved direction.
            return {"kind": "home_accept_nearby", "arrived": True}
        if hd <= 0.40 and abs(hy) <= 25.0 and abs(hb) >= 155.0:
            m = motion("home_reverse_straight", 400, -400, "backward",
                       distance=max(0.03, min(0.15, hd)))
            if m:
                return m

    spin = s9 * s10 > 0
    linear = (-float(s9) + float(s10)) / 2.0
    yaw_cmd = (float(s9) + float(s10)) / 2.0
    angle = float(turn_deg or 0.0)

    if not reverse_only:
        if not spin and linear > 0:
            # Keep driving along a gentler curve, then straight if the target is ahead.
            base = min(500.0, max(350.0, abs(linear)))
            target = angle if angle else math.copysign(abs(yaw_cmd) / 14.0, yaw_cmd)
            if yaw_cmd * target > 0:
                for frac in (0.65, 0.4, 0.25):
                    delta = (1.0 if yaw_cmd > 0 else -1.0) * max(50.0, abs(yaw_cmd) * frac)
                    delta = min(abs(delta), 200.0) * (1.0 if yaw_cmd > 0 else -1.0)
                    if abs(delta) < abs(yaw_cmd):
                        m = motion("gentle_arc", int(-base + delta), int(base + delta),
                                   "forward", angle=target if abs(target) > 0.1 else 0.0)
                        if m:
                            return m
        # The requested curve may lead into an obstacle on one side. Steer
            # forward into the free side instead of backing up and retrying.
            blocked = footprint_sweep_hit(depth, s9, s10, turn_deg=angle, lidar_points=lp)
            if blocked is not None and abs(blocked[1]) > 0.05:
                free_sign = -1 if blocked[1] > 0 else 1
            else:
                gaps = observe_forward_gaps(scan, depth, target_deg=angle)
                free_sign = (1 if gaps[0]["angle_deg"] >= 0 else -1) if gaps else (1 if angle >= 0 else -1)
            preferred_signs = [free_sign, -free_sign]
            gaps_now = observe_forward_gaps(scan, depth, target_deg=angle)
            if gaps_now and abs(gaps_now[0]["angle_deg"]) >= 10.0:
                gap_sign = 1 if gaps_now[0]["angle_deg"] > 0 else -1
                # Only switch preference if the requested side is actually blocked.
                if blocked is not None and gap_sign * blocked[1] < 0:
                    preferred_signs = [gap_sign, -gap_sign]
            for idx_sign, fs in enumerate(preferred_signs[:1]):
                for delta in (150, 220, 100):
                    d = fs * delta
                    m = motion("free_side_arc", -500 + d, 500 + d, "forward",
                               angle=fs * 20.0)
                    if m:
                        m["side"] = "left" if fs > 0 else "right"
                        return m

            if abs(angle) <= 35.0 and angle != 0.0:
                m = motion("straight", -int(base), int(base), "forward", distance=0.30)
                if m:
                    return m

        if not spin and linear < 0 and abs(angle) <= 35.0 and home is not None:
            m = motion("reverse_straight", 400, -400, "backward")
            if m:
                return m

        if spin:
            sign = 1 if s9 > 0 else -1
            remaining = directed_turn_deg(angle, sign) if angle else 0.0
            # A locked turn near +/-180 degrees can take the long way round.
            if remaining > 180.0 and abs(angle) < 135.0:
                remaining = abs(angle)
            if mode == "spin_to_bearing" and 0.0 < remaining <= 120.0:
                for delta in (250, 180, 100):
                    d = sign * delta
                    m = motion("forward_arc", -500 + d, 500 + d, "forward",
                               angle=sign * remaining)
                    if m:
                        return m
    if spin and not reverse_only and mode == "spin_to_bearing" and 35.0 < abs(angle) <= 65.0 and angle * s9 > 0:
        # A small turn that makes a forward curve possible is useful immediately.
        sign = 1 if s9 > 0 else -1
        remaining = abs(angle)
        for inc in (30.0, 20.0, 10.0):
            if remaining - inc <= 35.0 and remaining > inc:
                m = motion("partial_turn", sign * 450, sign * 450, "turn", angle=sign * inc)
                if m:
                    return m

    if spin and reverse_only:
        sign = 1 if s9 > 0 else -1
        remaining = directed_turn_deg(angle, sign) if angle else 0.0
        if remaining > 180.0 and abs(angle) < 135.0:
            remaining = abs(angle)
        # Smaller increments: each tick is rechecked by the controller.
        for inc in (30.0, 20.0, 10.0):
            if partial_exhausted or remaining <= inc:
                continue
            m = motion("partial_turn", sign * 450, sign * 450, "turn", angle=sign * inc)
            if m:
                return m
        if remaining > 0.0:
            other = -sign
            long_angle = other * (360.0 - remaining)
            if abs(long_angle) <= 270.0:
                m = motion("opposite_turn", other * 700, other * 700, "turn", angle=long_angle)
                if m:
                    m["turn_sign"] = other
                    return m

    # Before reversing, a blocked rotation can still use a checked forward arc
    # toward the widest observed gap.
    if spin and not reverse_only and mode == "spin_to_bearing":
        for gap in observe_forward_gaps(scan, depth, target_deg=angle)[:2]:
            ga = float(gap["angle_deg"])
            if abs(ga) < 5.0:
                m = motion("straight", -450, 450, "forward", distance=0.20)
            else:
                fs = 1 if ga > 0 else -1
                d = fs * (220 if abs(ga) >= 20.0 else 150)
                m = motion("free_side_arc", -500 + d, 500 + d, "forward", angle=ga)
                if m:
                    m["side"] = "left" if fs > 0 else "right"
            if m:
                return m

    if allow_reverse and (reverse_only or not (home is not None and float(home["dist"]) <= 0.12)):
        # Last resort only: a short, straight reverse. Never reverse along an arc.
        m = motion("reverse_straight", 400, -400, "backward", distance=0.15)
        if m:
            return m
    return None


def stationary_sweep_analysis(
    destination: str = "vor_kueche",
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    pose: Optional[Sequence[float]] = None,
) -> Dict[str, Any]:
    """Read-only analysis of leaving the current position. Never commands motors."""
    scan_data = fetch_lidar_scan(url=lidar_url, timeout_s=1.0)
    scan = scan_data.get("points") or []
    with open(map_graph_path, "r", encoding="utf-8") as fh:
        graph = json.load(fh)
    wps = graph.get("waypoints") or {}
    name = resolve_waypoint_name(destination, wps)
    if name not in wps:
        raise ValueError("Unknown waypoint: %s" % destination)
    gp = wps[name].get("pose") or {}
    goal = (float(gp.get("x_m", 0.0)), float(gp.get("y_m", 0.0)))
    if pose is None:
        saved = load_last_pose()
        if saved is None:
            raise ValueError("No saved pose")
        pose = (float(saved["x_m"]), float(saved["y_m"]), float(saved["yaw_deg"]))
    rx, ry, yaw = [float(v) for v in pose]
    fm = FloorMap.load(floor_map_path)
    dep = None
    target = goal
    if fm is not None:
        dep = compute_home_departure_waypoint(fm, (rx, ry), goal)
        plan = plan_path_astar(fm, (rx, ry), goal)
        if plan.get("ok") and len(plan.get("waypoints") or []) > 1:
            w = plan["waypoints"][1]
            target = (float(w["x_m"]), float(w["y_m"]))
    _, bearing, _ = compute_goal_deltas(rx, ry, yaw, target[0], target[1], yaw)
    sign = 1.0 if bearing >= 0 else -1.0
    s9 = s10 = sign * DRIVE_SPEED_TURN

    depth = []
    depth_info: Dict[str, Any] = {"available": False}
    try:
        import et_realsense
        import et_depth_corridor
        cfg = et_realsense.load_camera_config()
        latest, legacy = et_depth_corridor.fetch(cfg)
        if latest is not None:
            analysis = et_depth_corridor.analyze(latest, cfg)
            depth = [(o[0], o[1]) for o in analysis.get("obstacles", [])]
            depth_info = {"available": True, "obstacles": len(depth), "seq": latest.get("seq")}
        elif legacy is not None:
            depth_info = {"available": False, "legacy": True}
    except Exception as exc:
        depth_info = {"available": False, "error": str(exc)}

    dep_robot = None
    if dep is not None:
        _, db, _ = compute_goal_deltas(rx, ry, yaw, dep[0], dep[1], yaw)
        dd = math.hypot(dep[0] - rx, dep[1] - ry)
        dep_robot = (dd * math.cos(math.radians(db)), dd * math.sin(math.radians(db)))
    at_home = math.hypot(rx, ry) <= HOME_DEPARTURE_RADIUS_M
    result = plan_sweep_escape(scan, depth, s9, s10, turn_deg=bearing,
                               home_departure=at_home, departure_robot=dep_robot)
    result.update({
        "stationary": True,
        "destination": name,
        "pose": [rx, ry, yaw],
        "bearing_deg": round(bearing, 2),
        "depth": depth_info,
        "forward_escape_possible": (result.get("forward") or {}).get("distance_m") is not None,
        "home_departure_xy": list(dep) if dep is not None else None,
    })
    return result


def footprint_corridor_check_marker_escape() -> None:
    return None


def footprint_corridor_check_marker() -> None:
    return None


def footprint_corridor_check(
    polar_pts: Sequence[Sequence[float]],
    direction: str = "forward",
    half_width_m: float = CORRIDOR_HALF_WIDTH_M,
    ahead_m: float = CORRIDOR_AHEAD_M,
    front_stop_x_m: float = CORRIDOR_FRONT_STOP_X_M,
) -> Dict[str, Any]:
    """Rectangular corridor check in the robot frame (points: [angle_deg, dist_m, ...]).

    Detects obstacles beside the wheels / at the front corners that a narrow forward
    cone can miss. Returns state clear | slow | blocked plus a steering suggestion
    (steer_deg > 0 = steer left, < 0 = steer right).
    """
    sign = 1.0 if direction != "backward" else -1.0
    left_min: Optional[float] = None    # nearest lateral distance on the left side
    right_min: Optional[float] = None
    front_min_x: Optional[float] = None
    inside = 0
    ahead_inside = 0
    side_hits = {"left": 0, "right": 0}
    for p in polar_pts or []:
        try:
            ang = math.radians(float(p[0]))
            d = float(p[1])
        except Exception:
            continue
        if not (math.isfinite(ang) and math.isfinite(d)) or d < CORRIDOR_SELF_MIN_RANGE_M or d > 3.0:
            continue
        if is_lidar_self_hit(float(p[0]), d):
            continue
        x = sign * d * math.cos(ang)
        y = sign * d * math.sin(ang)
        if x < -CORRIDOR_BEHIND_M or x > ahead_m:
            continue
        ay = abs(y)
        if ay <= half_width_m:
            inside += 1
            # Points beside the axle (x < CORRIDOR_AHEAD_MIN_X_M) are not "in front":
            # a side wall alongside E.T. or a leaked self reflection (front_x_m ~0.006)
            # must not trigger corner steering or a corridor block.
            if x >= CORRIDOR_AHEAD_MIN_X_M:
                ahead_inside += 1
                if front_min_x is None or x < front_min_x:
                    front_min_x = x
                if y >= 0:
                    side_hits["left"] += 1
                else:
                    side_hits["right"] += 1
        elif ay <= half_width_m + CORRIDOR_SIDE_BAND_M + 0.10:
            if y > 0:
                if left_min is None or ay < left_min:
                    left_min = ay
            else:
                if right_min is None or ay < right_min:
                    right_min = ay
    res: Dict[str, Any] = {
        "state": "clear",
        "inside_points": inside,
        "front_x_m": round(front_min_x, 3) if front_min_x is not None else None,
        "left_side_m": round(left_min, 3) if left_min is not None else None,
        "right_side_m": round(right_min, 3) if right_min is not None else None,
        "steer_deg": 0.0,
        "speed_scale": 1.0,
    }
    if ahead_inside >= CORRIDOR_MIN_AHEAD_POINTS and front_min_x is not None and front_min_x < float(front_stop_x_m):
        # obstacle inside the footprint corridor ahead: steer toward the freer side if it is
        # only a corner beside the wheels, otherwise stop.
        if side_hits["left"] > 0 and side_hits["right"] == 0:
            res.update(state="slow", steer_deg=-12.0, speed_scale=0.6, reason="corner_left")
        elif side_hits["right"] > 0 and side_hits["left"] == 0:
            res.update(state="slow", steer_deg=12.0, speed_scale=0.6, reason="corner_right")
        else:
            res.update(state="blocked", reason="corridor_blocked")
        return res
    steer = 0.0
    scale = 1.0
    if left_min is not None and left_min < CORRIDOR_SIDE_SLOW_M and (right_min is None or left_min < right_min - 0.02):
        steer = -10.0 * (CORRIDOR_SIDE_SLOW_M - left_min) / 0.10
        scale = 0.75
        res["reason"] = "side_left_close"
    elif right_min is not None and right_min < CORRIDOR_SIDE_SLOW_M and (left_min is None or right_min < left_min - 0.02):
        steer = 10.0 * (CORRIDOR_SIDE_SLOW_M - right_min) / 0.10
        scale = 0.75
        res["reason"] = "side_right_close"
    if steer != 0.0:
        res.update(state="slow", steer_deg=round(max(-15.0, min(15.0, steer)), 2), speed_scale=scale)
    return res


def doorway_lidar_centering(
    polar_pts: Sequence[Sequence[float]],
    max_side_m: float = 0.85,
    min_side_m: float = 0.22,
) -> Optional[Dict[str, Any]]:
    """Live LiDAR left/right equalization in a doorway (forward motion).

    Returns a gentle steering trim (steer_deg > 0 = steer left, < 0 = steer right)
    when both door jambs / walls are visible on left and right.
    """
    left_d: Optional[float] = None
    right_d: Optional[float] = None
    for p in polar_pts or []:
        try:
            ang = math.radians(float(p[0]))
            d = float(p[1])
        except Exception:
            continue
        if not (math.isfinite(ang) and math.isfinite(d)) or d < CORRIDOR_SELF_MIN_RANGE_M or d > 2.0:
            continue
        # Same self-reflection and configured near masks as corridor check and near-wall escape.
        if is_lidar_self_hit(float(p[0]), d):
            continue
        x = d * math.cos(ang)
        y = d * math.sin(ang)
        if x < -0.15 or x > 0.65:
            continue
        ay = abs(y)
        if ay < min_side_m or ay > max_side_m:
            continue
        if y > 0:
            if left_d is None or ay < left_d:
                left_d = ay
        else:
            if right_d is None or ay < right_d:
                right_d = ay
    if left_d is None or right_d is None:
        return None
    asym = left_d - right_d  # > 0 -> more space on left -> steer left (+deg)
    if abs(asym) <= 0.03:
        return {"left_m": round(left_d, 3), "right_m": round(right_d, 3), "steer_deg": 0.0}
    steer = max(-10.0, min(10.0, asym * 22.0))
    return {"left_m": round(left_d, 3), "right_m": round(right_d, 3), "steer_deg": round(steer, 2)}


def apply_corridor_to_wheels(s9: int, s10: int, corridor: Dict[str, Any]) -> Tuple[int, int]:
    """Slow down and add a differential steering bias away from a close side obstacle.

    Forward convention on E.T.: wheel 9 negative, wheel 10 positive. A positive delta
    (as in delta = KP * bearing, bearing > 0 = goal to the left) turns left.
    """
    if not corridor or corridor.get("state") != "slow":
        return s9, s10
    scale = float(corridor.get("speed_scale", 1.0))
    steer = float(corridor.get("steer_deg", 0.0))
    fwd9 = -float(s9)
    fwd10 = float(s10)
    base = 0.5 * (fwd9 + fwd10)
    diff = 0.5 * (fwd10 - fwd9)  # > 0 -> turning?
    base *= scale
    diff += CONTINUOUS_STEER_KP * steer * 0.5
    n9 = -(base - diff)
    n10 = base + diff
    return _clamp_wheel_speed(int(round(n9))), _clamp_wheel_speed(int(round(n10)))


# ---------------------------------------------------------------------------
# HETX-96b: wheel health guard (load / current / temperature / status)
# ---------------------------------------------------------------------------
WHEEL_HEALTH_PERIOD_S = 0.25          # ~4 Hz register polling (2 reads of 11 bytes)
WHEEL_CURRENT_A_PER_UNIT = 0.0065     # STS3215 present current reg 69
WHEEL_STALL_CMD_MIN = 300             # commanded |speed| above this ...
WHEEL_STALL_ENC_MIN_TICKS = 3         # ... but encoder moves less than this ...
WHEEL_STALL_TIME_S = 0.7             # ... for longer than this -> stall
WHEEL_OVERCURRENT_A = 1.5            # sustained current above this ...
WHEEL_OVERCURRENT_TIME_S = 1.0       # ... for longer than this -> stop
WHEEL_MAX_TEMP_C = 60.0
WHEEL_TEMP_CONFIRM_SAMPLES = 3  # consecutive hot reads (~0.75 s) before stopping
WHEEL_STATUS_OVERLOAD_BIT = 0x20
WHEEL_STATUS_CURRENT_BIT = 0x08
WHEEL_STATUS_TEMP_BIT = 0x04


def _signed_sign_magnitude(raw: int, sign_bit: int = 0x0400) -> int:
    mag = raw & (sign_bit - 1)
    return -mag if (raw & sign_bit) else mag


def _bridge_right_bus() -> Optional[Any]:
    import gc
    bus = _BRIDGE_BUS_CACHE.get("bus")
    if bus is None:
        for obj in gc.get_objects():
            try:
                if type(obj).__name__ == "FeetechBus" and getattr(obj, "port", None) == RIGHT_WHEEL_PORT:
                    if getattr(obj, "fd", None) is not None and not getattr(obj, "sim", False):
                        bus = obj
                        break
            except Exception:
                continue
        if bus is None:
            return None
        _BRIDGE_BUS_CACHE["bus"] = bus
    return bus


def read_wheel_health_via_bridge_bus(servo_id: int) -> Optional[Dict[str, Any]]:
    """Read regs 60..70 (load, voltage, temperature, status, current) in one transaction."""
    bus = _bridge_right_bus()
    if bus is None:
        return None
    try:
        data = bus.read_bytes(int(servo_id), 60, 11)
    except Exception:
        return None
    if not data or len(data) != 11:
        return None
    return decode_wheel_health_block(bytes(data))


def decode_wheel_health_block(data: bytes) -> Dict[str, Any]:
    load_raw = data[0] | (data[1] << 8)
    cur_raw = data[9] | (data[10] << 8)
    cur_units = _signed_sign_magnitude(cur_raw, 0x8000)
    return {
        "load": _signed_sign_magnitude(load_raw, 0x0400),
        "voltage_v": data[2] / 10.0,
        "temperature_c": float(data[3]),
        "status": int(data[5]),
        "current_a": abs(cur_units) * WHEEL_CURRENT_A_PER_UNIT,
    }


class WheelHealthMonitor:
    """Low-rate wheel health supervision. Never writes registers (never clears overload bits)."""

    def __init__(self, read_fn: Optional[Callable[[int], Optional[Dict[str, Any]]]] = None,
                 encoder_fn: Optional[Callable[[int], Optional[int]]] = None,
                 period_s: float = WHEEL_HEALTH_PERIOD_S):
        self.read_fn = read_fn
        self.encoder_fn = encoder_fn
        self.period_s = float(period_s)
        self.last_poll_t: Optional[float] = None
        self.samples = 0
        self.cur_sum = {9: 0.0, 10: 0.0}
        self.cur_peak = {9: 0.0, 10: 0.0}
        self.temp_sum = {9: 0.0, 10: 0.0}
        self.temp_peak = {9: 0.0, 10: 0.0}
        self.load_peak = {9: 0, 10: 0}
        self.status_seen = {9: 0, 10: 0}
        self.temp_hot_count: Dict[int, int] = {9: 0, 10: 0}
        self.read_failures = 0
        self.overcurrent_since: Dict[int, Optional[float]] = {9: None, 10: None}
        self.stall_since: Optional[float] = None
        self.stall_enc: Dict[int, Optional[int]] = {9: None, 10: None}
        self.fault: Optional[Dict[str, Any]] = None

    def poll(self, now: float, cmd9: int, cmd10: int, force: bool = False) -> Optional[Dict[str, Any]]:
        if self.read_fn is None and self.encoder_fn is None:
            return None
        if not force and self.last_poll_t is not None and now - self.last_poll_t < self.period_s:
            return self.fault
        self.last_poll_t = now
        cmds = {9: int(cmd9), 10: int(cmd10)}
        # --- encoder stall check ---
        if self.encoder_fn is not None:
            enc: Dict[int, Optional[int]] = {}
            for sid in (9, 10):
                try:
                    enc[sid] = self.encoder_fn(sid)
                except Exception:
                    enc[sid] = None
            driving = [sid for sid in (9, 10) if abs(cmds[sid]) > WHEEL_STALL_CMD_MIN]
            if driving and all(enc[sid] is not None for sid in driving):
                if self.stall_since is None or any(self.stall_enc[sid] is None for sid in driving):
                    self.stall_since = now
                    for sid in (9, 10):
                        self.stall_enc[sid] = enc[sid]
                else:
                    moved = False
                    for sid in driving:
                        d = abs(encoder_delta_ticks(int(enc[sid]), int(self.stall_enc[sid])))
                        if d >= WHEEL_STALL_ENC_MIN_TICKS:
                            moved = True
                    if moved:
                        self.stall_since = now
                        for sid in (9, 10):
                            self.stall_enc[sid] = enc[sid]
                    elif now - self.stall_since > WHEEL_STALL_TIME_S:
                        stuck = [sid for sid in driving]
                        self.fault = {
                            "fault": "wheel_stall",
                            "wheels": stuck,
                            "commanded": [cmds[9], cmds[10]],
                            "duration_s": round(now - self.stall_since, 2),
                            "reason_de": (
                                "Rad " + " und ".join(str(s) for s in stuck) +
                                " blockiert: Trotz Fahrbefehl dreht sich das Rad seit "
                                f"{now - self.stall_since:.1f} s nicht (Encoder unveraendert). "
                                "Ich habe angehalten. Bitte pruefen, ob ein Rad an einer Kante, "
                                "Leiste oder einem Kabel haengt."
                            ),
                        }
                        return self.fault
            else:
                self.stall_since = None
                self.stall_enc = {9: None, 10: None}
        # --- register health ---
        if self.read_fn is None:
            return None
        for sid in (9, 10):
            try:
                h = self.read_fn(sid)
            except Exception:
                h = None
            if not h:
                self.read_failures += 1
                continue
            self.samples += 1
            cur = float(h.get("current_a", 0.0))
            tmp = float(h.get("temperature_c", 0.0))
            self.cur_sum[sid] += cur
            self.temp_sum[sid] += tmp
            self.cur_peak[sid] = max(self.cur_peak[sid], cur)
            self.temp_peak[sid] = max(self.temp_peak[sid], tmp)
            self.load_peak[sid] = max(self.load_peak[sid], abs(int(h.get("load", 0))))
            st = int(h.get("status", 0))
            self.status_seen[sid] |= st
            if st & (WHEEL_STATUS_OVERLOAD_BIT | WHEEL_STATUS_CURRENT_BIT):
                bit = "Ueberlast" if st & WHEEL_STATUS_OVERLOAD_BIT else "Ueberstrom"
                self.fault = {
                    "fault": "wheel_overload" if st & WHEEL_STATUS_OVERLOAD_BIT else "wheel_current_error",
                    "wheels": [sid], "status": st,
                    "reason_de": (
                        f"Rad {sid} meldet {bit} (Status-Register 65 = {st}). Ich habe angehalten und "
                        "sende keine weiteren Fahrbefehle. Bitte Rad pruefen und ggf. die Stromversorgung "
                        "der Anker SOLIX kurz aus- und wieder einschalten."
                    ),
                }
                return self.fault
            # 2026-12-29: single-sample bus glitches (e.g. 28 -> 60 -> 28 °C) must not stop
            # the drive; require WHEEL_TEMP_CONFIRM_SAMPLES consecutive hot reads unless the
            # servo itself raises its temperature status bit.
            if tmp >= WHEEL_MAX_TEMP_C:
                self.temp_hot_count[sid] = self.temp_hot_count.get(sid, 0) + 1
            else:
                self.temp_hot_count[sid] = 0
            if self.temp_hot_count[sid] >= WHEEL_TEMP_CONFIRM_SAMPLES or (st & WHEEL_STATUS_TEMP_BIT):
                self.fault = {
                    "fault": "wheel_overtemperature",
                    "wheels": [sid], "temperature_c": tmp,
                    "reason_de": (
                        f"Rad {sid} ist zu warm ({tmp:.0f} °C, Grenze {WHEEL_MAX_TEMP_C:.0f} °C). "
                        "Ich habe angehalten. Bitte abkuehlen lassen."
                    ),
                }
                return self.fault
            if cur > WHEEL_OVERCURRENT_A:
                if self.overcurrent_since[sid] is None:
                    self.overcurrent_since[sid] = now
                elif now - self.overcurrent_since[sid] > WHEEL_OVERCURRENT_TIME_S:
                    self.fault = {
                        "fault": "wheel_overcurrent",
                        "wheels": [sid], "current_a": round(cur, 3),
                        "reason_de": (
                            f"Rad {sid} zieht seit ueber {WHEEL_OVERCURRENT_TIME_S:.0f} s mehr als "
                            f"{WHEEL_OVERCURRENT_A:.1f} A ({cur:.2f} A) - vermutlich blockiert. "
                            "Ich habe angehalten."
                        ),
                    }
                    return self.fault
            else:
                self.overcurrent_since[sid] = None
        return None

    def summary(self) -> Dict[str, Any]:
        n = max(1, self.samples // 2) if self.samples else 0
        out: Dict[str, Any] = {"samples": self.samples, "read_failures": self.read_failures}
        for sid in (9, 10):
            out[str(sid)] = {
                "current_peak_a": round(self.cur_peak[sid], 3),
                "current_avg_a": round(self.cur_sum[sid] / n, 3) if n else None,
                "temperature_peak_c": self.temp_peak[sid],
                "temperature_avg_c": round(self.temp_sum[sid] / n, 1) if n else None,
                "load_peak": self.load_peak[sid],
                "status_bits_seen": self.status_seen[sid],
            }
        if self.fault:
            out["fault"] = self.fault
        return out


def _clamp_wheel_speed(val: float, limit: int = DRIVE_SPEED_WHEEL_MAX) -> int:
    iv = int(round(val))
    if iv > limit:
        return limit
    if iv < -limit:
        return -limit
    return iv



# ---- HETX-92: door/furniture-tolerant 2D likelihood field + AMCL particle filter + wheel encoders ----
LF_RES_M = 0.05
LF_MAX_DIST_M = 0.25
LF_Z_HIT = 0.85
LF_Z_RAND = 0.15
LF_SIGMA_M = 0.08
LF_MAX_RAYS = 70
LF_INLIER_DIST_M = 0.15
AMCL_PARTICLES = 60
AMCL_MIN_CONFIDENCE = 0.30
AMCL_MIN_INLIER_RATIO = 0.35
AMCL_MAX_CORRECTION_M = 0.45
AMCL_MAX_CORRECTION_YAW_DEG = 25.0
ENCODER_TICKS_PER_REV = 4096
ENCODER_M_PER_TICK = LINEAR_M_PER_SEC_AT_600 / 600.0   # speed unit ~= 1 tick/s
WHEEL_BASE_M = (2.0 * (1050.0 / 600.0) * LINEAR_M_PER_SEC_AT_600) / math.radians(TURN_DEG_PER_SEC_AT_1050)
RIGHT_WHEEL_PORT = "/dev/cu.usbmodem5C940864321"


class LikelihoodField:
    """Door/furniture-tolerant 2D likelihood field on a dense 5 cm grid (pure stdlib).

    Distance-to-nearest-occupied-cell (chamfer 3-4, truncated at LF_MAX_DIST_M) is
    precomputed once; each cell stores log(z_hit * exp(-d^2 / 2 sigma^2) + z_rand).
    The z_rand floor keeps 30-40 % outlier rays (closed door, moved chair) from
    destroying the lock of the remaining real wall rays.
    """

    def __init__(self, floor_map: "FloorMap", res_m: float = LF_RES_M, max_dist_m: float = LF_MAX_DIST_M):
        t0 = time.monotonic()
        self.res_m = float(res_m)
        self.inv_res = 1.0 / self.res_m
        self.max_dist_m = float(max_dist_m)
        occ = [(ix, iy) for (ix, iy), lo in floor_map.grid.items() if lo >= LOG_ODDS_OCC_THRESH]
        self.occupied_cells = len(occ)
        pad = int(math.ceil(MAX_RANGE_M / self.res_m)) + 2
        if occ:
            min_ix = min(c[0] for c in occ) - pad
            max_ix = max(c[0] for c in occ) + pad
            min_iy = min(c[1] for c in occ) - pad
            max_iy = max(c[1] for c in occ) + pad
        else:
            min_ix = min_iy = -pad
            max_ix = max_iy = pad
        self.min_ix = min_ix
        self.min_iy = min_iy
        w = max_ix - min_ix + 1
        h = max_iy - min_iy + 1
        self.w = w
        self.h = h
        INF = 1 << 28
        dist = array("i", [INF]) * (w * h)
        for ix, iy in occ:
            dist[(iy - min_iy) * w + (ix - min_ix)] = 0
        # chamfer 3-4 two-pass distance transform (units of 1/3 cell)
        a3, a4 = 3, 4
        for y in range(h):
            row = y * w
            for x in range(w):
                i = row + x
                v = dist[i]
                if v == 0:
                    continue
                if x > 0:
                    c = dist[i - 1] + a3
                    if c < v:
                        v = c
                if y > 0:
                    up = i - w
                    c = dist[up] + a3
                    if c < v:
                        v = c
                    if x > 0:
                        c = dist[up - 1] + a4
                        if c < v:
                            v = c
                    if x < w - 1:
                        c = dist[up + 1] + a4
                        if c < v:
                            v = c
                dist[i] = v
        for y in range(h - 1, -1, -1):
            row = y * w
            for x in range(w - 1, -1, -1):
                i = row + x
                v = dist[i]
                if v == 0:
                    continue
                if x < w - 1:
                    c = dist[i + 1] + a3
                    if c < v:
                        v = c
                if y < h - 1:
                    dn = i + w
                    c = dist[dn] + a3
                    if c < v:
                        v = c
                    if x < w - 1:
                        c = dist[dn + 1] + a4
                        if c < v:
                            v = c
                    if x > 0:
                        c = dist[dn - 1] + a4
                        if c < v:
                            v = c
                dist[i] = v
        cell_units = 3.0 / self.res_m  # chamfer units per meter
        inv_2s2 = 1.0 / (2.0 * LF_SIGMA_M * LF_SIGMA_M)
        lut = []
        max_units = int(math.ceil(self.max_dist_m * cell_units)) + 1
        for u in range(max_units + 1):
            d = min(self.max_dist_m, u / cell_units)
            lut.append(math.log(LF_Z_HIT * math.exp(-d * d * inv_2s2) + LF_Z_RAND))
        floor_log = math.log(LF_Z_HIT * math.exp(-self.max_dist_m ** 2 * inv_2s2) + LF_Z_RAND)
        self.floor_log = floor_log
        self.best_log = math.log(LF_Z_HIT + LF_Z_RAND)
        d_in = LF_INLIER_DIST_M
        self.inlier_log = math.log(LF_Z_HIT * math.exp(-d_in * d_in * inv_2s2) + LF_Z_RAND)
        logp = array("f", [floor_log]) * (w * h)
        for i in range(w * h):
            u = dist[i]
            if u <= max_units:
                logp[i] = lut[u]
        self.logp = logp
        self.build_ms = (time.monotonic() - t0) * 1000.0

    def log_at(self, wx: float, wy: float) -> float:
        ix = int(math.floor(wx * self.inv_res)) - self.min_ix
        if ix < 0 or ix >= self.w:
            return self.floor_log
        iy = int(math.floor(wy * self.inv_res)) - self.min_iy
        if iy < 0 or iy >= self.h:
            return self.floor_log
        return self.logp[iy * self.w + ix]

    def score(self, local_xy: Sequence[Tuple[float, float]], x: float, y: float, yaw_rad: float) -> float:
        """Mean log-likelihood of the scan (robot-frame points) at pose (x, y, yaw_rad)."""
        n = len(local_xy)
        if n == 0:
            return self.floor_log
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        logp = self.logp
        w = self.w
        h = self.h
        inv = self.inv_res
        mix = self.min_ix
        miy = self.min_iy
        fl = math.floor
        floor_log = self.floor_log
        tot = 0.0
        for lx, ly in local_xy:
            ix = int(fl((x + c * lx - s * ly) * inv)) - mix
            if 0 <= ix < w:
                iy = int(fl((y + s * lx + c * ly) * inv)) - miy
                if 0 <= iy < h:
                    tot += logp[iy * w + ix]
                    continue
            tot += floor_log
        return tot / n

    def score_and_inliers(
        self, local_xy: Sequence[Tuple[float, float]], x: float, y: float, yaw_rad: float
    ) -> Tuple[float, float, int]:
        n = len(local_xy)
        if n == 0:
            return self.floor_log, 0.0, 0
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        logp = self.logp
        w = self.w
        h = self.h
        inv = self.inv_res
        mix = self.min_ix
        miy = self.min_iy
        fl = math.floor
        floor_log = self.floor_log
        inl_log = self.inlier_log
        tot = 0.0
        inl = 0
        for lx, ly in local_xy:
            ix = int(fl((x + c * lx - s * ly) * inv)) - mix
            v = floor_log
            if 0 <= ix < w:
                iy = int(fl((y + s * lx + c * ly) * inv)) - miy
                if 0 <= iy < h:
                    v = logp[iy * w + ix]
            tot += v
            if v >= inl_log:
                inl += 1
        return tot / n, inl / float(n), inl

    def normalized(self, mean_log: float) -> float:
        span = self.best_log - self.floor_log
        if span <= 1e-9:
            return 0.0
        return max(0.0, min(1.0, (mean_log - self.floor_log) / span))


def subsample_scan_xy(polar_pts: Sequence[Sequence[float]], max_rays: int = LF_MAX_RAYS) -> List[Tuple[float, float]]:
    xy = polar_to_xy(polar_pts)
    if len(xy) <= max_rays:
        return xy
    step = len(xy) / float(max_rays)
    return [xy[int(i * step)] for i in range(max_rays)]


def _floor_map_likelihood_field(self: "FloorMap") -> LikelihoodField:
    sig = (self.scans_integrated, len(self.grid))
    lf = getattr(self, "_lf_cache", None)
    if lf is not None and getattr(self, "_lf_sig", None) == sig:
        return lf
    lf = LikelihoodField(self)
    self._lf_cache = lf
    self._lf_sig = sig
    return lf


FloorMap.likelihood_field = _floor_map_likelihood_field  # type: ignore[attr-defined]


class ParticleFilterLocalizer:
    """Pure-Python AMCL-style particle filter for strictly local pose tracking."""

    def __init__(self, n: int = AMCL_PARTICLES, seed: Optional[int] = None):
        import random
        self.rng = random.Random(seed)
        self.n = int(n)
        self.particles: List[List[float]] = []  # [x, y, yaw_rad, weight]
        self.initialized = False
        self.last_resampled = False
        self.updates = 0

    def initialize_around(
        self, x: float, y: float, yaw_deg: float, n: int = AMCL_PARTICLES,
        sigma_xy: float = 0.12, sigma_yaw_deg: float = 6.0,
    ) -> None:
        n = max(5, int(n))
        self.n = n
        g = self.rng.gauss
        yaw = math.radians(yaw_deg)
        sy = math.radians(sigma_yaw_deg)
        w = 1.0 / n
        self.particles = [[x + g(0.0, sigma_xy), y + g(0.0, sigma_xy), yaw + g(0.0, sy), w] for _ in range(n)]
        self.initialized = True

    def initialize_multi_hypothesis(
        self, candidates: Sequence[Any], n: int = 120, sigma_xy: float = 0.15, sigma_yaw_deg: float = 8.0,
    ) -> None:
        cands: List[Tuple[float, float, float, float]] = []
        for c in candidates or []:
            if isinstance(c, dict):
                cands.append((float(c.get("x_m", c.get("robot_x_m", 0.0))),
                              float(c.get("y_m", c.get("robot_y_m", 0.0))),
                              float(c.get("yaw_deg", c.get("robot_yaw_deg", 0.0))),
                              float(c.get("weight", c.get("confidence", 1.0)) or 1.0)))
            else:
                cands.append((float(c[0]), float(c[1]), float(c[2]), float(c[3]) if len(c) > 3 else 1.0))
        if not cands:
            raise ValueError("initialize_multi_hypothesis needs at least one candidate")
        n = max(len(cands), int(n))
        tot = sum(max(0.0, c[3]) for c in cands) or float(len(cands))
        g = self.rng.gauss
        parts: List[List[float]] = []
        for i, (cx, cy, cyaw, cw) in enumerate(cands):
            share = max(0.0, cw) / tot if tot > 0 else 1.0 / len(cands)
            k = int(round(n * share)) if i < len(cands) - 1 else n - len(parts)
            k = max(1, min(k, n - len(parts) - (len(cands) - 1 - i)))
            for _ in range(k):
                parts.append([cx + g(0.0, sigma_xy), cy + g(0.0, sigma_xy),
                              math.radians(cyaw) + g(0.0, math.radians(sigma_yaw_deg)), 0.0])
        while len(parts) < n:
            cx, cy, cyaw, _ = cands[len(parts) % len(cands)]
            parts.append([cx + g(0.0, sigma_xy), cy + g(0.0, sigma_xy), math.radians(cyaw), 0.0])
        for p in parts:
            p[3] = 1.0 / len(parts)
        self.particles = parts
        self.n = len(parts)
        self.initialized = True

    def predict(self, ds_m: float, dtheta_rad: float) -> None:
        if not self.initialized:
            return
        ds = float(ds_m)
        dth = float(dtheta_rad)
        sigma_xy = max(0.015, 0.18 * abs(ds) + 0.03 * abs(dth))
        sigma_yaw = max(0.02, 0.18 * abs(dth) + 0.05 * abs(ds))
        g = self.rng.gauss
        half = 0.5 * dth
        for p in self.particles:
            th_mid = p[2] + half
            p[0] += ds * math.cos(th_mid) + g(0.0, sigma_xy)
            p[1] += ds * math.sin(th_mid) + g(0.0, sigma_xy)
            p[2] += dth + g(0.0, sigma_yaw)

    def _estimate(self) -> Tuple[float, float, float, float, float]:
        sx = sy = sc = ss = 0.0
        for x, y, th, w in self.particles:
            sx += w * x
            sy += w * y
            sc += w * math.cos(th)
            ss += w * math.sin(th)
        yaw = math.atan2(ss, sc)
        vx = vy = vyaw = 0.0
        for x, y, th, w in self.particles:
            vx += w * (x - sx) ** 2
            vy += w * (y - sy) ** 2
            d = math.atan2(math.sin(th - yaw), math.cos(th - yaw))
            vyaw += w * d * d
        return sx, sy, yaw, math.sqrt(max(0.0, vx + vy)), math.degrees(math.sqrt(max(0.0, vyaw)))

    def estimate(self) -> Tuple[float, float, float]:
        x, y, yaw, _, _ = self._estimate()
        return x, y, math.degrees(yaw)

    def update(
        self, scan_points: Sequence[Any], likelihood_field: LikelihoodField, scan_is_xy: bool = False,
    ) -> Tuple[float, float, float, float, float, float, float]:
        """Weight particles by the likelihood field, normalize (log-sum-exp), resample if needed.

        scan_points: polar [angle_deg, dist_m, ...] unless scan_is_xy=True.
        Returns (mean_x, mean_y, mean_yaw_deg, confidence, inlier_ratio, pos_std_m, yaw_std_deg).
        """
        local_xy = list(scan_points) if scan_is_xy else subsample_scan_xy(scan_points)
        if not self.initialized:
            raise RuntimeError("ParticleFilterLocalizer not initialized")
        lf = likelihood_field
        logp = lf.logp
        w = lf.w
        h = lf.h
        inv = lf.inv_res
        mix = lf.min_ix
        miy = lf.min_iy
        fl = math.floor
        floor_log = lf.floor_log
        n_rays = max(1, len(local_xy))
        cos = math.cos
        sin = math.sin
        logs: List[float] = []
        for p in self.particles:
            px = p[0]
            py = p[1]
            th = p[2]
            c = cos(th)
            s = sin(th)
            tot = 0.0
            for lx, ly in local_xy:
                ix = int(fl((px + c * lx - s * ly) * inv)) - mix
                if 0 <= ix < w:
                    iy = int(fl((py + s * lx + c * ly) * inv)) - miy
                    if 0 <= iy < h:
                        tot += logp[iy * w + ix]
                        continue
                tot += floor_log
            # measurement log-likelihood; divide by a temperature so 70 correlated
            # rays do not collapse the cloud instantly.
            logs.append(tot / LF_LIKELIHOOD_TEMPERATURE + (math.log(p[3]) if p[3] > 0.0 else -60.0))
        mx = max(logs)
        exps = [math.exp(v - mx) for v in logs]
        z = sum(exps) or 1.0
        ess_inv = 0.0
        for p, e in zip(self.particles, exps):
            wn = e / z
            p[3] = wn
            ess_inv += wn * wn
        self.updates += 1
        ess = 1.0 / ess_inv if ess_inv > 0 else 0.0
        self.last_ess = ess
        self.last_resampled = False
        if ess < 0.5 * len(self.particles):
            self._systematic_resample()
            self.last_resampled = True
        x, y, yaw, pos_std, yaw_std = self._estimate()
        mean_log, inlier_ratio, _ = lf.score_and_inliers(local_xy, x, y, yaw)
        confidence = lf.normalized(mean_log)
        # spread penalty: an uncertain cloud is less trustworthy
        if pos_std > 0.25:
            confidence *= max(0.3, 1.0 - (pos_std - 0.25))
        self.last_local_xy = local_xy
        return (x, y, normalize_deg(math.degrees(yaw)), confidence, inlier_ratio, pos_std, yaw_std)

    def _systematic_resample(self) -> None:
        n = len(self.particles)
        if n == 0:
            return
        step = 1.0 / n
        u = self.rng.random() * step
        cum = self.particles[0][3]
        i = 0
        new: List[List[float]] = []
        g = self.rng.gauss
        wnew = 1.0 / n
        for m in range(n):
            target = u + m * step
            while target > cum and i < n - 1:
                i += 1
                cum += self.particles[i][3]
            x, y, th, _ = self.particles[i]
            new.append([x + g(0.0, 0.008), y + g(0.0, 0.008), th + g(0.0, math.radians(0.4)), wnew])
        self.particles = new


LF_LIKELIHOOD_TEMPERATURE = 6.0


def encoder_delta_ticks(new: int, old: int) -> int:
    return ((int(new) - int(old) + 2048) % 4096) - 2048


def wheel_ticks_to_motion(d_left_ticks: float, d_right_ticks: float) -> Tuple[float, float]:
    """(ID 9 ticks, ID 10 ticks) -> (ds_m, dtheta_rad). Forward: 9 negative, 10 positive; CCW: +9/+10."""
    left_fwd = -float(d_left_ticks) * ENCODER_M_PER_TICK
    right_fwd = float(d_right_ticks) * ENCODER_M_PER_TICK
    ds = 0.5 * (left_fwd + right_fwd)
    dtheta = (right_fwd - left_fwd) / WHEEL_BASE_M
    return ds, dtheta


class WheelEncoderOdometry:
    """STS3215 wheel encoder odometry from reg 56 (present position) of IDs 9 & 10.

    read_fn(servo_id) -> Optional[int] must be a read-only register reader. Any failure
    falls back to time-based (speed x dt) odometry; the source is reported as
    odom_source "encoder" or "time_fallback".
    """

    def __init__(self, read_fn: Optional[Callable[[int], Optional[int]]] = None):
        self.read_fn = read_fn
        self.prev: Optional[Tuple[int, int]] = None
        self.last_source = "time_fallback"
        self.encoder_samples = 0
        self.fallback_samples = 0
        self.last_ticks: Optional[Tuple[int, int]] = None

    def read_positions(self) -> Optional[Tuple[int, int]]:
        if self.read_fn is None:
            return None
        try:
            p9 = self.read_fn(9)
            p10 = self.read_fn(10)
        except Exception:
            return None
        if p9 is None or p10 is None:
            return None
        try:
            p9i = int(p9) & 0x0FFF
            p10i = int(p10) & 0x0FFF
        except Exception:
            return None
        return p9i, p10i

    def reset(self) -> None:
        self.prev = self.read_positions()
        self.last_ticks = self.prev

    @staticmethod
    def time_motion(s9: float, s10: float, dt: float) -> Tuple[float, float]:
        lin_cmd = (-float(s9) + float(s10)) / 2.0
        turn_cmd = (float(s9) + float(s10)) / 2.0
        v = lin_cmd / 600.0 * LINEAR_M_PER_SEC_AT_600
        wdeg = turn_cmd / 1050.0 * TURN_DEG_PER_SEC_AT_1050
        return v * dt, math.radians(wdeg * dt)

    def step(self, s9: float, s10: float, dt: float) -> Tuple[float, float, str]:
        cur = self.read_positions()
        if cur is not None and self.prev is not None:
            d9 = encoder_delta_ticks(cur[0], self.prev[0])
            d10 = encoder_delta_ticks(cur[1], self.prev[1])
            self.prev = cur
            self.last_ticks = cur
            ds, dth = wheel_ticks_to_motion(d9, d10)
            # sanity: reject impossible jumps (e.g. > 1.5 m or > 180 deg within one tick)
            if abs(ds) <= 1.5 and abs(dth) <= math.pi:
                self.encoder_samples += 1
                self.last_source = "encoder"
                return ds, dth, "encoder"
        elif cur is not None:
            self.prev = cur
            self.last_ticks = cur
        else:
            self.prev = None  # lost reference; next good read re-baselines
        self.fallback_samples += 1
        self.last_source = "time_fallback"
        ds, dth = self.time_motion(s9, s10, dt)
        return ds, dth, "time_fallback"


def _read_wheel_position_via_bridge_bus(servo_id: int) -> Optional[int]:
    """Read reg 56 through the already-open right FeetechBus in this process (et_bridge).

    Re-using the bridge's own file descriptor avoids a second open of the serial port.
    Returns None when no open bus exists (offline tests / other processes).
    """
    import gc
    bus = _BRIDGE_BUS_CACHE.get("bus")
    if bus is None:
        for obj in gc.get_objects():
            try:
                if type(obj).__name__ == "FeetechBus" and getattr(obj, "port", None) == RIGHT_WHEEL_PORT:
                    if getattr(obj, "fd", None) is not None and not getattr(obj, "sim", False):
                        bus = obj
                        break
            except Exception:
                continue
        if bus is None:
            return None
        _BRIDGE_BUS_CACHE["bus"] = bus
    try:
        data = bus.read_bytes(int(servo_id), 56, 2)
    except Exception:
        return None
    if not data or len(data) != 2:
        return None
    return struct.unpack("<H", data)[0] & 0x0FFF


_BRIDGE_BUS_CACHE: Dict[str, Any] = {"bus": None}
_LAST_LIVE_SCAN: Dict[str, Any] = {"points": None}



# ---------------------------------------------------------------------------
# HETX-97: live local head-camera floor guard
# ---------------------------------------------------------------------------
def _load_floor_guard_module():
    try:
        import et_floor_guard  # sibling module, pure stdlib
        return et_floor_guard
    except Exception:
        pass
    try:
        import importlib.util
        for cand in (os.path.join(os.path.dirname(os.path.abspath(__file__)), "et_floor_guard.py"),
                     os.path.expanduser("~/et_floor_guard.py")):
            if os.path.isfile(cand):
                spec = importlib.util.spec_from_file_location("et_floor_guard", cand)
                mod = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(mod)
                return mod
    except Exception:
        pass
    return None


def start_live_floor_guard(enabled: Optional[bool] = None, source: Optional[Any] = None,
                           config: Optional[Dict[str, Any]] = None) -> Optional[Any]:
    """Start the camera worker for one drive. Returns None when disabled/unavailable."""
    fg = _load_floor_guard_module()
    if fg is None:
        return None
    try:
        cfg = fg.load_live_config()
        if config:
            cfg.update(config)
        if enabled is False or (enabled is None and not cfg.get("enabled", True)):
            return None
        live = fg.LiveFloorGuard(config=cfg, source=source)
        live.start()
        live._fg_mod = fg
        return live
    except Exception:
        return None



def _storm_may_override(info):
    """Storm fallback may slow only an unconfirmed depth stop. Confirmed or remembered stops stay stops."""
    if not info:
        return False
    obs = info.get("obstacles") or []
    depth = [o for o in obs if o.get("kind") == "depth_obstacle"]
    if not depth:
        return False
    return not any(o.get("confirmed", True) or o.get("remembered") for o in depth)


def camera_guard_apply(live: Any, s9: int, s10: int, guard_dir: str, near_home: bool,
                       goal_dist_m: Optional[float], tick: int, trace: List[Dict[str, Any]]):
    """Returns (s9, s10, stop_info or None). Never raises."""
    if live is None:
        return s9, s10, None
    motion = hasattr(live, "note_motion")
    if motion:
        try:
            live.note_motion(s9, s10)
        except Exception:
            pass
    result = _camera_guard_apply_inner(live, s9, s10, guard_dir, near_home, goal_dist_m, tick, trace)
    if motion:
        try:
            live.set_applied_motion(result[0], result[1])
        except Exception:
            pass
    return result


def _camera_guard_apply_inner(live: Any, s9: int, s10: int, guard_dir: str, near_home: bool,
                              goal_dist_m: Optional[float], tick: int, trace: List[Dict[str, Any]]):
    try:
        dec = live.decide(guard_dir, near_home=near_home, goal_dist_m=goal_dist_m)
    except Exception:
        return s9, s10, None
    if dec.get("action") == "stop":
        info = {k: dec.get(k) for k in ("signal", "nearest_m", "obstacles", "age_s", "frame_seq", "reason")}
        try:
            info["reason_de"] = live._fg_mod.camera_stop_reason_de(dec)
        except Exception:
            info["reason_de"] = "Die Kopfkamera sieht ein Hindernis auf dem Boden. Ich habe angehalten."
        trace.append({"tick": tick, "action": "camera_floor_obstacle", **info})
        return 0, 0, info
    if dec.get("action") == "slow" and guard_dir == "forward":
        try:
            n9, n10 = live._fg_mod.apply_camera_decision_to_wheels(s9, s10, dec, clamp=_clamp_wheel_speed)
        except Exception:
            n9, n10 = s9, s10
        if tick % 5 == 0:
            trace.append({"tick": tick, "action": "camera_slow", "reason": dec.get("reason"),
                          "speed_scale": dec.get("speed_scale"), "steer_deg": dec.get("steer_deg"),
                          "side_obstacle": dec.get("side_obstacle"), "wheel_speeds": [n9, n10]})
        return n9, n10, None
    return s9, s10, None


def _publish_home_dock_clearance(direction: Optional[str]) -> None:
    """Share the active docking direction with the bridge's LiDAR guards (same process)."""
    import sys

    lid = sys.modules.get("et_lidar")
    if lid is None:
        if direction is None:
            return
        try:
            import et_lidar as lid  # type: ignore
        except Exception:
            return
    setter = getattr(lid, "set_home_dock_clearance", None)
    if setter is not None:
        setter(direction)


def _home_dock_allows(chk: Dict[str, Any]) -> bool:
    if chk.get("state") != "blocked" or chk.get("min_m") is None:
        return False
    d = float(chk["min_m"])
    return math.isfinite(d) and d >= HOME_DOCK_FRONT_STOP_M


MIN_FORWARD_WHEEL_SPEED = 400


def enforce_drive_speed(s9, s10):
    """Keep both wheels above the speed needed to overcome caster friction."""
    a, b = float(s9), float(s10)
    if a == 0.0 and b == 0.0:
        return int(a), int(b)
    linear = (-a + b) / 2.0
    yaw = (a + b) / 2.0
    if linear <= 0.0:
        return int(round(a)), int(round(b))
    if a * b > 0 and linear < 0.25 * abs(yaw):
        # Predominantly an in-place rotation; do not turn it into forward travel.
        return int(round(a)), int(round(b))
    left, right = -a, b
    if a <= 0 <= b and min(left, right) >= MIN_FORWARD_WHEEL_SPEED:
        return int(round(a)), int(round(b))
    diff = (right - left) / 2.0
    diff = max(-120.0, min(120.0, diff))
    base = max(linear, MIN_FORWARD_WHEEL_SPEED + abs(diff))
    return int(round(-(base - diff))), int(round(base + diff))


def recovery_transform(points, pose):
    px, py, pa = pose
    c, s = math.cos(math.radians(pa)), math.sin(math.radians(pa))
    out = []
    for p in points:
        dx, dy = float(p[0]) - px, float(p[1]) - py
        out.append((c * dx + s * dy, -s * dx + c * dy))
    return out


def recovery_move_hit(points, distance=0.0, angle=0.0):
    """Rectangular footprint check for a straight move or an in-place rotation."""
    steps = max(1, int(math.ceil(max(abs(distance) / 0.04, abs(angle) / 5.0))))
    margin = 0.035
    for p in points:
        x, y = float(p[0]), float(p[1])
        if math.hypot(x, y) > 1.4 + abs(distance):
            continue
        initial = _sweep_clearance(x, y)
        for i in range(1, steps + 1):
            f = i / float(steps)
            a = math.radians(angle * f)
            c, s = math.cos(a), math.sin(a)
            dx = x - distance * f
            xr, yr = c * dx + s * y, -s * dx + c * y
            cl = _sweep_clearance(xr, yr)
            if cl <= margin and (cl < initial - 1e-6 or initial <= 0.0):
                return (round(x, 3), round(y, 3))
    return None


def recovery_candidates(points, target_deg=0.0, reverse_options=(0.0,), prefer_straight=False,
                        extra_angles=()):
    """Find reverse / in-place turn / forward sequences using the real footprint."""
    out = []
    for rev in reverse_options:
        if rev > 0 and recovery_move_hit(points, distance=-rev) is not None:
            continue
        shifted = [(float(x) + rev, float(y)) for x, y in points]
        angles = [0.0] + [float(v) for v in extra_angles]
        angles += [float(v) for k in range(1, 13) for v in (15 * k, -15 * k)]
        unique = []
        for ang in angles:
            ang = normalize_deg(ang)
            if all(abs(normalize_deg(ang - q)) > 4.0 for q in unique):
                unique.append(ang)
        for ang in unique:
            if recovery_move_hit(shifted, angle=ang) is not None:
                continue
            rotated = recovery_transform(shifted, (0.0, 0.0, ang))
            forward = 0.0
            for d in (0.45, 0.35, 0.25):
                if recovery_move_hit(rotated, distance=d) is None:
                    forward = d
                    break
            if not forward:
                continue
            c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
            end = (-rev + forward * c, forward * s, ang)
            continuing = recovery_move_hit(rotated, distance=forward + 0.18) is None
            if rev > 0 and abs(ang) < 1.0 and not continuing:
                continue
            clearance = 1.5
            for x, y in rotated:
                dx, dy = x - forward, y
                if -0.4 <= dx <= 0.8:
                    clearance = min(clearance, math.hypot(max(0.0, dx - SWEEP_FRONT_M, SWEEP_REAR_M - dx),
                                                          max(0.0, abs(dy) - SWEEP_HALF_WIDTH_M)))
            deviation = abs(normalize_deg(ang - target_deg))
            score = (3.2 * rev + 0.0045 * abs(ang) + 0.010 * deviation
                     - 0.8 * min(clearance, 0.6) - 0.8 * forward)
            if not continuing:
                score += 0.65
            if prefer_straight and rev == 0 and abs(ang) < 1:
                score -= 1.0
            out.append({"reverse_m": float(rev), "turn_deg": round(float(ang), 2),
                        "forward_m": float(forward), "end": end,
                        "score": round(float(score), 4)})
    out.sort(key=lambda q: q["score"])
    return out


def go_to_waypoint_continuous(
    set_wheels_fn: Callable[[int, int], None],
    stop_wheels_fn: Callable[[], None],
    prepare_wheels_fn: Optional[Callable[[], None]] = None,
    lidar_guard_fn: Optional[Callable[[str], Dict[str, Any]]] = None,
    waypoint: str = "home",
    pos_tol_m: float = 0.06,
    yaw_tol_deg: float = 6.0,
    wall_timeout_s: float = 120.0,
    control_period_s: float = CONTINUOUS_CONTROL_PERIOD_S,
    safety_poll_s: float = CONTINUOUS_SAFETY_POLL_S,
    lidar_url: str = DEFAULT_LIDAR_API_URL,
    map_graph_path: str = DEFAULT_MAP_GRAPH_PATH,
    home_scan_path: str = DEFAULT_HOME_SCAN_PATH,
    floor_map_path: str = DEFAULT_FLOOR_MAP_PATH,
    abort_check: Optional[Callable[[], bool]] = None,
    localize_fn: Optional[Callable[..., Dict[str, Any]]] = None,
    sleep_fn: Optional[Callable[[float], None]] = None,
    clock_fn: Optional[Callable[[], float]] = None,
    read_wheel_encoder_fn: Optional[Callable[[int], Optional[int]]] = None,
    use_particle_filter: Optional[bool] = None,
    corridor_scan_fn: Optional[Callable[[], Optional[Sequence[Sequence[float]]]]] = None,
    wheel_health_read_fn: Optional[Callable[[int], Optional[Dict[str, Any]]]] = None,
    floor_guard: Optional[Any] = None,
    floor_guard_source: Optional[Any] = None,
    max_replans: int = DYNAMIC_OBS_MAX_REPLANS,
    enable_replanning: bool = True,
    head_scan_fn: Optional[Callable[..., Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """
    Continuous closed-loop 2D LiDAR navigation controller (~5 Hz steering, ~25 Hz safety).

    Drives E.T. smoothly like a robot vacuum with live differential wheel steering
    (zero 5-second stop-and-go pauses) and fast local-window floor-map tracking
    (+/- 0.9 m, +/- 45 deg, < 25 ms). Guaranteed finally: wheels -> 0 and torque off.
    """
    _sleep = sleep_fn if sleep_fn is not None else time.sleep
    _clock = clock_fn if clock_fn is not None else time.monotonic
    if corridor_scan_fn is None and localize_fn is None and sleep_fn is None:
        def corridor_scan_fn() -> Optional[Sequence[Sequence[float]]]:  # real robot only
            try:
                return fetch_lidar_scan(url=lidar_url, timeout_s=0.5).get("points")
            except Exception:
                return None

    _sleep = sleep_fn if sleep_fn is not None else time.sleep
    _clock = clock_fn if clock_fn is not None else time.monotonic

    graph = load_map_graph(path=map_graph_path, home_scan_path=home_scan_path, auto_save=True)
    wps = graph.get("waypoints") or {}
    wp_name = resolve_waypoint_name(waypoint or "home", wps)
    if wp_name not in wps:
        raise ValueError(
            f"Waypoint '{waypoint}' not found in map_graph. Available waypoints: {sorted(list(wps.keys()))}"
        )
    wp_entry = wps[wp_name]
    fm = FloorMap.load(floor_map_path)
    has_floor_map = fm is not None and len(fm.occupied_points_xy()) >= 40
    if not has_floor_map and not wp_entry.get("points"):
        raise ValueError(f"Waypoint '{wp_name}' has no reference scan and no floor map exists.")

    wp_pose_d = wp_entry.get("pose") or {}
    final_goal_x = float(wp_pose_d.get("x_m", 0.0)) if has_floor_map else 0.0
    final_goal_y = float(wp_pose_d.get("y_m", 0.0)) if has_floor_map else 0.0
    final_goal_yaw = float(wp_pose_d.get("yaw_deg", 0.0)) if has_floor_map else 0.0

    pos_tol_m = max(0.02, min(0.25, float(pos_tol_m)))
    yaw_tol_deg = max(2.0, min(25.0, float(yaw_tol_deg)))
    wall_timeout_s = max(5.0, min(180.0, float(wall_timeout_s)))
    control_period_s = max(0.08, min(0.50, float(control_period_s)))
    safety_poll_s = max(0.01, min(control_period_s, float(safety_poll_s)))

    prior_pose: Optional[Tuple[float, float, float]] = None
    # Only the real robot path (no injected localize_fn) seeds from the persisted pose,
    # so offline simulations with injected localizers stay deterministic.
    _saved0 = load_last_pose() if localize_fn is None else None
    if _saved0 is not None:
        prior_pose = (float(_saved0["x_m"]), float(_saved0["y_m"]), float(_saved0["yaw_deg"]))

    def _do_localize(fast_track: bool = False, allow_global_fallback: bool = True) -> Dict[str, Any]:
        if localize_fn is not None:
            try:
                return localize_fn(wp_name, prior_pose)
            except TypeError:
                return localize_fn(wp_name)
        return localize_against_waypoint(
            reference=wp_name,
            lidar_url=lidar_url,
            map_graph_path=map_graph_path,
            home_scan_path=home_scan_path,
            floor_map_path=floor_map_path,
            prior_pose=prior_pose,
            floor_map_override=fm if has_floor_map else None,
            graph_override=graph,
            fast_track=fast_track,
            allow_global_fallback=allow_global_fallback,
        )

    def _is_conf_ok(loc_d: Dict[str, Any]) -> bool:
        if loc_d.get("pose_rejected_reason") or loc_d.get("global_double_check_ok") is False:
            return False
        if loc_d.get("high_confidence") is False and not loc_d.get("local_tracked"):
            return False
        c = float(loc_d.get("confidence", 0.0))
        if c < MIN_CONFIDENCE_TO_DRIVE:
            return False
        if c < 0.35 and (float(loc_d.get("rms_m", 9.0)) > 0.065 or int(loc_d.get("angular_sectors", 0)) < 5):
            return False
        return True

    odom_fallback_steps = 0
    odom_cmd = [0, 0]            # last commanded wheel speeds [s9, s10]
    ramp_prev = [0, 0]
    _real_robot = localize_fn is None and sleep_fn is None
    if wheel_health_read_fn is None and _real_robot:
        wheel_health_read_fn = read_wheel_health_via_bridge_bus
    wheel_fault: Optional[Dict[str, Any]] = None
    ramp_last_t: List[Optional[float]] = [None]
    odom_cmd_t = [_clock()]      # time of last odometry integration
    odom_bridge_t0: Optional[float] = None
    odom_bridge_dist = 0.0
    odom_pred: Optional[Tuple[float, float, float]] = None

    # HETX-92: wheel-encoder odometry (reg 56 on IDs 9 & 10) with time-based fallback.
    if read_wheel_encoder_fn is None and localize_fn is None:
        read_wheel_encoder_fn = _read_wheel_position_via_bridge_bus
    wheel_odom = WheelEncoderOdometry(read_wheel_encoder_fn)
    wheel_health = WheelHealthMonitor(
        wheel_health_read_fn,
        read_wheel_encoder_fn if (_real_robot or wheel_health_read_fn is not None) else None,
    )
    odom_sources = {"encoder": 0, "time_fallback": 0}
    last_odom_source = ["time_fallback"]
    pf_motion: List[Tuple[float, float]] = []   # motion segments not yet applied to the particle filter
    pf: Optional[ParticleFilterLocalizer] = None
    pf_field: Optional[LikelihoodField] = None
    amcl_enabled = (use_particle_filter if use_particle_filter is not None else (localize_fn is None)) and has_floor_map
    amcl_ticks = 0
    amcl_tick_ms: List[float] = []

    def _odom_integrate() -> None:
        """Dead-reckon the predicted pose from wheel encoders (fallback: commanded speed x dt)."""
        nonlocal odom_pred, odom_bridge_dist
        now_o = _clock()
        dt_o = max(0.0, min(1.0, now_o - odom_cmd_t[0]))
        odom_cmd_t[0] = now_o
        s9c, s10c = float(odom_cmd[0]), float(odom_cmd[1])
        ds_o, dth_o, src_o = wheel_odom.step(s9c, s10c, dt_o)
        last_odom_source[0] = src_o
        if odom_pred is None:
            return
        odom_sources[src_o] = odom_sources.get(src_o, 0) + 1
        px, py, pyaw = odom_pred
        mid = math.radians(pyaw) + 0.5 * dth_o
        odom_pred = (
            px + ds_o * math.cos(mid),
            py + ds_o * math.sin(mid),
            normalize_deg(pyaw + math.degrees(dth_o)),
        )
        if pf is not None and (ds_o != 0.0 or dth_o != 0.0):
            pf_motion.append((ds_o, dth_o))
        if odom_bridge_t0 is not None:
            odom_bridge_dist += abs(ds_o)

    def _pf_apply_motion() -> None:
        if pf is None:
            return
        for ds_o, dth_o in pf_motion:
            pf.predict(ds_o, dth_o)
        pf_motion.clear()

    def _amcl_refine(loc_in: Dict[str, Any]) -> Dict[str, Any]:
        """Fuse the local scan matcher with the AMCL particle filter (strictly local)."""
        nonlocal amcl_ticks
        if pf is None or pf_field is None:
            return loc_in
        scan = _LAST_LIVE_SCAN.get("points")
        if not scan:
            return loc_in
        t_pf = time.monotonic()
        _pf_apply_motion()
        pred = pf.estimate()
        try:
            mx, my, myaw, pconf, pinl, pstd, pyawstd = pf.update(scan, pf_field)
        except Exception:
            return loc_in
        amcl_ticks += 1
        corr = math.hypot(mx - pred[0], my - pred[1])
        corr_yaw = abs(normalize_deg(myaw - pred[2]))
        pf_ok = (
            pconf >= AMCL_MIN_CONFIDENCE
            and pinl >= AMCL_MIN_INLIER_RATIO
            and corr <= AMCL_MAX_CORRECTION_M
            and corr_yaw <= AMCL_MAX_CORRECTION_YAW_DEG
            and len(scan) >= 20
        )
        out = dict(loc_in)
        out["amcl"] = {
            "x_m": round(mx, 4),
            "y_m": round(my, 4),
            "yaw_deg": round(myaw, 2),
            "confidence": round(pconf, 4),
            "inlier_ratio": round(pinl, 4),
            "pos_std_m": round(pstd, 4),
            "yaw_std_deg": round(pyawstd, 2),
            "correction_m": round(corr, 4),
            "ok": bool(pf_ok),
            "resampled": bool(pf.last_resampled),
        }
        matcher_ok = _is_conf_ok(loc_in)
        if pf_ok:
            gx = float(wp_pose_d.get("x_m", 0.0)) if has_floor_map else 0.0
            gy = float(wp_pose_d.get("y_m", 0.0)) if has_floor_map else 0.0
            gyaw = float(wp_pose_d.get("yaw_deg", 0.0)) if has_floor_map else 0.0
            d_g, b_g, t_g = compute_goal_deltas(mx, my, myaw, gx, gy, gyaw)
            out.update({
                "robot_x_m": round(mx, 4),
                "robot_y_m": round(my, 4),
                "robot_yaw_deg": round(myaw, 2),
                "dist_to_goal_m": round(d_g, 4),
                "bearing_to_goal_deg": round(b_g, 2),
                "final_turn_deg": round(t_g, 2),
                "confidence": round(max(float(loc_in.get("confidence", 0.0)) if matcher_ok else 0.0, pconf), 4),
                "inlier_ratio": round(max(float(loc_in.get("inlier_ratio", 0.0)) if matcher_ok else 0.0, pinl), 4),
                "high_confidence": True,
                "local_tracked": True,
                "local_only": True,
                "pose_source": "amcl",
            })
            out.pop("pose_rejected_reason", None)
            if "angular_sectors" not in out:
                out["angular_sectors"] = scan_clearance_info(scan).get("scan_angular_sectors", 0)
            if "rms_m" not in out or not matcher_ok:
                out["rms_m"] = round(max(0.0, 0.15 * (1.0 - pinl)), 4)
        elif not matcher_ok:
            # keep the filter anchored on the odometry prediction instead of a bad match
            out["pose_source"] = "amcl_uncertain"
        amcl_tick_ms.append((time.monotonic() - t_pf) * 1000.0)
        out["amcl"]["elapsed_ms"] = round(amcl_tick_ms[-1], 2)
        return out

    t0 = _clock()
    trace: List[Dict[str, Any]] = []
    last_loc: Optional[Dict[str, Any]] = None
    prev_pose: Optional[Tuple[float, float, float]] = None
    stopped_by = "wall_timeout"
    arrived = False
    ticks_executed = 0
    sub_waypoints: List[Dict[str, Any]] = []
    path_start_xy: Tuple[float, float] = (0.0, 0.0)
    sub_idx = 0
    astar_plan_info: Optional[Dict[str, Any]] = None
    lidar_stop_info: Optional[Dict[str, Any]] = None
    home_dock_active_dir: Optional[str] = None
    dyn_obs: Optional[DynamicObstacleLayer] = DynamicObstacleLayer(fm) if (has_floor_map and fm is not None) else None
    replans: List[Dict[str, Any]] = []
    last_replan_t: float = -999.0
    last_replan_xy: Optional[Tuple[float, float]] = None
    uncounted_replans: int = 0
    uncounted_replan_log: List[Dict[str, Any]] = []
    corridor_oppose_ticks = 0
    escape_info: Optional[Dict[str, Any]] = None
    no_path_reason_de: Optional[str] = None
    replan_no_path: bool = False
    pending_lidar_replan: Optional[Dict[str, Any]] = None
    is_home_goal = (wp_name == "home") or (math.hypot(final_goal_x, final_goal_y) <= 0.15)

    if abort_check is not None and abort_check():
        return {
            "ok": True,
            "nav_version": NAV_VERSION,
            "mode": "continuous",
            "waypoint": wp_name,
            "room_id": wp_entry.get("room_id", "start_room"),
            "arrived": False,
            "stopped_by": "et_stop",
            "steps_executed": 0,
            "ticks_executed": 0,
            "elapsed_s": round(_clock() - t0, 2),
            "astar_plan": None,
            "final_pose": None,
            "trace": [],
        }

    init_loc = _do_localize(fast_track=False)
    last_loc = init_loc
    gate_refused = bool(init_loc.get("start_gate_error_de")) or init_loc.get("global_gate_ok") is False or \
        init_loc.get("pose_rejected_reason") == "saved_pose_low_likelihood"
    if gate_refused or not _is_conf_ok(init_loc):
        trace.append({"tick": 0, "action": "abort_low_confidence", "pose": init_loc})
        return {
            "ok": True,
            "nav_version": NAV_VERSION,
            "mode": "continuous",
            "waypoint": wp_name,
            "room_id": wp_entry.get("room_id", "start_room"),
            "arrived": False,
            "stopped_by": "localization_uncertain" if gate_refused else "low_confidence",
            "error_de": (init_loc.get("start_gate_error_de") or GLOBAL_GATE_ERROR_DE) if gate_refused else None,
            "steps_executed": len(trace),
            "ticks_executed": 0,
            "elapsed_s": round(_clock() - t0, 2),
            "astar_plan": None,
            "final_pose": last_loc,
            "trace": trace,
        }

    rx0 = float(init_loc.get("robot_x_m", 0.0))
    ry0 = float(init_loc.get("robot_y_m", 0.0))
    ryaw0 = float(init_loc.get("robot_yaw_deg", 0.0))
    prev_pose = (rx0, ry0, ryaw0)
    prior_pose = prev_pose
    odom_pred = prev_pose
    odom_cmd_t[0] = _clock()
    if amcl_enabled and fm is not None:
        try:
            pf_field = fm.likelihood_field()
            pf = ParticleFilterLocalizer(n=AMCL_PARTICLES)
            pf.initialize_around(rx0, ry0, ryaw0, n=AMCL_PARTICLES)
        except Exception:
            pf = None
            pf_field = None
    pf_motion.clear()
    if has_floor_map and float(init_loc.get("confidence", 0.0)) >= MIN_CONFIDENCE_TO_DRIVE:
        save_last_pose(rx0, ry0, ryaw0, float(init_loc.get("confidence", 0.0)))

    if has_floor_map and fm is not None:
        final_dist0 = math.hypot(final_goal_x - rx0, final_goal_y - ry0)
        if final_dist0 > 0.55:
            plan = plan_path_astar(fm, (rx0, ry0), (final_goal_x, final_goal_y))
            if plan.get("ok") and len(plan.get("waypoints") or []) >= 2:
                astar_plan_info = plan
                sub_waypoints = list(plan["waypoints"][1:])
                sub_idx = 0
                path_start_xy = (rx0, ry0)

    init_dist, _, init_yaw_err = compute_goal_deltas(
        rx0, ry0, ryaw0, final_goal_x, final_goal_y, final_goal_yaw
    )
    if init_dist <= pos_tol_m and abs(init_yaw_err) <= yaw_tol_deg:
        trace.append({"tick": 0, "action": "arrived", "pose": init_loc})
        return {
            "ok": True,
            "nav_version": NAV_VERSION,
            "mode": "continuous",
            "waypoint": wp_name,
            "room_id": wp_entry.get("room_id", "start_room"),
            "arrived": True,
            "stopped_by": "arrived",
            "steps_executed": 1,
            "ticks_executed": 0,
            "elapsed_s": round(_clock() - t0, 2),
            "astar_plan": astar_plan_info,
            "final_pose": init_loc,
            "trace": trace,
        }

    active_mode: Optional[str] = None
    locked_turn_sign: int = 0
    consecutive_outliers = 0
    consecutive_low_conf = 0
    first_tick = True
    stall_ref: Optional[Tuple[float, float, float, float]] = None  # (t, x, y, yaw) start of active-drive window
    stall_prev_t: Optional[float] = None
    stall_info: Optional[Dict[str, Any]] = None

    def _pick_turn_sign(err_deg: float) -> int:
        nonlocal locked_turn_sign
        if abs(err_deg) >= 150.0:
            if locked_turn_sign == 0:
                locked_turn_sign = 1
            return locked_turn_sign
        if locked_turn_sign != 0 and abs(err_deg) > 135.0:
            return locked_turn_sign
        locked_turn_sign = 1 if err_deg > 0 else -1
        return locked_turn_sign

    def _spin_speeds(err_deg: float, min_speed: int = 340) -> Tuple[int, int]:
        sign = _pick_turn_sign(err_deg)
        mag = abs(err_deg)
        if mag >= 25.0:
            spd = DRIVE_SPEED_TURN
        else:
            spd = int(round(min_speed + (DRIVE_SPEED_TURN - min_speed) * (mag / 25.0)))
        spd = max(min_speed, min(DRIVE_SPEED_TURN, spd))
        return (sign * spd, sign * spd)

    def _path_samples(pts: Sequence[Tuple[float, float]], horizon_m: float = 2.0) -> List[Tuple[float, float]]:
        out_pts: List[Tuple[float, float]] = []
        travelled = 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            seg = math.hypot(bx - ax, by - ay)
            if seg < 1e-6:
                continue
            n = max(1, int(math.ceil(seg / 0.10)))
            for k in range(1, n + 1):
                if travelled + seg * k / n > horizon_m:
                    return out_pts
                out_pts.append((ax + (bx - ax) * k / n, ay + (by - ay) * k / n))
            travelled += seg
        return out_pts

    def _paths_identical(old_pts: Sequence[Tuple[float, float]], new_pts: Sequence[Tuple[float, float]]) -> bool:
        a = _path_samples(list(old_pts))
        b = _path_samples(list(new_pts))
        if not a or not b:
            return False
        def _dev(src, dst):
            worst = 0.0
            for px, py in src:
                worst = max(worst, min(math.hypot(px - qx, py - qy) for qx, qy in dst))
            return worst
        return max(_dev(a, b), _dev(b, a)) <= DYNAMIC_OBS_SAME_PATH_M

    def _try_replan(trigger: str, obs_xy: Optional[Tuple[float, float]], now_t: float) -> bool:
        nonlocal sub_waypoints, sub_idx, path_start_xy, astar_plan_info, stall_ref, last_replan_t, no_path_reason_de, replan_no_path
        nonlocal last_replan_xy, uncounted_replans
        if not (enable_replanning and has_floor_map and fm is not None and dyn_obs is not None):
            return False
        try:
            set_wheels_fn(0, 0)
        except Exception:
            pass
        ramp_prev[0], ramp_prev[1] = 0, 0
        odom_cmd[0], odom_cmd[1] = 0, 0
        if cam_live is not None and hasattr(cam_live, "set_applied_motion"):
            try:
                cam_live.set_applied_motion(0, 0)
            except Exception:
                pass
        _odom_integrate()
        # Cluster accounting: re-detections of the same obstacle (within 0.30 m of an
        # existing cluster member) do not consume the replan budget again, unless E.T.
        # has made > 0.5 m progress since that cluster was last counted.
        cluster = None
        counts_against_budget = True
        if obs_xy is not None:
            cluster = dyn_obs.cluster_for(float(obs_xy[0]), float(obs_xy[1]))
            ca = cluster.get("counted_at")
            if ca is not None and math.hypot(rx - ca[0], ry - ca[1]) <= DYNAMIC_OBS_CLUSTER_PROGRESS_M:
                counts_against_budget = False
        if counts_against_budget and len(replans) >= int(max_replans):
            no_path_reason_de = (
                f"Kein Weg frei: Maximale Anzahl Umplanungen ({int(max_replans)}) erreicht."
            )
            return False
        if not counts_against_budget and uncounted_replans >= DYNAMIC_OBS_MAX_UNCOUNTED_REPLANS:
            no_path_reason_de = (
                f"Kein Weg frei: Maximale Anzahl Umplanungen ({int(max_replans)}) erreicht."
            )
            return False
        old_path_pts: List[Tuple[float, float]] = [(rx, ry)]
        for i in range(sub_idx, len(sub_waypoints)):
            old_path_pts.append((float(sub_waypoints[i]["x_m"]), float(sub_waypoints[i]["y_m"])))
        planning_fm = dyn_obs.make_planning_map(now_t)
        new_plan = plan_path_astar(
            planning_fm,
            (rx, ry),
            (final_goal_x, final_goal_y),
            home_departure=False,
        )
        if not new_plan.get("ok") or len(new_plan.get("waypoints") or []) < 2:
            replan_no_path = True
            no_path_reason_de = "Kein Weg frei: Hindernis blockiert alle Routen zum Ziel."
            trace.append({
                "tick": ticks_executed,
                "action": "replan_failed",
                "trigger": trigger,
                "obstacle_xy": list(obs_xy) if obs_xy else None,
                "error": new_plan.get("error"),
            })
            return False
        new_path_pts = [(float(w["x_m"]), float(w["y_m"])) for w in new_plan["waypoints"]]
        identical = _paths_identical(old_path_pts, new_path_pts)
        if identical and trigger != "dynamic_path_blocked":
            # Hard stop (LiDAR / camera) and the planner cannot find a different route:
            # do not resume into the obstacle.
            trace.append({
                "tick": ticks_executed,
                "action": "replan_identical_path",
                "trigger": trigger,
                "obstacle_xy": [round(obs_xy[0], 3), round(obs_xy[1], 3)] if obs_xy else None,
            })
            return False
        if identical:
            counts_against_budget = False
        sub_waypoints = list(new_plan["waypoints"][1:])
        sub_idx = 0
        path_start_xy = (rx, ry)
        astar_plan_info = new_plan
        stall_ref = None
        last_replan_t = now_t
        rec = {
            "index": len(replans) + 1,
            "tick": ticks_executed,
            "trigger": trigger,
            "from_xy": [round(rx, 3), round(ry, 3)],
            "obstacle_xy": [round(obs_xy[0], 3), round(obs_xy[1], 3)] if obs_xy else None,
            "new_length_m": new_plan.get("total_length_m"),
            "hard_clearance_used_m": new_plan.get("hard_clearance_used_m"),
            "waypoints_count": len(sub_waypoints),
        }
        last_replan_xy = (rx, ry)
        rec["counted"] = bool(counts_against_budget)
        rec["identical_path"] = bool(identical)
        if cluster is not None:
            rec["cluster_xy"] = [round(cluster["x"], 3), round(cluster["y"], 3)]
        if counts_against_budget:
            rec["index"] = len(replans) + 1
            replans.append(rec)
            if cluster is not None:
                cluster["counted_at"] = (rx, ry)
        else:
            uncounted_replans += 1
            rec["index"] = len(replans)
            uncounted_replan_log.append(rec)
        trace.append({"tick": ticks_executed, "action": "replan", **rec})
        return True

    try:
        if prepare_wheels_fn is not None:
            prepare_wheels_fn()

        cam_live = floor_guard
        cam_owned = False
        if cam_live is not None and not hasattr(cam_live, "_fg_mod"):
            cam_live._fg_mod = _load_floor_guard_module()
        if cam_live is None and (floor_guard_source is not None or _real_robot):
            cam_live = start_live_floor_guard(source=floor_guard_source)
            cam_owned = cam_live is not None
        cam_stop_info: Optional[Dict[str, Any]] = None

        # Forward-first navigation state for this drive.
        _untracked_set_wheels = set_wheels_fn
        fwd: Dict[str, Any] = {
            "pose": (rx0, ry0, ryaw0),
            "dir": 0,
            "cmd": (0, 0),
            "t": _clock(),
            "reverse_m": 0.0,
            "forward_m": 0.0,
            "reverses": [],
            "memory": {},
            "seen": {},
            "hits": [],
            "blocked": {},
            "recoveries": 0,
            "scans": 0,
            "stalls": 0,
            "pending": None,
            "maneuver": None,
            "stall_previous": [],
            "progress_t": _clock(),
            "best_remaining": None,
            "best_heading": None,
            "heading_target": None,
            "route_m": (float(astar_plan_info.get("total_length_m") or 0.0)
                        if isinstance(astar_plan_info, dict) else math.hypot(final_goal_x-rx0, final_goal_y-ry0)),
            "dock": False,
            "limit_reason": None,
            "tick": 0,
        }

        def _fw_world(x, y, pose=None):
            px, py, pa = fwd["pose"] if pose is None else pose
            c, sn = math.cos(math.radians(pa)), math.sin(math.radians(pa))
            return (px + c*x - sn*y, py + sn*x + c*y)

        def _fw_local(x, y):
            px, py, pa = fwd["pose"]
            c, sn = math.cos(math.radians(pa)), math.sin(math.radians(pa))
            dx, dy = x-px, y-py
            return (c*dx + sn*dy, -sn*dx + c*dy)

        def _fw_set_wheels(a, b):
            now_w = _clock()
            pa, pb = fwd["cmd"]
            prev_lin = (-float(pa) + float(pb)) / 2.0
            dt_w = max(0.0, min(1.0, now_w - fwd["t"]))
            # Use the faster calibrated estimate to keep reverse travel bounded.
            speed_m = max(abs(prev_lin) / 600.0 * SWEEP_ESCAPE_MPS_AT_600, 0.0) * dt_w
            if fwd["dir"] < 0 and pa > 0 and pb < 0:
                fwd["reverse_m"] += speed_m
            elif fwd["dir"] > 0 and pa < 0 and pb > 0:
                fwd["forward_m"] += max(0.0, abs(prev_lin) / 600.0 * LINEAR_M_PER_SEC_AT_600 * dt_w)
                if fwd["forward_m"] >= 0.40:
                    fwd["reverse_m"] = 0.0
            lin_w = (-float(a) + float(b)) / 2.0
            new_dir = 0
            if a*b < 0:
                new_dir = 1 if lin_w > 0 else -1
            if new_dir == -1 and fwd["dir"] != -1:
                pose_w = fwd["pose"]
                if not fwd["dock"]:
                    fwd["reverses"].append((pose_w[0], pose_w[1], now_w))
                fwd["forward_m"] = 0.0
            if new_dir:
                fwd["dir"] = new_dir
            fwd["cmd"] = (a, b)
            fwd["t"] = now_w
            return _untracked_set_wheels(a, b)

        set_wheels_fn = _fw_set_wheels

        def _fw_read_scan():
            try:
                if corridor_scan_fn is not None:
                    return corridor_scan_fn()
                if _real_robot:
                    return fetch_lidar_scan(url=lidar_url, timeout_s=0.5).get("points")
                return _LAST_LIVE_SCAN.get("points")
            except Exception:
                return None

        def _fw_remember(points, confirmed=True):
            now_m = _clock()
            for q in points or []:
                try:
                    x, y = float(q[0]), float(q[1])
                except Exception:
                    continue
                if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x, y) > 1.8:
                    continue
                wx, wy = _fw_world(x, y)
                key = (int(math.floor(wx/0.06)), int(math.floor(wy/0.06)))
                if not confirmed:
                    seen = fwd["seen"].get(key)
                    tick_m = fwd["tick"]
                    if seen is None or seen[0] < tick_m:
                        count_m = 1 if seen is None else seen[1] + 1
                        fwd["seen"][key] = (tick_m, count_m)
                    if fwd["seen"][key][1] < 2:
                        continue
                fwd["memory"][key] = (wx, wy, now_m)

        def _fw_sync_pose():
            base = fwd.get("pose_anchor")
            ob = fwd.get("odom_anchor")
            if base is None or ob is None or odom_pred is None:
                return
            _odom_integrate()
            dx, dy = odom_pred[0] - ob[0], odom_pred[1] - ob[1]
            da = math.radians(base[2] - ob[2])
            fwd["pose"] = (
                base[0] + math.cos(da) * dx - math.sin(da) * dy,
                base[1] + math.sin(da) * dx + math.cos(da) * dy,
                normalize_deg(base[2] + odom_pred[2] - ob[2]),
            )

        def _fw_capture():
            _fw_sync_pose()
            if cam_live is None:
                return
            mem_c = getattr(cam_live, "_depth_memory", None)
            if mem_c is None:
                mem_c = getattr(getattr(cam_live, "guard", None), "_depth_memory", None)
            if mem_c is None or not hasattr(mem_c, "robot_points"):
                return
            try:
                # Use the depth camera's expiring observations. Re-copying expired
                # points would make a short-lived depth error persist indefinitely.
                source_c = getattr(mem_c, "sweep_points", None)
                pts_c = source_c() if callable(source_c) else mem_c.robot_points()
            except Exception:
                return
            frame_c = getattr(mem_c, "last_key", None)
            if frame_c is not None and fwd.get("captured_frame") == frame_c:
                return
            fwd["captured_frame"] = frame_c
            confirmed_c = [q for q in pts_c if len(q) < 3 or int(q[2]) >= 2]
            if isinstance(getattr(mem_c, "cells", None), dict) and hasattr(mem_c, "_robot"):
                now_c = _clock()
                try:
                    clock_c = mem_c.clock()
                    for cell_c in list(mem_c.cells.values()):
                        if int(cell_c.get("hits", 1)) < 2:
                            continue
                        age_c = max(0.0, clock_c - float(cell_c["t"]))
                        if age_c > 30.0:
                            continue
                        x_c, y_c = mem_c._robot(cell_c["x"], cell_c["y"])
                        if not (math.isfinite(x_c) and math.isfinite(y_c)) or math.hypot(x_c, y_c) > 1.8:
                            continue
                        wx_c, wy_c = _fw_world(x_c, y_c)
                        key_c = (int(math.floor(wx_c/0.06)), int(math.floor(wy_c/0.06)))
                        tm_c = now_c - age_c
                        old_c = fwd["memory"].get(key_c)
                        if old_c is None or old_c[2] < tm_c:
                            fwd["memory"][key_c] = (wx_c, wy_c, tm_c)
                except Exception:
                    _fw_remember(confirmed_c, confirmed=True)
            else:
                _fw_remember(confirmed_c, confirmed=True)
            _fw_remember([q for q in pts_c if len(q) >= 3 and int(q[2]) < 2], confirmed=False)

        def _fw_depth():
            _fw_capture()
            now_d = _clock()
            out_d = list(depth_points_from_live(cam_live))
            px, py, _ = fwd["pose"]
            expired = []
            for key, (wx, wy, tm) in fwd["memory"].items():
                ttl_d = fwd.get("memory_ttl", {}).get(key, 30.0)
                if now_d - tm > ttl_d:
                    expired.append(key)
                    continue
                if math.hypot(wx-px, wy-py) <= 1.8:
                    out_d.append(_fw_local(wx, wy))
            for key in expired:
                del fwd["memory"][key]
                fwd.get("memory_ttl", {}).pop(key, None)
            return out_d

        def _fw_stop():
            try:
                set_wheels_fn(0, 0)
            except Exception:
                pass
            _odom_integrate()
            odom_cmd[0], odom_cmd[1] = 0, 0
            ramp_prev[0], ramp_prev[1] = 0, 0
            if cam_live is not None:
                try:
                    if hasattr(cam_live, "note_motion"):
                        cam_live.note_motion(0, 0)
                    if hasattr(cam_live, "set_applied_motion"):
                        cam_live.set_applied_motion(0, 0)
                except Exception:
                    pass

        def _fw_timeout():
            now_t = _clock()
            prog_t = fwd.get("timeout_progress")
            if prog_t is not None:
                last_t = max(float(prog_t["t"]), float(fwd.get("dock_progress_t") or 0.0))
            else:
                last_t = t0
            limit_t = navigation_timeout_limit(wall_timeout_s, fwd["route_m"], now_t, t0, last_t)
            return now_t - t0 >= limit_t

        def _fw_note_hit(h):
            if h is None:
                return
            try:
                wx, wy = _fw_world(float(h[0]), float(h[1]))
            except Exception:
                return
            fwd["hits"].append((wx, wy, float(h[1])))
            fwd["hits"] = fwd["hits"][-12:]

        def _fw_oscillating():
            px, py, _ = fwd["pose"]
            near = [r for r in fwd["reverses"] if math.hypot(r[0]-px, r[1]-py) <= 0.80]
            return len(near) >= 2

        def _fw_choose_forward(scan, depth_f, avoid=()):
            if not scan:
                return None
            try:
                if cam_live is not None:
                    dec_f = cam_live.decide("forward", near_home=False,
                        goal_dist_m=math.hypot(fwd["pose"][0]-final_goal_x, fwd["pose"][1]-final_goal_y))
                    if isinstance(dec_f, dict) and dec_f.get("action") == "stop":
                        return None
            except Exception:
                return None
            if lidar_guard_fn is not None:
                try:
                    if lidar_guard_fn("forward").get("state") != "clear":
                        return None
                except Exception:
                    return None

            px, py, pa = fwd["pose"]
            tx, ty = final_goal_x, final_goal_y
            if sub_waypoints:
                sw_f = sub_waypoints[min(sub_idx, len(sub_waypoints)-1)]
                tx, ty = float(sw_f["x_m"]), float(sw_f["y_m"])
            target_f = normalize_deg(math.degrees(math.atan2(ty-py, tx-px))-pa)
            gaps_f = observe_forward_gaps(scan, depth_f, target_deg=target_f)
            candidates = []
            for g in gaps_f:
                ga = float(g["angle_deg"])
                for turn_f in ((220, 150) if abs(ga) >= 20 else (150,)):
                    delta_f = (1 if ga > 0 else -1) * turn_f if abs(ga) >= 5 else 0
                    candidates.append((-550 + delta_f, 550 + delta_f, ga))
            candidates.extend([(-500, 500, 0.0), (-350, 650, 20.0), (-650, 350, -20.0),
                               (-280, 720, 30.0), (-720, 280, -30.0)])

            lp_f = lidar_points_robot(scan)
            for a, b, ang_f in candidates:
                if any(abs((a+b)- (u+v)) < 100 for u, v in avoid):
                    continue
                blocked_f = False
                for q in depth_f:
                    xq, yq = float(q[0]), float(q[1])
                    if abs(yq) <= SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M and 0.0 < xq <= SWEEP_FRONT_M + 0.18:
                        # A close obstacle directly ahead cannot be passed by a short arc.
                        if abs(a+b) <= 80 or xq <= SWEEP_FRONT_M + 0.05:
                            blocked_f = True
                            break
                        # Let a steering arc pass only if it moves away from this point.
                        if (a+b) * yq >= 0:
                            blocked_f = True
                            break
                if blocked_f:
                    continue
                if a == -b:
                    if not sweep_straight_check(scan, depth_f, "forward", 0.18)["clear"]:
                        continue
                elif footprint_sweep_hit(depth_f, a, b, turn_deg=ang_f, lidar_points=lp_f) is not None:
                    continue
                # Check actual nearby points along the initial forward direction.
                heading_f = 0.0 if a == -b else (12.0 if a+b > 0 else -12.0)
                pts_check = _clean_nav_points(scan, depth_f, radius=1.0)
                if forward_course_length(pts_check, heading_f, horizon=0.30) < 0.18:
                    continue
                return (int(a), int(b))
            return None

        def _fw_remember_scan(info):
            all_pts = list(info.get("obstacles") or [])
            weak = set()
            for q in info.get("single_frame_obstacles") or []:
                weak.add((float(q[0]), float(q[1])))
            strong = [q for q in all_pts if (float(q[0]), float(q[1])) not in weak]
            _fw_remember(strong, confirmed=True)
            ttl = fwd.setdefault("memory_ttl", {})
            for q in strong:
                wx, wy = _fw_world(float(q[0]), float(q[1]))
                ttl.pop((int(math.floor(wx/0.06)), int(math.floor(wy/0.06))), None)
            # Keep a single-frame observation briefly, but do not let it block
            # navigation for the whole drive.
            for q in all_pts:
                if (float(q[0]), float(q[1])) not in weak:
                    continue
                x, y = float(q[0]), float(q[1])
                if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x, y) > 1.8:
                    continue
                wx, wy = _fw_world(x, y)
                key = (int(math.floor(wx/0.06)), int(math.floor(wy/0.06)))
                if key not in fwd["memory"]:
                    fwd["memory"][key] = (wx, wy, _clock())
                    ttl[key] = 5.0

        def _fw_gap_recover(reason):
            """Stop, look left/right, mark the blocked side and route through the widest gap."""
            nonlocal sub_waypoints, sub_idx, path_start_xy, astar_plan_info
            nonlocal stall_ref, stall_prev_t, locked_turn_sign, last_replan_t
            _fw_stop()
            if fwd["recoveries"] >= 5:
                fwd["reverses"] = []
                fwd["no_reverse"] = True
                return False
            fwd["recoveries"] += 1
            scan_info = None
            should_scan = head_scan_fn is not None and fwd["scans"] < 4
            if should_scan:
                fwd["scans"] += 1
                side_hint = 0
                if fwd["hits"]:
                    hy = _fw_local(fwd["hits"][-1][0], fwd["hits"][-1][1])[1]
                    side_hint = -1 if hy < 0 else 1
                try:
                    scan_info = head_scan_fn(first_side=-side_hint if side_hint else 1)
                except InterruptedError:
                    raise
                except Exception as exc_h:
                    scan_info = {"ok": False, "error": "%s: %s" % (type(exc_h).__name__, exc_h)}
                fwd["last_scan"] = (ticks_executed, _clock())
                if isinstance(scan_info, dict):
                    _fw_remember_scan(scan_info)
                trace.append({
                    "tick": ticks_executed, "action": "head_scan", "reason": reason,
                    "ok": bool(isinstance(scan_info, dict) and scan_info.get("ok")),
                    "views": (scan_info.get("views") if isinstance(scan_info, dict) else None),
                    "obstacles": len((scan_info.get("obstacles") or [])) if isinstance(scan_info, dict) else 0,
                    "error": scan_info.get("error") if isinstance(scan_info, dict) else None,
                })
                if isinstance(scan_info, dict) and scan_info.get("centered") is False:
                    _fw_stop()
                    raise RuntimeError("Kopf konnte nach dem Umschauen nicht zentriert werden; Fahrt gestoppt.")
                if abort_check is not None and abort_check():
                    return False

            scan_r = _fw_read_scan()
            depth_r = _fw_depth()
            now_r = _clock()
            px, py, pa = fwd["pose"]

            # Mark the side that repeatedly blocked the controller, and extend the
            # marked area away from E.T. along that side. Keep the robot's own cell free.
            marked = []
            recent_hits = []
            for hx, hy, _ in fwd["hits"]:
                lx, ly = _fw_local(hx, hy)
                if math.hypot(lx, ly) <= 1.3:
                    recent_hits.append((hx, hy, lx, ly))
            if not recent_hits and reason in ("stalled", "blocked"):
                # No specific sweep point (e.g. forward stall): mark a small area
                # immediately ahead only when an actual forward obstacle was seen.
                pass
            blocked_side = 0
            if recent_hits:
                blocked_side = -1 if recent_hits[-1][3] < 0 else 1
                hx, hy, lx, ly = recent_hits[-1]
                lateral_sign = -1 if ly < 0 else 1
                marked.append((hx, hy))

            if dyn_obs is not None:
                for mx, my in marked:
                    fwd["blocked"][dyn_obs._w2g(mx, my)] = (mx, my)
                # Include observed low obstacles in the replanning map.
                for dx_r, dy_r in _clean_nav_points(None, depth_r, resolution=0.10, radius=1.5):
                    wx, wy = _fw_world(dx_r, dy_r)
                    if math.hypot(dx_r, dy_r) >= 0.36:
                        fwd["blocked"][dyn_obs._w2g(wx, wy)] = (wx, wy)
                for mx, my in fwd["blocked"].values():
                    dyn_obs.cells[dyn_obs._w2g(mx, my)] = now_r + DYNAMIC_OBS_TTL_S

            tx, ty = final_goal_x, final_goal_y
            if sub_waypoints:
                # Use a point farther along the remaining route rather than a nearby
                # intermediate waypoint that caused the original right/left correction.
                acc_r = 0.0
                prev_r = (px, py)
                for sw_r in sub_waypoints[sub_idx:]:
                    tx, ty = float(sw_r["x_m"]), float(sw_r["y_m"])
                    acc_r += math.hypot(tx-prev_r[0], ty-prev_r[1])
                    prev_r = (tx, ty)
                    if math.hypot(tx-px, ty-py) >= 0.65:
                        break
            target_r = normalize_deg(math.degrees(math.atan2(ty-py, tx-px))-pa)

            # Gap analysis rotates with the robot. If the route is behind, evaluate
            # the direction toward the route by rotating all sensor data.
            rotate_r = 0.0
            if abs(target_r) > 70.0:
                rotate_r = target_r
            if rotate_r:
                cr, sr = math.cos(math.radians(-rotate_r)), math.sin(math.radians(-rotate_r))
                scan_eval = [[normalize_deg(float(q[0])-rotate_r), q[1]] + list(q[2:]) for q in (scan_r or [])]
                depth_eval = [(cr*q[0]-sr*q[1], sr*q[0]+cr*q[1]) for q in depth_r]
                gaps_r = observe_forward_gaps(scan_eval, depth_eval, target_deg=0.0)
                for g in gaps_r:
                    g["angle_deg"] = normalize_deg(g["angle_deg"] + rotate_r)
            else:
                gaps_r = observe_forward_gaps(scan_r, depth_r, target_deg=target_r)

            chosen = None
            new_path = None
            new_plan_r = None
            goal_dist_r = math.hypot(final_goal_x-px, final_goal_y-py)
            planning = None
            if has_floor_map and fm is not None:
                if dyn_obs is not None:
                    planning = dyn_obs.make_planning_map(now_r)
                else:
                    planning = fm

            for g in gaps_r:
                ga = float(g["angle_deg"])
                gd = min(float(g["distance_m"]), goal_dist_r)
                if gd < 0.20:
                    continue
                gx, gy = _fw_world(gd*math.cos(math.radians(ga)), gd*math.sin(math.radians(ga)))
                gap_wp = {"x_m": round(gx, 4), "y_m": round(gy, 4), "narrow_passage": True,
                          "min_clearance_m": g["center_clearance_m"], "recovery_gap": True}
                if planning is not None:
                    clr_r = _clearance_lookup(planning)
                    # Reject a gap whose centre is too close to a marked obstacle.
                    if clr_r(gx, gy) < 0.25:
                        smaller = max(0.35, gd-0.20)
                        gx2, gy2 = _fw_world(smaller*math.cos(math.radians(ga)), smaller*math.sin(math.radians(ga)))
                        if clr_r(gx2, gy2) < 0.25:
                            continue
                        gx, gy = gx2, gy2
                        gap_wp["x_m"], gap_wp["y_m"] = round(gx, 4), round(gy, 4)
                    try:
                        plan_r = plan_path_astar(planning, (gx, gy), (final_goal_x, final_goal_y),
                                                 home_departure=False)
                    except Exception:
                        plan_r = {"ok": False}
                    if not plan_r.get("ok") or len(plan_r.get("waypoints") or []) < 2:
                        continue
                    tail_r = list(plan_r["waypoints"][1:])
                    new_plan_r = dict(plan_r)
                    new_plan_r["waypoints"] = [
                        {"x_m": round(px, 4), "y_m": round(py, 4), "narrow_passage": False}
                    , gap_wp] + tail_r
                    new_path = [gap_wp] + tail_r
                else:
                    new_path = [gap_wp, {"x_m": round(final_goal_x, 4), "y_m": round(final_goal_y, 4),
                                         "narrow_passage": False}]
                chosen = g
                break

            event_r = {
                "tick": ticks_executed, "action": "forward_recovery", "reason": reason,
                "blocked_side": "right" if blocked_side < 0 else ("left" if blocked_side > 0 else None),
                "blocked_xy": [[round(x, 3), round(y, 3)] for x, y in marked[:1]],
                "gaps": [{k: g[k] for k in ("angle_deg", "width_m", "free_m")} for g in gaps_r],
                "chosen": ({k: chosen[k] for k in ("angle_deg", "width_m", "free_m")} if chosen else None),
                "replanned": new_path is not None,
            }
            trace.append(event_r)
            if new_path is not None:
                sub_waypoints = new_path
                sub_idx = 0
                path_start_xy = (px, py)
                if new_plan_r is not None:
                    astar_plan_info = new_plan_r
                replans.append({
                    "index": len(replans)+1, "tick": ticks_executed, "trigger": reason,
                    "from_xy": [round(px, 3), round(py, 3)],
                    "obstacle_xy": event_r["blocked_xy"][0] if event_r["blocked_xy"] else None,
                    "waypoints_count": len(new_path), "counted": True,
                })
                last_replan_t = now_r
                fwd["best_remaining"] = None
                fwd["best_heading"] = None

            fwd["reverses"] = []
            sweep_state["count"] = 0
            sweep_state["opposite"] = None
            sweep_state["partial_ticks"] = 0
            stall_ref = None
            stall_prev_t = None
            locked_turn_sign = 0
            ramp_last_t[0] = None

            if reason == "stalled":
                avoid_r = list(fwd["stall_previous"])
                choice_r = _fw_choose_forward(scan_r, depth_r, avoid=avoid_r)
                if choice_r is None:
                    return False
                fwd["maneuver"] = {
                    "x": px, "y": py, "t": _clock(),
                    "yaw": pa,
                    "heading": normalize_deg(pa + (0.0 if choice_r[0] == -choice_r[1]
                                                  else (20.0 if sum(choice_r) > 0 else -20.0))),
                    "wheels": choice_r,
                }
                event_r["forward_wheels"] = list(choice_r)
                return True
            return new_path is not None

        def _fw_maneuver_recover(reason, reuse_scan=False):
            """Mandatory recovery: scan, mark obstacles, plan and execute a checked maneuver."""
            nonlocal sub_waypoints, sub_idx, path_start_xy, astar_plan_info
            nonlocal stall_ref, stall_prev_t, locked_turn_sign, last_replan_t
            nonlocal prev_pose, prior_pose, spin_prev_yaw, active_mode, odom_pred
            _fw_sync_pose()
            _fw_stop()
            state = fwd.setdefault("terminal", {"calls": 0, "failed": []})
            if state["calls"] >= 8:
                return False
            if not enable_replanning:
                return False
            if reason == "stalled":
                state["stall_calls"] = state.get("stall_calls", 0) + 1
                if state["stall_calls"] > 3:
                    return False
            state["calls"] += 1
            if abort_check is not None and abort_check():
                return False

            scan_recent = fwd.get("last_scan")
            reuse = bool(reuse_scan and scan_recent is not None
                         and scan_recent[0] == ticks_executed)
            if head_scan_fn is not None and not reuse:
                side_hint = 0
                if fwd["hits"]:
                    side_hint = -1 if _fw_local(fwd["hits"][-1][0], fwd["hits"][-1][1])[1] < 0 else 1
                try:
                    scan_info = head_scan_fn(first_side=-side_hint if side_hint else 1)
                except InterruptedError:
                    raise
                except Exception as exc:
                    scan_info = {"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)}
                fwd["scans"] += 1
                fwd["last_scan"] = (ticks_executed, _clock())
                if isinstance(scan_info, dict):
                    _fw_remember_scan(scan_info)
                trace.append({
                    "tick": ticks_executed, "action": "head_scan", "reason": reason,
                    "ok": bool(isinstance(scan_info, dict) and scan_info.get("ok")),
                    "views": scan_info.get("views") if isinstance(scan_info, dict) else None,
                    "obstacles": len(scan_info.get("obstacles") or []) if isinstance(scan_info, dict) else 0,
                    "error": scan_info.get("error") if isinstance(scan_info, dict) else None,
                })
                if isinstance(scan_info, dict) and scan_info.get("centered") is False:
                    _fw_stop()
                    raise RuntimeError("Kopf konnte nach dem Umschauen nicht zentriert werden; Fahrt gestoppt.")
                if abort_check is not None and abort_check():
                    return False

            def set_cmd(a, b):
                _odom_integrate()
                if cam_live is not None:
                    try:
                        if hasattr(cam_live, "note_motion"):
                            cam_live.note_motion(odom_cmd[0], odom_cmd[1])
                    except Exception:
                        pass
                set_wheels_fn(a, b)
                odom_cmd[0], odom_cmd[1] = int(a), int(b)
                if cam_live is not None:
                    try:
                        if hasattr(cam_live, "set_applied_motion"):
                            cam_live.set_applied_motion(a, b)
                    except Exception:
                        pass

            def stop_cmd():
                set_cmd(0, 0)
                _fw_sync_pose()

            def run_segment(kind, amount):
                """Execute one segment, rechecking sensors; rotate in increments <= 10 deg."""
                nonlocal odom_pred
                remaining = float(amount)
                chunks = []
                segment_start = tuple(fwd["pose"])
                if kind == "turn":
                    while abs(remaining) > 0.5:
                        ch = math.copysign(min(10.0, abs(remaining)), remaining)
                        chunks.append(ch)
                        remaining -= ch
                else:
                    chunks = [remaining]
                for chunk in chunks:
                    _fw_sync_pose()
                    start = tuple(fwd["pose"])
                    t_start = _clock()
                    target_yaw = normalize_deg(start[2] + chunk)
                    done = False
                    last_sensor = -1.0
                    sensor_ok = False
                    try:
                        while True:
                            if abort_check is not None and abort_check():
                                raise InterruptedError("Motion aborted by et_stop")
                            _fw_sync_pose()
                            now = _clock()
                            pose = fwd["pose"]
                            if kind == "turn":
                                err = normalize_deg(target_yaw - pose[2])
                                progress_done = err * chunk <= 0.0 or abs(err) <= 1.5
                            else:
                                progress_done = math.hypot(pose[0]-start[0], pose[1]-start[1]) >= abs(chunk)
                            if progress_done:
                                done = True
                                break
                            limit_t = 5.0 if kind == "turn" else max(6.0, abs(chunk) / 0.025 + 2.0)
                            if now - t_start > limit_t or _fw_timeout():
                                break
                            if now - last_sensor >= 0.10 or last_sensor < 0:
                                sc = _fw_read_scan()
                                if not sc:
                                    break
                                dp = _fw_depth()
                                pts = _clean_nav_points(sc, dp, resolution=0.04, radius=1.5)
                                if kind == "reverse":
                                    sensor_ok = safe_reverse_check(
                                        sc, dp, min(0.06, abs(chunk)), guard=lidar_guard_fn)["clear"]
                                    sensor_ok = sensor_ok and recovery_move_hit(pts, distance=-0.04) is None
                                elif kind == "turn":
                                    sensor_ok = recovery_move_hit(pts, angle=err) is None
                                else:
                                    sensor_ok = recovery_move_hit(pts, distance=0.08) is None
                                    if sensor_ok and lidar_guard_fn is not None:
                                        try:
                                            sensor_ok = lidar_guard_fn("forward").get("state") == "clear"
                                        except Exception:
                                            sensor_ok = False
                                    if sensor_ok and cam_live is not None:
                                        try:
                                            dec = cam_live.decide("forward", near_home=False,
                                                goal_dist_m=math.hypot(fwd["pose"][0]-final_goal_x,
                                                                       fwd["pose"][1]-final_goal_y))
                                            if isinstance(dec, dict) and dec.get("action") == "stop":
                                                sensor_ok = False
                                        except Exception:
                                            sensor_ok = False
                                last_sensor = now
                            if not sensor_ok:
                                break
                            elapsed = now - t_start
                            if kind == "turn":
                                sp = 450 if elapsed < 0.15 else (500 if abs(err) < 4.0 else 650)
                                a = b = sp if chunk > 0 else -sp
                            elif kind == "reverse":
                                sp = 400 if elapsed < 0.15 else 480
                                a, b = sp, -sp
                            else:
                                sp = 450 if elapsed < 0.15 else (600 if reason == "stalled" else 520)
                                a, b = -sp, sp
                            set_cmd(a, b)
                            _sleep(0.05)
                            fault = wheel_health.poll(_clock(), a, b)
                            if fault:
                                fwd["terminal_wheel_fault"] = fault
                                break
                    finally:
                        stop_cmd()
                    if not done:
                        return False
                # Confirm the movement independently: encoders can slip, and
                # commanded-time odometry cannot detect a stationary robot.
                try:
                    prior_pose = tuple(fwd["pose"])
                    observed = _do_localize(fast_track=True, allow_global_fallback=False)
                except Exception:
                    observed = None
                if isinstance(observed, dict) and _is_conf_ok(observed):
                    actual = (float(observed.get("robot_x_m", fwd["pose"][0])),
                              float(observed.get("robot_y_m", fwd["pose"][1])),
                              float(observed.get("robot_yaw_deg", fwd["pose"][2])))
                    if kind == "turn":
                        expected = abs(float(amount))
                        measured = abs(normalize_deg(actual[2] - segment_start[2]))
                    else:
                        expected = abs(float(amount))
                        measured = math.hypot(actual[0]-segment_start[0], actual[1]-segment_start[1])
                    if math.hypot(actual[0]-fwd["pose"][0], actual[1]-fwd["pose"][1]) <= 0.65:
                        fwd["pose"] = actual
                        fwd["pose_anchor"] = actual
                        odom_pred = actual
                        fwd["odom_anchor"] = actual
                        prior_pose = actual
                    if expected >= (5.0 if kind == "turn" else 0.08) and measured < 0.35 * expected:
                        trace.append({"tick": ticks_executed, "action": "maneuver_no_motion",
                                      "segment": kind, "expected": round(expected, 3),
                                      "measured": round(measured, 3)})
                        return False
                return True

            success = False
            try:
                for attempt in range(3):
                    if abort_check is not None and abort_check():
                        raise InterruptedError("Motion aborted by et_stop")
                    if _fw_timeout() or fwd.get("terminal_wheel_fault"):
                        break
                    _fw_sync_pose()
                    scan = _fw_read_scan()
                    if not scan:
                        trace.append({"tick": ticks_executed, "action": "maneuver_recovery",
                                      "reason": reason, "result": "lidar_unavailable"})
                        break
                    depth = _fw_depth()
                    points = _clean_nav_points(scan, depth, resolution=0.05, radius=1.8)
                    px, py, pa = fwd["pose"]
                    now = _clock()

                    # Store actual nearby obstacles; do not extend an artificial barrier
                    # across a free passage beside them.
                    if dyn_obs is not None:
                        for hx, hy, _ in fwd["hits"][-4:]:
                            lx, ly = _fw_local(hx, hy)
                            if 0.30 <= math.hypot(lx, ly) <= 1.3:
                                fwd["blocked"][dyn_obs._w2g(hx, hy)] = (hx, hy)
                        for lx, ly in _clean_nav_points(None, depth, resolution=0.10, radius=1.5):
                            if math.hypot(lx, ly) >= 0.36:
                                wx, wy = _fw_world(lx, ly)
                                fwd["blocked"][dyn_obs._w2g(wx, wy)] = (wx, wy)
                        for wx, wy in fwd["blocked"].values():
                            dyn_obs.cells[dyn_obs._w2g(wx, wy)] = now + DYNAMIC_OBS_TTL_S

                    planning = None
                    if has_floor_map and fm is not None:
                        base_map = dyn_obs.make_planning_map(now) if dyn_obs is not None else fm
                        planning = FloorMap(res_m=base_map.res_m)
                        planning.grid = dict(base_map.grid)
                        for lx, ly in _clean_nav_points(scan, (), resolution=0.10, radius=1.8):
                            wx, wy = _fw_world(lx, ly)
                            planning.grid[planning.world_to_cell(wx, wy)] = max(
                                planning.grid.get(planning.world_to_cell(wx, wy), 0.0),
                                LOG_ODDS_OCC_THRESH + 1.5)

                    reverse_options = [0.0]
                    if not (reason == "stalled" and fwd.get("last_reverse_stall")):
                        reverse_options += [0.15, 0.30]
                    allowed_reverse = [0.0]
                    for rv in reverse_options[1:]:
                        if safe_reverse_check(scan, depth, rv, guard=lidar_guard_fn)["clear"]:
                            allowed_reverse.append(rv)
                    # Bound cumulative reversing across repeated recoveries.
                    if fwd.get("recovery_reverse_total", 0.0) >= 0.60:
                        allowed_reverse = [0.0]

                    goal_angle = normalize_deg(math.degrees(math.atan2(final_goal_y-py, final_goal_x-px))-pa)
                    target = goal_angle
                    extra = []
                    if planning is not None:
                        for rv in (allowed_reverse[0], allowed_reverse[-1]):
                            sx, sy = _fw_world(-rv, 0.0)
                            try:
                                pl = plan_path_astar(planning, (sx, sy), (final_goal_x, final_goal_y),
                                                     hard_clearance_m=SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M + 0.01,
                                                     doorway_waypoints=False, home_departure=False)
                            except Exception:
                                pl = {"ok": False}
                            if pl.get("ok"):
                                wps_a = pl.get("waypoints") or []
                                look = None
                                for wp in wps_a[1:]:
                                    look = (float(wp["x_m"]), float(wp["y_m"]))
                                    if math.hypot(look[0]-sx, look[1]-sy) >= 0.35:
                                        break
                                if look is not None:
                                    ang = normalize_deg(math.degrees(math.atan2(look[1]-sy, look[0]-sx))-pa)
                                    extra.append(ang)
                                    if len(extra) == 1:
                                        target = ang
                            if len(allowed_reverse) == 1:
                                break

                    candidates = recovery_candidates(
                        points, target_deg=target, reverse_options=allowed_reverse,
                        prefer_straight=(reason == "stalled" and attempt == 0),
                        extra_angles=extra)
                    selected = None
                    route = None
                    plan_info = None
                    astar_tries = 0
                    for cand in candidates:
                        ex, ey, ea = cand["end"]
                        wx, wy = _fw_world(ex, ey)
                        wh = normalize_deg(pa + ea)
                        if any(math.hypot(wx-fx, wy-fy) < 0.18 and abs(normalize_deg(wh-fh)) < 25.0
                               for fx, fy, fh in state["failed"]):
                            continue
                        gd = math.hypot(final_goal_x-px, final_goal_y-py)
                        if gd <= math.hypot(ex, ey) + 0.05 and abs(goal_angle) <= 10.0 and cand["reverse_m"] == 0:
                            cand = dict(cand, forward_m=max(0.05, min(cand["forward_m"], gd)))
                        endwp = {"x_m": round(wx, 4), "y_m": round(wy, 4),
                                 "narrow_passage": True, "recovery_gap": True}
                        if planning is not None:
                            if astar_tries >= 8:
                                break
                            astar_tries += 1
                            try:
                                plan = plan_path_astar(
                                    planning, (wx, wy), (final_goal_x, final_goal_y),
                                    hard_clearance_m=SWEEP_HALF_WIDTH_M + SWEEP_MARGIN_M + 0.01,
                                    doorway_waypoints=False, home_departure=False)
                            except Exception:
                                plan = {"ok": False}
                            if not plan.get("ok"):
                                try:
                                    plan = plan_path_astar(
                                        planning, (wx, wy), (final_goal_x, final_goal_y),
                                        hard_clearance_m=0.25,
                                        doorway_waypoints=False, home_departure=False)
                                except Exception:
                                    plan = {"ok": False}
                            if not plan.get("ok") or len(plan.get("waypoints") or []) < 2:
                                continue
                            plan_info = dict(plan)
                            tail = list(plan["waypoints"][1:])
                            plan_info["waypoints"] = [
                                {"x_m": round(px, 4), "y_m": round(py, 4), "narrow_passage": False},
                                endwp] + tail
                            route = [endwp] + tail
                        else:
                            route = [endwp, {"x_m": round(final_goal_x, 4), "y_m": round(final_goal_y, 4),
                                             "narrow_passage": False}]
                        selected = cand
                        break

                    event = {
                        "tick": ticks_executed, "action": "maneuver_recovery", "reason": reason,
                        "attempt": attempt + 1, "candidates": len(candidates),
                        "reverse_options": allowed_reverse,
                        "selected": ({k: selected[k] for k in ("reverse_m", "turn_deg", "forward_m")}
                                     if selected else None),
                        "pose": [round(px, 3), round(py, 3), round(pa, 2)],
                        "near_lidar": [[round(x, 3), round(y, 3)] for x, y in
                                       sorted(_clean_nav_points(scan, (), .1, 1.2),
                                              key=lambda q: math.hypot(q[0], q[1]))[:12]],
                        "near_depth": [[round(x, 3), round(y, 3)] for x, y in
                                       sorted(_clean_nav_points(None, depth, .1, 1.2),
                                              key=lambda q: math.hypot(q[0], q[1]))[:12]],
                    }
                    trace.append(event)
                    if selected is None:
                        break

                    sub_waypoints = route
                    sub_idx = 0
                    path_start_xy = (px, py)
                    if plan_info is not None:
                        astar_plan_info = plan_info
                    replans.append({
                        "index": len(replans)+1, "tick": ticks_executed,
                        "trigger": "maneuver_" + str(reason),
                        "from_xy": [round(px, 3), round(py, 3)],
                        "obstacle_xy": None, "waypoints_count": len(route), "counted": True,
                    })
                    last_replan_t = now

                    ok = True
                    phase = None
                    if selected["reverse_m"] > 0:
                        phase = "reverse"
                        before = tuple(fwd["pose"])
                        ok = run_segment("reverse", selected["reverse_m"])
                        _fw_sync_pose()
                        fwd["recovery_reverse_total"] = fwd.get("recovery_reverse_total", 0.0) + math.hypot(
                            fwd["pose"][0]-before[0], fwd["pose"][1]-before[1])
                    if ok and abs(selected["turn_deg"]) >= 1.0:
                        phase = "turn"
                        ok = run_segment("turn", selected["turn_deg"])
                    if ok:
                        phase = "forward"
                        ok = run_segment("forward", selected["forward_m"])
                    event["result"] = "ok" if ok else "blocked_" + str(phase)
                    if ok:
                        success = True
                        break
                    state["failed"].append((
                        float(route[0]["x_m"]), float(route[0]["y_m"]),
                        normalize_deg(pa + selected["turn_deg"])))
            except InterruptedError:
                stop_cmd()
                if abort_check is not None and abort_check():
                    return False
                raise
            finally:
                stop_cmd()
                ramp_prev[0], ramp_prev[1] = 0, 0
                ramp_last_t[0] = None

            if success:
                prev_pose = tuple(fwd["pose"])
                prior_pose = odom_pred if odom_pred is not None else tuple(fwd["pose"])
                spin_prev_yaw = fwd["pose"][2]
                active_mode = None
                stall_ref = None
                stall_prev_t = None
                locked_turn_sign = 0
                fwd["reverses"] = []
                fwd["reverse_m"] = 0.0
                fwd["forward_m"] = 0.0
                fwd["no_reverse"] = False
                fwd["pending"] = None
                fwd["maneuver"] = None
                fwd["progress_t"] = _clock()
                fwd["best_remaining"] = None
                fwd["best_heading"] = None
                fwd["hits"] = []
                fwd.pop("last_sweep_recovery", None)
                fwd["recovery_reverse_total"] = 0.0
                sweep_state["count"] = 0
                sweep_state["opposite"] = None
                sweep_state["partial_ticks"] = 0
                sweep_state["reverse_ticks"] = 0
            return success

        def _fw_recover(reason):
            if not enable_replanning and reason not in ("stalled",):
                return _fw_gap_recover(reason)
            if reason == "stalled":
                ok_m = _fw_maneuver_recover(reason)
                fwd["terminal_failed_tick"] = None if ok_m else ticks_executed
                return ok_m
            ok_g = _fw_gap_recover(reason)
            if ok_g:
                fwd["terminal_failed_tick"] = None
                return True
            if abort_check is not None and abort_check():
                return False
            if not enable_replanning:
                return False
            ok_m = _fw_maneuver_recover(reason, reuse_scan=True)
            fwd["terminal_failed_tick"] = None if ok_m else ticks_executed
            return ok_m

        def _fw_terminal(reason):
            nonlocal wheel_fault
            if abort_check is not None and abort_check():
                return False
            if not enable_replanning:
                return False
            if fwd.get("terminal_failed_tick") == ticks_executed:
                return False
            _fw_stop()
            try:
                fwd["terminal_call"] = True
                ok_t = _fw_maneuver_recover(reason, reuse_scan=True)
            finally:
                fwd["terminal_call"] = False
                if fwd.get("terminal_wheel_fault"):
                    wheel_fault = fwd["terminal_wheel_fault"]
            return ok_t

        def _fw_home_dock():
            """Turn to the home heading, then reverse straight toward the wall behind home."""
            nonlocal arrived, stopped_by, last_loc, prior_pose, prev_pose, odom_pred
            nonlocal sweep_reason_de, wheel_fault
            _fw_sync_pose()
            _fw_stop()
            state = {"result": None, "reversed_m": 0.0, "rear_m": None}
            trace.append({"tick": ticks_executed, "action": "home_dock_start",
                          "pose": [round(float(v), 3) for v in fwd["pose"]]})
            hx, hy = float(final_goal_x), float(final_goal_y)
            hg = math.radians(final_goal_yaw)

            def home_xy(pose):
                dx, dy = pose[0] - hx, pose[1] - hy
                return (math.cos(hg)*dx + math.sin(hg)*dy,
                        -math.sin(hg)*dx + math.cos(hg)*dy)

            def command(a, b):
                _odom_integrate()
                if cam_live is not None:
                    try:
                        if hasattr(cam_live, "note_motion"):
                            cam_live.note_motion(odom_cmd[0], odom_cmd[1])
                    except Exception:
                        pass
                set_wheels_fn(a, b)
                odom_cmd[0], odom_cmd[1] = int(a), int(b)
                if cam_live is not None:
                    try:
                        if hasattr(cam_live, "set_applied_motion"):
                            cam_live.set_applied_motion(a, b)
                    except Exception:
                        pass

            def stop():
                command(0, 0)
                _fw_sync_pose()

            def relocate():
                nonlocal last_loc, prior_pose, prev_pose, odom_pred
                _fw_sync_pose()
                prior_pose = tuple(fwd["pose"])
                try:
                    observed = _do_localize(fast_track=True, allow_global_fallback=False)
                except Exception:
                    observed = None
                if not isinstance(observed, dict) or not _is_conf_ok(observed):
                    return False
                actual = (float(observed.get("robot_x_m", prior_pose[0])),
                          float(observed.get("robot_y_m", prior_pose[1])),
                          float(observed.get("robot_yaw_deg", prior_pose[2])))
                if math.hypot(actual[0]-prior_pose[0], actual[1]-prior_pose[1]) > 0.35:
                    return False
                last_loc = observed
                fwd["pose"] = actual
                fwd["pose_anchor"] = actual
                fwd["odom_anchor"] = actual
                odom_pred = actual
                prior_pose = actual
                prev_pose = actual
                if float(observed.get("confidence", 0.0)) >= MIN_CONFIDENCE_TO_DRIVE:
                    save_last_pose(actual[0], actual[1], actual[2], float(observed.get("confidence", 0.0)))
                return True

            mapped = []
            if has_floor_map and fm is not None:
                p0 = fwd["pose"]
                mapped = list(fm.occupied_points_near(p0[0], p0[1], radius_m=2.0))
                if dyn_obs is not None:
                    for key_d, expiry_d in dyn_obs.cells.items():
                        if expiry_d > _clock():
                            wx_d, wy_d = (key_d[0] + 0.5)*dyn_obs.res_m, (key_d[1] + 0.5)*dyn_obs.res_m
                            if math.hypot(wx_d-p0[0], wy_d-p0[1]) <= 2.0:
                                mapped.append((wx_d, wy_d))
            remembered = dict()
            lidar_memory = dict()

            def sensors():
                _fw_sync_pose()
                sc = _fw_read_scan()
                if not sc:
                    return None
                if lidar_guard_fn is not None:
                    try:
                        g = lidar_guard_fn("backward")
                    except Exception:
                        return None
                    if not isinstance(g, dict) or g.get("state") == "lost":
                        return None
                else:
                    g = {"state": "clear"}
                dep = _fw_depth()
                for x, y in _clean_nav_points(None, dep, resolution=0.04, radius=1.5):
                    wx, wy = _fw_world(x, y)
                    remembered[(int(round(wx/0.04)), int(round(wy/0.04)))] = (wx, wy)
                px, py, pa = fwd["pose"]
                static = recovery_transform(list(mapped) + list(remembered.values()), (px, py, pa))
                live = _sweep_lidar_all(sc)
                # Glass may disappear between scans or when viewed at another angle.
                # Keep nearby returns for the whole docking maneuver.
                for lx, ly in live:
                    if math.hypot(lx, ly) <= 1.3:
                        wx, wy = _fw_world(lx, ly)
                        lidar_memory[(int(round(wx/0.05)), int(round(wy/0.05)))] = (wx, wy)
                static = static + recovery_transform(list(lidar_memory.values()), (px, py, pa))
                pts = _clean_nav_points(sc, static, resolution=0.03, radius=1.6)
                return sc, live, static, pts, g

            def rear_gap(points):
                gaps = []
                for x, y in points:
                    if x <= SWEEP_REAR_M + 0.02 and abs(y) <= SWEEP_HALF_WIDTH_M + 0.02:
                        gaps.append(SWEEP_REAR_M - x)
                return min(gaps) if gaps else None

            def finish(reason, detail=None):
                state["result"] = reason
                fwd["dock_result"] = reason
                if detail is not None:
                    state["detail"] = detail

            try:
                initial = tuple(fwd["pose"])
                already_close = (math.hypot(initial[0]-hx, initial[1]-hy) <= 0.10
                                 and abs(normalize_deg(final_goal_yaw-initial[2])) <= 12.0)
                # Look around once while stopped so low objects such as the bottle
                # are included; live LiDAR and the saved map also cover glass doors.
                if head_scan_fn is not None and not already_close:
                    try:
                        info = head_scan_fn(first_side=1)
                    except InterruptedError:
                        raise
                    except Exception as exc:
                        info = {"ok": False, "error": str(exc)}
                    trace.append({"tick": ticks_executed, "action": "head_scan", "reason": "home_dock",
                                  "ok": bool(isinstance(info, dict) and info.get("ok"))})
                    if isinstance(info, dict):
                        _fw_remember_scan(info)
                        if info.get("centered") is False:
                            finish("head_not_centered")
                            return

                # Already parked: accept the existing tolerant heading without
                # turning the rear corners into the wall.
                initial_rel = home_xy(initial)
                parked_tol = max(15.0, float(yaw_tol_deg))
                if (math.hypot(initial[0]-hx, initial[1]-hy) <= max(float(pos_tol_m), 0.06)
                        and abs(normalize_deg(final_goal_yaw-initial[2])) <= parked_tol):
                    pdata = sensors()
                    if pdata is None:
                        finish("lidar_lost")
                        return
                    pgap = rear_gap(pdata[3])
                    if pgap is None or pgap <= 0.19:
                        finish("home_position")
                        trace.append({"tick": ticks_executed, "kind": "home_skip_alignment",
                                      "yaw_err_deg": round(normalize_deg(final_goal_yaw-initial[2]), 2)})
                        state["already_parked"] = True

                # Rotation in checked increments of at most 10 degrees.
                turn_direction = 0
                turn_chunks = 0
                dock_start = _clock()
                while not state.get("already_parked"):
                    if abort_check is not None and abort_check():
                        finish("et_stop")
                        return
                    if _fw_timeout():
                        finish("wall_timeout")
                        return
                    if _clock() - dock_start > 35.0:
                        finish("dock_turn_timeout")
                        return
                    data = sensors()
                    if data is None:
                        finish("lidar_lost")
                        return
                    sc, live, static, pts, g = data
                    err = normalize_deg(final_goal_yaw - fwd["pose"][2])
                    tolerance = 10.0 if turn_direction == 0 else 7.0
                    if abs(err) <= tolerance:
                        break
                    if turn_direction == 0:
                        short = normalize_deg(err)
                        other = short - math.copysign(360.0, short)
                        if recovery_move_hit(pts, angle=short) is None:
                            turn_direction = 1 if short > 0 else -1
                        elif recovery_move_hit(pts, angle=other) is None:
                            turn_direction = -1 if short > 0 else 1
                        else:
                            finish("dock_turn_blocked", recovery_move_hit(pts, angle=short))
                            return
                    remaining = err * turn_direction
                    if remaining < 0:
                        # Small overshoot: correct back instead of making another full turn.
                        if remaining > -30.0:
                            stop()
                            turn_direction = 0
                            continue
                        remaining += 360.0
                    # Find the next <=10 degree step along the chosen direction.
                    target = normalize_deg(fwd["pose"][2] + turn_direction * min(10.0, remaining))
                    chunk_goal = min(10.0, remaining)
                    chunk_start = fwd["pose"][2]
                    t_chunk = _clock()
                    last_check = -1.0
                    while True:
                        if abort_check is not None and abort_check():
                            finish("et_stop")
                            return
                        _fw_sync_pose()
                        now = _clock()
                        if _fw_timeout():
                            finish("wall_timeout")
                            return
                        moved_ang = normalize_deg(fwd["pose"][2] - chunk_start) * turn_direction
                        left_home = normalize_deg(final_goal_yaw - fwd["pose"][2])
                        if abs(left_home) <= 7.0 or chunk_goal - moved_ang <= 1.5:
                            break
                        if now - t_chunk > 5.0:
                            finish("dock_turn_stalled")
                            return
                        if last_check < 0 or now - last_check >= 0.10:
                            data = sensors()
                            if data is None:
                                finish("lidar_lost")
                                return
                            step = turn_direction * max(0.0, min(10.0, chunk_goal-moved_ang))
                            hit = recovery_move_hit(data[3], angle=step)
                            if hit is not None:
                                finish("dock_turn_blocked", hit)
                                return
                            last_check = now
                        sp = 450 if (now-t_chunk < 0.10 or chunk_goal-moved_ang < 3.0) else 650
                        command(turn_direction*sp, turn_direction*sp)
                        _sleep(0.05)
                        fault = wheel_health.poll(_clock(), turn_direction*sp, turn_direction*sp)
                        if fault:
                            wheel_fault = fault
                            finish("wheel_health_stop")
                            return
                    # Recheck sensors and the footprint before every 10-degree
                    # increment. Pause only occasionally for localization to avoid
                    # repeated wheel starts.
                    turn_chunks += 1
                    left_now = abs(normalize_deg(final_goal_yaw-fwd["pose"][2]))
                    near_obstacle = any(math.hypot(x, y) <= 0.65 for x, y in data[3])
                    if turn_chunks % 3 == 0 or left_now <= 12.0:
                        stop()
                        if not relocate():
                            finish("localization_lost")
                            return
                    else:
                        _fw_sync_pose()
                    # A real turn resets no limits beyond the docking progress itself.
                    fwd["dock_progress_t"] = _clock()
                if not state.get("already_parked"):
                    stop()
                    if turn_direction != 0 and not relocate():
                        finish("localization_lost")
                        return
                trace.append({"tick": ticks_executed, "action": "home_dock_aligned",
                              "pose": [round(float(v), 3) for v in fwd["pose"]]})

                rev_start = tuple(fwd["pose"])
                rev_t = _clock()
                last_check = -1.0
                last_loc_t = rev_t
                best_rev = 0.0
                while not state.get("already_parked"):
                    if abort_check is not None and abort_check():
                        finish("et_stop")
                        return
                    now = _clock()
                    if _fw_timeout():
                        finish("wall_timeout")
                        return
                    _fw_sync_pose()
                    if now - last_loc_t >= 0.8:
                        if not relocate():
                            finish("localization_lost")
                            return
                        last_loc_t = now
                    pose = fwd["pose"]
                    traveled = math.hypot(pose[0]-rev_start[0], pose[1]-rev_start[1])
                    state["reversed_m"] = traveled
                    rel_x, rel_y = home_xy(pose)

                    data = sensors()
                    if data is None:
                        finish("lidar_lost")
                        return
                    sc, live, static, pts, g = data
                    gap = rear_gap(pts)
                    state["rear_m"] = gap
                    if gap is not None and gap <= 0.155:
                        if rel_x > 0.22:
                            finish("dock_reverse_blocked", {"rear_gap_m": round(float(gap), 3)})
                            return
                        finish("wall")
                        break
                    if rel_x <= 0.025:
                        # Saved home is the fallback if the wall is not observed.
                        # If a wall slightly beyond home is observed, allow a small
                        # additional reverse, but never more than 8 cm past home.
                        if gap is None or rel_x <= -0.08 or gap > 0.25:
                            finish("home_position")
                            break
                    if already_close and gap is None:
                        finish("home_position")
                        break
                    if traveled >= 0.70 or now-rev_t > 25.0:
                        finish("dock_reverse_limit")
                        return

                    yaw_err_d = normalize_deg(final_goal_yaw - pose[2])
                    if abs(yaw_err_d) > 12.0:
                        finish("dock_heading_drift")
                        return

                    # Require rear LiDAR observations before moving backwards.
                    rear_observed = 0
                    for q in sc:
                        try:
                            qa, qd = float(q[0]), float(q[1])
                        except Exception:
                            continue
                        if (math.isfinite(qa) and math.isfinite(qd)
                                and qd >= SWEEP_LIDAR_INNER_RADIUS_M
                                and abs(normalize_deg(qa)) >= 135.0
                                and not is_lidar_self_hit(qa, qd)):
                            rear_observed += 1
                    if rear_observed < 2:
                        finish("rear_lidar_unobserved")
                        return

                    step_d = 0.04
                    hit_side = recovery_move_hit(pts, distance=-step_d)
                    for x, y in pts:
                        if (SWEEP_REAR_M - step_d <= x <= SWEEP_FRONT_M
                                and abs(y) < SWEEP_HALF_WIDTH_M):
                            hit_side = (round(x, 3), round(y, 3))
                            break
                    if hit_side is not None:
                        finish("dock_reverse_blocked", hit_side)
                        return
                    if g.get("state") != "clear":
                        md = g.get("min_m")
                        # The normal travel guard may stop before the final docking
                        # distance. Accept a blocked guard only when its measured
                        # distance is consistent with the wall still being behind us.
                        if (g.get("state") == "blocked" and md is not None
                                and float(md) >= -SWEEP_REAR_M + 0.15):
                            pass
                        else:
                            finish("dock_reverse_blocked", g)
                            return

                    _publish_home_dock_clearance("backward")
                    fwd["dock"] = True
                    sp = 400
                    command(sp, -sp)
                    _sleep(0.05)
                    fault = wheel_health.poll(_clock(), sp, -sp)
                    if fault:
                        wheel_fault = fault
                        finish("wheel_health_stop")
                        return
                    if traveled >= best_rev + 0.04:
                        best_rev = traveled
                        fwd["dock_progress_t"] = _clock()
            except InterruptedError:
                finish("et_stop")
            finally:
                try:
                    stop()
                finally:
                    _publish_home_dock_clearance(None)
                    fwd["dock"] = False
                if state["result"] not in ("wall", "home_position"):
                    trace.append({"tick": ticks_executed, "action": "home_dock_aborted",
                                  "result": state["result"], "detail": state.get("detail"),
                                  "pose": [round(float(v), 3) for v in fwd["pose"]]})

            success = state["result"] in ("wall", "home_position")
            if success and not state.get("already_parked"):
                located = relocate()
                final_err = abs(normalize_deg(final_goal_yaw-fwd["pose"][2]))
                if not located:
                    finish("localization_lost")
                    success = False
                elif final_err > 12.0:
                    finish("dock_heading_drift")
                    success = False
            pose = fwd["pose"]
            dist_end = math.hypot(pose[0]-hx, pose[1]-hy)
            if success and dist_end > 0.35:
                finish("dock_offset")
                success = False
            if isinstance(last_loc, dict):
                last_loc = dict(last_loc)
                last_loc.update(robot_x_m=pose[0], robot_y_m=pose[1], robot_yaw_deg=pose[2])
            fwd["dock_result"] = state["result"]
            event = {
                "tick": ticks_executed, "action": "home_dock_end",
                "result": state["result"],
                "pose": [round(float(v), 3) for v in pose],
                "dist_m": round(dist_end, 3),
                "yaw_err_deg": round(normalize_deg(final_goal_yaw-pose[2]), 2),
                "reversed_m": round(float(state["reversed_m"]), 3),
                "rear_m": (round(float(state["rear_m"]), 3) if state["rear_m"] is not None else None),
            }
            if "detail" in state:
                event["detail"] = state["detail"]
            trace.append(event)

            return state

        def _fw_run_home_dock():
            nonlocal arrived, stopped_by, sweep_reason_de
            result = _fw_home_dock()
            reason = result.get("result") if isinstance(result, dict) else fwd.get("dock_failure")
            # Early exits from the docking loop are stored in fwd.
            reason = fwd.get("dock_result", reason)
            if reason in ("wall", "home_position"):
                arrived = True
                stopped_by = "arrived"
            elif reason == "et_stop" or (abort_check is not None and abort_check()):
                stopped_by = "et_stop"
            elif reason == "wall_timeout":
                stopped_by = "wall_timeout"
            elif reason == "wheel_health_stop":
                stopped_by = "wheel_health_stop"
            elif reason in ("lidar_lost", "localization_lost"):
                stopped_by = reason
            else:
                stopped_by = "side_sweep_obstacle"
                sweep_reason_de = "E.T. konnte nicht sicher an der Home-Position einparken (%s). Ich habe angehalten." % reason

        # Start within 0.35 m of a wall (e.g. pressed against the pillar left of the
        # kitchen opening): reverse or rotate away safely before following the path.
        start_near_home_dock = (wp_name == "home" and math.hypot(rx0-final_goal_x, ry0-final_goal_y) <= 0.35)
        if (enable_replanning and not start_near_home_dock
                and (corridor_scan_fn is not None or _real_robot)):
            try:
                esc_scan = corridor_scan_fn() if corridor_scan_fn is not None else fetch_lidar_scan(url=lidar_url, timeout_s=0.6).get("points")
            except Exception:
                esc_scan = None
            esc = near_wall_escape_decision(esc_scan) if esc_scan else None
            if esc is not None and esc.get("action") == "reverse":
                initial_depth = depth_points_from_live(cam_live)
                front_cam_blocked = False
                if cam_live is not None:
                    try:
                        initial_dec = cam_live.decide("forward", near_home=False,
                            goal_dist_m=math.hypot(final_goal_x-rx0, final_goal_y-ry0))
                        front_cam_blocked = isinstance(initial_dec, dict) and initial_dec.get("action") == "stop"
                    except Exception:
                        front_cam_blocked = True
                if sweep_straight_check(esc_scan, initial_depth, "forward", 0.18,
                                        camera_blocked=front_cam_blocked)["clear"]:
                    # Let the normal forward controller leave the wall.
                    esc = None
                elif not safe_reverse_check(esc_scan, initial_depth, NEAR_WALL_ESCAPE_REVERSE_M,
                                            guard=lidar_guard_fn)["clear"]:
                    esc = None
            if esc is not None and esc.get("action") in ("reverse", "rotate_away"):
                escape_info = dict(esc)
                escape_info["moved_m"] = 0.0
                esc_t0 = _clock()
                try:
                    if esc["action"] == "reverse":
                        # gentle reverse, abort if rear gets closer than 0.25 m
                        rev_speed = 420
                        est_speed_mps = 0.065 * rev_speed / 800.0
                        max_t = NEAR_WALL_ESCAPE_REVERSE_M / max(0.01, est_speed_mps)
                        while _clock() - esc_t0 < max_t:
                            if abort_check is not None and abort_check():
                                break
                            if corridor_scan_fn is not None:
                                try:
                                    esc_scan = corridor_scan_fn()
                                except Exception:
                                    esc_scan = None
                            if not safe_reverse_check(esc_scan, _fw_depth(), 0.05,
                                                      guard=lidar_guard_fn)["clear"]:
                                escape_info["aborted"] = "rear_blocked"
                                break
                            set_wheels_fn(rev_speed, -rev_speed)
                            _sleep(0.05)
                        escape_info["moved_m"] = round(min(NEAR_WALL_ESCAPE_REVERSE_M, (_clock() - esc_t0) * est_speed_mps), 3)
                    else:
                        turn = float(esc.get("turn_deg", 0.0))
                        sgn = 1 if turn > 0 else -1
                        # CCW (+yaw) = both wheels positive
                        max_t = abs(turn) / 19.0 * 1050.0 / 700.0
                        while _clock() - esc_t0 < max_t:
                            if abort_check is not None and abort_check():
                                break
                            set_wheels_fn(sgn * 700, sgn * 700)
                            _sleep(0.05)
                        escape_info["turned_deg"] = turn
                finally:
                    try:
                        set_wheels_fn(0, 0)
                    except Exception:
                        pass
                    odom_cmd[0], odom_cmd[1] = 0, 0
                    ramp_prev[0], ramp_prev[1] = 0, 0
                trace.append({"tick": 0, "action": "near_wall_escape", "escape": escape_info})
                _sleep(0.2)

        sweep_state: Dict[str, Any] = {
            "home_pending": (not is_home_goal and math.hypot(rx0, ry0) <= HOME_DEPARTURE_RADIUS_M),
            "count": 0,
            "last_xy": None,
        }
        sweep_escapes: List[Dict[str, Any]] = []
        sweep_reason_de: Optional[str] = None
        depth_stop_events: List[Tuple[float, float, bool]] = []
        depth_lidar_fallback = False
        spin_accum_deg = 0.0
        spin_prev_yaw: Optional[float] = None
        spin_anchor: Optional[Tuple[float, float]] = None
        spin_limit_deg = 540.0

        while True:
            tick_t0 = _clock()
            if abort_check is not None and abort_check():
                stopped_by = "et_stop"
                break
            if _fw_timeout():
                stopped_by = "wall_timeout"
                break

            ticks_executed += 1

            if first_tick:
                loc = init_loc
                first_tick = False
            else:
                if localize_fn is None and odom_pred is not None:
                    _odom_integrate()
                    prior_pose = odom_pred
                # Initial pose is already established: never relocalize globally mid-drive.
                try:
                    loc = _do_localize(fast_track=True, allow_global_fallback=False)
                except Exception as loc_exc:
                    if pf is None:
                        raise
                    loc = {
                        "ok": False,
                        "robot_x_m": prior_pose[0] if prior_pose else 0.0,
                        "robot_y_m": prior_pose[1] if prior_pose else 0.0,
                        "robot_yaw_deg": prior_pose[2] if prior_pose else 0.0,
                        "confidence": 0.0,
                        "high_confidence": False,
                        "local_tracked": False,
                        "localize_error": str(loc_exc)[:160],
                    }
                loc = _amcl_refine(loc)
                loc["odom_source"] = last_odom_source[0]

            rx_raw = float(loc.get("robot_x_m", 0.0))
            ry_raw = float(loc.get("robot_y_m", 0.0))
            ryaw_raw = float(loc.get("robot_yaw_deg", 0.0))
            _odom_integrate()
            jump_m = 0.0
            is_jump = False
            ref_pose = odom_pred if odom_pred is not None else prev_pose
            if ref_pose is not None:
                jump_m = math.hypot(rx_raw - ref_pose[0], ry_raw - ref_pose[1])
                is_jump = jump_m > OUTLIER_JUMP_M

            if is_jump or not _is_conf_ok(loc):
                # HETX-88: bridge short LiDAR dropouts with wheel-odometry dead reckoning
                # (max 2.5 s / 0.35 m) while retrying local matching around the predicted pose.
                now_b = _clock()
                if odom_bridge_t0 is None:
                    odom_bridge_t0 = now_b
                    odom_bridge_dist = 0.0
                    if odom_pred is None and prev_pose is not None:
                        odom_pred = prev_pose
                odom_fallback_steps += 1
                if is_jump:
                    consecutive_outliers += 1
                else:
                    consecutive_low_conf += 1
                bridge_elapsed = now_b - odom_bridge_t0
                if bridge_elapsed > ODOM_BRIDGE_MAX_S or odom_bridge_dist > ODOM_BRIDGE_MAX_M:
                    last_loc = loc
                    stopped_by = "pose_jump_outlier" if is_jump else "localization_lost"
                    trace.append({
                        "tick": ticks_executed,
                        "action": "abort_" + stopped_by,
                        "jump_m": round(jump_m, 3),
                        "confidence": loc.get("confidence"),
                        "odom_bridge_s": round(bridge_elapsed, 2),
                        "odom_bridge_m": round(odom_bridge_dist, 3),
                        "odom_fallback_steps": odom_fallback_steps,
                    })
                    break
                if odom_pred is not None:
                    prior_pose = odom_pred
                # Keep the collision stop active while bridging on wheel odometry.
                bridge_lin = (-float(odom_cmd[0]) + float(odom_cmd[1])) / 2.0
                if lidar_guard_fn is not None and bridge_lin != 0.0:
                    bridge_dir = "forward" if bridge_lin > 0.0 else "backward"
                    bridge_chk = lidar_guard_fn(bridge_dir)
                    dock_odom_ok = False
                    if odom_pred is not None and lidar_guard_fn is not None:
                        dock_odom_ok = (
                            is_home_goal
                            and home_dock_active_dir == bridge_dir
                            and math.hypot(odom_pred[0] - final_goal_x, odom_pred[1] - final_goal_y)
                            <= HOME_DOCK_APPROACH_RADIUS_M
                            and _home_dock_allows(bridge_chk)
                        )
                    if dock_odom_ok:
                        _publish_home_dock_clearance(bridge_dir)
                    elif bridge_chk.get("state") != "clear":
                        stopped_by = "lidar_collision_stop" if bridge_chk.get("state") == "blocked" else "lidar_lost"
                        lidar_stop_info = bridge_chk
                        trace.append({
                            "tick": ticks_executed,
                            "action": stopped_by,
                            "guard_dir": "forward" if bridge_lin > 0.0 else "backward",
                            "min_m": bridge_chk.get("min_m"),
                            "reason": bridge_chk.get("reason"),
                        })
                        if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break
                trace.append({
                    "tick": ticks_executed,
                    "action": "odom_fallback_bridge",
                    "cause": "pose_jump_outlier" if is_jump else "low_confidence",
                    "jump_m": round(jump_m, 3),
                    "confidence": loc.get("confidence"),
                    "odom_bridge_s": round(bridge_elapsed, 2),
                })
                _sleep(min(safety_poll_s, control_period_s))
                continue
            consecutive_outliers = 0
            consecutive_low_conf = 0
            odom_bridge_t0 = None
            odom_bridge_dist = 0.0

            last_loc = loc
            rx, ry, ryaw = rx_raw, ry_raw, ryaw_raw
            prev_pose = (rx, ry, ryaw)
            # Depth memory must follow rotation even while the camera guard is
            # skipped during turn-in-place. Advance with the last applied command.
            if cam_live is not None and hasattr(cam_live, "note_motion"):
                try:
                    cam_live.note_motion(odom_cmd[0], odom_cmd[1])
                except Exception:
                    pass
            if spin_prev_yaw is None:
                spin_prev_yaw = ryaw
                spin_anchor = (rx, ry)
            else:
                spin_accum_deg += abs(normalize_deg(ryaw - spin_prev_yaw))
                spin_prev_yaw = ryaw
                if spin_anchor is not None and math.hypot(rx - spin_anchor[0], ry - spin_anchor[1]) >= 0.20:
                    spin_accum_deg = 0.0
                    spin_anchor = (rx, ry)
            if spin_accum_deg > spin_limit_deg:
                stopped_by = "turn_in_place_limit"
                try:
                    set_wheels_fn(0, 0)
                except Exception:
                    pass
                trace.append({
                    "tick": ticks_executed,
                    "action": "turn_in_place_limit",
                    "turned_deg": round(spin_accum_deg, 1),
                    "pose": [round(rx, 3), round(ry, 3), round(ryaw, 2)],
                    "reason_de": "E.T. hat sich mehr als 540 Grad auf der Stelle gedreht, ohne voranzukommen. Ich habe angehalten.",
                })
                if stopped_by == "turn_in_place_limit" and _fw_terminal("turn_in_place_limit"):
                    stopped_by = "wall_timeout"
                    sweep_reason_de = None
                    lidar_stop_info = None
                    cam_stop_info = None
                    spin_accum_deg = 0.0
                    continue
                if abort_check is not None and abort_check():
                    stopped_by = "et_stop"
                elif fwd.get("terminal_wheel_fault"):
                    stopped_by = "wheel_health_stop"
                break
            prior_pose = prev_pose
            odom_pred = prev_pose
            fwd["pose"] = (rx, ry, ryaw)
            fwd["pose_anchor"] = (rx, ry, ryaw)
            fwd["odom_anchor"] = (rx, ry, ryaw)
            fwd["tick"] = ticks_executed
            _fw_capture()
            if dyn_obs is not None and fwd["blocked"]:
                for cell_b in fwd["blocked"]:
                    dyn_obs.cells[cell_b] = max(dyn_obs.cells.get(cell_b, 0.0), _clock() + 10.0)

            # Progress is measured toward the remaining route, not by oscillation.
            rem_p = 0.0
            if sub_waypoints:
                px_p, py_p = rx, ry
                for wp_p in sub_waypoints[sub_idx:]:
                    nx_p, ny_p = float(wp_p["x_m"]), float(wp_p["y_m"])
                    rem_p += math.hypot(nx_p-px_p, ny_p-py_p)
                    px_p, py_p = nx_p, ny_p
            else:
                rem_p = math.hypot(final_goal_x-rx, final_goal_y-ry)
            if fwd["best_remaining"] is None:
                fwd["best_remaining"] = rem_p
            elif rem_p <= fwd["best_remaining"] - 0.03:
                fwd["best_remaining"] = rem_p
                fwd["progress_t"] = _clock()

            if math.hypot(final_goal_x-rx, final_goal_y-ry) <= max(pos_tol_m+0.04, 0.10):
                ht_p = ("final",)
                herr_p = abs(normalize_deg(final_goal_yaw-ryaw))
            else:
                ht_p = (sub_idx, len(replans))
                if sub_waypoints:
                    wp_h = sub_waypoints[min(sub_idx, len(sub_waypoints)-1)]
                    herr_p = abs(normalize_deg(math.degrees(math.atan2(float(wp_h["y_m"])-ry, float(wp_h["x_m"])-rx))-ryaw))
                else:
                    herr_p = abs(normalize_deg(math.degrees(math.atan2(final_goal_y-ry, final_goal_x-rx))-ryaw))
            if fwd["heading_target"] != ht_p or fwd["best_heading"] is None:
                fwd["heading_target"] = ht_p
                fwd["best_heading"] = herr_p
            elif herr_p <= fwd["best_heading"] - 10.0:
                fwd["best_heading"] = herr_p
                fwd["progress_t"] = _clock()

            # Independent progress monitor: recovery or replanning alone does not
            # extend the timeout.
            goal_progress_d = math.hypot(final_goal_x-rx, final_goal_y-ry)
            prog = fwd.setdefault("timeout_progress", {
                "t": t0, "goal": goal_progress_d, "route": rem_p,
                "heading": None, "heading_target": None})
            improved = False
            if goal_progress_d <= prog["goal"] - 0.03:
                prog["goal"] = goal_progress_d
                improved = True
            if rem_p <= prog["route"] - 0.03:
                prog["route"] = rem_p
                improved = True
            # Initial turning toward a route is progress too, but repeated
            # oscillation between headings must not keep a blocked drive alive.
            turn_target_heading = math.degrees(math.atan2(final_goal_y-ry, final_goal_x-rx))
            if sub_waypoints:
                tw = sub_waypoints[min(sub_idx, len(sub_waypoints)-1)]
                turn_target_heading = math.degrees(math.atan2(
                    float(tw["y_m"])-ry, float(tw["x_m"])-rx))
            turn_err_p = abs(normalize_deg(turn_target_heading-ry))
            htarget = (sub_idx, len(replans))
            if prog["heading_target"] != htarget or prog["heading"] is None:
                prog["heading_target"] = htarget
                prog["heading"] = turn_err_p
            elif turn_err_p <= prog["heading"] - 15.0:
                prog["heading"] = turn_err_p
                # Limit heading-only extensions between positional improvements.
                if prog.get("heading_count", 0) < 12:
                    prog["heading_count"] = prog.get("heading_count", 0) + 1
                    prog["t"] = _clock()
            if improved:
                prog["t"] = _clock()
                prog["heading_count"] = 0
            fwd["dock_progress_t"] = 0.0

            dock_rel_x = (math.cos(math.radians(final_goal_yaw))*(rx-final_goal_x)
                          + math.sin(math.radians(final_goal_yaw))*(ry-final_goal_y))
            dock_rel_y = (-math.sin(math.radians(final_goal_yaw))*(rx-final_goal_x)
                          + math.cos(math.radians(final_goal_yaw))*(ry-final_goal_y))
            if (wp_name == "home" and goal_progress_d <= 0.60
                    and dock_rel_x >= -0.08
                    and (abs(dock_rel_y) <= 0.28 or goal_progress_d <= 0.35)):
                _fw_run_home_dock()
                break

            pending_f = fwd["pending"]
            fwd["pending"] = None
            if pending_f is None and _fw_oscillating():
                pending_f = "oscillation"
            if pending_f is not None:
                recovered_f = _fw_recover(pending_f)
                if abort_check is not None and abort_check():
                    stopped_by = "et_stop"
                    break
                if not recovered_f and pending_f == "stalled":
                    _fw_stop()
                    stopped_by = "stalled"
                    break
                if not recovered_f and pending_f == "oscillation":
                    # Never answer repeated oscillation with another reverse.
                    # If a forward gap exists the recovery above already routes through it.
                    _fw_stop()
                    fwd["no_reverse"] = True
            conf = float(loc.get("confidence", 0.0))
            if conf >= MIN_CONFIDENCE_TO_DRIVE and has_floor_map:
                save_last_pose(rx, ry, ryaw, conf)

            narrow_seg = False
            is_final_leg = True
            if sub_waypoints:
                while sub_idx < len(sub_waypoints) - 1:
                    sw = sub_waypoints[sub_idx]
                    if sub_waypoint_reached(sw, _prev_sub_xy(sub_waypoints, sub_idx, path_start_xy), rx, ry):
                        sub_idx += 1
                    else:
                        break
                active_sw = sub_waypoints[sub_idx]
                is_final_leg = sub_idx == len(sub_waypoints) - 1
                narrow_seg = bool(active_sw.get("narrow_passage", False))
                dist, bearing, yaw_err = compute_goal_deltas(
                    rx,
                    ry,
                    ryaw,
                    float(active_sw["x_m"]),
                    float(active_sw["y_m"]),
                    final_goal_yaw if is_final_leg else ryaw,
                )
            else:
                dist, bearing, yaw_err = compute_goal_deltas(
                    rx, ry, ryaw, final_goal_x, final_goal_y, final_goal_yaw
                )

            if is_final_leg and dist <= pos_tol_m and abs(yaw_err) <= yaw_tol_deg:
                arrived = True
                stopped_by = "arrived"
                trace.append({
                    "tick": ticks_executed,
                    "action": "arrived",
                    "dist_m": round(dist, 4),
                    "yaw_err_deg": round(yaw_err, 2),
                    "confidence": conf,
                })
                break

            g_dx = rx - final_goal_x
            g_dy = ry - final_goal_y
            g_th = math.radians(final_goal_yaw)
            rel_x = math.cos(g_th) * g_dx + math.sin(g_th) * g_dy
            rel_y = -math.sin(g_th) * g_dx + math.cos(g_th) * g_dy

            guard_dir = "turn"
            ctrl_mode = "cruise"
            # Hysteresis: once final yaw alignment started, keep aligning while the
            # localized distance stays within pos_tol + 4 cm. Scan-match jitter of a
            # few cm around pos_tol otherwise flips align_yaw <-> spin_to_bearing and
            # the opposite spins cancel (robot never finishes the turn).
            align_hold = (active_mode == "align_yaw" and dist <= pos_tol_m + 0.04)
            if is_final_leg and (dist <= pos_tol_m or align_hold):
                ctrl_mode = "align_yaw"
                s9, s10 = _spin_speeds(yaw_err, min_speed=320)
                guard_dir = "turn"
            elif is_final_leg and (
                (
                    active_mode == "turn_before_dock"
                    and dist <= 0.55
                    and rel_x > 0.08
                    and abs(rel_y) <= 0.52 * rel_x
                    and abs(yaw_err) > 10.0
                )
                or (
                    dist <= 0.50
                    and rel_x > 0.12
                    and abs(rel_y) <= 0.45 * rel_x
                    and abs(rel_y) <= 0.22
                    and abs(yaw_err) > 22.0
                )
            ):
                ctrl_mode = "turn_before_dock"
                s9, s10 = _spin_speeds(yaw_err, min_speed=360)
                guard_dir = "turn"
            elif (is_home_goal and is_final_leg and abs(bearing) >= 140.0 and dist <= 0.55
                  and not fwd.get("dock_forward")):
                back_err = normalize_deg(bearing - 180.0)
                dock_scan = _fw_read_scan()
                dock_depth = _fw_depth()
                dock_check = safe_reverse_check(
                    dock_scan, dock_depth, min(0.08, max(0.03, dist-pos_tol_m)),
                    guard=lidar_guard_fn)
                if not dock_check["clear"]:
                    # Rear cannot be confirmed clear: turn around and approach forwards.
                    fwd["dock_forward"] = True
                    fwd["dock"] = False
                    ctrl_mode = "spin_to_bearing"
                    s9, s10 = _spin_speeds(bearing, min_speed=380)
                    guard_dir = "turn"
                    trace.append({"tick": ticks_executed, "action": "dock_reverse_refused",
                                  "reason": dock_check.get("reason"),
                                  "obstacle": dock_check.get("obstacle")})
                else:
                    # Align first, then reverse only straight. Hysteresis avoids toggling.
                    align_limit = 8.0 if active_mode == "spin_back_dock" else 15.0
                    if abs(back_err) > align_limit:
                        ctrl_mode = "spin_back_dock"
                        s9, s10 = _spin_speeds(back_err, min_speed=360)
                        guard_dir = "turn"
                    else:
                        ctrl_mode = "dock_backward"
                        locked_turn_sign = 0
                        base_hi = DRIVE_SPEED_DOORWAY if narrow_seg else 600
                        frac = max(0.0, min(1.0, (dist - pos_tol_m) / max(0.05, 0.35 - pos_tol_m)))
                        base_back = int(round(380.0 + (base_hi - 380.0) * frac))
                        s9, s10 = base_back, -base_back
                        guard_dir = "backward"
            else:
                need_spin = (abs(bearing) > 35.0) or (
                    active_mode == "spin_to_bearing" and abs(bearing) > 20.0
                )
                if need_spin:
                    ctrl_mode = "spin_to_bearing"
                    s9, s10 = _spin_speeds(bearing, min_speed=380)
                    guard_dir = "turn"
                else:
                    ctrl_mode = "cruise"
                    locked_turn_sign = 0
                    base_nom = float(DRIVE_SPEED_DOORWAY if narrow_seg else DRIVE_SPEED_LINEAR)
                    if is_final_leg and dist < 0.35:
                        frac = max(0.0, min(1.0, (dist - pos_tol_m) / max(0.05, 0.35 - pos_tol_m)))
                        base_spd = 450.0 + (base_nom - 450.0) * frac
                    else:
                        base_spd = base_nom
                    steer_bearing = float(bearing)
                    if sub_waypoints and not (is_home_goal and is_final_leg and dist <= HOME_DOCK_APPROACH_RADIUS_M):
                        track_sw = sub_waypoints[sub_idx]
                        steer_bearing, _track_cross = path_tracking_bearing(
                            rx, ry, ryaw,
                            _prev_sub_xy(sub_waypoints, sub_idx, path_start_xy),
                            (float(track_sw["x_m"]), float(track_sw["y_m"])),
                            float(bearing))
                    delta = max(
                        -float(CONTINUOUS_STEER_MAX_DELTA),
                        min(float(CONTINUOUS_STEER_MAX_DELTA), CONTINUOUS_STEER_KP * steer_bearing),
                    )
                    s9 = _clamp_wheel_speed(-base_spd + delta)
                    s10 = _clamp_wheel_speed(base_spd + delta)
                    guard_dir = "forward"

            # A stall recovery drives a short, checked forward alternative.
            man_f = fwd["maneuver"]
            if man_f is not None:
                moved_f = math.hypot(rx-man_f["x"], ry-man_f["y"])
                if moved_f >= 0.15 or _clock()-man_f["t"] > 6.0:
                    fwd["maneuver"] = None
                    man_f = None
                else:
                    sc_f = _fw_read_scan()
                    dp_f = _fw_depth()
                    a_f, b_f = man_f["wheels"]
                    safe_f = bool(sc_f)
                    if safe_f:
                        if a_f == -b_f:
                            safe_f = sweep_straight_check(sc_f, dp_f, "forward", 0.12)["clear"]
                        else:
                            safe_f = footprint_sweep_hit(
                                dp_f, a_f, b_f,
                                turn_deg=12.0 if a_f+b_f > 0 else -12.0,
                                lidar_points=lidar_points_robot(sc_f)) is None
                    if safe_f:
                        s9, s10 = a_f, b_f
                        ctrl_mode = "cruise"
                        guard_dir = "forward"
                    else:
                        fwd["maneuver"] = None
                        man_f = None

            fwd["dock"] = bool(is_home_goal and is_final_leg and ctrl_mode == "dock_backward")

            # Allow fallback maneuvers again after meaningful progress.
            alt_anchor = sweep_state.get("alt_anchor")
            if alt_anchor is None or math.hypot(rx - alt_anchor[0], ry - alt_anchor[1]) >= 0.50:
                sweep_state["alt_anchor"] = (rx, ry)
                sweep_state["reverse_ticks"] = 0
                sweep_state["partial_ticks"] = 0

            # Continue a previously chosen turn in the opposite direction.
            op_turn = sweep_state.get("opposite")
            if op_turn:
                if ctrl_mode != op_turn["mode"] or ctrl_mode not in (
                    "spin_to_bearing", "align_yaw", "turn_before_dock", "spin_back_dock"
                ):
                    sweep_state["opposite"] = None
                else:
                    if ctrl_mode in ("align_yaw", "turn_before_dock"):
                        op_err = float(yaw_err)
                    elif ctrl_mode == "spin_back_dock":
                        op_err = float(normalize_deg(float(bearing) - 180.0))
                    else:
                        op_err = float(bearing)
                    op_sign = int(op_turn["sign"])
                    op_rem = directed_turn_deg(op_err, op_sign)
                    if op_rem <= 180.0:
                        sweep_state["opposite"] = None
                    else:
                        s9 = s10 = op_sign * 700
                        locked_turn_sign = op_sign

            goal_d_now = math.hypot(rx - final_goal_x, ry - final_goal_y)
            # E.T. parks at home by reversing, so the final backward docking leg needs the
            # same reduced clearance as a forward final approach.
            home_dock_zone = (
                is_home_goal
                and goal_d_now <= HOME_DOCK_APPROACH_RADIUS_M
                and (
                    guard_dir == "forward"
                    or (guard_dir == "backward" and ctrl_mode == "dock_backward" and is_final_leg)
                )
            )
            _publish_home_dock_clearance(guard_dir if home_dock_zone else None)
            home_dock_active_dir = guard_dir if home_dock_zone else None
            if home_dock_zone:
                # Proportionally cap speed for final approach into home (preserving steering)
                mx_spd = max(abs(s9), abs(s10))
                if mx_spd > HOME_DOCK_MAX_SPEED:
                    sc = float(HOME_DOCK_MAX_SPEED) / float(mx_spd)
                    s9 = int(round(s9 * sc))
                    s10 = int(round(s10 * sc))

            # Handle any pending LiDAR block caught during the 25 Hz inner poll loop
            if (
                pending_lidar_replan is not None
                and home_dock_zone
                and _home_dock_allows(pending_lidar_replan)
            ):
                pending_lidar_replan = None  # the checks below re-read the current LiDAR scan
            if pending_lidar_replan is not None:
                pchk = pending_lidar_replan
                pending_lidar_replan = None
                now_p = _clock()
                obs_xy_p: Optional[Tuple[float, float]] = None
                if dyn_obs is not None:
                    scan_p = _LAST_LIVE_SCAN.get("points")
                    n_add = dyn_obs.update_from_lidar(
                        scan_p or [], rx, ry, ryaw, now_p,
                        ignore_near_xy=(final_goal_x, final_goal_y) if is_home_goal else None,
                    )
                    if n_add == 0:
                        d_obs = max(0.25, min(1.0, float(pchk.get("min_m") or 0.35)))
                        ang_p = math.radians(ryaw)
                        obs_xy_p = (rx + d_obs * math.cos(ang_p), ry + d_obs * math.sin(ang_p))
                        dyn_obs.add_obstacle_world(obs_xy_p[0], obs_xy_p[1], 0.26, now_p, source="lidar_guard")
                    elif dyn_obs.obstacles_log:
                        last_o = dyn_obs.obstacles_log[-1]
                        obs_xy_p = (last_o["x_m"], last_o["y_m"])
                if _try_replan("lidar_guard_inner", obs_xy_p, now_p):
                    continue
                stopped_by = "lidar_collision_stop"
                lidar_stop_info = pchk
                trace.append({"tick": ticks_executed, "action": stopped_by, "guard_dir": guard_dir,
                              "min_m": pchk.get("min_m"), "reason": pchk.get("reason")})
                if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                    stopped_by = "wall_timeout"
                    sweep_reason_de = None
                    lidar_stop_info = None
                    cam_stop_info = None
                    spin_accum_deg = 0.0
                    continue
                if abort_check is not None and abort_check():
                    stopped_by = "et_stop"
                elif fwd.get("terminal_wheel_fault"):
                    stopped_by = "wheel_health_stop"
                break

            corridor_info: Optional[Dict[str, Any]] = None
            cpts: Optional[Sequence[Sequence[float]]] = None
            if guard_dir in ("forward", "backward") and corridor_scan_fn is not None:
                try:
                    cpts = corridor_scan_fn()
                except Exception:
                    cpts = None
                if cpts:
                    if dyn_obs is not None and (ticks_executed % 2 == 0):
                        dyn_obs.update_from_lidar(
                            cpts, rx, ry, ryaw, _clock(),
                            ignore_near_xy=(final_goal_x, final_goal_y) if is_home_goal else None,
                        )
                    f_stop_x = HOME_DOCK_FRONT_STOP_M if home_dock_zone else CORRIDOR_FRONT_STOP_X_M
                    corridor_info = footprint_corridor_check(cpts, guard_dir, front_stop_x_m=f_stop_x)
                    if corridor_info.get("state") == "blocked":
                        now_c = _clock()
                        obs_xy_c: Optional[Tuple[float, float]] = None
                        if dyn_obs is not None and guard_dir == "forward":
                            n_add = dyn_obs.update_from_lidar(
                                cpts, rx, ry, ryaw, now_c,
                                ignore_near_xy=(final_goal_x, final_goal_y) if is_home_goal else None,
                            )
                            if n_add == 0:
                                d_obs = max(0.25, float(corridor_info.get("front_x_m") or 0.35))
                                ang_c = math.radians(ryaw)
                                obs_xy_c = (rx + d_obs * math.cos(ang_c), ry + d_obs * math.sin(ang_c))
                                dyn_obs.add_obstacle_world(obs_xy_c[0], obs_xy_c[1], 0.26, now_c, source="lidar_corridor")
                            elif dyn_obs.obstacles_log:
                                last_o = dyn_obs.obstacles_log[-1]
                                obs_xy_c = (last_o["x_m"], last_o["y_m"])
                            if _try_replan("lidar_corridor", obs_xy_c, now_c):
                                continue
                        stopped_by = "lidar_collision_stop"
                        lidar_stop_info = {"state": "blocked", "reason": "corridor_blocked",
                                           "corridor": corridor_info}
                        trace.append({"tick": ticks_executed, "action": stopped_by,
                                      "guard_dir": guard_dir, "reason": "corridor_blocked",
                                      "corridor": corridor_info})
                        if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break
                    if corridor_info.get("state") == "slow" and guard_dir == "forward":
                        # Corridor steering is only a trim: it must not persistently override
                        # the planned path heading. steer_deg > 0 = left, bearing > 0 = path left.
                        c_steer = float(corridor_info.get("steer_deg", 0.0) or 0.0)
                        if ctrl_mode == "cruise" and c_steer != 0.0 and c_steer * float(bearing) < 0.0:
                            corridor_oppose_ticks += 1
                            if corridor_oppose_ticks > CORRIDOR_OPPOSE_MAX_TICKS or abs(float(bearing)) >= 6.0:
                                corridor_info = dict(corridor_info)
                                corridor_info["steer_suppressed_deg"] = c_steer
                                corridor_info["steer_deg"] = 0.0
                        else:
                            corridor_oppose_ticks = 0
                        s9, s10 = apply_corridor_to_wheels(s9, s10, corridor_info)
                        if ticks_executed % 5 == 0:
                            trace.append({"tick": ticks_executed, "action": "corridor_steer",
                                          "corridor": corridor_info, "wheel_speeds": [s9, s10]})
                    elif narrow_seg and guard_dir == "forward" and not home_dock_zone:
                        # Live LiDAR left/right centering inside doorways
                        dw_ctr = doorway_lidar_centering(cpts)
                        if dw_ctr and abs(float(dw_ctr.get("steer_deg", 0.0))) >= 0.5:
                            s9, s10 = apply_corridor_to_wheels(
                                s9, s10, {"state": "slow", "speed_scale": 1.0, "steer_deg": dw_ctr["steer_deg"]}
                            )
                            if ticks_executed % 5 == 0:
                                trace.append({"tick": ticks_executed, "action": "doorway_lidar_center",
                                              "centering": dw_ctr, "wheel_speeds": [s9, s10]})

            if guard_dir in ("forward", "backward") and lidar_guard_fn is not None:
                chk = lidar_guard_fn(guard_dir)
                if chk.get("state") != "clear":
                    # Home docking: allow approaching the front glass wall down to 0.15 m at low speed
                    if (
                        home_dock_zone
                        and chk.get("state") == "blocked"
                        and chk.get("min_m") is not None
                        and float(chk["min_m"]) >= HOME_DOCK_FRONT_STOP_M
                    ):
                        pass
                    elif (
                        chk.get("state") == "blocked"
                        and guard_dir == "forward"
                        and enable_replanning
                        and dyn_obs is not None
                        and (corridor_scan_fn is not None or _LAST_LIVE_SCAN.get("points") or float(chk.get("min_m") or 0.0) >= 0.26)
                    ):
                        now_g = _clock()
                        scan_g = cpts if cpts is not None else _LAST_LIVE_SCAN.get("points")
                        n_add = dyn_obs.update_from_lidar(
                            scan_g or [], rx, ry, ryaw, now_g,
                            ignore_near_xy=(final_goal_x, final_goal_y) if is_home_goal else None,
                        )
                        obs_xy_g: Optional[Tuple[float, float]] = None
                        if n_add == 0:
                            d_obs = max(0.25, min(1.0, float(chk.get("min_m") or 0.35)))
                            ang_g = math.radians(ryaw)
                            obs_xy_g = (rx + d_obs * math.cos(ang_g), ry + d_obs * math.sin(ang_g))
                            dyn_obs.add_obstacle_world(obs_xy_g[0], obs_xy_g[1], 0.26, now_g, source="lidar_guard")
                        elif dyn_obs.obstacles_log:
                            last_o = dyn_obs.obstacles_log[-1]
                            obs_xy_g = (last_o["x_m"], last_o["y_m"])
                        if _try_replan("lidar_guard", obs_xy_g, now_g):
                            continue
                        stopped_by = "lidar_collision_stop"
                        lidar_stop_info = chk
                        trace.append({
                            "tick": ticks_executed,
                            "action": stopped_by,
                            "guard_dir": guard_dir,
                            "min_m": chk.get("min_m"),
                            "reason": chk.get("reason"),
                        })
                        if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break
                    else:
                        stopped_by = "lidar_collision_stop" if chk.get("state") == "blocked" else "lidar_lost"
                        lidar_stop_info = chk
                        trace.append({
                            "tick": ticks_executed,
                            "action": stopped_by,
                            "guard_dir": guard_dir,
                            "min_m": chk.get("min_m"),
                            "reason": chk.get("reason"),
                        })
                        if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break

            # HETX-97: head-camera floor guard (forward motion only).
            if cam_live is not None and guard_dir == "forward":
                pre_cam_s9, pre_cam_s10 = s9, s10
                s9, s10, cam_stop_info = camera_guard_apply(
                    cam_live, s9, s10, guard_dir, wp_name == "home", goal_d_now, ticks_executed, trace)
                if cam_stop_info is not None and depth_lidar_fallback and _storm_may_override(cam_stop_info):
                    # False-stop storm: keep LiDAR protection, drive slowly, do not replan again.
                    # Never override an obstacle confirmed in the current or a remembered frame.
                    s9 = int(round(pre_cam_s9 * 0.45))
                    s10 = int(round(pre_cam_s10 * 0.45))
                    trace.append({"tick": ticks_executed, "action": "depth_lidar_fallback",
                                  "nearest_m": cam_stop_info.get("nearest_m")})
                    cam_stop_info = None
                if cam_stop_info is not None:
                    now_cam = _clock()
                    try:
                        set_wheels_fn(0, 0)
                    except Exception:
                        pass
                    if cam_live is not None and hasattr(cam_live, "set_applied_motion"):
                        try:
                            cam_live.set_applied_motion(0, 0)
                        except Exception:
                            pass
                    cam_obs_list0 = cam_stop_info.get("obstacles") or []
                    confirmed_stop = True
                    if cam_obs_list0 and any(o.get("kind") == "depth_obstacle" for o in cam_obs_list0):
                        confirmed_stop = any(o.get("confirmed", True) for o in cam_obs_list0 if o.get("kind") == "depth_obstacle")
                    depth_stop_events.append((rx, ry, bool(confirmed_stop)))
                    recent = [e for e in depth_stop_events if math.hypot(rx - e[0], ry - e[1]) <= 1.0]
                    if len(recent) > 2 and not any(e[2] for e in recent):
                        depth_lidar_fallback = True
                        if _storm_may_override(cam_stop_info):
                            s9 = int(round(pre_cam_s9 * 0.45))
                            s10 = int(round(pre_cam_s10 * 0.45))
                            trace.append({"tick": ticks_executed, "action": "depth_lidar_fallback",
                                          "stops_within_1m": len(recent)})
                            cam_stop_info = None
                    elif enable_replanning and dyn_obs is not None and not home_dock_zone:
                        cam_obs_list = cam_stop_info.get("obstacles") or []
                        center_cam = [o for o in cam_obs_list if o.get("lane") == "center"] or cam_obs_list
                        obs_xy_cam: Optional[Tuple[float, float]] = None
                        if center_cam:
                            for co in center_cam[:2]:
                                if co.get("kind") == "depth_obstacle" or co.get("lateral_m") is not None:
                                    if co.get("kind") == "depth_obstacle" and not co.get("confirmed", True):
                                        continue
                                    obs_xy_cam = dyn_obs.add_depth_obstacle(
                                        rx, ry, ryaw,
                                        float(co.get("distance_m") or cam_stop_info.get("nearest_m") or 0.65),
                                        co.get("lateral_m"),
                                        now_cam,
                                    )
                                else:
                                    obs_xy_cam = dyn_obs.add_camera_obstacle(
                                        rx, ry, ryaw,
                                        float(co.get("distance_m") or cam_stop_info.get("nearest_m") or 0.65),
                                        str(co.get("side") or "center"),
                                        now_cam,
                                        center_x=co.get("center_x"),
                                    )
                        else:
                            obs_xy_cam = dyn_obs.add_camera_obstacle(
                                rx, ry, ryaw,
                                float(cam_stop_info.get("nearest_m") or 0.65),
                                "center",
                                now_cam,
                            )
                        try:
                            if hasattr(cam_live, "guard") and hasattr(cam_live.guard, "reset"):
                                cam_live.guard.reset()
                        except Exception:
                            pass
                        if _try_replan("camera_floor_obstacle", obs_xy_cam, now_cam):
                            cam_stop_info = None
                            continue
                    stopped_by = "camera_floor_obstacle"
                    if no_path_reason_de and cam_stop_info.get("reason_de"):
                        cam_stop_info = dict(cam_stop_info)
                        cam_stop_info["reason_de"] = f"Kein Weg frei: {cam_stop_info['reason_de']}"
                    if stopped_by == "camera_floor_obstacle" and _fw_terminal("camera_floor_obstacle"):
                        stopped_by = "wall_timeout"
                        sweep_reason_de = None
                        lidar_stop_info = None
                        cam_stop_info = None
                        spin_accum_deg = 0.0
                        continue
                    if abort_check is not None and abort_check():
                        stopped_by = "et_stop"
                    elif fwd.get("terminal_wheel_fault"):
                        stopped_by = "wheel_health_stop"
                    break

            # Proactive path-crossing check: replan early if a dynamic obstacle sits on our upcoming segment
            if (
                enable_replanning
                and dyn_obs is not None
                and guard_dir == "forward"
                and not home_dock_zone
                and sub_waypoints
                and (
                    (_clock() - last_replan_t) >= DYNAMIC_OBS_REPLAN_COOLDOWN_S
                    or last_replan_xy is None
                    or math.hypot(rx - last_replan_xy[0], ry - last_replan_xy[1]) >= DYNAMIC_OBS_REPLAN_COOLDOWN_M
                )
            ):
                now_pr = _clock()
                blk_xy = dyn_obs.path_blocked(sub_waypoints, sub_idx, rx, ry, now_pr)
                if blk_xy is not None:
                    if _try_replan("dynamic_path_blocked", blk_xy, now_pr):
                        continue

            # HETX-96b: moderate acceleration ramp (deceleration / reversal is immediate).
            now_r = _clock()
            dt_r = max(0.0, min(0.5, now_r - ramp_last_t[0])) if ramp_last_t[0] is not None else control_period_s
            ramp_last_t[0] = now_r
            max_step = WHEEL_ACCEL_UNITS_PER_S * max(dt_r, 0.02)
            ramped = []
            reversal = any(
                prev_c != 0 and tgt != 0 and (tgt > 0) != (prev_c > 0)
                for tgt, prev_c in ((s9, ramp_prev[0]), (s10, ramp_prev[1]))
            )
            skip_ramp = reversal or guard_dir == "turn"
            for tgt, prev_c in (() if skip_ramp else ((s9, ramp_prev[0]), (s10, ramp_prev[1]))):
                if tgt == 0 or (prev_c != 0 and (tgt > 0) != (prev_c > 0)) or abs(tgt) <= abs(prev_c):
                    ramped.append(tgt)
                else:
                    step = min(abs(tgt) - abs(prev_c), max_step)
                    ramped.append(int(round(math.copysign(abs(prev_c) + step, tgt))))
            if not skip_ramp:
                s9, s10 = ramped[0], ramped[1]
            if guard_dir == "forward" and ctrl_mode != "dock_backward":
                # Even this minimum speed is slow (~0.04-0.08 m/s), but overcomes caster friction.
                s9, s10 = enforce_drive_speed(s9, s10)
            ramp_prev[0], ramp_prev[1] = s9, s10
            sweep_pts = depth_points_from_live(cam_live)
            if sweep_state["home_pending"] and math.hypot(rx - rx0, ry - ry0) >= SWEEP_ESCAPE_STEP_M:
                sweep_state["home_pending"] = False
            sweep_active = (s9 != 0 or s10 != 0) and (
                (s9 * s10 > 0 and abs(s9) + abs(s10) > 40)
                or (s9 * s10 < 0 and abs(abs(s9) - abs(s10)) > 80)
            )
            if guard_dir == "turn" or (s9 * s10 < 0 and abs(abs(s9) - abs(s10)) > 80):
                try:
                    scan_pts = None
                    if corridor_scan_fn is not None:
                        scan_pts = corridor_scan_fn()
                    elif _LAST_LIVE_SCAN.get("points"):
                        scan_pts = _LAST_LIVE_SCAN.get("points")
                    sweep_lidar = lidar_points_robot(scan_pts)
                except Exception:
                    scan_pts = None
                    sweep_lidar = []
                if ctrl_mode in ("align_yaw", "turn_before_dock"):
                    sweep_turn = float(yaw_err)
                elif ctrl_mode == "spin_back_dock":
                    sweep_turn = float(normalize_deg(float(bearing) - 180.0))
                elif guard_dir == "turn":
                    sweep_turn = float(bearing)
                elif ctrl_mode == "cruise":
                    sweep_turn = float(bearing)
                elif ctrl_mode == "dock_backward":
                    sweep_turn = float(normalize_deg(float(bearing) - 180.0))
                else:
                    sweep_turn = 0.0
                sw_exact = bool(s9 * s10 > 0)
                if sw_exact and sweep_state.get("opposite"):
                    op_sign = int(sweep_state["opposite"]["sign"])
                    if s9 * op_sign > 0:
                        sweep_turn = op_sign * directed_turn_deg(sweep_turn, op_sign)
                if sw_exact and abs(sweep_turn) < 0.5:
                    # Still verify a minimal amount of motion for a tiny correction.
                    sweep_turn = 0.5 if s9 > 0 else -0.5
                hit = footprint_sweep_hit(sweep_pts, s9, s10, turn_deg=sweep_turn,
                                          lidar_points=sweep_lidar, exact_angle=sw_exact and abs(sweep_turn) <= 360.0)
                sweep_home = bool(sweep_state["home_pending"] and sweep_active)
                if hit is not None:
                    _fw_note_hit(hit)
                if hit is not None or sweep_home:
                    _odom_integrate()
                    try:
                        set_wheels_fn(0, 0)
                    except Exception:
                        pass
                    odom_cmd[0], odom_cmd[1] = 0, 0
                    ramp_prev[0], ramp_prev[1] = 0, 0

                    def _sw_motion(a: int, b: int) -> None:
                        if cam_live is not None:
                            try:
                                if hasattr(cam_live, "note_motion"):
                                    cam_live.note_motion(odom_cmd[0], odom_cmd[1])
                                if hasattr(cam_live, "set_applied_motion"):
                                    cam_live.set_applied_motion(a, b)
                            except Exception:
                                pass

                    _sw_motion(0, 0)
                    sw_accum = [0.0]

                    def _sw_read_scan() -> Any:
                        try:
                            if corridor_scan_fn is not None:
                                return corridor_scan_fn()
                            if _real_robot:
                                return fetch_lidar_scan(url=lidar_url, timeout_s=0.5).get("points")
                            return _LAST_LIVE_SCAN.get("points")
                        except Exception:
                            return None

                    def _sw_integrate() -> float:
                        before = odom_pred
                        prev_t = odom_cmd_t[0]
                        prev9, prev10 = odom_cmd[0], odom_cmd[1]
                        _odom_integrate()
                        after = odom_pred
                        d = 0.0
                        if before is not None and after is not None:
                            d = math.hypot(after[0] - before[0], after[1] - before[1])
                        # The escape must never exceed its limit if encoder-based or
                        # time-based odometry uses the older, slower speed calibration.
                        if (prev9 != 0 or prev10 != 0) and last_odom_source[0] != "encoder":
                            dt = max(0.0, min(1.0, odom_cmd_t[0] - prev_t))
                            linear = abs((-float(prev9) + float(prev10)) / 2.0)
                            d = max(d, dt * linear / 600.0 * SWEEP_ESCAPE_MPS_AT_600)
                        return d

                    def _sw_set(a: int, b: int) -> None:
                        sw_accum[0] += _sw_integrate()
                        set_wheels_fn(a, b)
                        odom_cmd[0], odom_cmd[1] = a, b

                    def _sw_distance() -> float:
                        d = sw_accum[0] + _sw_integrate()
                        sw_accum[0] = 0.0
                        return d

                    def _sw_camera() -> bool:
                        if cam_live is None:
                            return False
                        try:
                            dec = cam_live.decide("forward", near_home=False,
                                                  goal_dist_m=math.hypot(final_goal_x - rx, final_goal_y - ry))
                        except Exception:
                            return True
                        return bool(isinstance(dec, dict) and dec.get("action") == "stop")

                    sw_original = (s9, s10, sweep_turn, ctrl_mode)
                    sw_target = (
                        (float(sub_waypoints[sub_idx]["x_m"]), float(sub_waypoints[sub_idx]["y_m"]))
                        if sub_waypoints else (final_goal_x, final_goal_y)
                    )

                    def _sw_turn_command() -> Tuple[float, float, float]:
                        a0, b0, angle0, mode0 = sw_original
                        pose = odom_pred if odom_pred is not None else (rx, ry, ryaw)
                        if mode0 in ("align_yaw", "turn_before_dock"):
                            angle = normalize_deg(final_goal_yaw - pose[2])
                        else:
                            _, angle, _ = compute_goal_deltas(pose[0], pose[1], pose[2],
                                                              sw_target[0], sw_target[1], final_goal_yaw)
                            if mode0 == "spin_back_dock":
                                angle = normalize_deg(angle - 180.0)
                        if a0 * b0 < 0:
                            # Preserve the original arc when only a gentle curve is needed.
                            if abs(angle) <= 35.0 and mode0 == "cruise":
                                return float(a0), float(b0), float(angle)
                        if abs(angle) < 8.0:
                            return 0.0, 0.0, 0.0
                        sgn = 1.0 if angle > 0 else -1.0
                        return sgn * DRIVE_SPEED_TURN, sgn * DRIVE_SPEED_TURN, float(angle)

                    sw_scan = _sw_read_scan()
                    sw_cam_blocked = _sw_camera()
                    sw_depth = depth_points_from_live(cam_live)
                    dep_robot = None
                    if sweep_home:
                        dep_world = None
                        try:
                            if isinstance(astar_plan_info, dict):
                                dep_world = astar_plan_info.get("home_departure_xy")
                            if dep_world is None and has_floor_map and fm is not None:
                                dep_world = compute_home_departure_waypoint(
                                    fm, (rx, ry), (final_goal_x, final_goal_y))
                        except Exception:
                            dep_world = None
                        if dep_world is not None:
                            _, dep_bearing, _ = compute_goal_deltas(
                                rx, ry, ryaw, float(dep_world[0]), float(dep_world[1]), ryaw)
                            dep_d = math.hypot(float(dep_world[0]) - rx, float(dep_world[1]) - ry)
                            dep_robot = (dep_d * math.cos(math.radians(dep_bearing)),
                                         dep_d * math.sin(math.radians(dep_bearing)))

                    def _sw_alternative(reverse_only: bool = False) -> Optional[Dict[str, Any]]:
                        home_info = None
                        if is_home_goal and is_final_leg:
                            home_info = {
                                "dist": math.hypot(rx - final_goal_x, ry - final_goal_y),
                                "yaw_err": normalize_deg(final_goal_yaw - ryaw),
                                "bearing": compute_goal_deltas(rx, ry, ryaw, final_goal_x,
                                                               final_goal_y, final_goal_yaw)[1],
                                "pos_tol": pos_tol_m,
                                "yaw_tol": yaw_tol_deg,
                            }
                        alt_scan = _sw_read_scan() if reverse_only else sw_scan
                        alt_depth = depth_points_from_live(cam_live) if reverse_only else sw_depth
                        alt_cam = _sw_camera() if reverse_only else sw_cam_blocked
                        rev_count = int(sweep_state.get("reverse_ticks", 0))
                        alt_angle = sweep_turn
                        if reverse_only and sw_result is not None:
                            # An escape may already have moved E.T.; use its current pose.
                            pose_now = odom_pred if odom_pred is not None else (rx, ry, ryaw)
                            if ctrl_mode in ("align_yaw", "turn_before_dock"):
                                alt_angle = normalize_deg(final_goal_yaw - pose_now[2])
                            else:
                                _, alt_angle, _ = compute_goal_deltas(
                                    pose_now[0], pose_now[1], pose_now[2],
                                    sw_target[0], sw_target[1], final_goal_yaw)
                                if ctrl_mode in ("spin_back_dock", "dock_backward"):
                                    alt_angle = normalize_deg(alt_angle - 180.0)
                            if s9 * s10 > 0 and float(alt_angle) * s9 < 0:
                                # Direction changed; let the next control tick recompute.
                                alt_angle = 0.0
                        alt = choose_sweep_alternative(
                            alt_scan, _clean_nav_points(None, list(alt_depth or []) + _fw_depth()),
                            s9, s10, alt_angle, ctrl_mode,
                            camera_blocked=bool(alt_cam), guard=lidar_guard_fn,
                            home=home_info, reverse_only=reverse_only,
                            allow_reverse=(reverse_only and rev_count < 8
                                           and not fwd.get("no_reverse")
                                           and fwd["reverse_m"] < SHORT_REVERSE_MAX_M),
                            partial_exhausted=int(sweep_state.get("partial_ticks", 0)) >= 12,
                        )
                        if alt and alt.get("kind") == "partial_turn":
                            partial = int(sweep_state.get("partial_ticks", 0))
                            if partial >= 12:
                                return _sw_alternative(True) if not reverse_only else None
                            sweep_state["partial_ticks"] = partial + 1
                        return alt

                    sw_alt = None
                    if not sweep_home and hit is not None:
                        sw_alt = _sw_alternative(False)

                    if sw_alt is not None:
                        sw_plan = {"action": "alternative"}
                    else:
                        sw_plan = plan_sweep_escape(
                            sw_scan, sw_depth, s9, s10, turn_deg=sweep_turn,
                            home_departure=sweep_home, departure_robot=dep_robot,
                            camera_forward_blocked=sw_cam_blocked,
                        )
                    if sweep_home:
                        sweep_state["home_pending"] = False
                    # The original arc/turn may have become blocked only after refreshing depth.
                    if sw_plan.get("action") in ("forward", "backward"):
                        last_sw = sweep_state.get("last_xy")
                        if last_sw is not None and math.hypot(rx - last_sw[0], ry - last_sw[1]) > 1.0:
                            sweep_state["count"] = 0
                        if sweep_state["count"] >= 3:
                            sw_hit = sw_plan.get("hit_xy_robot") or (list(hit) if hit is not None else None)
                            if sw_hit is not None:
                                sw_plan = dict(sw_plan, action="abort",
                                               reason_de=side_sweep_reason_de(sw_hit))
                            else:
                                sw_plan = dict(sw_plan, action="turn")

                    if sw_alt is None and not sweep_home and (
                        sw_plan.get("action") == "backward" or
                        (sw_plan.get("action") == "abort" and hit is not None)
                    ):
                        last_sr = fwd.get("last_sweep_recovery")
                        if fwd["recoveries"] < 5 and not (
                            last_sr is not None and math.hypot(rx-last_sr[0], ry-last_sr[1]) < 0.25
                        ):
                            fwd["last_sweep_recovery"] = (rx, ry)
                            if _fw_recover("no_forward_arc"):
                                continue
                            if abort_check is not None and abort_check():
                                stopped_by = "et_stop"
                                break
                        if sw_plan.get("action") == "backward" and (
                            fwd.get("no_reverse") or fwd["reverse_m"] >= SHORT_REVERSE_MAX_M
                        ):
                            sw_plan = dict(sw_plan, action="abort",
                                           reason_de=side_sweep_reason_de(list(hit) if hit is not None else None))

                    sw_result = None
                    if sw_plan.get("action") in ("forward", "backward"):
                        trace.append({
                            "tick": ticks_executed, "action": "side_sweep_escape_start",
                            "direction": sw_plan["action"], "planned_m": sw_plan["distance_m"],
                            "home_departure": sweep_home,
                            "home_departure_robot": sw_plan.get("home_departure_robot"),
                            "hit_xy_robot": sw_plan.get("hit_xy_robot"),
                        })
                        _publish_home_dock_clearance(None)
                        sw_result = execute_sweep_escape(
                            sw_plan,
                            read_scan=_sw_read_scan,
                            read_depth=lambda: _clean_nav_points(None, _fw_depth()),
                            set_wheels=_sw_set,
                            integrate=_sw_distance,
                            clock=_clock,
                            sleep=_sleep,
                            motion=_sw_motion,
                            turn_command=_sw_turn_command,
                            abort=abort_check,
                            camera=_sw_camera,
                            guard=lidar_guard_fn,
                            health=lambda a, b: wheel_health.poll(_clock(), a, b),
                            timed_out=_fw_timeout,
                        )
                        _sw_distance()
                        ramp_prev[0], ramp_prev[1] = 0, 0
                        stall_ref = None
                        locked_turn_sign = 0
                        sweep_state["count"] += 1
                        if odom_pred is not None:
                            sweep_state["last_xy"] = (odom_pred[0], odom_pred[1])
                            prior_pose = odom_pred
                            prev_pose = odom_pred
                            spin_prev_yaw = odom_pred[2]
                        trace.append({"tick": ticks_executed, "action": "side_sweep_escape_end", **sw_result})
                        sweep_escapes.append(dict(sw_result))
                        if sw_result["status"] == "clear":
                            if _fw_oscillating():
                                fwd["pending"] = "oscillation"
                            continue
                        if sw_result["status"] == "abort":
                            stopped_by = sw_result.get("stopped_by", "et_stop")
                            if sw_result.get("wheel_fault"):
                                wheel_fault = sw_result["wheel_fault"]
                            if (stopped_by in ("side_sweep_obstacle", "stalled", "lidar_collision_stop",
                                                 "camera_floor_obstacle", "blocked", "escape_exhausted")
                                    and not sw_result.get("wheel_fault")
                                    and _fw_terminal(stopped_by)):
                                stopped_by = "wall_timeout"
                                continue
                            if abort_check is not None and abort_check():
                                stopped_by = "et_stop"
                            elif fwd.get("terminal_wheel_fault"):
                                stopped_by = "wheel_health_stop"
                            break

                    if (sw_alt is None and not sweep_home and
                            (sw_plan.get("action") == "abort" or
                             (sw_result is not None and sw_result["status"] == "blocked"))):
                        # Last resort before stopping: back out a short, checked straight distance.
                        sw_alt = _sw_alternative(True)

                    if sw_alt is not None:
                        trace.append({"tick": ticks_executed, "action": "side_sweep_alternative",
                                      "hit_xy_robot": list(hit) if hit is not None else None,
                                      "blocked_turn_deg": round(float(sweep_turn), 2), **sw_alt})
                        if sw_alt.get("arrived"):
                            set_wheels_fn(0, 0)
                            arrived = True
                            stopped_by = "arrived"
                            trace.append({"tick": ticks_executed, "action": "arrived",
                                          "dist_m": round(math.hypot(rx - final_goal_x, ry - final_goal_y), 4),
                                          "yaw_err_deg": round(normalize_deg(final_goal_yaw - ryaw), 2),
                                          "confidence": conf,
                                          "alignment_relaxed": True})
                            break
                        s9, s10 = int(sw_alt["s9"]), int(sw_alt["s10"])
                        guard_dir = str(sw_alt["guard_dir"])
                        sweep_state["last_alt_tick"] = ticks_executed
                        if sw_alt["kind"] in ("reverse_diagonal", "reverse_straight") and ctrl_mode != "dock_backward":
                            sweep_state["reverse_ticks"] = int(sweep_state.get("reverse_ticks", 0)) + 1
                        if sw_alt["kind"] == "opposite_turn":
                            sweep_state["opposite"] = {"sign": int(sw_alt["turn_sign"]), "mode": ctrl_mode}
                        sw_plan = {"action": "alternative"}
                        sw_result = None

                    if sw_plan.get("action") == "abort" or (sw_result is not None and sw_result["status"] == "blocked"):
                        # Explore both sides before giving up completely.
                        if head_scan_fn is not None and fwd["scans"] == 0 and fwd["recoveries"] < 5:
                            if _fw_recover("blocked"):
                                continue
                            if abort_check is not None and abort_check():
                                stopped_by = "et_stop"
                                break
                        sw_failure = sw_result if sw_result is not None else sw_plan
                        sw_hit = sw_failure.get("hit_xy_robot")
                        sweep_reason_de = sw_failure.get("reason_de") or side_sweep_reason_de(sw_hit)
                        try:
                            set_wheels_fn(0, 0)
                        except Exception:
                            pass
                        stopped_by = "side_sweep_obstacle"
                        trace.append({"tick": ticks_executed, "action": "side_sweep_obstacle",
                                      "guard_dir": guard_dir, "hit_xy_robot": sw_hit,
                                      "wheel_speeds": [s9, s10], "reason_de": sweep_reason_de,
                                      "forward": sw_plan.get("forward"), "backward": sw_plan.get("backward")})
                        if stopped_by == "side_sweep_obstacle" and _fw_terminal("side_sweep_obstacle"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break
            # Alternatives selected above may also contain low forward speeds.
            if guard_dir == "forward" and ctrl_mode != "dock_backward":
                boosted = enforce_drive_speed(s9, s10)
                if tuple(boosted) != (int(s9), int(s10)):
                    bscan = _fw_read_scan()
                    if not bscan:
                        _fw_stop()
                        if _fw_terminal("side_sweep_obstacle"):
                            continue
                        stopped_by = "side_sweep_obstacle"
                        break
                    bdepth = _fw_depth()
                    if boosted[0] == -boosted[1]:
                        bhit = not sweep_straight_check(bscan, bdepth, "forward", 0.10)["clear"]
                    else:
                        bhit = footprint_sweep_hit(
                            bdepth, boosted[0], boosted[1],
                            turn_deg=12.0 if sum(boosted) > 0 else -12.0,
                            lidar_points=lidar_points_robot(bscan)) is not None
                    if bhit:
                        _fw_stop()
                        if _fw_recover("no_forward_arc"):
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        else:
                            stopped_by = "side_sweep_obstacle"
                        break
                    s9, s10 = boosted
                    ramp_prev[0], ramp_prev[1] = s9, s10

            # Final reverse gate covers every command issued by the main control loop.
            if (-float(s9) + float(s10)) < 0.0 and not (s9 * s10 > 0):
                _reverse_allowed = (
                    guard_dir == "backward"
                    and (fwd.get("dock") or (
                        not fwd.get("no_reverse") and fwd["reverse_m"] < SHORT_REVERSE_MAX_M
                    ))
                )
                _reverse_speed = int(round(min(600.0, max(abs(float(s9)), abs(float(s10))))))
                _reverse_scan = _fw_read_scan()
                _reverse_check = safe_reverse_check(
                    _reverse_scan, _fw_depth(), 0.05, guard=lidar_guard_fn)
                if _reverse_allowed and _reverse_check["clear"]:
                    s9, s10 = _reverse_speed, -_reverse_speed
                else:
                    _fw_stop()
                    trace.append({"tick": ticks_executed, "action": "reverse_refused",
                                  "reason": (_reverse_check.get("reason") or "reverse_limit"),
                                  "obstacle": _reverse_check.get("obstacle"),
                                  "reverse_m": round(float(fwd["reverse_m"]), 3)})
                    if _fw_recover("reverse_refused"):
                        continue
                    if abort_check is not None and abort_check():
                        stopped_by = "et_stop"
                    else:
                        stopped_by = "side_sweep_obstacle"
                        sweep_reason_de = "E.T. ist stehen geblieben: Rückwärtsfahren ist hier nicht sicher."
                    if stopped_by != "et_stop" and _fw_terminal("reverse_refused"):
                        stopped_by = "wall_timeout"
                        sweep_reason_de = None
                        continue
                    if abort_check is not None and abort_check():
                        stopped_by = "et_stop"
                    elif fwd.get("terminal_wheel_fault"):
                        stopped_by = "wheel_health_stop"
                    break

            set_wheels_fn(s9, s10)
            _odom_integrate()
            odom_cmd[0], odom_cmd[1] = s9, s10
            if cam_live is not None and hasattr(cam_live, "set_applied_motion"):
                try:
                    cam_live.set_applied_motion(s9, s10)
                except Exception:
                    pass

            # HETX-96b: wheel health guard (low rate)
            try:
                wheel_fault = wheel_health.poll(_clock(), s9, s10)
            except Exception:
                wheel_fault = None
            if wheel_fault:
                stopped_by = "wheel_health_stop"
                trace.append({"tick": ticks_executed, "action": "wheel_health_stop", **wheel_fault})
                try:
                    set_wheels_fn(0, 0)
                except Exception:
                    pass
                break

            # Stall guard (Blockier-Erkennung): only while actively commanding non-zero wheel speed.
            stall_now = _clock()
            if s9 != 0 or s10 != 0:
                if (
                    stall_ref is None
                    or stall_prev_t is None
                    or (stall_now - stall_prev_t) > max(1.0, 3.0 * control_period_s)
                ):
                    # (re)start the window: first command, or after a pause without active commands
                    stall_ref = (stall_now, rx, ry, ryaw)
                else:
                    ref_t, ref_x, ref_y, ref_yaw = stall_ref
                    stall_move = math.hypot(rx - ref_x, ry - ref_y)
                    stall_dyaw = abs(normalize_deg(ryaw - ref_yaw))
                    if stall_move >= STALL_MIN_MOVE_M or stall_dyaw >= STALL_MIN_YAW_DEG:
                        # progress made -> slide the window forward to the current pose
                        stall_ref = (stall_now, rx, ry, ryaw)
                    elif stall_now - ref_t >= STALL_WINDOW_S:
                        _fw_stop()
                        stall_info = {
                            "window_s": round(stall_now - ref_t, 2),
                            "moved_m": round(stall_move, 4),
                            "heading_change_deg": round(stall_dyaw, 2),
                            "wheel_speeds": [s9, s10],
                            "mode": ctrl_mode,
                        }
                        trace.append({
                            "tick": ticks_executed,
                            "action": "stalled",
                            **stall_info,
                        })
                        if fwd["stalls"] < 2:
                            fwd["stalls"] += 1
                            fwd["pending"] = "stalled"
                            fwd["maneuver"] = None
                            # Avoid repeating a forward command that just stalled.
                            if -float(s9) + float(s10) > 0 and s9 * s10 < 0:
                                fwd["stall_previous"].append((int(s9), int(s10)))
                            elif float(s9) > 0 > float(s10):
                                # Reverse stall: use forward motion to release from the rear obstacle.
                                fwd["no_reverse"] = True
                            stall_ref = None
                            stall_prev_t = None
                            trace.append({"tick": ticks_executed, "action": "stall_recovery_start",
                                          "attempt": fwd["stalls"]})
                            continue
                        stopped_by = "stalled"
                        if stopped_by == "stalled" and _fw_terminal("stalled"):
                            stopped_by = "wall_timeout"
                            sweep_reason_de = None
                            lidar_stop_info = None
                            cam_stop_info = None
                            spin_accum_deg = 0.0
                            continue
                        if abort_check is not None and abort_check():
                            stopped_by = "et_stop"
                        elif fwd.get("terminal_wheel_fault"):
                            stopped_by = "wheel_health_stop"
                        break
                stall_prev_t = stall_now
            else:
                stall_ref = None
                stall_prev_t = None

            mode_changed = ctrl_mode != active_mode
            active_mode = ctrl_mode
            if mode_changed or ticks_executed == 1 or (ticks_executed % 5 == 0):
                trace.append({
                    "tick": ticks_executed,
                    "mode": ctrl_mode,
                    "wheel_speeds": [s9, s10],
                    "dist_m": round(dist, 4),
                    "bearing_deg": round(bearing, 2),
                    "yaw_err_deg": round(yaw_err, 2),
                    "confidence": conf,
                    "local_tracked": bool(loc.get("local_tracked", False)),
                    "narrow_passage": narrow_seg,
                    "sub_waypoint_idx": sub_idx if sub_waypoints else None,
                })

            next_tick_at = tick_t0 + control_period_s
            aborted_inner = False
            while True:
                now = _clock()
                if abort_check is not None and abort_check():
                    stopped_by = "et_stop"
                    aborted_inner = True
                    break
                if _fw_timeout():
                    stopped_by = "wall_timeout"
                    aborted_inner = True
                    break
                if guard_dir in ("forward", "backward") and lidar_guard_fn is not None:
                    chk = lidar_guard_fn(guard_dir)
                    if chk.get("state") != "clear":
                        if (
                            home_dock_zone
                            and chk.get("state") == "blocked"
                            and chk.get("min_m") is not None
                            and float(chk["min_m"]) >= HOME_DOCK_FRONT_STOP_M
                        ):
                            pass
                        elif (
                            chk.get("state") == "blocked"
                            and guard_dir == "forward"
                            and enable_replanning
                            and dyn_obs is not None
                            and (corridor_scan_fn is not None or _LAST_LIVE_SCAN.get("points") or float(chk.get("min_m") or 0.0) >= 0.26)
                        ):
                            try:
                                set_wheels_fn(0, 0)
                            except Exception:
                                pass
                            ramp_prev[0], ramp_prev[1] = 0, 0
                            pending_lidar_replan = chk
                            break
                        else:
                            stopped_by = "lidar_collision_stop" if chk.get("state") == "blocked" else "lidar_lost"
                            lidar_stop_info = chk
                            trace.append({
                                "tick": ticks_executed,
                                "action": stopped_by,
                                "guard_dir": guard_dir,
                                "min_m": chk.get("min_m"),
                                "reason": chk.get("reason"),
                            })
                            aborted_inner = True
                            break
                rem = next_tick_at - now
                if rem <= 0.0:
                    break
                _sleep(min(safety_poll_s, rem))

            if aborted_inner:
                if stopped_by == "lidar_collision_stop" and _fw_terminal("lidar_collision_stop"):
                    stopped_by = "wall_timeout"
                    lidar_stop_info = None
                    continue
                if abort_check is not None and abort_check():
                    stopped_by = "et_stop"
                elif fwd.get("terminal_wheel_fault"):
                    stopped_by = "wheel_health_stop"
                break
    finally:
        try:
            set_wheels_fn(0, 0)
        except Exception:
            pass
        try:
            stop_wheels_fn()
        except Exception:
            pass
        _publish_home_dock_clearance(None)
        try:
            if cam_live is not None and cam_owned:
                cam_live.stop()
        except Exception:
            pass

    out: Dict[str, Any] = {
        "ok": True,
        "nav_version": NAV_VERSION,
        "mode": "continuous",
        "waypoint": wp_name,
        "room_id": wp_entry.get("room_id", "start_room"),
        "arrived": arrived,
        "stopped_by": stopped_by,
        "steps_executed": len(trace),
        "ticks_executed": ticks_executed,
        "elapsed_s": round(_clock() - t0, 2),
        "astar_plan": astar_plan_info,
        "final_pose": last_loc,
        "trace": trace,
    }
    if lidar_stop_info is not None:
        out["lidar_stop"] = lidar_stop_info
    out["odom_fallback_steps"] = odom_fallback_steps
    out["odom_source_counts"] = dict(odom_sources)
    out["odom_source"] = "encoder" if odom_sources.get("encoder", 0) > 0 and odom_sources.get("encoder", 0) >= odom_sources.get("time_fallback", 0) else "time_fallback"
    out["amcl_enabled"] = bool(pf is not None)
    out["amcl_ticks"] = amcl_ticks
    if amcl_tick_ms:
        out["amcl_tick_ms_avg"] = round(sum(amcl_tick_ms) / len(amcl_tick_ms), 2)
        out["amcl_tick_ms_max"] = round(max(amcl_tick_ms), 2)
    if pf_field is not None:
        out["likelihood_field_build_ms"] = round(pf_field.build_ms, 1)
    if stall_info is not None:
        out["stall"] = stall_info
    out["timeout_policy"] = {
        "distance_based": bool(wall_timeout_s >= 120.0),
        "progress_window_s": 45.0 if wall_timeout_s >= 120.0 else None,
        "route_m": round(float(fwd["route_m"]), 3) if "fwd" in locals() else None,
        "hard_limit_s": 360.0 if wall_timeout_s >= 120.0 else wall_timeout_s,
    }
    try:
        if cam_live is not None:
            out["camera_floor_guard"] = cam_live.summary()
        else:
            out["camera_floor_guard"] = {"enabled": False}
    except Exception:
        pass
    if escape_info is not None:
        out["near_wall_escape"] = escape_info
    if sweep_escapes:
        out["side_sweep_escapes"] = sweep_escapes
    out["replans_count"] = len(replans)
    out["replans"] = replans
    out["replans_uncounted"] = uncounted_replan_log
    if dyn_obs is not None:
        out["dynamic_clusters"] = [
            {"x_m": round(c["x"], 3), "y_m": round(c["y"], 3), "detections": len(c["pts"])}
            for c in dyn_obs.clusters
        ]
    out["no_path"] = bool(replan_no_path)
    if stopped_by == "turn_in_place_limit":
        out["reason_de"] = "E.T. hat sich mehr als 540 Grad auf der Stelle gedreht, ohne voranzukommen. Ich habe angehalten."
    try:
        log_path = os.path.expanduser("~/et_nav_trace.jsonl")
        rec = {
            "t_unix": time.time(),
            "waypoint": wp_name,
            "stopped_by": stopped_by,
            "arrived": arrived,
            "elapsed_s": out.get("elapsed_s"),
            "replans_count": len(replans),
            "trace": trace,
        }
        with open(log_path, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
    except Exception:
        pass
    if dyn_obs is not None:
        out["dynamic_obstacles_count"] = len(dyn_obs.obstacles_log)
    if no_path_reason_de is not None and not out.get("reason_de"):
        out["reason_de"] = no_path_reason_de
    if cam_stop_info is not None:
        out["camera_stop"] = cam_stop_info
        out["reason_de"] = cam_stop_info.get("reason_de")
    if stopped_by == "side_sweep_obstacle":
        out["reason_de"] = sweep_reason_de or side_sweep_reason_de(None)
    try:
        out["wheel_health"] = wheel_health.summary()
    except Exception:
        pass
    if wheel_fault:
        out["wheel_fault"] = wheel_fault
        out["error_de"] = wheel_fault.get("reason_de")
        out["ok"] = False
    try:
        if isinstance(last_loc, dict) and has_floor_map:
            out["dist_to_goal_m"] = round(
                math.hypot(float(last_loc.get("robot_x_m", 0.0)) - final_goal_x,
                           float(last_loc.get("robot_y_m", 0.0)) - final_goal_y), 4)
        elif isinstance(last_loc, dict) and last_loc.get("dist_to_goal_m") is not None:
            out["dist_to_goal_m"] = round(float(last_loc.get("dist_to_goal_m")), 4)
    except Exception:
        pass
    return out


def go_to_room(
    drive_fn: Callable[[Dict[str, Any]], Dict[str, Any]],
    target: str,
    **kwargs: Any,
) -> Dict[str, Any]:
    """Alias for go_to_waypoint targeting any named room/waypoint."""
    return go_to_waypoint(drive_fn=drive_fn, waypoint=target, **kwargs)
