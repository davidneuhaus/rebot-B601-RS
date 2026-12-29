#!/usr/bin/env python3
"""E.T. (XLeRobot) LD19 / FHL-LD19 LiDAR driver - Phase 1.

Pure Python 3.9+ stdlib only (termios, select, struct, threading, json, math, glob).
Works as an imported module (et_bridge.py, et_vision_monitor.py) and as a CLI:

  python3 et_lidar.py --check            # read-only: detect port, print one snapshot
  python3 et_lidar.py --check --seconds 3
  python3 et_lidar.py --print-config     # show effective ~/.et_lidar_config.json

Protocol (LDRobot LD19 datasheet / ldlidar_stl_sdk):
  230400 baud 8N1, one-way UART stream of 47-byte packets:
    0x54 | 0x2C | speed u16 (deg/s) | start_angle u16 (0.01 deg)
    | 12 x (distance u16 mm, intensity u8) | end_angle u16 (0.01 deg)
    | timestamp u16 (ms) | crc8
  CRC8: official 256-entry LDRobot table, polynomial 0x4D, init 0.

Frames:
  The LD19 counts angles CLOCKWISE (left-handed) from its forward axis.
  We convert to the ROS base_link convention (right-handed, +X forward,
  +Y left, CCW positive):  theta = -(raw_angle) + yaw_offset_deg.
  Mounted upside-down (upside_down=true) the sensor is mirrored, so seen
  from above it counts counter-clockwise:
  theta = +(raw_angle) + yaw_offset_deg.

This module never touches the servo boards and never moves E.T.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import select
import struct
import sys
import tempfile
import threading
import time

try:
    import termios
except ImportError:  # pragma: no cover - non POSIX
    termios = None

__version__ = "lidar_phase1"

CONFIG_PATH = os.path.expanduser("~/.et_lidar_config.json")
PORT_GLOB = "/dev/cu.usbserial-*"
BAUD = 230400

PACKET_LEN = 47
HEADER = 0x54
VER_LEN = 0x2C
POINTS_PER_PACKET = 12

# Official LDRobot CRC8 table (polynomial 0x4D), from ldlidar_stl_sdk lipkg.cpp.
CRC_TABLE = (
    0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE, 0xF2, 0xBF, 0x68, 0x25,
    0x8B, 0xC6, 0x11, 0x5C, 0xA9, 0xE4, 0x33, 0x7E, 0xD0, 0x9D, 0x4A, 0x07,
    0x5B, 0x16, 0xC1, 0x8C, 0x22, 0x6F, 0xB8, 0xF5, 0x1F, 0x52, 0x85, 0xC8,
    0x66, 0x2B, 0xFC, 0xB1, 0xED, 0xA0, 0x77, 0x3A, 0x94, 0xD9, 0x0E, 0x43,
    0xB6, 0xFB, 0x2C, 0x61, 0xCF, 0x82, 0x55, 0x18, 0x44, 0x09, 0xDE, 0x93,
    0x3D, 0x70, 0xA7, 0xEA, 0x3E, 0x73, 0xA4, 0xE9, 0x47, 0x0A, 0xDD, 0x90,
    0xCC, 0x81, 0x56, 0x1B, 0xB5, 0xF8, 0x2F, 0x62, 0x97, 0xDA, 0x0D, 0x40,
    0xEE, 0xA3, 0x74, 0x39, 0x65, 0x28, 0xFF, 0xB2, 0x1C, 0x51, 0x86, 0xCB,
    0x21, 0x6C, 0xBB, 0xF6, 0x58, 0x15, 0xC2, 0x8F, 0xD3, 0x9E, 0x49, 0x04,
    0xAA, 0xE7, 0x30, 0x7D, 0x88, 0xC5, 0x12, 0x5F, 0xF1, 0xBC, 0x6B, 0x26,
    0x7A, 0x37, 0xE0, 0xAD, 0x03, 0x4E, 0x99, 0xD4, 0x7C, 0x31, 0xE6, 0xAB,
    0x05, 0x48, 0x9F, 0xD2, 0x8E, 0xC3, 0x14, 0x59, 0xF7, 0xBA, 0x6D, 0x20,
    0xD5, 0x98, 0x4F, 0x02, 0xAC, 0xE1, 0x36, 0x7B, 0x27, 0x6A, 0xBD, 0xF0,
    0x5E, 0x13, 0xC4, 0x89, 0x63, 0x2E, 0xF9, 0xB4, 0x1A, 0x57, 0x80, 0xCD,
    0x91, 0xDC, 0x0B, 0x46, 0xE8, 0xA5, 0x72, 0x3F, 0xCA, 0x87, 0x50, 0x1D,
    0xB3, 0xFE, 0x29, 0x64, 0x38, 0x75, 0xA2, 0xEF, 0x41, 0x0C, 0xDB, 0x96,
    0x42, 0x0F, 0xD8, 0x95, 0x3B, 0x76, 0xA1, 0xEC, 0xB0, 0xFD, 0x2A, 0x67,
    0xC9, 0x84, 0x53, 0x1E, 0xEB, 0xA6, 0x71, 0x3C, 0x92, 0xDF, 0x08, 0x45,
    0x19, 0x54, 0x83, 0xCE, 0x60, 0x2D, 0xFA, 0xB7, 0x5D, 0x10, 0xC7, 0x8A,
    0x24, 0x69, 0xBE, 0xF3, 0xAF, 0xE2, 0x35, 0x78, 0xD6, 0x9B, 0x4C, 0x01,
    0xF4, 0xB9, 0x6E, 0x23, 0x8D, 0xC0, 0x17, 0x5A, 0x06, 0x4B, 0x9C, 0xD1,
    0x7F, 0x32, 0xE5, 0xA8,
)

DEFAULT_CONFIG = {
    "port": None,                  # None = auto-detect /dev/cu.usbserial-*
    "mount_x_m": 0.0,              # laser position relative to wheel axle center (base_link), +X forward
    "mount_y_m": 0.0,              # +Y left
    "yaw_offset_deg": 0.0,         # CCW rotation of the LiDAR zero direction relative to robot forward
    "upside_down": False,          # True = LD19 mounted inverted (mirrored -> CCW raw angles seen from above)
    "mount_height_m": None,        # optional: scan plane height above floor (e.g. 0.38)
    "masked_sectors_deg": [],      # base_link sectors [[start, end], ...] ignored (RASKOG posts, arms)
    "masked_near_sectors": [],     # [[start, end, max_range_m], ...]: ignore returns closer than max_range_m in sector only
    "min_distance_mm": 30,
    "max_distance_mm": 12000,
    "min_intensity": 15,
    "stop_distance_m": 0.30,
    "collision_stop_enabled": True,
    "travel_cone_deg": 40.0,
}

STALE_CLEARANCE_SEC = 1.5   # check_travel_clearance(): inactive when older
SCAN_WINDOW_SEC = 0.25      # points kept for one displayed/evaluated scan (~2 revolutions at 10 Hz)
RECONNECT_SEC = 1.0


# ---------------------------------------------------------------------------
# CRC / packet parsing
# ---------------------------------------------------------------------------

def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


def normalize_deg(angle: float) -> float:
    """Normalize degrees to [-180, +180)."""
    a = math.fmod(float(angle) + 180.0, 360.0)
    if a < 0:
        a += 360.0
    return a - 180.0


def parse_packet(packet: bytes):
    """Parse one 47-byte LD19 packet. Returns dict or None (bad header/length/CRC)."""
    if packet is None or len(packet) != PACKET_LEN:
        return None
    if packet[0] != HEADER or packet[1] != VER_LEN:
        return None
    if crc8(packet[:-1]) != packet[-1]:
        return None
    speed, start_angle = struct.unpack_from("<HH", packet, 2)
    raw_points = []
    off = 6
    for _ in range(POINTS_PER_PACKET):
        dist, inten = struct.unpack_from("<HB", packet, off)
        raw_points.append((dist, inten))
        off += 3
    end_angle, timestamp = struct.unpack_from("<HH", packet, off)
    span = (end_angle - start_angle) % 36000  # handles wrap 355 deg -> 5 deg
    step = span / float(POINTS_PER_PACKET - 1)
    points = []
    for i, (dist, inten) in enumerate(raw_points):
        ang = ((start_angle + step * i) % 36000) / 100.0
        points.append((ang, dist, inten))
    return {
        "speed_dps": speed,
        "start_angle_deg": start_angle / 100.0,
        "end_angle_deg": end_angle / 100.0,
        "timestamp_ms": timestamp,
        "points": points,  # [(raw_angle_deg clockwise, distance_mm, intensity)]
    }


class PacketStreamParser:
    """Byte-stream re-synchronizing parser. Feed arbitrary chunks, get valid packets."""

    def __init__(self):
        self.buf = bytearray()
        self.packets_ok = 0
        self.packets_bad = 0

    def feed(self, data: bytes) -> list:
        out = []
        if data:
            self.buf.extend(data)
        while True:
            idx = self.buf.find(bytes([HEADER]))
            if idx < 0:
                self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < 2:
                break
            if self.buf[1] != VER_LEN:
                del self.buf[:1]
                self.packets_bad += 1
                continue
            if len(self.buf) < PACKET_LEN:
                break
            pkt = bytes(self.buf[:PACKET_LEN])
            parsed = parse_packet(pkt)
            if parsed is None:
                del self.buf[:1]
                self.packets_bad += 1
                continue
            del self.buf[:PACKET_LEN]
            self.packets_ok += 1
            out.append(parsed)
        if len(self.buf) > 4096:
            del self.buf[:-PACKET_LEN]
        return out


def build_packet(start_angle_deg, end_angle_deg, distances_mm, intensities=None,
                 speed_dps=3600, timestamp_ms=0) -> bytes:
    """Build a valid synthetic 47-byte packet (used by tests and --selftest)."""
    intensities = list(intensities) if intensities is not None else [200] * POINTS_PER_PACKET
    distances_mm = list(distances_mm)
    if len(distances_mm) != POINTS_PER_PACKET or len(intensities) != POINTS_PER_PACKET:
        raise ValueError("need exactly 12 distances and intensities")
    body = struct.pack("<BBHH", HEADER, VER_LEN, int(speed_dps), int(round(start_angle_deg * 100)) % 36000)
    for d, i in zip(distances_mm, intensities):
        body += struct.pack("<HB", int(d), int(i) & 0xFF)
    body += struct.pack("<HH", int(round(end_angle_deg * 100)) % 36000, int(timestamp_ms) & 0xFFFF)
    return body + bytes([crc8(body)])


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

def _coerce_sectors(value):
    sectors = []
    if value is None:
        return sectors
    if not isinstance(value, (list, tuple)):
        raise ValueError("masked_sectors_deg muss eine Liste von [start, end] sein")
    for item in value:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError("Jeder Sektor muss [start_deg, end_deg] sein")
        a, b = float(item[0]), float(item[1])
        if not (math.isfinite(a) and math.isfinite(b)):
            raise ValueError("Sektor-Winkel muss endlich sein")
        sectors.append([round(normalize_deg(a), 2), round(normalize_deg(b), 2)])
    if len(sectors) > 32:
        raise ValueError("Maximal 32 Sektoren")
    return sectors


def sanitize_config(raw: dict, base: dict = None) -> dict:
    cfg = dict(DEFAULT_CONFIG)
    if base:
        cfg.update(base)
    if not isinstance(raw, dict):
        return cfg
    if "port" in raw:
        p = raw["port"]
        cfg["port"] = str(p) if p else None
    for key in ("mount_x_m", "mount_y_m", "yaw_offset_deg"):
        if key in raw:
            v = float(raw[key])
            if not math.isfinite(v) or abs(v) > (360.0 if key == "yaw_offset_deg" else 2.0):
                raise ValueError("%s ausserhalb des gueltigen Bereichs" % key)
            cfg[key] = round(v, 4)
    cfg["yaw_offset_deg"] = round(normalize_deg(cfg["yaw_offset_deg"]), 4) if abs(cfg["yaw_offset_deg"]) > 180 else cfg["yaw_offset_deg"]
    if "masked_sectors_deg" in raw:
        cfg["masked_sectors_deg"] = _coerce_sectors(raw["masked_sectors_deg"])
    if "masked_near_sectors" in raw:
        near = []
        val = raw["masked_near_sectors"] or []
        if not isinstance(val, (list, tuple)):
            raise ValueError("masked_near_sectors muss eine Liste von [start, end, max_range_m] sein")
        for item in val:
            if not isinstance(item, (list, tuple)) or len(item) != 3:
                raise ValueError("masked_near_sectors: Eintrag muss [start, end, max_range_m] sein")
            a, b, r = float(item[0]), float(item[1]), float(item[2])
            if not (math.isfinite(a) and math.isfinite(b) and math.isfinite(r)) or not 0.0 < r <= 1.0:
                raise ValueError("masked_near_sectors: max_range_m muss zwischen 0 und 1.0 liegen")
            near.append([round(normalize_deg(a), 2), round(normalize_deg(b), 2), round(r, 3)])
        cfg["masked_near_sectors"] = near[:32]
    else:
        cfg["masked_near_sectors"] = list(cfg.get("masked_near_sectors") or [])
    for key, lo, hi in (("min_distance_mm", 0, 1000), ("max_distance_mm", 100, 30000), ("min_intensity", 0, 255)):
        if key in raw:
            v = int(raw[key])
            if not lo <= v <= hi:
                raise ValueError("%s ausserhalb %s..%s" % (key, lo, hi))
            cfg[key] = v
    if "stop_distance_m" in raw:
        v = float(raw["stop_distance_m"])
        if not math.isfinite(v) or not 0.05 <= v <= 3.0:
            raise ValueError("stop_distance_m muss zwischen 0.05 und 3.0 liegen")
        cfg["stop_distance_m"] = round(v, 3)
    if "travel_cone_deg" in raw:
        v = float(raw["travel_cone_deg"])
        if not math.isfinite(v) or not 5.0 <= v <= 90.0:
            raise ValueError("travel_cone_deg muss zwischen 5 und 90 liegen")
        cfg["travel_cone_deg"] = round(v, 2)
    if "collision_stop_enabled" in raw:
        cfg["collision_stop_enabled"] = bool(raw["collision_stop_enabled"])
    if "upside_down" in raw:
        cfg["upside_down"] = _coerce_bool(raw["upside_down"], "upside_down")
    else:
        cfg["upside_down"] = bool(cfg.get("upside_down", False))
    if "mount_height_m" in raw:
        h = raw["mount_height_m"]
        if h is None:
            cfg["mount_height_m"] = None
        else:
            h = float(h)
            if not math.isfinite(h) or not 0.0 <= h <= 3.0:
                raise ValueError("mount_height_m muss zwischen 0.0 und 3.0 liegen")
            cfg["mount_height_m"] = round(h, 4)
    return cfg


def _coerce_bool(value, name: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        v = value.strip().lower()
        if v in ("true", "1", "yes", "ja"):
            return True
        if v in ("false", "0", "no", "nein", ""):
            return False
    raise ValueError("%s muss true oder false sein" % name)


def load_config(path: str = None) -> dict:
    path = path or CONFIG_PATH
    try:
        with open(path, "r", encoding="utf-8") as fh:
            raw = json.load(fh)
        return sanitize_config(raw)
    except FileNotFoundError:
        return dict(DEFAULT_CONFIG)
    except Exception:
        return dict(DEFAULT_CONFIG)


def save_config(cfg: dict, path: str = None) -> None:
    path = path or CONFIG_PATH
    directory = os.path.dirname(path) or "."
    fd, tmp = tempfile.mkstemp(prefix=".et_lidar_", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(cfg, fh, indent=2, ensure_ascii=False)
            fh.write("\n")
        os.replace(tmp, path)
    except Exception:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


# ---------------------------------------------------------------------------
# Geometry / filtering
# ---------------------------------------------------------------------------

def raw_to_base_angle_deg(raw_angle_deg: float, yaw_offset_deg: float = 0.0, upside_down: bool = False) -> float:
    """LD19 raw angle -> base_link CCW angle (deg, [-180, 180)).

    Upright (upside_down=False): raw angles run clockwise seen from above:
        theta = -raw + yaw_offset
    Inverted (upside_down=True): mirrored, raw angles run counter-clockwise:
        theta = +raw + yaw_offset
    """
    sign = 1.0 if upside_down else -1.0
    return normalize_deg(sign * float(raw_angle_deg) + float(yaw_offset_deg))


def angle_in_sector(angle_deg: float, start_deg: float, end_deg: float) -> bool:
    """True if angle lies in sector going CCW from start to end (inclusive)."""
    a = normalize_deg(angle_deg)
    s = normalize_deg(start_deg)
    e = normalize_deg(end_deg)
    span = (e - s) % 360.0
    rel = (a - s) % 360.0
    return rel <= span + 1e-9


def angle_in_any_sector(angle_deg: float, sectors) -> bool:
    for sec in sectors or []:
        if angle_in_sector(angle_deg, sec[0], sec[1]):
            return True
    return False


def transform_point(raw_angle_deg, distance_mm, intensity, cfg):
    """Raw LD19 point -> [base_link_angle_deg, dist_m, intensity] or None if filtered."""
    if distance_mm < cfg["min_distance_mm"] or distance_mm > cfg["max_distance_mm"]:
        return None
    if intensity < cfg["min_intensity"]:
        return None
    theta = math.radians(raw_to_base_angle_deg(
        raw_angle_deg, cfg.get("yaw_offset_deg", 0.0), bool(cfg.get("upside_down", False))))
    d = distance_mm / 1000.0
    x = d * math.cos(theta) + float(cfg.get("mount_x_m", 0.0))
    y = d * math.sin(theta) + float(cfg.get("mount_y_m", 0.0))
    dist = math.hypot(x, y)
    ang = normalize_deg(math.degrees(math.atan2(y, x)))
    if angle_in_any_sector(ang, cfg.get("masked_sectors_deg")):
        return None
    for sec in cfg.get("masked_near_sectors") or []:
        try:
            if dist <= float(sec[2]) and angle_in_sector(ang, float(sec[0]), float(sec[1])):
                return None  # persistent self-hit close to the sensor in this narrow sector
        except Exception:
            continue
    return [round(ang, 2), round(dist, 4), int(intensity)]


def transform_points(raw_points, cfg) -> list:
    out = []
    for raw_angle, dist_mm, inten in raw_points:
        p = transform_point(raw_angle, dist_mm, inten, cfg)
        if p is not None:
            out.append(p)
    return out


# Cardinal sectors in base_link (CCW positive, 0 = forward).
CLEARANCE_SECTORS = {
    "front": (-45.0, 45.0),
    "left": (45.0, 135.0),
    "back": (135.0, -135.0),
    "right": (-135.0, -45.0),
}


def compute_clearances(points) -> dict:
    res = {k: None for k in CLEARANCE_SECTORS}
    for ang, dist, _inten in points:
        for name, (s, e) in CLEARANCE_SECTORS.items():
            if angle_in_sector(ang, s, e):
                if res[name] is None or dist < res[name]:
                    res[name] = dist
                break
    return {k: (round(v, 3) if v is not None else None) for k, v in res.items()}


def cone_min_distance(points, center_deg: float, half_width_deg: float):
    best = None
    for ang, dist, _inten in points:
        if abs(normalize_deg(ang - center_deg)) <= half_width_deg + 1e-9:
            if best is None or dist < best:
                best = dist
    return best


def normalize_direction(direction) -> str:
    d = str(direction or "").strip().lower()
    if d in ("forward", "front", "vor", "vorwaerts", "fwd", "+"):
        return "forward"
    if d in ("backward", "back", "reverse", "rueckwaerts", "zurueck", "bwd", "-"):
        return "backward"
    if d in ("turn", "rotate", "spin", "in_place"):
        return "turn"
    return d or "forward"


# ---------------------------------------------------------------------------
# Serial
# ---------------------------------------------------------------------------

def find_lidar_ports(pattern: str = PORT_GLOB) -> list:
    ports = []
    for p in sorted(glob.glob(pattern)):
        base = os.path.basename(p)
        if "usbmodem" in base:
            continue  # Waveshare servo boards
        ports.append(p)
    return ports


def open_serial_230400(port: str) -> int:
    """Open port read-only, raw, 230400 8N1, non-blocking."""
    if termios is None:
        raise OSError("termios nicht verfuegbar")
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # iflag: no translations, no flow control
        attrs[1] = 0  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        if hasattr(termios, "CRTSCTS"):
            attrs[2] &= ~termios.CRTSCTS
        attrs[3] = 0  # lflag
        speed = getattr(termios, "B230400", None)
        if speed is None:
            raise OSError("B230400 nicht verfuegbar")
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        try:
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error:
            pass
    except Exception:
        os.close(fd)
        raise
    return fd


# ---------------------------------------------------------------------------
# Reader
# ---------------------------------------------------------------------------

class Ld19Reader:
    """Background reader with auto-reconnect. Thread-safe scan buffer."""

    def __init__(self, port: str = None, config_path: str = None, autostart: bool = True,
                 opener=None, port_finder=None):
        self.config_path = config_path or CONFIG_PATH
        self._config = load_config(self.config_path)
        self._config_mtime = self._mtime()
        self._explicit_port = port
        self._opener = opener or open_serial_230400
        self._port_finder = port_finder or find_lidar_ports
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._fd = None
        self._port = None
        self._serial_open = False
        self._parser = PacketStreamParser()
        self._points = []          # [(t_monotonic, [ang, dist, inten])]
        self._last_packet_t = None
        self._speed_dps = None
        self._last_error = None
        self._revolutions = 0
        if autostart:
            self.start()

    # -- lifecycle --
    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="et-lidar-reader", daemon=True)
            self._thread.start()

    def stop(self):
        self._stop.set()
        t = self._thread
        if t is not None:
            t.join(timeout=2.0)
        self._close_fd()

    def _mtime(self):
        try:
            return os.path.getmtime(self.config_path)
        except OSError:
            return None

    def _close_fd(self):
        fd = self._fd
        self._fd = None
        self._serial_open = False
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    # -- config --
    def get_config(self) -> dict:
        self._reload_config_if_changed()
        with self._lock:
            return json.loads(json.dumps(self._config))

    def _reload_config_if_changed(self):
        m = self._mtime()
        if m != self._config_mtime:
            cfg = load_config(self.config_path)
            with self._lock:
                self._config = cfg
                self._config_mtime = m
                self._points = []  # old points were transformed with old config

    def update_config(self, updates: dict, persist: bool = True) -> dict:
        with self._lock:
            cfg = sanitize_config(updates, base=self._config)
            self._config = cfg
            self._points = []
        if persist:
            save_config(cfg, self.config_path)
            self._config_mtime = self._mtime()
        return json.loads(json.dumps(cfg))

    # -- data input (also used by tests) --
    def feed_bytes(self, data: bytes, now: float = None) -> int:
        packets = self._parser.feed(data)
        for pkt in packets:
            self.ingest_packet(pkt, now=now)
        return len(packets)

    def ingest_packet(self, pkt: dict, now: float = None) -> None:
        now = time.monotonic() if now is None else now
        with self._lock:
            cfg = self._config
            pts = transform_points(pkt["points"], cfg)
            for p in pts:
                self._points.append((now, p))
            self._last_packet_t = now
            self._speed_dps = pkt.get("speed_dps")
            cutoff = now - SCAN_WINDOW_SEC
            if self._points and self._points[0][0] < cutoff:
                self._points = [x for x in self._points if x[0] >= cutoff]

    def _current_points_locked(self, now):
        cutoff = now - SCAN_WINDOW_SEC
        return [p for (t, p) in self._points if t >= cutoff]

    # -- thread --
    def _candidate_ports(self):
        if self._explicit_port:
            return [self._explicit_port] if os.path.exists(self._explicit_port) else []
        cfg_port = self._config.get("port")
        if cfg_port:
            return [cfg_port] if os.path.exists(cfg_port) else []
        return list(self._port_finder())

    def _run(self):
        while not self._stop.is_set():
            try:
                self._reload_config_if_changed()
                if self._fd is None:
                    opened = False
                    for port in self._candidate_ports():
                        try:
                            self._fd = self._opener(port)
                            self._port = port
                            self._serial_open = True
                            self._parser = PacketStreamParser()
                            self._last_error = None
                            opened = True
                            break
                        except OSError as exc:
                            self._last_error = "%s: %s" % (port, exc)
                    if not opened:
                        self._stop.wait(RECONNECT_SEC)
                        continue
                try:
                    ready, _, _ = select.select([self._fd], [], [], 0.2)
                except (OSError, ValueError) as exc:
                    self._last_error = "select: %s" % exc
                    self._close_fd()
                    continue
                if not ready:
                    # Detect unplug even when no data arrives.
                    if self._port and not os.path.exists(self._port):
                        self._close_fd()
                    continue
                try:
                    data = os.read(self._fd, 4096)
                except BlockingIOError:
                    continue
                except OSError as exc:
                    self._last_error = "read: %s" % exc
                    self._close_fd()
                    continue
                if not data:
                    # EOF: device unplugged
                    self._close_fd()
                    self._stop.wait(0.2)
                    continue
                self.feed_bytes(data)
            except Exception as exc:  # never let the daemon die
                self._last_error = repr(exc)
                self._close_fd()
                self._stop.wait(RECONNECT_SEC)
        self._close_fd()

    # -- output --
    def _state(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            age = None if self._last_packet_t is None else max(0.0, now - self._last_packet_t)
            fresh = age is not None and age <= STALE_CLEARANCE_SEC
            connected = bool(self._serial_open and fresh)
            points = self._current_points_locked(now) if fresh else []
            return connected, age, points

    def get_snapshot(self, include_points: bool = True) -> dict:
        self._reload_config_if_changed()
        now = time.monotonic()
        connected, age, points = self._state(now)
        with self._lock:
            cfg = json.loads(json.dumps(self._config))
            port = self._port if self._serial_open else None
            speed = self._speed_dps
            serial_open = self._serial_open
            err = self._last_error
            candidates = None
        if port is None:
            try:
                c = self._candidate_ports()
                candidates = c[0] if c else None
            except Exception:
                candidates = None
        clear = compute_clearances(points) if points else {"front": None, "left": None, "right": None, "back": None}
        min_obst = min((p[1] for p in points), default=None)
        rpm_hz = round(speed / 360.0, 2) if (connected and speed) else None
        snap = {
            "ok": True,
            "version": __version__,
            "connected": connected,
            "serial_open": bool(serial_open),
            "port": port or candidates,
            "rpm_hz": rpm_hz,
            "speed_dps": speed if connected else None,
            "point_count": len(points),
            "age_sec": round(age, 3) if age is not None else None,
            "clearances_m": clear,
            "min_obstacle_m": round(min_obst, 3) if min_obst is not None else None,
            "config": cfg,
            "collision_stop_enabled": bool(cfg.get("collision_stop_enabled", True)),
            "stop_distance_m": cfg.get("stop_distance_m", 0.30),
            "last_error": err,
            "message": None if connected else "Warte auf FHL-LD19 (/dev/cu.usbserial-*)",
        }
        if include_points:
            snap["points"] = [list(p) for p in points]
        return snap

    def check_travel_clearance(self, direction="forward", stop_distance_m: float = None,
                               max_age_sec: float = STALE_CLEARANCE_SEC) -> dict:
        """Is the travel cone free? Inactive (always clear) if LiDAR disconnected/stale."""
        self._reload_config_if_changed()
        now = time.monotonic()
        connected, age, points = self._state(now)
        with self._lock:
            cfg = dict(self._config)
        threshold = float(stop_distance_m if stop_distance_m is not None else cfg.get("stop_distance_m", 0.30))
        dirn = normalize_direction(direction)
        active = bool(connected and age is not None and age <= max_age_sec and cfg.get("collision_stop_enabled", True))
        result = {
            "clear": True,
            "min_dist_m": None,
            "active": active,
            "direction": dirn,
            "stop_distance_m": threshold,
            "age_sec": round(age, 3) if age is not None else None,
        }
        if not connected or age is None or age > max_age_sec:
            result["active"] = False
            return result
        if dirn == "turn":
            return result
        center = 0.0 if dirn == "forward" else 180.0
        md = cone_min_distance(points, center, float(cfg.get("travel_cone_deg", 40.0)))
        result["min_dist_m"] = round(md, 3) if md is not None else None
        if active and md is not None and md < threshold:
            result["clear"] = False
        return result


_SHARED = None
_SHARED_LOCK = threading.Lock()


def get_shared_reader() -> Ld19Reader:
    """Process-wide reader (lazy start)."""
    global _SHARED
    with _SHARED_LOCK:
        if _SHARED is None:
            _SHARED = Ld19Reader(autostart=True)
        return _SHARED


def lidar_status_summary() -> dict:
    """Compact status for et_status."""
    try:
        r = get_shared_reader()
        snap = r.get_snapshot(include_points=False)
        return {
            "connected": snap["connected"],
            "port": snap["port"],
            "rpm_hz": snap["rpm_hz"],
            "front_m": snap["clearances_m"].get("front"),
            "collision_stop_enabled": snap["collision_stop_enabled"],
            "stop_distance_m": snap["stop_distance_m"],
            "age_sec": snap["age_sec"],
        }
    except Exception as exc:
        return {"connected": False, "error": repr(exc)}


# ---------------------------------------------------------------------------
# Wheel collision-stop decision (used by et_bridge.py)
# ---------------------------------------------------------------------------

def decode_sign_magnitude(raw: int) -> int:
    raw = int(raw) & 0xFFFF
    mag = raw & 0x7FFF
    return -mag if (raw & 0x8000) else mag


def classify_wheel_motion(speed9: int, speed10: int) -> str:
    """Signed wheel speeds (negative = sign bit). Forward on E.T.: 9 negative, 10 positive."""
    s9, s10 = int(speed9), int(speed10)
    if s9 == 0 and s10 == 0:
        return "stop"
    fwd9 = -s9   # forward contribution of left wheel
    fwd10 = s10  # forward contribution of right wheel
    linear = (fwd9 + fwd10) / 2.0
    turn = (abs(fwd9) + abs(fwd10)) / 2.0
    if abs(linear) < 0.25 * max(turn, 1.0):
        return "turn"
    return "forward" if linear > 0 else "backward"


# Temporary permission published only by continuous navigation during final home docking.
_HOME_DOCK_OVERRIDE = None
HOME_DOCK_OVERRIDE_TTL_S = 2.0


def set_home_dock_clearance(direction=None) -> None:
    """Allow the bridge-level guards to use 0.15 m for one docking direction; None clears."""
    global _HOME_DOCK_OVERRIDE
    if direction in ("forward", "backward"):
        _HOME_DOCK_OVERRIDE = (direction, time.monotonic() + HOME_DOCK_OVERRIDE_TTL_S)
    else:
        _HOME_DOCK_OVERRIDE = None


def collision_stop_decision(speed9: int, speed10: int, reader: Ld19Reader = None,
                            max_age_sec: float = 1.0) -> dict:
    """Decide whether a wheel command must be blocked. Never raises."""
    decision = {"collision_stopped": False, "motion": classify_wheel_motion(speed9, speed10),
                "obstacle_m": None, "active": False}
    try:
        if decision["motion"] in ("stop", "turn"):
            return decision
        r = reader or get_shared_reader()
        dock = _HOME_DOCK_OVERRIDE
        if (
            dock is not None
            and time.monotonic() <= dock[1]
            and decision["motion"] == dock[0]
            and max(abs(int(speed9)), abs(int(speed10))) <= 800
        ):
            chk = r.check_travel_clearance(decision["motion"], stop_distance_m=0.15, max_age_sec=max_age_sec)
            decision["home_docking"] = True
        else:
            chk = r.check_travel_clearance(decision["motion"], max_age_sec=max_age_sec)
        decision["active"] = bool(chk.get("active"))
        decision["obstacle_m"] = chk.get("min_dist_m")
        decision["stop_distance_m"] = chk.get("stop_distance_m")
        if chk.get("active") and not chk.get("clear"):
            decision["collision_stopped"] = True
    except Exception as exc:
        decision["error"] = repr(exc)
    return decision


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="E.T. LD19 LiDAR reader (read-only)")
    ap.add_argument("--check", action="store_true", help="Detect LiDAR, read briefly, print snapshot JSON")
    ap.add_argument("--seconds", type=float, default=2.0, help="Seconds to read during --check")
    ap.add_argument("--port", default=None, help="Explicit serial port")
    ap.add_argument("--print-config", action="store_true", help="Print effective config")
    ap.add_argument("--selftest", action="store_true", help="Parse a synthetic packet and exit")
    args = ap.parse_args(argv)

    if args.print_config:
        print(json.dumps(load_config(), indent=2, ensure_ascii=False))
        return 0
    if args.selftest:
        pkt = build_packet(355.0, 5.0, [1000] * 12)
        parsed = parse_packet(pkt)
        ok = parsed is not None and abs(parsed["points"][0][0] - 355.0) < 1e-6
        print(json.dumps({"ok": ok, "packet_hex": pkt.hex(), "parsed_angles": [round(p[0], 2) for p in parsed["points"]] if parsed else None}))
        return 0 if ok else 1

    reader = Ld19Reader(port=args.port, autostart=True)
    try:
        deadline = time.monotonic() + max(0.2, args.seconds)
        while time.monotonic() < deadline:
            time.sleep(0.1)
        snap = reader.get_snapshot()
        snap["ports_found"] = find_lidar_ports()
        snap["points"] = snap["points"][:720]
        print(json.dumps(snap, indent=2, ensure_ascii=False))
    finally:
        reader.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
