#!/usr/bin/env python3
"""
E.T. (WowRobo XLeRobot 0.4.0) - Meta Quest 3S WebXR Teleoperation Server.

Zero-install: pure Python 3 stdlib (no pip). HTTPS page + WSS (/ws) share ONE TLS port
(default 8443), so the Meta Quest Browser only has to accept ONE self-signed certificate.
The self-signed certificate is created with the built-in /usr/bin/openssl (SAN: LAN IP + localhost).

Safety:
  * Default start is TESTMODUS (dry run): controller data is streamed and displayed, NO servo is touched.
  * --live starts directly in LIVE through the same voltage and safety checks as the LIVE button.
  * Serial ports are only opened for a short read-only voltage probe (released immediately) or
    while LIVE is active -> no conflict with et_bridge.py while idle.
  * LIVE only on explicit request (--live / button / hold A or X 1 s) and only if both boards report >= 9.0 V.
  * Dead-man switch: an arm follows its controller only while that controller's GRIP (squeeze) is held.
    Relative tracking anchored at the moment GRIP is pressed -> no jump.
  * Trigger = gripper (soft torque limit reg 48 = 380 while gripping, 1000 when released).
  * Left stick = drive/turn, right stick = head pan/tilt.
  * NOT-AUS (button, B or Y): wheels 0, torque off on all servos, back to TESTMODUS.
  * Watchdog: no packet for 0.5 s, WebSocket disconnect or VR session end -> wheels 0, torque off.
  * Positions clamped to [200, 3900], per-tick rate limit, gentle speed/acceleration.

Usage:
  python3 et_quest_teleop.py                 # hardware, port 8443
  python3 et_quest_teleop.py --live          # start directly in LIVE mode
  python3 et_quest_teleop.py --sim           # simulated servos (testing without robot)
  python3 et_quest_teleop.py --port 8443
"""

import argparse
import html
import base64
import errno
import fcntl
import glob
import hashlib
import json
import math
import os
import select
import signal
import socket
import ssl
import struct
import subprocess
import sys
import termios
import threading
import time
from urllib.parse import urlsplit

VERSION = "et_quest_teleop v5 (26.12.2026)"

LEFT_PORT = "/dev/cu.usbmodem5B790144191"   # Left arm IDs 1..6, Head pan=7 tilt=8
RIGHT_PORT = "/dev/cu.usbmodem5C940864321"  # Right arm IDs 1..6, Wheels IDs 9..10

IOSSIOSPEED_CANDIDATES = ((0x80045402, "I"), (0x80085402, "Q"))
IOSSDATALAT = 0x80045400      # macOS _IOW('T', 0, int): USB serial latency timer in microseconds
BAUD_RATE = 1_000_000

POS_MIN, POS_MAX = 200, 3900
MIN_VOLTAGE = 9.0
POWER_HINT = "Bitte den Power-Knopf der Anker SOLIX C300 ca. 3 Sekunden halten und die USB-Kabel pruefen."

REG_MODE = 33
REG_TORQUE_ENABLE = 40
REG_ACCELERATION = 41
REG_GOAL_POSITION = 42
REG_TORQUE_LIMIT = 48
REG_GOAL_SPEED = 46
REG_PRESENT_POSITION = 56
REG_PRESENT_VOLTAGE = 62
REG_PRESENT_CURRENT = 69      # 2 bytes LE, magnitude = raw & 0x7FFF, 1 unit = 6.5 mA

GENTLE_ACC = 15               # startup / prepare acceleration stays gentle
# v5: brisk but smooth teleop defaults (Normal preset). 1800 steps/s ~= 158 deg/s.
ARM_GOAL_SPEED = 1800
ARM_ACC = 60
HEAD_GOAL_SPEED = 500
SPEED_PRESETS = {
    # name: (label, arm goal speed steps/s, arm acceleration, step limit ticks/s)
    "sanft": ("Sanft", 700, 30, 1200.0),
    "normal": ("Normal (v5)", 1800, 60, 2400.0),
    "schnell": ("Schnell", 2600, 80, 3000.0),
}
DEFAULT_SPEED_PRESET = "normal"
SYNC_START_REG = 41           # Acc(41) + GoalPos(42..43) + GoalTime(44..45) + GoalSpeed(46..47)
SYNC_DATA_LEN = 7
READ_TIMEOUT_FAST = 0.008     # v5: short timeout for gripper current/position sensing
READ_AFTER_WRITE_GUARD_S = 0.0004
GRIP_SOFT = 380
GRIP_FULL = 1000

# Teleop tuning & SO-101 6-DOF analytical IK (verified Vector-Wangel/XLeRobot geometry)
SO101_L1 = 0.1159             # upper arm length [m]
SO101_L2 = 0.1350             # lower arm / forearm length [m]
SO101_THETA1_OFFSET = math.atan2(0.028, 0.11257)
SO101_THETA2_OFFSET = math.atan2(0.0052, 0.1349) + SO101_THETA1_OFFSET
TICKS_PER_RAD = 4096.0 / (2.0 * math.pi)
SO101_HOME_POS2 = 840         # v4.4: David's verified symmetric folded start pose (25.12.2026)
SO101_HOME_POS3 = 3052
SO101_THETA1_HOME = math.radians(135.0)
SO101_THETA2_HOME = math.radians(140.0)

# v4.4 calibrated poses
ARM_START_POSE = {1: 2049, 2: 840, 3: 3052, 4: 2175, 5: 1022, 6: 2051}    # symmetric folded start
ARM_READY_POSE = {1: 2048, 2: 1450, 3: 2450, 4: 2048, 5: 2048, 6: 2720}   # forward-ready, grippers open
PRESET_SPEED = 350
PRESET_ACC = 15
PRESET_MAX_STEP = 10          # ticks per 50 Hz control tick (~500 ticks/s)
PRESET_TICKS_PER_SEC = 500.0   # v5: dt-scaled, parking/ready stay gentle
TELEMETRY_PATH = "/tmp/et_quest_telemetry.jsonl"
TELEMETRY_INTERVAL = 0.10
TELEMETRY_MAX_BYTES = 5 * 1024 * 1024
SO101_D_MAX = 0.96 * (SO101_L1 + SO101_L2)
SO101_D_MIN = max(abs(SO101_L1 - SO101_L2) + 0.015, 0.035)
SO101_R_MIN = 0.015

# Per-side servo sign table (verified live by David in v2):
#   LEFT  in v2: ID1 (+dx) CORRECT, ID2 (-dy -> up) CORRECT
#   RIGHT in v2: ID1 (-dx) INVERTED -> flip to +1.0; ID2 (-dy) INVERTED -> flip to +1.0
ARM_SIGNS = {
    "left":  {"yaw": 1.0, "j2": -1.0, "j3": 1.0, "j4_comp": -1.0, "j4_pitch": 1.0, "j5_roll": 1.0},
    # v4.3: both SO-101 arms are physically identical (et_bridge.py: joints 2, 3, 5 same sign) -> identical signs.
    "right": {"yaw": 1.0, "j2": -1.0, "j3": 1.0, "j4_comp": -1.0, "j4_pitch": 1.0, "j5_roll": 1.0},
}
# v4.2: David verified live that LEFT forward/back reach is correct, RIGHT reach was inverted.
# Flip ONLY the right arm's radial forward/back component (up/down and left/right untouched).
ARM_REACH_SIGN = {"left": 1.0, "right": 1.0}   # v4.3: identical on both arms

IK_GAIN = 0.85                # meters of end-effector motion per meter of hand motion
YAW_TICKS_PER_M = 2000.0      # hand X displacement -> base yaw (ID 1) ticks
TICKS_PER_M = 2200.0          # legacy reference
MAX_DELTA = 1200              # max ticks any joint may deviate from its anchor while gripped
MAX_STEP_PER_TICK = 24        # legacy v4.4 value (kept for reference)
MAX_TICKS_PER_SEC = 2400.0    # v5: dt-scaled step limit (~211 deg/s), Normal preset
WRIST_GAIN = 650.0            # ticks per radian of wrist rotation
GRIP_THRESHOLD = 0.6
TRIGGER_THRESHOLD = 0.12
GRIPPER_CLOSE_TRAVEL = 600    # legacy (v4/v4.1)
# v4.2: on SO-101 higher ID6 ticks = OPEN (et_breakfast_show GRIP_OPEN_DELTA = +500), HOME 2053 = CLOSED.
GRIP_OPEN_POS = 2720          # trigger 0 -> wide open
GRIP_CLOSED_POS = 2000        # trigger 1 -> closed
GRIPPER_TRIGGER_ON = 0.08
GRIPPER_SPEED = 500
GRIPPER_ACC = 20
# v4.3: analog trigger force ramp + motor-current hold-at-contact
GRIP_SOFT_MIN = 320           # torque limit at trigger just above GRIPPER_TRIGGER_ON
GRIP_SOFT_MAX = 380           # torque limit at trigger 0.70
GRIP_FIRM_TRIG = 0.70
GRIP_FIRM_MAX = 680           # torque limit at trigger 1.00
GRIP_LIMIT_WRITE_DELTA = 20   # only rewrite REG_TORQUE_LIMIT when it changed by >= 20
GRIP_CONTACT_MA = 140.0       # enter contact (~22 raw units)
GRIP_RELEASE_MA = 90.0        # exit contact (hysteresis)
GRIP_HOLD_MAX_TRIG = 0.72     # hold-at-contact only in soft mode; above this firmer grip allowed
GRIP_HOLD_PAST_TICKS = 55     # max closing overshoot past the contact position
GRIP_SENSE_EVERY = 8          # v5: every 8th tick at ~100 Hz (~12.5 Hz, same as v4.4)
CURRENT_UNIT_MA = 6.5
GRIPPER_MAX_STEP = 18         # legacy per 20 ms tick
GRIPPER_TICKS_PER_SEC = 900.0  # v5: dt-scaled (same speed as v4.4)
HEAD_TRACK_GAIN = 650.0       # ticks per radian of user head yaw/pitch
HEAD_PAN_MIN, HEAD_PAN_MAX = 1200, 2900
HEAD_TILT_MIN, HEAD_TILT_MAX = 1550, 2250   # v4.2: no upper stop, no 90 deg drop onto the phone
# v4.2: verified room-facing neutral pose (24.12.: ID8 ~1850 looks straight ahead; ~2050+ tilts down).
# Torque-off in TESTMODUS lets gravity droop the head to ~2400-2500, so never anchor to that reading.
HEAD_NEUTRAL = {7: 2048, 8: 1850}
HEAD_ACC = 20
HEAD_MAX_STEP = 16            # legacy per 20 ms tick
HEAD_TICKS_PER_SEC = 800.0     # v5: dt-scaled (same speed as v4.4)
STICK_DEADZONE = 0.15
WHEEL_MAX = 750
HEAD_RATE = 450.0             # ticks/s at full stick deflection

WATCHDOG_S = 0.5
WHEEL_WATCHDOG_S = 0.4
CONTROL_HZ = 100.0            # v5: fallback ceiling; a new Quest packet wakes the loop immediately
MIN_CONTROL_PERIOD = 0.004    # min spacing between control ticks (never saturate the 1 Mbaud bus)

CERT_PATH = "/tmp/et_quest_cert.pem"
KEY_PATH = "/tmp/et_quest_key.pem"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

SIM = False


def log(msg):
    print("[ET-Quest %s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


def clamp_pos(v):
    return max(POS_MIN, min(POS_MAX, int(round(v))))


def sign_magnitude(v):
    v = max(-3000, min(3000, int(round(v))))
    return (abs(v) | 0x8000) if v < 0 else v


def dz(v, dead=STICK_DEADZONE):
    if v is None:
        return 0.0
    v = max(-1.0, min(1.0, float(v)))
    if abs(v) < dead:
        return 0.0
    return math.copysign((abs(v) - dead) / (1.0 - dead), v)


# ----------------------------------------------------------------------------- serial bus
class PortError(Exception):
    pass


class FeetechBus:
    """Zero-install macOS termios/fcntl serial driver for Feetech STS3215 (same protocol as et_bridge.py)."""

    def __init__(self, port, name):
        self.port = port
        self.name = name
        self.fd = None
        self.sim_regs = {}
        self.io_lock = threading.RLock()   # v5: serialises access to this bus (state lock is separate)
        self.last_write_t = 0.0
        self.low_latency = None

    @property
    def is_open(self):
        return self.fd is not None or (SIM and getattr(self, "_sim_open", False))

    def open(self):
        if self.is_open:
            return
        if SIM:
            self._sim_open = True
            return
        if not os.path.exists(self.port):
            raise PortError("%s: Port %s nicht gefunden (USB-Kabel / Board pruefen)." % (self.name, self.port))
        try:
            fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            raise PortError("%s: Port %s konnte nicht geoeffnet werden: %s" % (self.name, self.port, e))
        try:
            try:
                fcntl.ioctl(fd, termios.TIOCEXCL)
            except (OSError, AttributeError):
                pass
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 1
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            errors = []
            for req, fmt in IOSSIOSPEED_CANDIDATES:
                try:
                    fcntl.ioctl(fd, req, struct.pack(fmt, BAUD_RATE))
                    break
                except (OSError, ValueError) as e:
                    errors.append("%s/%s: %s" % (hex(req), fmt, e))
            else:
                raise PortError("%s: 1.000.000 Baud konnte nicht gesetzt werden (%s)" % (self.name, "; ".join(errors)))
            termios.tcflush(fd, termios.TCIOFLUSH)
            # v5: ask macOS for a 1 us USB-serial latency timer (optional, ignored if unsupported)
            try:
                fcntl.ioctl(fd, IOSSDATALAT, struct.pack("I", 1))
                self.low_latency = True
            except Exception:
                self.low_latency = False
        except Exception:
            os.close(fd)
            raise
        self.fd = fd

    def close(self):
        if SIM:
            self._sim_open = False
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def _packet(self, sid, ins, params):
        body = bytes([sid, len(params) + 2, ins]) + params
        return b"\xFF\xFF" + body + bytes([(~sum(body)) & 0xFF])

    def write_bytes(self, sid, reg, data):
        reg = int(reg)
        if reg in (5, 16):
            # Safety: never touch STS3215 servo ID (5) or max torque limit (16).
            log("BLOCKED write to protected register %d (servo %s)" % (reg, sid))
            return
        with self.io_lock:
            self._write_bytes_locked(sid, reg, data)

    def _write_bytes_locked(self, sid, reg, data):
        # v5: fire-and-forget WRITE, no fixed sleep afterwards.
        if SIM:
            self.sim_regs[(sid, reg)] = bytes(data)
            if reg == REG_GOAL_POSITION and len(data) >= 2:
                self.sim_regs[(sid, REG_PRESENT_POSITION)] = data[:2]
            return
        if self.fd is None:
            return
        try:
            os.write(self.fd, self._packet(sid, 0x03, bytes([reg]) + bytes(data)))
        except OSError:
            return
        self.last_write_t = time.perf_counter()

    def build_sync_write(self, entries):
        """Build a Feetech SYNC_WRITE (0x83) packet for registers 41..47.
        entries: iterable of (sid, pos, acc, speed). Returns packet bytes."""
        params = bytearray([SYNC_START_REG, SYNC_DATA_LEN])
        for sid, pos, acc, speed in entries:
            acc = max(0, min(254, int(round(acc))))
            speed = max(0, min(65535, int(round(speed))))
            params.append(int(sid) & 0xFF)
            params.append(acc)
            params += struct.pack("<HHH", clamp_pos(pos), 0, speed)
        return self._packet(0xFE, 0x83, bytes(params))

    def sync_write_positions(self, entries):
        """Write goal position (+acc, time=0, speed) for several servos in ONE packet."""
        entries = list(entries)
        if not entries:
            return
        pkt = self.build_sync_write(entries)
        with self.io_lock:
            if SIM:
                for sid, pos, acc, speed in entries:
                    data = struct.pack("<HHH", clamp_pos(pos), 0, int(speed))
                    self.sim_regs[(int(sid), REG_ACCELERATION)] = bytes([int(acc) & 0xFF])
                    self.sim_regs[(int(sid), REG_GOAL_POSITION)] = data
                    self.sim_regs[(int(sid), REG_PRESENT_POSITION)] = data[:2]
                self.sync_packets = getattr(self, "sync_packets", [])
                self.sync_packets.append(pkt)
                return
            if self.fd is None:
                return
            try:
                os.write(self.fd, pkt)
            except OSError:
                return
            self.last_write_t = time.perf_counter()

    def read_bytes(self, sid, reg, n, timeout=0.06):
        with self.io_lock:
            return self._read_bytes_locked(sid, reg, n, timeout)

    def _read_bytes_locked(self, sid, reg, n, timeout=0.06):
        if SIM:
            if reg == REG_PRESENT_VOLTAGE:
                return bytes([120])
            if reg == REG_PRESENT_POSITION:
                return self.sim_regs.get((sid, REG_PRESENT_POSITION), struct.pack("<H", 2048))
            return None
        if self.fd is None:
            return None
        try:
            # v5: tiny read-after-write guard so the previous TX frame has left the bus
            gap = time.perf_counter() - self.last_write_t
            if 0.0 <= gap < READ_AFTER_WRITE_GUARD_S:
                time.sleep(READ_AFTER_WRITE_GUARD_S - gap)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            os.write(self.fd, self._packet(sid, 0x02, bytes([reg, n])))
        except OSError:
            return None
        buf = b""
        deadline = time.time() + timeout
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], max(0.0, deadline - time.time()))
            if r:
                try:
                    buf += os.read(self.fd, 64)
                except (BlockingIOError, OSError):
                    pass
            i = 0
            while True:
                i = buf.find(b"\xFF\xFF", i)
                if i < 0 or len(buf) - i < 4:
                    break
                pid, ln = buf[i + 2], buf[i + 3]
                total = ln + 4
                if pid == sid and ln == n + 2:
                    if len(buf) - i < total:
                        break
                    pkt = buf[i:i + total]
                    if ((~sum(pkt[2:-1])) & 0xFF) == pkt[-1]:
                        return pkt[5:5 + n]
                i += 2
        return None

    def read_voltage(self, sid):
        for _ in range(2):
            d = self.read_bytes(sid, REG_PRESENT_VOLTAGE, 1)
            if d:
                return d[0] / 10.0
        return None

    def read_position(self, sid, timeout=0.06):
        for _ in range(2):
            d = self.read_bytes(sid, REG_PRESENT_POSITION, 2, timeout)
            if d and len(d) == 2:
                v = struct.unpack("<H", d)[0]
                return v & 0x0FFF
        return None

    def read_current_ma(self, sid):
        if SIM:
            d = self.sim_regs.get((sid, REG_PRESENT_CURRENT))
            if not d or len(d) != 2:
                return 0.0
            return (struct.unpack("<H", d)[0] & 0x7FFF) * CURRENT_UNIT_MA
        for _ in range(2):
            d = self.read_bytes(sid, REG_PRESENT_CURRENT, 2, READ_TIMEOUT_FAST)
            if d and len(d) == 2:
                return (struct.unpack("<H", d)[0] & 0x7FFF) * CURRENT_UNIT_MA
        return None

    def set_torque(self, sid, on):
        self.write_bytes(sid, REG_TORQUE_ENABLE, bytes([1 if on else 0]))

    def write_u16(self, sid, reg, v):
        self.write_bytes(sid, reg, struct.pack("<H", v & 0xFFFF))

    def move_to(self, sid, pos, speed):
        self.write_bytes(sid, REG_GOAL_POSITION, struct.pack("<HHH", clamp_pos(pos), 0, int(speed)))

    def prepare_position_servo(self, sid, speed):
        """Goal = current position (no jump), position mode, gentle acceleration, torque on."""
        cur = self.read_position(sid)
        self.write_bytes(sid, REG_MODE, bytes([0]))
        if cur is not None:
            self.write_bytes(sid, REG_GOAL_POSITION, struct.pack("<HHH", clamp_pos(cur), 0, 300))
        self.write_bytes(sid, REG_ACCELERATION, bytes([GENTLE_ACC]))
        self.set_torque(sid, True)
        return cur


# ----------------------------------------------------------------------------- quaternion helpers
def q_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_norm(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return tuple(c / n for c in q)


def q_rotate(q, v):
    x, y, z, w = q
    qv = (v[0], v[1], v[2], 0.0)
    r = q_mul(q_mul(q, qv), q_conj(q))
    return (r[0], r[1], r[2])


def twist_angle(q, axis):
    """Signed rotation angle (rad) of quaternion q around unit axis."""
    p = q[0] * axis[0] + q[1] * axis[1] + q[2] * axis[2]
    ang = 2.0 * math.atan2(p, q[3])
    if ang > math.pi:
        ang -= 2 * math.pi
    elif ang < -math.pi:
        ang += 2 * math.pi
    return ang


# ----------------------------------------------------------------------------- SO-101 2-link analytical IK
class SO101Kinematics:
    """Pure-math 2-link planar IK/FK for the SO-101 arm (elbow-up, verified XLeRobot lengths).

    Coordinates in the arm's vertical plane:
      r >= 0 : horizontal forward reach from shoulder axis [m]
      z      : vertical height relative to shoulder axis [m]
    Joint angles:
      theta1 : upper arm elevation angle from +r horizontal (CCW = upward) [rad]
      theta2 : exterior elbow bend angle in [0, pi] (0 = straight/extended, pi = folded) [rad]
    """

    def __init__(self, l1=SO101_L1, l2=SO101_L2):
        self.l1 = l1
        self.l2 = l2
        self.d_max = 0.96 * (l1 + l2)
        self.d_min = max(abs(l1 - l2) + 0.015, 0.035)
        self.r_min = SO101_R_MIN

    def clamp_workspace(self, r, z):
        r = max(self.r_min, float(r))
        z = float(z)
        d = math.hypot(r, z)
        if d > self.d_max:
            s = self.d_max / d
            r *= s
            z *= s
        elif d < self.d_min:
            if d < 1e-9:
                r, z = self.d_min, 0.0
            else:
                s = self.d_min / d
                r *= s
                z *= s
                if r < self.r_min:
                    r = self.r_min
                    z_lim = math.sqrt(max(0.0, self.d_min * self.d_min - r * r))
                    z = math.copysign(z_lim, z) if z != 0.0 else z_lim
        return r, z

    def forward_kinematics(self, theta1, theta2):
        r = self.l1 * math.cos(theta1) + self.l2 * math.cos(theta1 - theta2)
        z = self.l1 * math.sin(theta1) + self.l2 * math.sin(theta1 - theta2)
        return r, z

    def inverse_kinematics(self, r, z):
        r, z = self.clamp_workspace(r, z)
        d2 = r * r + z * z
        cos_t2 = (d2 - self.l1 * self.l1 - self.l2 * self.l2) / (2.0 * self.l1 * self.l2)
        cos_t2 = max(-1.0, min(1.0, cos_t2))
        theta2 = math.acos(cos_t2)
        beta = math.atan2(z, r)
        gamma = math.atan2(self.l2 * math.sin(theta2), self.l1 + self.l2 * math.cos(theta2))
        theta1 = beta + gamma
        return theta1, theta2


SO101_IK = SO101Kinematics()


# ----------------------------------------------------------------------------- teleop state
class ArmState:
    def __init__(self, side):
        self.side = side
        self.engaged = False
        self.anchor_p = None
        self.anchor_q = None
        self.anchor_servo = {}
        self.anchor_theta = None   # (theta1_0, theta2_0) at Grip engage
        self.anchor_rz = None      # (r0, z0) end-effector at Grip engage
        self.cmd = {}              # last commanded position per joint
        self.grip_prev = False
        self.gripper_open_pos = None
        self.gripper_anchor = None
        self.gripper_soft = False
        self.gripper_enabled = False
        self.grip_cmd = None
        self.trigger_prev = 0.0
        # v4.4 cylindrical IK frame
        self.anchor_fwd_xz = (0.0, 0.0, -1.0)
        self.anchor_right_xz = (1.0, 0.0, 0.0)
        self.anchor_yaw = 0.0
        self.anchor_xy = (0.0, 0.0)
        self.last_ik = None
        self.preset_prepared = False
        self.preset_grip_hold = False   # keep pose gripper position until the trigger is used
        # v4.3 current feedback / contact state
        self.grip_ma = 0.0
        self.grip_contact = False
        self.grip_present_pos = None
        self.grip_contact_pos = None   # position latched when contact starts
        self.grip_sense_tick = 0
        self.grip_limit_written = None
        self.grip_trig = 0.0


class Teleop:
    def __init__(self):
        self.lock = threading.RLock()
        self.left = FeetechBus(LEFT_PORT, "Linkes Board")
        self.right = FeetechBus(RIGHT_PORT, "Rechtes Board")
        self.mode = "test"            # "test" | "live"
        self.live_hw = False          # serial open + torque possibly enabled
        self.awaiting_first_input = False  # LIVE: no motion until the first XR/control packet
        self.xr_watchdog = False
        self.arms = {"left": ArmState("left"), "right": ArmState("right")}
        self.head = {7: None, 8: None}
        self.head_enabled = False
        self.head_user_anchor = None     # (yaw, pitch) of the user's head when LIVE tracking starts
        self.head_robot_anchor = None    # (p7, p8) of E.T. at that moment
        self.head_trim = [0.0, 0.0]      # manual offset from the right stick
        self.wheels = (0, 0)
        self.wheels_active = False
        self.last_packet = 0.0
        self.last_input = None
        self.owner = None             # websocket connection that controls
        self.owner_since = 0.0
        # diagnostics (27.12.): XR frames / clients / ignored packets
        self.xr_frames = 0
        self.last_xr_time = 0.0
        self.ignored_msgs = 0
        self.takeovers = 0
        self.last_xr_start = 0.0
        self._diag_last = {}
        self._grip_logged = {"left": False, "right": False}
        self.volts = {"left": None, "right": None}
        self.ports = {"left": False, "right": False}
        self.volt_time = 0.0
        self.message = "TESTMODUS: Es wird kein Servo bewegt."
        self.events = []
        self.estop_latched = False
        self.last_tick = time.time()
        self.probe_lock = threading.Lock()
        self.preset = None            # "ready" | "park" while a pose move is slewing
        self.preset_head = False
        self.last_telemetry = 0.0
        # v5 low-latency state
        self.wake_cv = threading.Condition()
        self.input_seq = 0
        self.seen_seq = 0
        self.last_rx_mono = None
        self.hw_epoch = 0             # incremented whenever motion must stop
        self.speed_preset = DEFAULT_SPEED_PRESET
        self.arm_speed = SPEED_PRESETS[DEFAULT_SPEED_PRESET][1]
        self.arm_acc = SPEED_PRESETS[DEFAULT_SPEED_PRESET][2]
        self.arm_step_rate = SPEED_PRESETS[DEFAULT_SPEED_PRESET][3]
        self.dt_ctrl = 1.0 / CONTROL_HZ
        self._last_loop = 0.0
        self._tick_times = []
        self.latency = {"rx_to_serial_ms": None, "serial_write_ms": None, "control_hz": 0.0}
        self._lat_rx = []
        self._lat_wr = []
        self.workers = {}
        for side in ("left", "right"):
            w = _BusWorker("bus-" + side)
            self.workers[side] = w

    # ---- helpers
    def bus(self, side):
        return self.left if side == "left" else self.right

    def note(self, msg):
        self.message = msg
        log(msg)

    def ports_present(self):
        if SIM:
            return {"left": True, "right": True}
        return {"left": os.path.exists(LEFT_PORT), "right": os.path.exists(RIGHT_PORT)}

    def probe_voltage(self):
        """Read-only: open ports briefly, read reg 62, close. Never writes."""
        if self.live_hw:
            # v5: voltage reads are serial I/O -> do not hold the state lock
            self._read_volts_live()
            return
        if not self.probe_lock.acquire(False):
            return
        try:
            present = self.ports_present()
            res = {}
            for side in ("left", "right"):
                if not present[side]:
                    res[side] = None
                    continue
                bus = self.bus(side)
                try:
                    bus.open()
                except PortError:
                    res[side] = None
                    continue
                try:
                    v = None
                    for sid in (tuple(range(1, 9)) if side == "left" else (1, 9, 10, 2, 3, 4, 5, 6)):
                        v = bus.read_voltage(sid)
                        if v is not None:
                            break
                    res[side] = v
                finally:
                    with self.lock:
                        if not self.live_hw:
                            with bus.io_lock:
                                bus.close()
            with self.lock:
                if not self.live_hw:
                    self.volts = res
                    self.ports = present
                    self.volt_time = time.time()
        finally:
            self.probe_lock.release()

    def _read_volts_live(self):
        res = {}
        for side in ("left", "right"):
            bus = self.bus(side)
            v = None
            for sid in (tuple(range(1, 9)) if side == "left" else (1, 9, 10, 2, 3, 4, 5, 6)):
                v = bus.read_voltage(sid)
                if v is not None:
                    break
            res[side] = v
        self.volts = res
        self.volt_time = time.time()

    # ---- safe stop
    def safe_stop_hw(self):
        """Wheels 0 + torque off on all servos, restore gripper torque limit, close ports.
        v5: caller must NOT hold self.lock; both bus io_locks are held so no motion
        write can slip in between/after the stop writes."""
        try:
            with self.left.io_lock:
                with self.right.io_lock:
                    self._safe_stop_hw_locked()
        finally:
            with self.lock:
                self._safe_stop_reset_state()

    def _safe_stop_hw_locked(self):
        try:
            if self.right.is_open:
                for _ in range(2):
                    for wid in (9, 10):
                        self.right.write_u16(wid, REG_GOAL_SPEED, 0)
                for wid in (9, 10):
                    self.right.set_torque(wid, False)
                for sid in range(1, 7):
                    self.right.set_torque(sid, False)
                self.right.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
            if self.left.is_open:
                for sid in range(1, 9):
                    self.left.set_torque(sid, False)
                self.left.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
        finally:
            self.left.close()
            self.right.close()

    def _safe_stop_reset_state(self):
            self.live_hw = False
            self.wheels = (0, 0)
            self.wheels_active = False
            self.preset = None
            self.preset_head = False
            self.head_enabled = False
            self.head_user_anchor = None
            self.head_robot_anchor = None
            self.head_trim = [0.0, 0.0]
            for a in self.arms.values():
                a.engaged = False
                a.anchor_theta = None
                a.anchor_rz = None
                a.gripper_enabled = False
                a.gripper_open_pos = None
                a.gripper_anchor = None
                a.gripper_soft = False
                a.grip_cmd = None
                a.grip_prev = False

    def stop_to_test(self, reason):
        with self.lock:
            was_live = self.mode == "live" or self.live_hw
            do_hw = self.live_hw
            self.hw_epoch += 1
            self.mode = "test"
            self.awaiting_first_input = False
        if do_hw:
            self.safe_stop_hw()
        if was_live:
            with self.lock:
                self.note("STOPP (%s): Raeder = 0, Drehmoment aus. Zurueck im TESTMODUS." % reason)

    def estop(self, reason="NOT-AUS"):
        with self.lock:
            do_hw = self.live_hw
            self.hw_epoch += 1
            self.mode = "test"
            self.awaiting_first_input = False
        if do_hw:
            self.safe_stop_hw()
        with self.lock:
            self.note("NOT-AUS (%s): Raeder = 0, Drehmoment auf allen Servos aus." % reason)

    def motion_allowed(self, epoch):
        return self.hw_epoch == epoch and self.live_hw and self.mode == "live"

    def set_speed_preset(self, name):
        key = str(name or "").strip().lower()
        alias = {"sanft": "sanft", "soft": "soft", "gentle": "sanft", "normal": "normal", "v5": "normal",
                 "schnell": "schnell", "fast": "schnell"}
        key = alias.get(key)
        if key == "soft":
            key = "sanft"
        if key not in SPEED_PRESETS:
            return False
        label, speed, acc, rate = SPEED_PRESETS[key]
        with self.lock:
            changed = key != self.speed_preset
            self.speed_preset = key
            self.arm_speed = speed
            self.arm_acc = acc
            self.arm_step_rate = rate
            if changed:
                self.note("Tempo: %s (Arm-Servo %d Schritte/s, Beschleunigung %d)." % (label, speed, acc))
        return True

    # ---- live activation
    def go_live(self):
        # v4.4: hold probe_lock while opening ports so the 3 s voltage probe cannot collide
        # on TIOCEXCL right after NOT-AUS. Taken BEFORE self.lock (probe takes probe_lock -> self.lock).
        got = self.probe_lock.acquire(timeout=1.5)
        try:
            return self._go_live_locked()
        finally:
            if got:
                self.probe_lock.release()

    def _go_live_locked(self):
        # v5: serial I/O happens without holding self.lock (bus io_locks serialise the ports).
        with self.lock:
            if self.mode == "live":
                return True
            epoch0 = self.hw_epoch
        present = self.ports_present()
        if not (present["left"] and present["right"]):
            missing = [n for s, n in (("left", "links"), ("right", "rechts")) if not present[s]]
            with self.lock:
                self.note("LIVE nicht moeglich: USB-Board %s nicht gefunden. %s" % ("/".join(missing), POWER_HINT))
            return False
        try:
            with self.left.io_lock:
                self.left.open()
            with self.right.io_lock:
                self.right.open()
        except PortError as e:
            with self.left.io_lock:
                self.left.close()
            with self.right.io_lock:
                self.right.close()
            with self.lock:
                self.note("LIVE nicht moeglich: %s" % e)
            return False
        with self.lock:
            self.live_hw = True
        # Voltage check (reg 62) BEFORE anything can move.
        self._read_volts_live()
        bad = []
        for side, name in (("left", "Links"), ("right", "Rechts")):
            v = self.volts.get(side)
            if v is None:
                bad.append("%s: kein Servo antwortet" % name)
            elif v < MIN_VOLTAGE:
                bad.append("%s: nur %.1f V" % (name, v))
        if bad:
            with self.lock:
                self.hw_epoch += 1
            self.safe_stop_hw()
            left_silent = self.volts.get("left") is None
            right_ok = isinstance(self.volts.get("right"), (int, float)) and self.volts.get("right") >= MIN_VOLTAGE
            if left_silent and right_ok:
                hint = ("Das rechte Board hat %.1f V, die Anker SOLIX ist also an. "
                        "Bitte das Stromkabel / die 12-V-Versorgung des LINKEN Waveshare-Boards pruefen."
                        % self.volts.get("right"))
            else:
                hint = POWER_HINT
            with self.lock:
                self.note("LIVE nicht moeglich: Spannung fehlt (%s). %s" % ("; ".join(bad), hint))
            return False
        # Read current positions; nothing is energised until GRIP / trigger / stick is used.
        heads = {}
        for hid in (7, 8):
            heads[hid] = self.left.read_position(hid)
        with self.lock:
            if self.hw_epoch != epoch0 or not self.live_hw:
                aborted = True
            else:
                aborted = False
                for a in self.arms.values():
                    a.engaged = False
                    a.anchor_theta = None
                    a.anchor_rz = None
                    a.grip_prev = False
                    a.gripper_enabled = False
                    a.gripper_open_pos = None
                    a.gripper_anchor = None
                    a.gripper_soft = False
                    a.grip_cmd = None
                for hid in (7, 8):
                    self.head[hid] = heads[hid]
                self.head_user_anchor = None
                self.head_robot_anchor = None
                self.head_trim = [0.0, 0.0]
                self.head_enabled = False
                self.mode = "live"
                self.preset = None
                self.preset_head = False
                self.last_packet = time.time()
                self.last_input = None
                self.awaiting_first_input = True
                self.xr_watchdog = False
                self.note("LIVE-STEUERUNG aktiv. Arme folgen nur, solange GRIP gehalten wird.")
        if aborted:
            self.safe_stop_hw()
            return False
        return True

    # ---- input processing (called for every WS packet)
    @staticmethod
    def _is_xr_input(msg):
        if msg.get("xr") is False or msg.get("session_end"):
            return False
        if msg.get("xr") is True:
            # Starting XR sends an explicit LIVE command before the first animation frame.
            if msg.get("cmd") == "live":
                return any(isinstance(msg.get(k), dict) for k in ("left", "right", "head"))
            return True
        return any(isinstance(msg.get(k), dict) for k in ("left", "right", "head"))

    @staticmethod
    def _claims_control(msg):
        '''A browser tab that starts VR, runs an XR session or sends a control
        command is the tab the user is actually using. Idle heartbeats
        (xr:false, left/right null) never claim control.'''
        if msg.get("session_end"):
            return False
        cmd = msg.get("cmd")
        if cmd in ("estop", "test"):
            return False
        if isinstance(cmd, str) and cmd:
            return True
        if msg.get("xr_active") is True or msg.get("event") in ("xr_start", "vr_click"):
            return True
        return Teleop._is_xr_input(msg)

    def _diag(self, key, msg, interval=2.0):
        now = time.time()
        if now - self._diag_last.get(key, 0.0) >= interval:
            self._diag_last[key] = now
            log(msg)

    def _actuators_active(self):
        return bool(self.wheels_active or self.wheels != (0, 0) or self.head_enabled or self.preset or
                    any(a.engaged or a.gripper_enabled for a in self.arms.values()))

    def handle_input(self, conn, msg, rx_mono=None):
        now = time.time()
        if rx_mono is None:
            rx_mono = time.perf_counter()
        spd = msg.get("speed")
        if spd is not None:
            self.set_speed_preset(spd)
        stop_call = None
        cmd = msg.get("cmd")
        xr_input = self._is_xr_input(msg)
        evicted = []
        with self.lock:
            if self.owner is not None and self.owner is not conn:
                # 27.12.: the tab that starts VR / streams XR frames / sends a command
                # becomes the controller, even if an older tab still owns the session.
                # Only while the old owner is actively streaming fresh XR frames and
                # this tab sends no XR frames itself is the claim refused (no tug of war).
                claims = self._claims_control(msg)
                owner_streaming = (self.mode == "live" and self.xr_watchdog and not self.awaiting_first_input and
                                   self.last_xr_time and time.time() - self.last_xr_time < WATCHDOG_S)
                if claims and (xr_input or not owner_streaming):
                    log("Quest/WebSocket %s: Steuerung uebernommen (vorher %s, cmd=%s, xr=%s)." % (
                        _peer_name(conn), _peer_name(self.owner), cmd, msg.get("xr")))
                    self.owner = conn
                    self.owner_since = time.time()
                    self.takeovers += 1
                    self.last_input = None
                    evicted = _evict_other_peers(conn)
                elif cmd in ("estop", "test"):
                    pass
                else:
                    self.ignored_msgs += 1
                    self._diag("ignored", "Quest/WebSocket %s: Paket ignoriert (Steuerung liegt bei %s, cmd=%s, xr=%s)." % (
                        _peer_name(conn), _peer_name(self.owner), cmd, msg.get("xr")), 5.0)
                    return
                if self.owner is not conn:
                    stop_call = (cmd, "Quest")
            if stop_call is None:
                if self.owner is None:
                    self.owner_since = time.time()
                    log("Quest/WebSocket %s: Steuerung uebernommen (vorher niemand)." % _peer_name(conn))
                self.owner = conn
            if xr_input and self.owner is conn:
                self.xr_frames += 1
                if self.xr_frames == 1 or time.time() - self.last_xr_time > 2.0:
                    log("Quest/WebSocket %s: XR-Frame empfangen (Nr. %d, links=%s, rechts=%s)." % (
                        _peer_name(conn), self.xr_frames,
                        "ja" if isinstance(msg.get("left"), dict) else "nein",
                        "ja" if isinstance(msg.get("right"), dict) else "nein"))
                self.last_xr_time = time.time()
            if msg.get("event") == "xr_start" and self.owner is conn:
                self.last_xr_start = time.time()
                log("Quest/WebSocket %s: VR/Passthrough-Session gestartet." % _peer_name(conn))
            elif msg.get("event") == "vr_click" and self.owner is conn:
                log("Quest/WebSocket %s: Button 'VR / Passthrough starten' gedrueckt." % _peer_name(conn))
            elif msg.get("event") == "vr_error" and self.owner is conn:
                log("Quest/WebSocket %s: VR-Start fehlgeschlagen: %s" % (_peer_name(conn), str(msg.get("detail"))[:160]))
            if self.owner is conn:
                for side in ("left", "right"):
                    c = msg.get(side)
                    if isinstance(c, dict):
                        held = float(c.get("grip", 0.0) or 0.0) >= GRIP_THRESHOLD or bool(c.get("grip_btn"))
                        if held != self._grip_logged[side]:
                            self._grip_logged[side] = held
                            log("Quest GRIP %s %s." % (side, "gedrueckt" if held else "losgelassen"))
                preset_cmd = cmd in ("ready", "park") and self.mode == "live"
                if self.awaiting_first_input:
                    if xr_input or preset_cmd:
                        self.awaiting_first_input = False
                        self.xr_watchdog = bool(xr_input)
                        self.last_packet = now
                        self.last_input = msg
                        self.last_rx_mono = rx_mono
                else:
                    # Outside-XR heartbeats/commands must not keep an active XR stream alive.
                    if self.mode == "live" and self.xr_watchdog and not xr_input:
                        pass
                    else:
                        # A delayed packet must not conceal a watchdog timeout.
                        stale = (self.mode == "live" and self.xr_watchdog and
                                 now - self.last_packet > WATCHDOG_S)
                        if stale:
                            stop_call = ("watchdog", "Watchdog: keine Daten seit %.1f s" % (now - self.last_packet))
                        else:
                            self.last_packet = now
                            self.last_input = msg
                            self.last_rx_mono = rx_mono
                            if xr_input and self.mode == "live":
                                self.xr_watchdog = True
                if cmd == "estop":
                    stop_call = ("estop", "Quest")
                elif cmd == "test":
                    stop_call = ("test", "Quest")
                elif cmd == "live":
                    pass
                elif cmd in ("ready", "park"):
                    if stop_call is None:
                        self.start_preset(cmd)
                elif isinstance(cmd, str) and cmd.startswith("speed_"):
                    pass
                elif msg.get("session_end"):
                    if self.mode == "live" or self.live_hw:
                        stop_call = ("test", "VR-Session beendet")
        if isinstance(cmd, str) and cmd.startswith("speed_"):
            self.set_speed_preset(cmd[6:])
        for sock in evicted:
            _close_evicted(sock)
        # v5: wake the control loop immediately (no waiting for the next 10 ms tick)
        with self.wake_cv:
            self.input_seq += 1
            self.wake_cv.notify()
        if stop_call:
            if stop_call[0] == "estop":
                self.estop(stop_call[1])
            else:
                self.stop_to_test(stop_call[1])
            if not (stop_call[0] == "watchdog" and cmd == "live"):
                return
        if cmd == "live":
            self.go_live()

    def start_preset(self, name):
        """Queue a gentle per-tick pose move (called with self.lock held). LIVE only."""
        if self.mode != "live" or not self.live_hw:
            self.note("Posen gehen nur im LIVE-Modus.")
            return False
        for a in self.arms.values():
            a.engaged = False
            a.preset_prepared = False
        self.preset = name
        self.preset_head = (name == "ready")
        self.note("Arbeits-Pose wird angefahren ..." if name == "ready" else "Startpose wird angefahren ...")
        return True

    def _slew_presets(self, epoch=None, pending=None):
        pose = ARM_READY_POSE if self.preset == "ready" else ARM_START_POSE
        done = True
        dt = self.dt_ctrl
        pstep = max(1.0, PRESET_TICKS_PER_SEC * dt)
        for side in ("left", "right"):
            a = self.arms[side]
            bus = self.bus(side)
            if not a.preset_prepared:
                cur = {}
                for sid in range(1, 7):
                    p = bus.read_position(sid)
                    if p is None:
                        return   # try again next tick
                    cur[sid] = p
                with bus.io_lock:
                    if epoch is not None and not self.motion_allowed(epoch):
                        return
                    for sid in range(1, 7):
                        bus.prepare_position_servo(sid, PRESET_SPEED)
                        bus.write_bytes(sid, REG_ACCELERATION, bytes([PRESET_ACC]))
                    bus.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
                a.cmd = dict(cur)
                a.grip_cmd = cur[6]
                a.gripper_enabled = True
                a.gripper_soft = False
                a.grip_limit_written = GRIP_FULL
                a.preset_prepared = True
            for sid in range(1, 7):
                tgt = clamp_pos(pose[sid])
                prev = a.cmd.get(sid, tgt)
                if abs(tgt - prev) < 1:
                    continue
                step = max(-pstep, min(pstep, tgt - prev))
                new = clamp_pos(prev + step)
                if pending is not None:
                    pending[side][sid] = (new, PRESET_ACC, PRESET_SPEED)
                else:
                    bus.move_to(sid, new, PRESET_SPEED)
                a.cmd[sid] = new
                if sid == 6:
                    a.grip_cmd = new
                if abs(tgt - new) >= 1:
                    done = False
        if self.preset_head:
            self._enable_head(epoch)
            for hid in (7, 8):
                if self.head[hid] is None:
                    self.head[hid] = HEAD_NEUTRAL[hid]
            before = dict(self.head)
            self._slew_head(7, HEAD_NEUTRAL[7], HEAD_PAN_MIN, HEAD_PAN_MAX, pending)
            self._slew_head(8, HEAD_NEUTRAL[8], HEAD_TILT_MIN, HEAD_TILT_MAX, pending)
            if abs(self.head[7] - HEAD_NEUTRAL[7]) >= 1 or abs(self.head[8] - HEAD_NEUTRAL[8]) >= 1:
                done = False
            # keep head anchor consistent so tracking resumes from neutral
            self.head_robot_anchor = None
            self.head_user_anchor = None
        if done:
            name = self.preset
            self.preset = None
            self.preset_head = False
            for a in self.arms.values():
                a.preset_prepared = False
                a.engaged = False
                a.preset_grip_hold = True
            self.note("Arbeits-Pose erreicht." if name == "ready" else "Startpose erreicht.")

    def _telemetry(self, now, msg):
        if now - self.last_telemetry < TELEMETRY_INTERVAL:
            return
        self.last_telemetry = now
        try:
            row = {"t": round(now, 3), "preset": self.preset}
            for side in ("left", "right"):
                a = self.arms[side]
                c = self._ctrl(msg, side) or {}
                ik = a.last_ik
                row[side] = {
                    "engaged": bool(a.engaged),
                    "p": [round(float(v), 4) for v in (c.get("p") or [])[:3]],
                    "q": [round(float(v), 4) for v in (c.get("q") or [])[:4]],
                    "grip": round(float(c.get("grip", 0.0) or 0.0), 3),
                    "trigger": round(float(c.get("trigger", 0.0) or 0.0), 3),
                    "ik": None if not ik else {"r": round(ik[0], 4), "z": round(ik[1], 4), "yaw": round(ik[2], 4)},
                    "cmd": {str(k): a.cmd.get(k) for k in range(1, 6)},
                    "grip_cmd": a.grip_cmd,
                    "grip_ma": round(float(a.grip_ma or 0.0), 1),
                    "grip_contact": bool(a.grip_contact),
                }
            try:
                if os.path.getsize(TELEMETRY_PATH) > TELEMETRY_MAX_BYTES:
                    os.replace(TELEMETRY_PATH, TELEMETRY_PATH + ".old")
            except OSError:
                pass
            with open(TELEMETRY_PATH, "a") as f:
                f.write(json.dumps(row, separators=(",", ":")) + "\n")
        except Exception:
            pass

    def disconnect(self, conn):
        do_stop = False
        with self.lock:
            idle = (self.mode == "live" and self.awaiting_first_input and not self._actuators_active())
            if self.owner is conn:
                self.owner = None
                self.last_input = None
                if (self.mode == "live" or self.live_hw) and not idle:
                    do_stop = True
            elif self.owner is None and self.awaiting_first_input and not idle:
                self.awaiting_first_input = False
                do_stop = self.mode == "live" or self.live_hw
        if do_stop:
            self.stop_to_test("Verbindung getrennt")

    # ---- control loop
    def control_loop(self):
        period = 1.0 / CONTROL_HZ
        while not STOP.is_set():
            # v5: event-driven. Wake as soon as a Quest packet arrives, else every 10 ms.
            with self.wake_cv:
                if self.input_seq == self.seen_seq:
                    self.wake_cv.wait(period)
                self.seen_seq = self.input_seq
            if self._last_loop:
                gap = time.perf_counter() - self._last_loop
                if gap < MIN_CONTROL_PERIOD:
                    time.sleep(MIN_CONTROL_PERIOD - gap)
            self._last_loop = time.perf_counter()
            t0 = time.time()
            try:
                self.tick(t0)
            except Exception as e:  # never let the loop die without stopping the robot
                log("control error: %r" % e)
                try:
                    self.estop("interner Fehler")
                except Exception:
                    pass
            self._note_hz(self._last_loop)

    def _note_hz(self, t):
        self._tick_times.append(t)
        while self._tick_times and t - self._tick_times[0] > 1.0:
            self._tick_times.pop(0)
        hz = float(len(self._tick_times))
        self.latency["control_hz"] = round(hz, 1)

    def tick(self, now):
        """v5: self.lock is held only for short state snapshots/updates, never during serial I/O."""
        with self.lock:
            dt = min(0.05, max(0.0, now - self.last_tick))
            if dt <= 0.0:
                dt = 1.0 / CONTROL_HZ
            self.last_tick = now
            self.dt_ctrl = dt
            if self.mode != "live" or not self.live_hw:
                return
            # LIVE may be armed before the browser starts XR. Do not write anything
            # to the servos while waiting; the first XR/control packet arms the watchdog.
            if self.awaiting_first_input:
                if not self._actuators_active():
                    return
                self.awaiting_first_input = False
            age = now - self.last_packet
            if age > WATCHDOG_S or self.owner is None:
                stop_reason = "Watchdog: keine Daten seit %.1f s" % age
            else:
                stop_reason = None
            wheel_stale = age > WHEEL_WATCHDOG_S
            msg = self.last_input or {}
            rx_mono = self.last_rx_mono
            epoch = self.hw_epoch
            preset_active = False
            if stop_reason is None and not wheel_stale and self.preset:
                cancel = False
                for side in ("left", "right"):
                    c = self._ctrl(msg, side)
                    if c and (float(c.get("grip", 0.0) or 0.0) >= GRIP_THRESHOLD or bool(c.get("grip_btn"))):
                        cancel = True
                if cancel:
                    self.preset = None
                    self.preset_head = False
                    for a in self.arms.values():
                        a.preset_prepared = False
                else:
                    preset_active = True
        if stop_reason:
            self.stop_to_test(stop_reason)
            return
        if wheel_stale:
            self._drive(0.0, 0.0, epoch)
            return
        pending = {"left": {}, "right": {}}
        if preset_active:
            self._slew_presets(epoch, pending)
            self._flush_pending(pending, epoch, rx_mono)
            self._wheels(msg, epoch)
            with self.lock:
                self._telemetry(now, msg)
            return
        self._arms_and_grippers(msg, dt, epoch, pending)
        self._head(msg, dt, epoch, pending)
        self._flush_pending(pending, epoch, rx_mono)
        self._wheels(msg, epoch)
        with self.lock:
            self._telemetry(now, msg)

    def _run_buses(self, jobs):
        """Run per-bus jobs in parallel and wait for both."""
        submitted = []
        inline = []
        for side, fn in jobs.items():
            if fn is None:
                continue
            w = self.workers.get(side)
            if w is None:
                inline.append(fn)
            else:
                w.submit(fn)
                submitted.append(w)
        for fn in inline:
            fn()
        for w in submitted:
            w.wait()

    def _flush_pending(self, pending, epoch, rx_mono):
        jobs = {}
        t_start = time.perf_counter()
        for side in ("left", "right"):
            entries = pending.get(side) or {}
            if not entries:
                jobs[side] = None
                continue
            bus = self.bus(side)
            items = [(sid, v[0], v[1], v[2]) for sid, v in sorted(entries.items())]

            def job(bus=bus, items=items):
                with bus.io_lock:
                    if not self.motion_allowed(epoch):
                        return
                    bus.sync_write_positions(items)
            jobs[side] = job
        if jobs.get("left") is None and jobs.get("right") is None:
            return
        self._run_buses(jobs)
        t_end = time.perf_counter()
        wr_ms = (t_end - t_start) * 1000.0
        self._lat_wr.append(wr_ms)
        if len(self._lat_wr) > 50:
            self._lat_wr.pop(0)
        self.latency["serial_write_ms"] = round(sum(self._lat_wr) / len(self._lat_wr), 2)
        if rx_mono is not None:
            rx_ms = (t_end - rx_mono) * 1000.0
            if 0.0 <= rx_ms < 5000.0:
                self._lat_rx.append(rx_ms)
                if len(self._lat_rx) > 50:
                    self._lat_rx.pop(0)
                self.latency["rx_to_serial_ms"] = round(sum(self._lat_rx) / len(self._lat_rx), 2)

    @staticmethod
    def _ctrl(msg, side):
        c = msg.get(side)
        return c if isinstance(c, dict) else None

    def _arms_and_grippers(self, msg, dt, epoch=None, pending=None):
        for side in ("left", "right"):
            a = self.arms[side]
            c = self._ctrl(msg, side)
            bus = self.bus(side)
            grip = float(c.get("grip", 0.0)) if c else 0.0
            held = bool(c) and (grip >= GRIP_THRESHOLD or bool(c.get("grip_btn")))
            tracked = bool(c) and c.get("p") and c.get("q")
            if held and tracked and not a.engaged:
                # Anchor: controller pose + current servo positions
                servo = {}
                ok = True
                for sid in (1, 2, 3, 4, 5):
                    p = bus.read_position(sid)
                    if p is None:
                        ok = False
                        break
                    servo[sid] = p
                if ok:
                    with bus.io_lock:
                        if epoch is not None and not self.motion_allowed(epoch):
                            ok = False
                        else:
                            for sid in (1, 2, 3, 4, 5):
                                bus.prepare_position_servo(sid, self.arm_speed)
                                bus.write_bytes(sid, REG_ACCELERATION, bytes([int(self.arm_acc)]))
                if ok:
                    a.anchor_p = tuple(float(v) for v in c["p"][:3])
                    a.anchor_q = q_norm(tuple(float(v) for v in c["q"][:4]))
                    a.anchor_servo = servo
                    sgn = ARM_SIGNS[side]
                    t1_0 = SO101_THETA1_HOME + sgn["j2"] * (servo[2] - SO101_HOME_POS2) / TICKS_PER_RAD
                    t2_0 = SO101_THETA2_HOME + sgn["j3"] * (servo[3] - SO101_HOME_POS3) / TICKS_PER_RAD
                    t2_0 = max(0.08, min(math.pi - 0.08, t2_0))
                    r0, z0 = SO101_IK.forward_kinematics(t1_0, t2_0)
                    r0, z0 = SO101_IK.clamp_workspace(r0, z0)
                    t1_0, t2_0 = SO101_IK.inverse_kinematics(r0, z0)
                    a.anchor_theta = (t1_0, t2_0)
                    a.anchor_rz = (r0, z0)
                    a.anchor_fwd_xz, a.anchor_right_xz = self._user_heading(msg)
                    a.anchor_yaw = sgn["yaw"] * (servo[1] - 2048) / TICKS_PER_RAD
                    a.anchor_xy = (r0 * math.cos(a.anchor_yaw), r0 * math.sin(a.anchor_yaw))
                    a.last_ik = (r0, z0, a.anchor_yaw)
                    a.cmd = dict(servo)
                    a.engaged = True
                    log("%s arm engaged (IK r0=%.3f z0=%.3f) at %s" % (side, r0, z0, servo))
            elif (not held or not tracked) and a.engaged:
                a.engaged = False   # hold last position (torque stays on until STOP/watchdog)
                log("%s arm released (holding)" % side)
            if a.engaged:
                self._follow(a, c, bus, dt, pending)
            # gripper via trigger (always active in LIVE; default OPEN, squeeze closes, release opens)
            trig = float(c.get("trigger", 0.0)) if c else 0.0
            self._gripper(a, bus, trig, dt, epoch, pending)

    @staticmethod
    def _user_heading(msg):
        """Horizontal user heading at engage: (fwd_xz, right_xz). Fallback: world -Z / +X."""
        fwd = (0.0, 0.0, -1.0)
        try:
            h = msg.get("head") if isinstance(msg, dict) else None
            q = h.get("q") if isinstance(h, dict) else None
            if isinstance(q, (list, tuple)) and len(q) >= 4:
                f = q_rotate(q_norm(tuple(float(v) for v in q[:4])), (0.0, 0.0, -1.0))
                n = math.hypot(f[0], f[2])
                if n > 1e-3:
                    fwd = (f[0] / n, 0.0, f[2] / n)
        except (TypeError, ValueError):
            pass
        return fwd, (-fwd[2], 0.0, fwd[0])

    def _compute_ik_targets(self, a, p, q):
        """v4.4 cylindrical 3D IK in the user's horizontal view frame (zero-jump relative anchor)."""
        sgn = ARM_SIGNS[a.side]
        dp = (p[0] - a.anchor_p[0], p[1] - a.anchor_p[1], p[2] - a.anchor_p[2])
        fx, _, fz = a.anchor_fwd_xz
        rx, _, rz = a.anchor_right_xz
        fwd = (dp[0] * fx + dp[2] * fz) * ARM_REACH_SIGN[a.side]
        right = dp[0] * rx + dp[2] * rz
        up = dp[1]

        r0, z0 = a.anchor_rz
        t1_0, t2_0 = a.anchor_theta
        x_tgt = max(SO101_R_MIN, a.anchor_xy[0] + IK_GAIN * fwd)
        y_tgt = a.anchor_xy[1] + IK_GAIN * right
        yaw_tgt = max(-1.35, min(1.35, math.atan2(y_tgt, x_tgt)))
        r_tgt = math.hypot(x_tgt, y_tgt)
        z_tgt = z0 + IK_GAIN * up
        a.last_ik = (r_tgt, z_tgt, yaw_tgt)
        t1, t2 = SO101_IK.inverse_kinematics(r_tgt, z_tgt)
        dt1 = t1 - t1_0
        dt2 = t2 - t2_0
        # Forearm world pitch change = dt1 - dt2; compensate ID 4 by -(dt1 - dt2) to keep gripper level
        dphi_forearm = dt1 - dt2

        q_rel = q_mul(q_conj(a.anchor_q), q)
        fwd_axis = q_rotate(a.anchor_q, (0.0, 0.0, -1.0))
        right_axis = q_rotate(a.anchor_q, (1.0, 0.0, 0.0))
        q_rel_world = q_mul(q_mul(a.anchor_q, q_rel), q_conj(a.anchor_q))
        roll = twist_angle(q_rel_world, fwd_axis)
        pitch = twist_angle(q_rel_world, right_axis)

        return {
            1: 2048 + sgn["yaw"] * yaw_tgt * TICKS_PER_RAD,
            2: a.anchor_servo[2] + sgn["j2"] * dt1 * TICKS_PER_RAD,
            3: a.anchor_servo[3] + sgn["j3"] * dt2 * TICKS_PER_RAD,
            4: a.anchor_servo[4] + sgn["j4_comp"] * (-dphi_forearm) * TICKS_PER_RAD + sgn["j4_pitch"] * pitch * WRIST_GAIN,
            5: a.anchor_servo[5] + sgn["j5_roll"] * roll * WRIST_GAIN,
        }

    def _follow(self, a, c, bus, dt=None, pending=None):
        if dt is None:
            dt = self.dt_ctrl
        p = tuple(float(v) for v in c["p"][:3])
        q = q_norm(tuple(float(v) for v in c["q"][:4]))
        targets = self._compute_ik_targets(a, p, q)
        step_lim = max(1.0, self.arm_step_rate * dt)   # v5: dt-scaled step limit
        for sid, tgt in targets.items():
            base = a.anchor_servo[sid]
            tgt = max(base - MAX_DELTA, min(base + MAX_DELTA, tgt))
            tgt = clamp_pos(tgt)
            prev = a.cmd.get(sid, base)
            step = max(-step_lim, min(step_lim, tgt - prev))
            new = clamp_pos(prev + step)
            if abs(new - prev) >= 1:
                if pending is not None:
                    pending[a.side][sid] = (new, self.arm_acc, self.arm_speed)
                else:
                    bus.move_to(sid, new, self.arm_speed)
            a.cmd[sid] = new

    @staticmethod
    def _grip_torque_for(trig):
        if trig <= GRIP_FIRM_TRIG:
            return GRIP_SOFT_MIN + ((trig - GRIPPER_TRIGGER_ON) / (GRIP_FIRM_TRIG - GRIPPER_TRIGGER_ON)) * (GRIP_SOFT_MAX - GRIP_SOFT_MIN)
        return GRIP_SOFT_MAX + ((min(1.0, trig) - GRIP_FIRM_TRIG) / (1.0 - GRIP_FIRM_TRIG)) * (GRIP_FIRM_MAX - GRIP_SOFT_MAX)

    def _grip_reset_sense(self, a):
        a.grip_ma = 0.0
        a.grip_contact = False
        a.grip_present_pos = None
        a.grip_contact_pos = None

    def _gripper(self, a, bus, trig, dt=None, epoch=None, pending=None):
        if dt is None:
            dt = self.dt_ctrl
        # v4.2: default OPEN. On the first LIVE control tick enable torque on ID 6 and
        # smoothly open the gripper to GRIP_OPEN_POS, starting from its real current position.
        if not a.gripper_enabled:
            cur = bus.read_position(6)
            if cur is None:
                return
            with bus.io_lock:
                if epoch is not None and not self.motion_allowed(epoch):
                    return
                bus.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
                bus.prepare_position_servo(6, GRIPPER_SPEED)
                bus.write_bytes(6, REG_ACCELERATION, bytes([GRIPPER_ACC]))
                bus.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
            a.gripper_soft = False
            a.gripper_enabled = True
            a.gripper_open_pos = GRIP_OPEN_POS
            a.gripper_anchor = GRIP_CLOSED_POS
            a.grip_cmd = clamp_pos(cur)
            a.grip_limit_written = GRIP_FULL
            self._grip_reset_sense(a)
        trig = max(0.0, min(1.0, trig))
        a.grip_trig = trig
        if a.preset_grip_hold:
            if trig > GRIPPER_TRIGGER_ON:
                a.preset_grip_hold = False
            else:
                # Pose (e.g. Startpose, gripper closed) stays until the user squeezes the trigger.
                self._grip_reset_sense(a)
                a.grip_contact = False
                a.grip_contact_pos = None
                return
        if trig > GRIPPER_TRIGGER_ON:
            # --- sense current + position at ~12.5 Hz (only while squeezing)
            a.grip_sense_tick += 1
            if a.grip_sense_tick % GRIP_SENSE_EVERY == 1 % GRIP_SENSE_EVERY or a.grip_present_pos is None:
                ma = bus.read_current_ma(6)
                pos = bus.read_position(6, READ_TIMEOUT_FAST)
                if ma is not None:
                    a.grip_ma = ma if a.grip_ma == 0.0 and not a.grip_contact else 0.5 * a.grip_ma + 0.5 * ma
                if pos is not None:
                    a.grip_present_pos = pos
                if a.grip_contact:
                    if a.grip_ma < GRIP_RELEASE_MA:
                        a.grip_contact = False
                        a.grip_contact_pos = None
                elif a.grip_ma >= GRIP_CONTACT_MA:
                    a.grip_contact = True
                    # Latch where contact began; the live position keeps creeping, so hold relative to this.
                    a.grip_contact_pos = a.grip_present_pos if a.grip_present_pos is not None else a.grip_cmd
            # --- analog torque ramp
            want = int(round(self._grip_torque_for(trig)))
            if (not a.gripper_soft or a.grip_limit_written is None
                    or abs(want - a.grip_limit_written) >= GRIP_LIMIT_WRITE_DELTA):
                bus.write_u16(6, REG_TORQUE_LIMIT, want)
                a.grip_limit_written = want
            a.gripper_soft = True
            tgt = GRIP_OPEN_POS - trig * (GRIP_OPEN_POS - GRIP_CLOSED_POS)
            # --- hold-at-contact in soft mode: don't crush soft objects
            if trig <= GRIP_HOLD_MAX_TRIG and a.grip_contact and a.grip_contact_pos is not None:
                tgt = max(tgt, a.grip_contact_pos - GRIP_HOLD_PAST_TICKS)
        else:
            # v4.4: on transition from active grip to released ALWAYS restore full torque limit.
            if a.gripper_soft or a.grip_limit_written != GRIP_FULL or a.grip_contact:
                bus.write_u16(6, REG_TORQUE_LIMIT, GRIP_FULL)
                a.grip_limit_written = GRIP_FULL
                a.gripper_soft = False
            self._grip_reset_sense(a)
            a.grip_contact = False
            a.grip_contact_pos = None
            a.grip_sense_tick = 0
            tgt = GRIP_OPEN_POS
        tgt = clamp_pos(tgt)
        prev = a.grip_cmd if a.grip_cmd is not None else tgt
        gstep = max(1.0, GRIPPER_TICKS_PER_SEC * dt)
        step = max(-gstep, min(gstep, tgt - prev))
        new = clamp_pos(prev + step)
        # While holding at contact, don't keep pushing the command further closed than the clamp.
        if trig > GRIPPER_TRIGGER_ON and trig <= GRIP_HOLD_MAX_TRIG and a.grip_contact and a.grip_contact_pos is not None and new < tgt:
            new = clamp_pos(tgt)
        if abs(new - prev) >= 1:
            if pending is not None:
                pending[a.side][6] = (new, GRIPPER_ACC, GRIPPER_SPEED)
            else:
                bus.move_to(6, new, GRIPPER_SPEED)
        a.grip_cmd = new

    def _drive(self, fwd, turn, epoch=None):
        """fwd > 0 forward, turn > 0 = turn right (clockwise)."""
        with self.right.io_lock:
            if epoch is not None and (fwd != 0.0 or turn != 0.0) and not self.motion_allowed(epoch):
                return
            self._drive_locked(fwd, turn)

    def _drive_locked(self, fwd, turn):
        if not self.right.is_open:
            return
        v9 = -fwd * WHEEL_MAX - turn * WHEEL_MAX
        v10 = fwd * WHEEL_MAX - turn * WHEEL_MAX
        v9 = int(max(-WHEEL_MAX, min(WHEEL_MAX, v9)))
        v10 = int(max(-WHEEL_MAX, min(WHEEL_MAX, v10)))
        if v9 == 0 and v10 == 0:
            if self.wheels_active:
                for wid in (9, 10):
                    self.right.write_u16(wid, REG_GOAL_SPEED, 0)
                self.wheels_active = False
            self.wheels = (0, 0)
            return
        if not self.wheels_active:
            for wid in (9, 10):
                self.right.write_bytes(wid, REG_MODE, bytes([1]))
                self.right.write_bytes(wid, REG_ACCELERATION, bytes([20]))
                self.right.set_torque(wid, True)
            self.wheels_active = True
        self.right.write_u16(9, REG_GOAL_SPEED, sign_magnitude(v9))
        self.right.write_u16(10, REG_GOAL_SPEED, sign_magnitude(v10))
        self.wheels = (v9, v10)

    def _wheels(self, msg, epoch=None):
        c = self._ctrl(msg, "left")
        st = c.get("stick") if c else None
        sx, sy = (st[0], st[1]) if st and len(st) >= 2 else (0.0, 0.0)
        fwd = -dz(sy)      # stick up = negative axis = forward
        turn = dz(sx)      # stick right = clockwise
        self._drive(fwd, turn, epoch)

    @staticmethod
    def _head_yaw_pitch(q):
        """Yaw (+ = user looks right) and pitch (+ = user looks up), radians."""
        f = q_rotate(q, (0.0, 0.0, -1.0))
        yaw = math.atan2(f[0], -f[2])
        horiz = math.sqrt(f[0] * f[0] + f[2] * f[2])
        pitch = math.atan2(f[1], horiz)
        return yaw, pitch

    def _head_pose(self, msg):
        h = msg.get("head")
        if not isinstance(h, dict):
            return None
        q = h.get("q")
        if not isinstance(q, (list, tuple)) or len(q) < 4:
            return None
        try:
            return q_norm(tuple(float(v) for v in q[:4]))
        except (TypeError, ValueError):
            return None

    def _enable_head(self, epoch=None):
        if self.head_enabled:
            return
        with self.left.io_lock:
            if epoch is not None and not self.motion_allowed(epoch):
                return
            self._enable_head_locked()

    def _enable_head_locked(self):
        for hid in (7, 8):
            cur = self.left.prepare_position_servo(hid, HEAD_GOAL_SPEED)
            self.left.write_bytes(hid, REG_ACCELERATION, bytes([HEAD_ACC]))
            if cur is not None:
                self.head[hid] = cur
        self.head_enabled = True

    def _slew_head(self, hid, target, lo, hi, pending=None):
        hstep = max(1.0, HEAD_TICKS_PER_SEC * self.dt_ctrl)
        target = max(lo, min(hi, target))
        prev = self.head[hid] if self.head[hid] is not None else target
        # If the servo starts outside the safe range (e.g. drooped tilt ~2450 > 2250),
        # walk it back in gently instead of clamping it in a single jump.
        if prev > hi:
            new = max(hi, prev - hstep)
        elif prev < lo:
            new = min(lo, prev + hstep)
        else:
            step = max(-hstep, min(hstep, target - prev))
            new = max(lo, min(hi, prev + step))
        new = int(round(new))
        if abs(new - prev) >= 1:
            if pending is not None:
                pending["left"][hid] = (new, HEAD_ACC, HEAD_GOAL_SPEED)
            else:
                self.left.move_to(hid, new, HEAD_GOAL_SPEED)
        self.head[hid] = new

    def _head(self, msg, dt, epoch=None, pending=None):
        c = self._ctrl(msg, "right")
        st = c.get("stick") if c else None
        sx, sy = (st[0], st[1]) if st and len(st) >= 2 else (0.0, 0.0)
        px, py = dz(sx), dz(sy)
        hq = self._head_pose(msg)

        if hq is not None and self.head_user_anchor is None:
            self.head_user_anchor = self._head_yaw_pitch(hq)
            if self.head[7] is None:
                self.head[7] = self.left.read_position(7)
            if self.head[8] is None:
                self.head[8] = self.left.read_position(8)
            # v4.2: straight-ahead gaze == verified neutral pose, not the drooped torque-off reading.
            self.head_robot_anchor = (HEAD_NEUTRAL[7], HEAD_NEUTRAL[8])
            self.head_trim = [0.0, 0.0]

        tracking = hq is not None and self.head_user_anchor is not None and self.head_robot_anchor is not None
        if not tracking and px == 0.0 and py == 0.0:
            return
        self._enable_head(epoch)
        if epoch is not None and not self.motion_allowed(epoch):
            return
        if self.head[7] is None:
            self.head[7] = 2048
        if self.head[8] is None:
            self.head[8] = 2048

        if tracking:
            yaw, pitch = self._head_yaw_pitch(hq)
            dyaw = yaw - self.head_user_anchor[0]
            while dyaw > math.pi:
                dyaw -= 2 * math.pi
            while dyaw < -math.pi:
                dyaw += 2 * math.pi
            dpitch = pitch - self.head_user_anchor[1]
            # right stick remains a manual trim on top of head tracking
            self.head_trim[0] += px * HEAD_RATE * dt
            self.head_trim[1] += py * HEAD_RATE * dt
            # pan: look left (dyaw<0) -> ID7 decreases; look right -> ID7 increases
            # tilt: look up (dpitch>0) -> ID8 decreases; look down -> ID8 increases
            t7 = self.head_robot_anchor[0] + dyaw * HEAD_TRACK_GAIN + self.head_trim[0]
            t8 = self.head_robot_anchor[1] - dpitch * HEAD_TRACK_GAIN + self.head_trim[1]
            self._slew_head(7, t7, HEAD_PAN_MIN, HEAD_PAN_MAX, pending)
            self._slew_head(8, t8, HEAD_TILT_MIN, HEAD_TILT_MAX, pending)
            return

        # no head pose: right stick only, same directions as before
        if px:
            self._slew_head(7, self.head[7] + px * HEAD_RATE * dt, HEAD_PAN_MIN, HEAD_PAN_MAX, pending)
        if py:
            self._slew_head(8, self.head[8] + py * HEAD_RATE * dt, HEAD_TILT_MIN, HEAD_TILT_MAX, pending)

    def status(self):
        with self.lock:
            inp = self.last_input or {}
            def cs(side):
                c = inp.get(side) if isinstance(inp.get(side), dict) else None
                if not c:
                    return None
                return {"grip": round(float(c.get("grip", 0)), 2), "trigger": round(float(c.get("trigger", 0)), 2),
                        "stick": [round(float(v), 2) for v in (c.get("stick") or [0, 0])[:2]],
                        "p": [round(float(v), 3) for v in (c.get("p") or [])[:3]],
                        "engaged": self.arms[side].engaged}
            present = self.ports_present()
            return {
                "version": VERSION, "sim": SIM, "mode": self.mode, "message": self.message,
                "connected": self.owner is not None,
                "active_clients": WS_CLIENTS,
                "owner": _peer_name(self.owner) if self.owner is not None else None,
                "xr_frames": self.xr_frames,
                "last_xr_age": round(time.time() - self.last_xr_time, 2) if self.last_xr_time else None,
                "awaiting_first_input": self.awaiting_first_input,
                "ignored_msgs": self.ignored_msgs,
                "takeovers": self.takeovers,
                "volts": self.volts, "ports": present, "power_hint": POWER_HINT,
                "wheels": list(self.wheels), "head": self.head,
                "left": cs("left"), "right": cs("right"),
                "grip_ma": {sd: round(float(self.arms[sd].grip_ma or 0.0), 1) for sd in ("left", "right")},
                "grip_contact": {sd: bool(self.arms[sd].grip_contact) for sd in ("left", "right")},
                "grip_cmd": {sd: self.arms[sd].grip_cmd for sd in ("left", "right")},
                "age": round(time.time() - self.last_packet, 2) if self.last_packet else None,
                "cams": read_cam_status_info(),
                "speed_preset": self.speed_preset,
                "speed_label": SPEED_PRESETS[self.speed_preset][0],
                "arm_speed": self.arm_speed,
                "latency": dict(self.latency),
            }


class _BusWorker:
    """Persistent worker thread for one Waveshare bus (v5 parallel dispatch)."""

    def __init__(self, name):
        self._cv = threading.Condition()
        self._fn = None
        self._done = threading.Event()
        self._done.set()
        self.thread = threading.Thread(target=self._run, name=name, daemon=True)
        self.thread.start()

    def _run(self):
        while True:
            with self._cv:
                while self._fn is None:
                    self._cv.wait()
                fn = self._fn
                self._fn = None
            try:
                fn()
            except Exception as e:
                log("bus worker error: %r" % e)
            finally:
                self._done.set()

    def submit(self, fn):
        self._done.clear()
        with self._cv:
            self._fn = fn
            self._cv.notify()

    def wait(self, timeout=2.0):
        self._done.wait(timeout)


STOP = threading.Event()
TELEOP = None

# ----------------------------------------------------------------------------- head camera stream
# Head camera UID verified 24.12.2026 was 0x111100005a39230. After replugging on 25.12.2026 the
# same head camera (looks into the room) enumerates as 0x11100005a39230. Prefer the old UID if
# it is present, otherwise the currently verified head camera. Never fall back to a wrist camera.
HEAD_CAM_UIDS = ("0x111100005a39230", "0x11100005a39230")
CAM_STREAM_SRC = "/tmp/et_quest_cam_stream.swift"
CAM_STREAM_BIN = "/tmp/et_quest_cam_stream"
CAM_LATEST = "/tmp/et_quest_cam_latest.jpg"
CAM_DEMAND = "/tmp/et_quest_cam_demand"
CAM_STATUS = "/tmp/et_quest_cam_status"

SWIFT_STREAM_SOURCE = r"""
import AVFoundation
import CoreImage
import CoreGraphics
import ImageIO
import Foundation

let args = CommandLine.arguments
guard args.count >= 6 else {
    fputs("Usage: et_quest_cam_stream <out_jpg> <demand_file> <uid_left> <uid_head> <uid_right>\n", stderr)
    exit(2)
}
let outPath = args[1]
let demandPath = args[2]
let slotUids = [args[3], args[4], args[5]]
let statusPath = "/tmp/et_quest_cam_status"

func writeStatus(_ s: String) {
    try? s.write(toFile: statusPath, atomically: true, encoding: .utf8)
}

let auth = AVCaptureDevice.authorizationStatus(for: .video)
guard auth == .authorized else {
    writeStatus("CAMERA_AUTH_DENIED:\(auth.rawValue)")
    fputs("CAMERA_AUTH_DENIED:\(auth.rawValue)\n", stderr)
    exit(3)
}

let discovery = AVCaptureDevice.DiscoverySession(
    deviceTypes: [.external, .builtInWideAngleCamera],
    mediaType: .video,
    position: .unspecified
)
var devByUid: [String: AVCaptureDevice] = [:]
for d in discovery.devices { devByUid[d.uniqueID] = d }

func demandFresh() -> Bool {
    guard let attrs = try? FileManager.default.attributesOfItem(atPath: demandPath),
          let m = attrs[.modificationDate] as? Date else { return false }
    return Date().timeIntervalSince(m) < 4.5
}

let tileW = 256
let tileH = 144
let stripW = tileW * 3
let stripH = tileH

final class SlotCapture: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    let slot: Int
    let uid: String
    let session = AVCaptureSession()
    let lock = NSLock()
    let ciCtx = CIContext(options: [.useSoftwareRenderer: false])
    var latest: CGImage?
    var lastFrame = Date.distantPast
    var ready = false

    init(slot: Int, uid: String, device: AVCaptureDevice) {
        self.slot = slot
        self.uid = uid
        super.init()
        // Use low/CIF preset so 3 USB 2.0 cameras share hub bandwidth reliably
        if session.canSetSessionPreset(.low) {
            session.sessionPreset = .low
        } else if session.canSetSessionPreset(.cif352x288) {
            session.sessionPreset = .cif352x288
        } else if session.canSetSessionPreset(.vga640x480) {
            session.sessionPreset = .vga640x480
        }
        do {
            let input = try AVCaptureDeviceInput(device: device)
            if session.canAddInput(input) { session.addInput(input) }
            let output = AVCaptureVideoDataOutput()
            output.alwaysDiscardsLateVideoFrames = true
            output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA]
            let q = DispatchQueue(label: "et.quest.cam.\(slot)")
            output.setSampleBufferDelegate(self, queue: q)
            if session.canAddOutput(output) {
                session.addOutput(output)
                ready = true
            }
        } catch {
            ready = false
        }
    }

    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        let now = Date()
        if now.timeIntervalSince(lastFrame) < 0.14 { return }
        guard let imgBuf = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let ci = CIImage(cvPixelBuffer: imgBuf)
        let ext = ci.extent
        if ext.width < 1 || ext.height < 1 { return }
        // Aspect-fill into 256x144
        let sx = CGFloat(tileW) / ext.width
        let sy = CGFloat(tileH) / ext.height
        let s = max(sx, sy)
        let scaled = ci.transformed(by: CGAffineTransform(scaleX: s, y: s))
        let cx = scaled.extent.origin.x + (scaled.extent.width - CGFloat(tileW)) * 0.5
        let cy = scaled.extent.origin.y + (scaled.extent.height - CGFloat(tileH)) * 0.5
        let crop = CGRect(x: cx, y: cy, width: CGFloat(tileW), height: CGFloat(tileH))
        guard let cg = ciCtx.createCGImage(scaled, from: crop) else { return }
        lock.lock()
        latest = cg
        lastFrame = now
        lock.unlock()
    }

    func getFrame() -> CGImage? {
        lock.lock()
        let img = latest
        lock.unlock()
        return img
    }
}

var slots: [SlotCapture?] = [nil, nil, nil]
var configured = 0
// Start head slot (index 1) first so it always gets USB bandwidth priority
for idx in [1, 0, 2] {
    let u = slotUids[idx]
    if u != "-", let dev = devByUid[u] {
        let sc = SlotCapture(slot: idx, uid: u, device: dev)
        if sc.ready {
            slots[idx] = sc
            configured += 1
        }
    }
}

guard configured > 0 else {
    writeStatus("CAMERA_NOT_FOUND:\(slotUids.joined(separator: ","))")
    fputs("CAMERA_NOT_FOUND\n", stderr)
    exit(4)
}

func renderStrip() -> Int {
    let cs = CGColorSpaceCreateDeviceRGB()
    let info = CGImageAlphaInfo.premultipliedLast.rawValue
    guard let ctx = CGContext(data: nil, width: stripW, height: stripH, bitsPerComponent: 8, bytesPerRow: 0, space: cs, bitmapInfo: info) else {
        return 0
    }
    ctx.setFillColor(red: 0.04, green: 0.06, blue: 0.10, alpha: 1.0)
    ctx.fill(CGRect(x: 0, y: 0, width: stripW, height: stripH))
    var liveCount = 0
    for i in 0..<3 {
        if let img = slots[i]?.getFrame() {
            ctx.draw(img, in: CGRect(x: i * tileW, y: 0, width: tileW, height: tileH))
            liveCount += 1
        }
    }
    if liveCount == 0 { return 0 }
    // Subtle divider lines
    ctx.setFillColor(red: 0.15, green: 0.22, blue: 0.34, alpha: 0.9)
    ctx.fill(CGRect(x: tileW - 1, y: 0, width: 2, height: stripH))
    ctx.fill(CGRect(x: tileW * 2 - 1, y: 0, width: 2, height: stripH))
    guard let outImg = ctx.makeImage() else { return 0 }
    let tmp = outPath + ".tmp"
    let url = URL(fileURLWithPath: tmp) as CFURL
    guard let dest = CGImageDestinationCreateWithURL(url, "public.jpeg" as CFString, 1, nil) else { return 0 }
    let opts: [CFString: Any] = [kCGImageDestinationLossyCompressionQuality: 0.68]
    CGImageDestinationAddImage(dest, outImg, opts as CFDictionary)
    if CGImageDestinationFinalize(dest) {
        _ = try? FileManager.default.replaceItemAt(URL(fileURLWithPath: outPath), withItemAt: URL(fileURLWithPath: tmp))
        if !FileManager.default.fileExists(atPath: outPath) {
            try? FileManager.default.moveItem(atPath: tmp, toPath: outPath)
        }
        return liveCount
    }
    return 0
}

var running = false
var saved = 0
writeStatus("IDLE:\(configured)/3")
while true {
    if demandFresh() {
        if !running {
            // Start head first, then left/right with tiny stagger for USB 2.0 stability
            for idx in [1, 0, 2] {
                if let sc = slots[idx] {
                    sc.session.startRunning()
                    Thread.sleep(forTimeInterval: 0.08)
                }
            }
            running = true
            writeStatus("STREAMING:\(configured)/3")
        }
        let n = renderStrip()
        if n > 0 {
            saved += 1
            if saved == 1 || saved % 25 == 0 {
                writeStatus("OK:\(n)/3:\(saved)")
            }
        }
        Thread.sleep(forTimeInterval: 0.18)
    } else {
        if running {
            for idx in [0, 2, 1] {
                slots[idx]?.session.stopRunning()
            }
            running = false
            writeStatus("IDLE:\(configured)/3")
        }
        Thread.sleep(forTimeInterval: 0.35)
    }
}
"""

WS_CLIENTS = 0
WS_CLIENTS_LOCK = threading.Lock()
# 27.12.: registry of connected browser tabs (conn -> {sock, addr, evicted})
WS_PEERS = {}
WS_SEND_LOCKS = {}


def _peer_name(conn):
    try:
        info = WS_PEERS.get(conn)
        addr = info.get("addr") if info else None
        if addr:
            return "Port %s" % (addr[1],)
    except Exception:
        pass
    return "?"


def _evict_other_peers(keep):
    '''Mark every other browser tab as evicted and return their sockets.'''
    out = []
    with WS_CLIENTS_LOCK:
        for c, info in WS_PEERS.items():
            if c is not keep and not info.get("evicted"):
                info["evicted"] = True
                out.append(info["sock"])
    return out


def _close_evicted(sock):
    '''Tell a stale tab it was replaced (so it does not reconnect) and close it.'''
    try:
        lk = WS_SEND_LOCKS.get(sock)
        if lk is not None:
            with lk:
                ws_send(sock, json.dumps({"type": "evicted"}))
        else:
            ws_send(sock, json.dumps({"type": "evicted"}))
    except Exception:
        pass
    log("Quest/WebSocket %s: alter Browser-Tab verdraengt und geschlossen." % _peer_name(sock))
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except Exception:
        pass
    try:
        sock.close()
    except Exception:
        pass
CAM_PROC = None
CAM_UID_ACTIVE = None
CAM_SLOTS_ACTIVE = ("-", "-", "-")
LAST_CAM_REQUEST = 0.0


def _touch(path):
    try:
        with open(path, "a"):
            os.utime(path, None)
    except OSError:
        pass


def camera_wanted():
    with WS_CLIENTS_LOCK:
        n = WS_CLIENTS
    return n > 0 or (time.time() - LAST_CAM_REQUEST) < 4.5


def read_cam_status_info():
    try:
        raw = open(CAM_STATUS).read().strip()
    except OSError:
        raw = ""
    return {"status": raw, "slots": list(CAM_SLOTS_ACTIVE)}


def choose_camera_slots():
    """Return (uid_left, uid_head, uid_right); '-' if a slot is absent.
    Always prioritizes the verified room head camera in the center slot."""
    rows = []
    try:
        for line in open("/tmp/et_quest_cam_uids.txt"):
            line = line.strip()
            if not line:
                continue
            parts = line.split("\t", 1)
            uid = parts[0].strip()
            name = parts[1].strip() if len(parts) > 1 else ""
            rows.append((uid, name))
    except OSError:
        pass
    uids = [u for u, _ in rows]
    head_uid = "-"
    for cand in HEAD_CAM_UIDS:
        if cand in uids:
            head_uid = cand
            break
    # Collect other external USB2.0_CAM1 cameras (never built-in FaceTime camera)
    others = []
    for u, name in rows:
        if u == head_uid:
            continue
        if "USB" in name.upper() or u.startswith("0x"):
            if "FaceTime" not in name and "Desk View" not in name:
                others.append(u)
    others.sort()
    if head_uid == "-" and others:
        head_uid = others.pop(0)
    left_uid = others[0] if len(others) >= 1 else "-"
    right_uid = others[1] if len(others) >= 2 else "-"
    return (left_uid, head_uid, right_uid)


def ensure_cam_binary():
    try:
        if os.path.isfile(CAM_STREAM_BIN) and os.access(CAM_STREAM_BIN, os.X_OK):
            try:
                if open(CAM_STREAM_SRC).read() == SWIFT_STREAM_SOURCE:
                    return True
            except OSError:
                pass
        with open(CAM_STREAM_SRC, "w") as f:
            f.write(SWIFT_STREAM_SOURCE)
        r = subprocess.run(["/usr/bin/swiftc", "-O", CAM_STREAM_SRC, "-o", CAM_STREAM_BIN],
                           capture_output=True, text=True, timeout=90)
        if r.returncode == 0 and os.path.isfile(CAM_STREAM_BIN):
            log("3-Kamera-Streamer kompiliert: %s" % CAM_STREAM_BIN)
            return True
        log("swiftc Kamera-Streamer fehlgeschlagen: %s" % (r.stderr or r.stdout)[-300:])
    except Exception as e:
        log("Kamera-Streamer nicht verfuegbar: %r" % e)
    return False


def refresh_camera_list():
    src = "/tmp/et_quest_camlist.swift"
    code = (
        "import AVFoundation\n"
        "let d = AVCaptureDevice.DiscoverySession(deviceTypes: [.external, .builtInWideAngleCamera], mediaType: .video, position: .unspecified)\n"
        "for dev in d.devices { print(\"\\(dev.uniqueID)\\t\\(dev.localizedName)\") }\n"
    )
    try:
        with open(src, "w") as f:
            f.write(code)
        r = subprocess.run(["/usr/bin/swift", src], capture_output=True, text=True, timeout=40)
        with open("/tmp/et_quest_cam_uids.txt", "w") as f:
            f.write(r.stdout or "")
    except Exception as e:
        log("Kameraliste nicht lesbar: %r" % e)


def camera_loop():
    global CAM_PROC, CAM_UID_ACTIVE, CAM_SLOTS_ACTIVE
    if SIM:
        return
    refresh_camera_list()
    slots = choose_camera_slots()
    CAM_SLOTS_ACTIVE = slots
    CAM_UID_ACTIVE = slots[1]
    log("3-Kamera-Leiste fuer Quest-HUD (L | KOPF | R): %s" % (slots,))
    if all(s == "-" for s in slots):
        log("Keine E.T.-Kameras gefunden")
        return
    if not ensure_cam_binary():
        return
    while not STOP.is_set():
        try:
            if camera_wanted():
                _touch(CAM_DEMAND)
            if CAM_PROC is None or CAM_PROC.poll() is not None:
                if CAM_PROC is not None:
                    log("Kamera-Streamer beendet (exit %s), Neustart" % CAM_PROC.returncode)
                CAM_PROC = subprocess.Popen(
                    [CAM_STREAM_BIN, CAM_LATEST, CAM_DEMAND, slots[0], slots[1], slots[2]],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
        except Exception as e:
            log("camera loop: %r" % e)
        STOP.wait(1.0)
    if CAM_PROC is not None and CAM_PROC.poll() is None:
        try:
            CAM_PROC.terminate()
        except Exception:
            pass


def read_latest_jpeg():
    try:
        st = os.stat(CAM_LATEST)
        if time.time() - st.st_mtime > 3.0:
            return None
        with open(CAM_LATEST, "rb") as f:
            data = f.read()
        if len(data) > 100 and data[:2] == b"\xff\xd8":
            return data
    except OSError:
        return None
    return None



def voltage_loop():
    while not STOP.is_set():
        try:
            TELEOP.probe_voltage()
        except Exception as e:
            log("voltage probe error: %r" % e)
        STOP.wait(3.0)


# ----------------------------------------------------------------------------- certificate
def lan_ip():
    for iface in ("en0", "en1"):
        try:
            out = subprocess.run(["ipconfig", "getifaddr", iface], capture_output=True, text=True, timeout=3)
            ip = out.stdout.strip()
            if ip:
                return ip
        except Exception:
            pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.2.1", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def ensure_cert(ip):
    marker = CERT_PATH + ".ip"
    try:
        if os.path.exists(CERT_PATH) and os.path.exists(KEY_PATH) and open(marker).read().strip() == ip:
            chk = subprocess.run(["/usr/bin/openssl", "x509", "-in", CERT_PATH, "-noout", "-checkend", "86400"],
                                 capture_output=True)
            if chk.returncode == 0:
                return
    except Exception:
        pass
    cmd = ["/usr/bin/openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825",
           "-keyout", KEY_PATH, "-out", CERT_PATH, "-subj", "/CN=et-quest-%s" % ip,
           "-addext", "subjectAltName=IP:%s,DNS:localhost,IP:127.0.0.1" % ip]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        # older LibreSSL without -addext: use a config file
        cfg = "/tmp/et_quest_openssl.cnf"
        with open(cfg, "w") as f:
            f.write("[req]\ndistinguished_name=dn\nx509_extensions=ext\nprompt=no\n[dn]\nCN=et-quest-%s\n"
                    "[ext]\nsubjectAltName=IP:%s,DNS:localhost,IP:127.0.0.1\n" % (ip, ip))
        r = subprocess.run(["/usr/bin/openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825",
                            "-keyout", KEY_PATH, "-out", CERT_PATH, "-config", cfg], capture_output=True, text=True)
        if r.returncode != 0:
            raise SystemExit("openssl failed: " + r.stderr)
    os.chmod(KEY_PATH, 0o600)
    with open(marker, "w") as f:
        f.write(ip)
    log("Zertifikat erstellt fuer IP %s" % ip)


# ----------------------------------------------------------------------------- websocket
def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("closed")
        buf += chunk
    return buf


def ws_send(sock, payload, opcode=0x1):
    if isinstance(payload, str):
        payload = payload.encode("utf-8")
    n = len(payload)
    hdr = bytes([0x80 | opcode])
    if n < 126:
        hdr += bytes([n])
    elif n < 65536:
        hdr += bytes([126]) + struct.pack(">H", n)
    else:
        hdr += bytes([127]) + struct.pack(">Q", n)
    sock.sendall(hdr + payload)


def ws_recv(sock):
    """Return (opcode, payload). Handles fragmentation."""
    data = b""
    first_op = None
    while True:
        b1, b2 = recv_exact(sock, 2)
        fin = b1 & 0x80
        op = b1 & 0x0F
        masked = b2 & 0x80
        ln = b2 & 0x7F
        if ln == 126:
            ln = struct.unpack(">H", recv_exact(sock, 2))[0]
        elif ln == 127:
            ln = struct.unpack(">Q", recv_exact(sock, 8))[0]
        if ln > 1_000_000:
            raise ConnectionError("frame too big")
        mask = recv_exact(sock, 4) if masked else None
        payload = recv_exact(sock, ln) if ln else b""
        if mask:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        if op >= 0x8:
            return op, payload
        if op != 0:
            first_op = op
        data += payload
        if fin:
            return first_op, data


def handle_ws(sock, conn_id, addr=None):
    global WS_CLIENTS
    sock.settimeout(5.0)
    TELEOP_LOCAL = TELEOP
    last_status = 0.0
    send_lock = threading.Lock()
    with WS_CLIENTS_LOCK:
        WS_CLIENTS += 1
        WS_PEERS[conn_id] = {"sock": sock, "addr": addr, "evicted": False}
        WS_SEND_LOCKS[sock] = send_lock
    try:
        ws_send(sock, json.dumps({"type": "hello", "status": TELEOP_LOCAL.status()}))
        while not STOP.is_set():
            try:
                op, payload = ws_recv(sock)
            except socket.timeout:
                # no data: control loop watchdog handles safety; keep sending status
                op, payload = None, b""
            except (ssl.SSLWantReadError,):
                continue
            if op == 0x8:
                break
            if op == 0x9:
                with send_lock:
                    ws_send(sock, payload, 0xA)
            elif op == 0x1:
                rx_mono = time.perf_counter()
                try:
                    msg = json.loads(payload.decode("utf-8"))
                except Exception:
                    msg = None
                if isinstance(msg, dict):
                    TELEOP_LOCAL.handle_input(conn_id, msg, rx_mono)
            now = time.time()
            # ~15 Hz status while LIVE and a trigger is pressed (snappy haptics), else ~5 Hz
            interval = 0.2
            try:
                st = TELEOP_LOCAL
                if st.mode == "live" and any(st.arms[sd].grip_trig > GRIPPER_TRIGGER_ON for sd in ("left", "right")):
                    interval = 1.0 / 15.0
            except Exception:
                interval = 0.2
            if now - last_status > interval:
                last_status = now
                with send_lock:
                    ws_send(sock, json.dumps({"type": "status", "status": TELEOP_LOCAL.status()}))
    except (ConnectionError, OSError, ssl.SSLError):
        pass
    finally:
        with WS_CLIENTS_LOCK:
            WS_CLIENTS = max(0, WS_CLIENTS - 1)
            info = WS_PEERS.pop(conn_id, None)
            WS_SEND_LOCKS.pop(sock, None)
        if info and info.get("evicted"):
            # Replaced by the tab the user is actually using: never a safety stop.
            with TELEOP_LOCAL.lock:
                if TELEOP_LOCAL.owner is conn_id:
                    TELEOP_LOCAL.owner = None
        else:
            TELEOP_LOCAL.disconnect(conn_id)
        try:
            sock.close()
        except OSError:
            pass


# ----------------------------------------------------------------------------- HTTP
def http_response(sock, code, ctype, body, keep=False):
    if isinstance(body, str):
        body = body.encode("utf-8")
    reason = {200: "OK", 404: "Not Found", 405: "Method Not Allowed", 503: "Service Unavailable"}.get(code, "OK")
    hdr = ("HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %d\r\nCache-Control: no-store, no-cache, must-revalidate\r\nPragma: no-cache\r\n"
           "Connection: %s\r\n\r\n" % (code, reason, ctype, len(body), "keep-alive" if keep else "close"))
    sock.sendall(hdr.encode("ascii") + body)


def read_http_head(sock):
    buf = b""
    sock.settimeout(10.0)
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            return None
        buf += chunk
        if len(buf) > 65536:
            return None
    return buf


def handle_client(raw, addr, ctx):
    sock = None
    try:
        raw.settimeout(10.0)
        try:
            raw.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        sock = ctx.wrap_socket(raw, server_side=True)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        # v5: HTTP/1.1 keep-alive loop (camera preview reuses one TLS connection)
        served = 0
        while served < 2000 and not STOP.is_set():
            head = read_http_head(sock)
            if not head:
                sock.close()
                return
            served += 1
            keep = _serve_http(sock, head, addr)
            if not keep:
                break
        sock.close()
    except (ssl.SSLError, OSError, socket.timeout):
        try:
            (sock or raw).close()
        except OSError:
            pass
    except Exception as e:
        log("client error %s: %r" % (addr, e))
        try:
            (sock or raw).close()
        except OSError:
            pass


def _client_wants_keep_alive(version, headers):
    conn = headers.get("connection", "").lower()
    if "close" in conn:
        return False
    if version == "HTTP/1.0":
        return "keep-alive" in conn
    return True


def _serve_http(sock, head, addr):
    """Serve one HTTP request. Returns True if the connection may be kept alive."""
    lines = head.split(b"\r\n")
    try:
        method, target, version = lines[0].decode("latin-1").split(" ", 2)
    except ValueError:
        return False
    headers = {}
    for ln in lines[1:]:
        if b":" in ln:
            k, v = ln.split(b":", 1)
            headers[k.strip().lower().decode("latin-1")] = v.strip().decode("latin-1")
    keep = _client_wants_keep_alive(version.strip(), headers)
    path = urlsplit(target).path
    if (headers.get("upgrade", "").lower() == "websocket" and "sec-websocket-key" in headers):
        if path != "/ws":
            http_response(sock, 404, "text/plain", "not found", keep=False)
            return False
        key = headers["sec-websocket-key"]
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("ascii")).digest()).decode("ascii")
        sock.sendall(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                      "Sec-WebSocket-Accept: %s\r\n\r\n" % accept).encode("ascii"))
        log("Quest/WebSocket verbunden: %s" % (addr,))
        handle_ws(sock, sock, addr)
        log("WebSocket getrennt: %s" % (addr,))
        return False
    if method != "GET":
        http_response(sock, 405, "text/plain", "method not allowed", keep=keep)
    elif path in ("/", "/index.html"):
        http_response(sock, 200, "text/html; charset=utf-8", render_page(), keep=keep)
    elif path == "/status":
        http_response(sock, 200, "application/json", json.dumps(TELEOP.status()), keep=keep)
    elif path == "/cam.jpg":
        global LAST_CAM_REQUEST
        LAST_CAM_REQUEST = time.time()
        _touch(CAM_DEMAND)
        data = read_latest_jpeg()
        if data is None:
            # give the streamer a moment on the first request
            deadline = time.time() + 1.6
            while data is None and time.time() < deadline:
                time.sleep(0.15)
                data = read_latest_jpeg()
        if data is None:
            http_response(sock, 503, "text/plain", "camera unavailable", keep=keep)
        else:
            http_response(sock, 200, "image/jpeg", data, keep=keep)
    else:
        http_response(sock, 404, "text/plain", "not found", keep=keep)
    return keep

def render_page():
    if TELEOP is None:
        return PAGE
    with TELEOP.lock:
        live = TELEOP.mode == "live" and TELEOP.live_hw
        message = TELEOP.message
    if not live:
        if message.startswith("LIVE nicht moeglich"):
            return PAGE.replace('<div id="note">…</div>',
                                '<div id="note">%s</div>' % html.escape(message), 1)
        return PAGE
    page = PAGE.replace('<span id="mode" class="big test">TESTMODUS</span>',
                        '<span id="mode" class="big live">LIVE-STEUERUNG</span>', 1)
    page = page.replace('<div id="note">…</div>', '<div id="note">%s</div>' % html.escape(message), 1)
    page = page.replace('<button id="btnReady" disabled', '<button id="btnReady"', 1)
    page = page.replace('<button id="btnPark" disabled', '<button id="btnPark"', 1)
    page = page.replace('<b>Bedienung:</b> Start immer im <b>TESTMODUS</b> (nichts bewegt sich). LIVE per Button oder <b>A/X 1 s halten</b>.',
                        '<b>Bedienung:</b> <b>LIVE-STEUERUNG</b> ist aktiv. Nach einem Stopp LIVE per Button oder <b>A/X 1 s halten</b> erneut aktivieren.', 1)
    return page


PAGE = r"""<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>E.T. — Meta Quest 3S Steuerung</title>
<style>
  body { margin:0; font-family:-apple-system,Helvetica,Arial,sans-serif; background:#0f1420; color:#eef; }
  #hud { padding:18px; max-width:1100px; margin:auto; }
  h1 { font-size:34px; margin:6px 0 12px; }
  .row { display:flex; flex-wrap:wrap; gap:12px; margin:10px 0; }
  .card { background:#1b2336; border-radius:14px; padding:14px 18px; flex:1 1 280px; font-size:20px; }
  .big { font-size:26px; font-weight:700; }
  button { font-size:26px; padding:18px 26px; border-radius:16px; border:0; margin:6px; color:#fff; font-weight:700; }
  #btnVR { background:#2d7ff9; font-size:32px; padding:24px 36px; }
  #btnLive { background:#1f9d55; }
  #btnTest { background:#555f77; }
  #btnStop { background:#d7263d; font-size:32px; padding:24px 36px; }
  button.spd { font-size:22px; padding:12px 18px; opacity:0.65; }
  button.spd.active { opacity:1; outline:4px solid #fff; }
  .test { color:#ffd166; } .live { color:#5dff9b; } .bad { color:#ff6b6b; } .ok { color:#5dff9b; }
  pre { font-size:18px; white-space:pre-wrap; margin:4px 0; }
  #note { font-size:20px; color:#bcd; }
  #liveError { display:none; margin:14px 0; padding:18px 22px; border-radius:16px; background:#7a1020; color:#fff; font-size:28px; font-weight:800; line-height:1.35; }
  canvas#xr { display:none; }
  #camPreview { width:100%; max-width:640px; border-radius:12px; background:#000; min-height:180px; display:block; }
  #camState { font-size:18px; color:#bcd; margin-top:6px; }
</style>
</head>
<body>
<div id="hud">
  <h1>E.T. — Meta Quest 3S Steuerung</h1>
  <div id="ver" style="font-size:18px;color:#9fb3d1">et_quest_teleop v5 (26.12.2026)</div>
  <div id="lat" style="font-size:18px;color:#9fb3d1">Latenz: –</div>
  <div class="row">
    <div class="card">Verbindung: <span id="conn" class="big bad">nicht verbunden</span></div>
    <div class="card">Modus: <span id="mode" class="big test">TESTMODUS</span></div>
    <div class="card">E.T. Spannung: <span id="volt" class="big">…</span></div>
  </div>
  <div id="liveError"></div>
  <div id="note">…</div>
  <div class="row">
    <button id="btnVR">VR / Passthrough starten</button>
    <button id="btnLive">LIVE-STEUERUNG aktivieren</button>
    <button id="btnTest">Zurück in TESTMODUS</button>
    <button id="btnStop">NOT-AUS / STOP</button>
    <button id="btnReady" disabled style="background:#2a7f8f">Arbeits-Pose</button>
    <button id="btnPark" disabled style="background:#7a5fb0">Startpose</button>
  </div>
  <div class="row" id="speedRow">
    <button id="btnSanft" class="spd" data-speed="sanft" style="background:#3d6b4f">Tempo Sanft</button>
    <button id="btnNormal" class="spd" data-speed="normal" style="background:#2d7ff9">Tempo Normal (v5)</button>
    <button id="btnSchnell" class="spd" data-speed="schnell" style="background:#b06a2a">Tempo Schnell</button>
  </div>
  <div class="row">
    <div class="card"><b>Linker Controller</b><pre id="cl">–</pre></div>
    <div class="card"><b>Rechter Controller</b><pre id="cr">–</pre></div>
    <div class="card"><b>E.T. 3-Kamera-Leiste (L | Kopf | R)</b><img id="camPreview" alt="3-Kamera-Leiste"><div id="camState">Kameras werden geladen …</div><div id="gripPct" class="big">Greifer L: – | R: –</div></div>
  </div>
  <div class="card" id="help">
    <b>Bedienung:</b> Start immer im <b>TESTMODUS</b> (nichts bewegt sich). LIVE per Button oder <b>A/X 1 s halten</b>.
    <b>GRIP halten</b> = Arm folgt der Hand (loslassen = Arm hält). <b>Trigger = Greifer</b> (Zeigefinger: drücken = zu, loslassen = auf).
    <b>Linker Stick</b> = fahren/drehen. <b>Kopf</b> folgt deiner Kopfbewegung; <b>rechter Stick</b> = Kopf-Feinjustierung. <b>B / Y</b> = NOT-AUS.
    <div id="fallback"></div>
  </div>
</div>
<canvas id="xr"></canvas>
<script>
(function(){
  var ws = null, wsOk = false, status = null;
  var replaced = false, pendingEvent = null;
  var pendingCmd = null, sessionEnd = false;
  var session = null, refSpace = null, gl = null;
  var hudCanvas = document.createElement('canvas'); hudCanvas.width = 768; hudCanvas.height = 192;
  var hctx = hudCanvas.getContext('2d');
  var hudTex = null, prog = null, quad = null, texLoc = null;
  var local = {left:null, right:null};
  var holdStart = {live:0}, prevBtn = {};
  var xrMode = '';
  var headQ = null;
  var camImg = null, camOk = false, vrStarting = false;

  function $(id){ return document.getElementById(id); }
  function connect(){
    ws = new WebSocket('wss://' + location.host + '/ws');
    ws.onopen = function(){ wsOk = true; if (!session || pendingCmd) sendState(); };
    ws.onclose = function(){ wsOk = false; if (!replaced) setTimeout(connect, 1000); };
    ws.onerror = function(){ try{ ws.close(); }catch(e){} };
    ws.onmessage = function(ev){
      try {
        var m = JSON.parse(ev.data);
        if (m.type === 'evicted') {
          // 27.12.: another tab took over. Do not reconnect, so this stale tab cannot steal control back.
          replaced = true;
          try { ws.close(); } catch(e){}
          $('note').textContent = 'Diese Seite wurde durch einen neueren Quest-Tab ersetzt. Bitte diesen Tab schliessen.';
          return;
        }
        if (m.status) { status = m.status; render(); }
      } catch(e){}
    };
  }
  connect();

  function fmtCtrl(c, s){
    if (!c) return 'nicht erkannt';
    var p = c.p ? c.p.map(function(v){return v.toFixed(2);}).join(', ') : '–';
    return 'Position: ' + p + '\nGrip: ' + c.grip.toFixed(2) + '   Trigger: ' + c.trigger.toFixed(2) +
           '\nStick: ' + c.stick[0].toFixed(2) + ' / ' + c.stick[1].toFixed(2) +
           (s && s.engaged ? '\nARM FOLGT' : '');
  }
  function render(){
    $('conn').textContent = wsOk ? 'WSS Verbunden' : 'nicht verbunden';
    $('conn').className = 'big ' + (wsOk ? 'ok' : 'bad');
    if (!status) return;
    var live = status.mode === 'live';
    $('mode').textContent = live ? 'LIVE-STEUERUNG' : 'TESTMODUS';
    $('btnLive').disabled = false;
    $('btnLive').textContent = live ? 'LIVE-STEUERUNG aktiv' : 'LIVE-STEUERUNG aktivieren';
    $('mode').className = 'big ' + (live ? 'live' : 'test');
    if ($('btnReady')) $('btnReady').disabled = !live;
    if ($('btnPark')) $('btnPark').disabled = !live;
    var v = status.volts || {}, p = status.ports || {};
    function vs(side){
      if (!p[side]) return 'USB fehlt';
      return (v[side] === null || v[side] === undefined) ? 'keine Antwort' : v[side].toFixed(1) + 'V';
    }
    var okp = p.left && p.right && v.left >= 9 && v.right >= 9;
    $('volt').textContent = 'Links: ' + vs('left') + ' | Rechts: ' + vs('right');
    $('volt').className = 'big ' + (okp ? 'ok' : 'bad');
    var msg = status.message || '';
    if (!okp) msg += ' — ' + (status.power_hint || '');
    $('note').textContent = msg + (status.sim ? ' [SIMULATION]' : '');
    var lat = status.latency || {};
    if ($('lat')) {
      var rx = (lat.rx_to_serial_ms === null || lat.rx_to_serial_ms === undefined) ? '–' : Number(lat.rx_to_serial_ms).toFixed(1) + ' ms';
      var sw = (lat.serial_write_ms === null || lat.serial_write_ms === undefined) ? '–' : Number(lat.serial_write_ms).toFixed(2) + ' ms';
      $('lat').textContent = 'Latenz Quest→Servo: ' + rx + '   Bus-Schreiben: ' + sw + '   Takt: ' + (lat.control_hz || 0) + ' Hz   Tempo: ' + (status.speed_label || '');
    }
    if (status.speed_preset) markSpeed(status.speed_preset);
    var err = $('liveError');
    if (err) {
      var failed = !live && /LIVE nicht moeglich/.test(status.message || '');
      err.style.display = failed ? 'block' : 'none';
      err.textContent = failed ? (status.message || '') : '';
    }
    var L = local.left, R = local.right;
    $('cl').textContent = L ? fmtCtrl(L, status.left) : fmtCtrl(status.left, status.left);
    $('cr').textContent = R ? fmtCtrl(R, status.right) : fmtCtrl(status.right, status.right);
    var gL = L || status.left, gR = R || status.right;
    if ($('gripPct')) $('gripPct').textContent = 'Trigger = Greifer   Greifer L: ' + gripPct(gL) + ' | R: ' + gripPct(gR);
  }
  setInterval(render, 250);

  function sendCmd(c){
    pendingCmd = c;
    if (ws && ws.readyState === 1) {
      sendState();
    } else {
      $('note').textContent = 'Verbindung getrennt – Befehl wird nach dem Wiederverbinden gesendet.';
    }
  }
  // Keep the displayed mode current even when the headset pauses the page's WebSocket traffic.
  setInterval(function(){
    if (ws && ws.readyState === 1) return;
    fetch('/status', {cache:'no-store'}).then(function(r){ return r.json(); }).then(function(s){
      status = s; render();
    }).catch(function(){});
  }, 1000);
  $('btnLive').onclick = function(){ sendCmd('live'); };
  $('btnTest').onclick = function(){ sendCmd('test'); };
  $('btnStop').onclick = function(){ sendCmd('estop'); };
  $('btnReady').onclick = function(){ sendCmd('ready'); };
  $('btnPark').onclick = function(){ sendCmd('park'); };
  var speedChoice = null;
  try {
    var qp = new URLSearchParams(location.search).get('speed');
    if (qp) speedChoice = String(qp).toLowerCase();
  } catch (e) {}
  var spdBtns = document.querySelectorAll('button.spd');
  for (var si = 0; si < spdBtns.length; si++) {
    spdBtns[si].onclick = function(){ speedChoice = this.getAttribute('data-speed'); sendCmd('speed_' + speedChoice); };
  }
  function markSpeed(name){
    for (var i = 0; i < spdBtns.length; i++) {
      var on = spdBtns[i].getAttribute('data-speed') === name;
      spdBtns[i].className = on ? 'spd active' : 'spd';
    }
  }

  function stickOf(gp){
    if (!gp || !gp.axes) return [0,0];
    var a = gp.axes;
    if (a.length >= 4) {
      if (Math.abs(a[2]||0) < 0.001 && Math.abs(a[3]||0) < 0.001 && (Math.abs(a[0]||0) > 0.001 || Math.abs(a[1]||0) > 0.001)) return [a[0]||0, a[1]||0];
      return [a[2]||0, a[3]||0];
    }
    return [a[0]||0, a[1]||0];
  }
  function btn(gp, i){ return gp && gp.buttons && gp.buttons[i] ? gp.buttons[i] : null; }
  function val(b){ return b ? (b.value !== undefined ? b.value : (b.pressed ? 1 : 0)) : 0; }
  function pressed(b){ return !!(b && (b.pressed || b.value > 0.5)); }

  function readSources(frame){
    var out = {left:null, right:null};
    if (!session) return out;
    var srcs = session.inputSources;
    for (var i = 0; i < srcs.length; i++){
      var s = srcs[i];
      if (s.handedness !== 'left' && s.handedness !== 'right') continue;
      var gp = s.gamepad;
      var space = s.gripSpace || s.targetRaySpace;
      var pose = (frame && space && refSpace) ? frame.getPose(space, refSpace) : null;
      var c = {
        grip: val(btn(gp,1)), grip_btn: pressed(btn(gp,1)), trigger: val(btn(gp,0)),
        stick: stickOf(gp),
        a: pressed(btn(gp,4)), b: pressed(btn(gp,5)),
        p: pose ? [pose.transform.position.x, pose.transform.position.y, pose.transform.position.z] : null,
        q: pose ? [pose.transform.orientation.x, pose.transform.orientation.y, pose.transform.orientation.z, pose.transform.orientation.w] : null
      };
      out[s.handedness] = c;
    }
    return out;
  }

  function checkButtons(inp){
    var L = inp.left, R = inp.right;
    var bStop = (L && L.b) || (R && R.b);
    if (bStop && !prevBtn.stop) sendCmd('estop');
    prevBtn.stop = bStop;
    var bLive = (L && L.a) || (R && R.a);
    if (bLive) {
      if (!holdStart.live) holdStart.live = performance.now();
      else if (performance.now() - holdStart.live > 1000 && !prevBtn.liveSent) { sendCmd('live'); prevBtn.liveSent = true; }
    } else { holdStart.live = 0; prevBtn.liveSent = false; }
  }

  var hapticLast = {left: 0, right: 0};
  function pulseHaptics(){
    try {
      if (!session || !status || status.mode !== 'live') return;
      var ma = status.grip_ma || {}, ct = status.grip_contact || {};
      var srcs = session.inputSources, now = performance.now();
      for (var i = 0; i < srcs.length; i++){
        var src = srcs[i], side = src.handedness;
        if (side !== 'left' && side !== 'right') continue;
        var m = Number(ma[side] || 0);
        if (!(m >= 100 || ct[side] === true)) continue;
        if (now - hapticLast[side] < 60) continue;
        hapticLast[side] = now;
        try {
          var h = src.gamepad && src.gamepad.hapticActuators && src.gamepad.hapticActuators[0];
          if (h && typeof h.pulse === 'function') {
            var inten = 0.08 + Math.max(0, Math.min(1, (m - 100) / 800)) * 0.52;
            h.pulse(inten, 60);
          }
        } catch (_) {}
      }
    } catch (_) {}
  }
  function gripPct(c){
    if (!c) return '–';
    return Math.round(Math.max(0, Math.min(1, c.trigger || 0)) * 100) + '%';
  }
  function pollCam(){
    var im = new Image();
    im.onload = function(){
      camImg = im; camOk = true;
      var prev = $('camPreview');
      if (prev) prev.src = im.src;
      if ($('camState')) $('camState').textContent = 'Kopfkamera live';
      setTimeout(pollCam, 120);
    };
    im.onerror = function(){
      camOk = false;
      if ($('camState')) $('camState').textContent = 'Kopfkamera gerade nicht verfügbar (Steuerung läuft trotzdem)';
      setTimeout(pollCam, 1000);
    };
    im.src = '/cam.jpg?t=' + Date.now();
  }
  pollCam();

  function sendState(){
    if (!ws || ws.readyState !== 1) return;
    // v5: latest-frame-wins. If the socket is backed up, skip this pose frame (commands still go out).
    if (ws.bufferedAmount > 1024 && !pendingCmd && !sessionEnd) return;
    var m = {type:'state', left: local.left, right: local.right, xr: !!session, tc: Math.round(performance.now())};
    if (headQ) m.head = {q: headQ};
    if (pendingCmd) { m.cmd = pendingCmd; pendingCmd = null; }
    if (sessionEnd) { m.session_end = true; sessionEnd = false; }
    if (speedChoice) m.speed = speedChoice;
    if (session) m.xr_active = true;
    if (pendingEvent) { m.event = pendingEvent.name; if (pendingEvent.detail) m.detail = pendingEvent.detail; pendingEvent = null; }
    ws.send(JSON.stringify(m));
  }
  function sendEvent(name, detail){
    pendingEvent = {name: name, detail: detail || null};
    if (ws && ws.readyState === 1) sendState();
  }
  // Heartbeat also outside XR (page buttons, watchdog keep-alive)
  setInterval(function(){ if (!session && !document.hidden) { local.left = null; local.right = null; sendState(); } }, 100);

  function drawHud(){
    var W = 768, H = 192, camH = 144;
    hctx.clearRect(0, 0, W, H);
    // Compact 3-camera strip (L | KOPF | R)
    hctx.fillStyle = 'rgba(8, 12, 22, 0.84)';
    hctx.fillRect(0, 0, W, camH);
    if (camOk && camImg && camImg.width) {
      try { hctx.drawImage(camImg, 0, 0, W, camH); } catch(e) {}
    } else {
      hctx.fillStyle = '#8fa3bf';
      hctx.font = 'bold 22px sans-serif';
      hctx.fillText('Kameras werden geladen …', 240, 80);
    }
    // Tiny corner labels for L | KOPF | R
    var labels = ['L', 'KOPF', 'R'];
    hctx.font = 'bold 16px sans-serif';
    for (var i = 0; i < 3; i++) {
      var lx = i * 256 + 6;
      var lw = labels[i].length * 11 + 14;
      hctx.fillStyle = 'rgba(0, 0, 0, 0.55)';
      hctx.fillRect(lx, 6, lw, 22);
      hctx.fillStyle = '#eef4ff';
      hctx.fillText(labels[i], lx + 7, 22);
    }
    // Thin frame around camera strip
    hctx.strokeStyle = 'rgba(120, 160, 220, 0.45)';
    hctx.lineWidth = 2;
    hctx.strokeRect(1, 1, W - 2, camH - 2);

    // Tiny minimal 1-line status pill directly underneath
    var live = status && status.mode === 'live';
    var v = status ? status.volts || {} : {}, p = status ? status.ports || {} : {};
    function vs(s){ if (!p[s]) return 'USB?'; return (v[s]==null) ? '--V' : v[s].toFixed(1)+'V'; }
    hctx.fillStyle = 'rgba(8, 12, 22, 0.78)';
    hctx.fillRect(0, camH + 4, W, H - camH - 4);
    var failed = !live && status && /LIVE nicht moeglich/.test(status.message || '');
    hctx.fillStyle = failed ? '#ff6b6b' : (live ? '#5dff9b' : '#ffd166');
    hctx.font = 'bold 22px sans-serif';
    var pill;
    var lat = status && status.latency ? status.latency : null;
    var latTxt = '';
    if (lat && lat.rx_to_serial_ms !== null && lat.rx_to_serial_ms !== undefined) {
      latTxt = '   ' + Number(lat.rx_to_serial_ms).toFixed(0) + 'ms ' + Math.round(lat.control_hz || 0) + 'Hz';
    }
    if (failed) {
      var why = (status.message || '').replace(/^LIVE nicht moeglich:\s*/, '');
      pill = '○ TEST · ' + why;
    } else {
      pill = (live ? '● LIVE' : '○ TEST') + '   L ' + vs('left') + '  |  R ' + vs('right') +
             '   Greifer L ' + gripPct(local.left) + '  R ' + gripPct(local.right) + latTxt;
    }
    // Fit the reason into the pill so the headset shows why LIVE stayed off.
    var size = 22;
    while (size > 13 && hctx.measureText(pill).width > W - 24) { size -= 1; hctx.font = 'bold ' + size + 'px sans-serif'; }
    hctx.fillText(pill, 12, camH + 34);
  }

  function initGL(canvas){
    gl = canvas.getContext('webgl', {alpha:true, antialias:true, premultipliedAlpha:false});
    if (!gl) return;
    var vs = 'attribute vec2 p; varying vec2 uv; void main(){ uv = vec2(p.x*0.5+0.5, 0.5-p.y*0.5); gl_Position = vec4(p*0.6, 0.0, 1.0); }';
    // Compact upper-right 3-cam strip in comfortable Quest FOV (center Passthrough completely free!)
    // v4.2: horizontally centered (x -0.34..+0.34), v4.3: y center -0.42 (y -0.505..-0.335)
    vs = 'attribute vec2 p; varying vec2 uv; void main(){ uv = vec2(p.x*0.5+0.5, 0.5-p.y*0.5); gl_Position = vec4(p.x*0.34, p.y*0.085 - 0.42, 0.0, 1.0); }';
    var fs = 'precision mediump float; varying vec2 uv; uniform sampler2D t; void main(){ gl_FragColor = texture2D(t, uv); }';
    function sh(type, src){ var s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s; }
    prog = gl.createProgram(); gl.attachShader(prog, sh(gl.VERTEX_SHADER, vs)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, fs)); gl.linkProgram(prog);
    quad = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, quad);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1,-1, 1,-1, -1,1, -1,1, 1,-1, 1,1]), gl.STATIC_DRAW);
    hudTex = gl.createTexture();
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  }
  function drawHudGL(){
    if (!gl || !prog) return;
    drawHud();
    gl.bindTexture(gl.TEXTURE_2D, hudTex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, hudCanvas);
    gl.useProgram(prog);
    gl.bindBuffer(gl.ARRAY_BUFFER, quad);
    var loc = gl.getAttribLocation(prog, 'p');
    gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
    gl.drawArrays(gl.TRIANGLES, 0, 6);
  }

  function onFrame(t, frame){
    if (!session) return;
    session.requestAnimationFrame(onFrame);
    var inp = readSources(frame);
    local.left = inp.left; local.right = inp.right;
    var vpPose = frame.getViewerPose(refSpace);
    if (vpPose && vpPose.transform && vpPose.transform.orientation) {
      var o = vpPose.transform.orientation;
      headQ = [o.x, o.y, o.z, o.w];
    }
    checkButtons(inp);
    sendState();
    pulseHaptics();
    var layer = session.renderState.baseLayer;
    if (gl && layer) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
      gl.clearColor(0,0,0,0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      var pose = vpPose;
      if (pose) {
        for (var i = 0; i < pose.views.length; i++){
          var vp = layer.getViewport(pose.views[i]);
          gl.viewport(vp.x, vp.y, vp.width, vp.height);
          drawHudGL();
        }
      }
    }
  }

  $('btnVR').onclick = async function(){
    sendEvent('vr_click');
    if (session || vrStarting) {
      $('fallback').textContent = 'VR läuft bereits.';
      return;
    }
    if (!navigator.xr) { $('fallback').textContent = 'WebXR nicht verfügbar – bitte im Meta Quest Browser öffnen. (2D-Testansicht aktiv)'; return; }
    vrStarting = true;
    $('btnVR').disabled = true;
    var opts = { optionalFeatures: ['local-floor','bounded-floor'] };
    try {
      try { session = await navigator.xr.requestSession('immersive-ar', opts); xrMode = 'immersive-ar (Passthrough)'; }
      catch (e1) {
        if (session) throw e1;
        session = await navigator.xr.requestSession('immersive-vr', opts); xrMode = 'immersive-vr';
      }
    } catch (e) {
      var msg = (e && e.message) ? e.message : String(e);
      if (/already an active/i.test(msg)) msg = 'VR läuft bereits. Bitte die Seite neu laden, falls das Bild hängt.';
      $('fallback').textContent = 'VR konnte nicht gestartet werden: ' + msg;
      sendEvent('vr_error', msg);
      session = null; vrStarting = false; $('btnVR').disabled = false; return;
    }
    vrStarting = false;
    var canvas = $('xr');
    initGL(canvas);
    try { await gl.makeXRCompatible(); } catch(e){}
    session.updateRenderState({ baseLayer: new XRWebGLLayer(session, gl, {alpha:true}) });
    try { refSpace = await session.requestReferenceSpace('local-floor'); }
    catch(e){ refSpace = await session.requestReferenceSpace('local'); }
    session.addEventListener('end', function(){ session = null; headQ = null; vrStarting = false; $('btnVR').disabled = false; sessionEnd = true; sendCmd('estop'); local.left = null; local.right = null; sendState(); });
    local.left = null; local.right = null;
    pendingEvent = {name: 'xr_start', detail: null};
    sendCmd('live');
    session.requestAnimationFrame(onFrame);
    $('fallback').textContent = 'VR aktiv: ' + xrMode;
  };

  if (!navigator.xr) {
    $('fallback').textContent = 'Hinweis: Kein WebXR in diesem Browser – 2D-Testansicht. Auf der Quest im Meta Quest Browser öffnen.';
  } else {
    navigator.xr.isSessionSupported('immersive-ar').then(function(ok){
      if (!ok) $('fallback').textContent = 'Hinweis: immersive-ar nicht unterstützt, es wird VR genutzt.';
    }).catch(function(){});
  }
})();
</script>
</body>
</html>
"""


def main():
    global SIM, TELEOP
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--live", action="store_true", help="start directly in LIVE mode after voltage and safety checks")
    args = ap.parse_args()
    SIM = args.sim
    TELEOP = Teleop()

    ip = lan_ip()
    ensure_cert(ip)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(CERT_PATH, KEY_PATH)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(32)
    srv.settimeout(1.0)

    def on_sig(signum, frame):
        STOP.set()
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    try:
        if args.live and not STOP.is_set():
            with TELEOP.lock:
                TELEOP.awaiting_first_input = True
            if TELEOP.go_live():
                log("Start im LIVE-MODUS - Arme folgen nur, solange GRIP gehalten wird.")
            else:
                with TELEOP.lock:
                    TELEOP.awaiting_first_input = False
                log("LIVE-Start fehlgeschlagen; Server bleibt im TESTMODUS.")
        threading.Thread(target=TELEOP.control_loop, daemon=True).start()
        threading.Thread(target=voltage_loop, daemon=True).start()
        threading.Thread(target=camera_loop, daemon=True).start()
        log("%s laeuft%s" % (VERSION, " (SIMULATION)" if SIM else ""))
        log("Quest Browser: https://%s:%d   (WSS auf gleichem Port: wss://%s:%d/ws)" % (ip, args.port, ip, args.port))
        if not args.live:
            log("Start im TESTMODUS - keine Servo-Bewegung.")
        while not STOP.is_set():
            try:
                raw, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError as e:
                if e.errno == errno.EINTR:
                    continue
                raise
            threading.Thread(target=handle_client, args=(raw, addr, ctx), daemon=True).start()
    finally:
        STOP.set()
        try:
            with TELEOP.lock:
                TELEOP.hw_epoch += 1
                TELEOP.mode = "test"
                do_hw = TELEOP.live_hw
            if do_hw:
                TELEOP.safe_stop_hw()
        finally:
            srv.close()
        log("Server beendet.")


if __name__ == "__main__":
    main()
