#!/usr/bin/env python3
"""
E.T. (XLeRobot) MCP v1 — Pure-Stdlib Python 3.9+ Bridge Client & System 0/1 Safety Sandbox.

Zero third-party dependencies: uses only Python 3.9+ standard library so it runs
natively on both SH-0000-0223 (work laptop, no pip installs) and SH-0000-0052.

Architecture:
- System 2 (LLM via Cloudflare Worker Streamable HTTP MCP)
- System 1 (Local Executor: 9 tools, analytical SO-101 IK, named actions, sequences)
- System 0 (Hard Server-Side Safety Sandbox: refuse-not-clip, voltage check,
            wheels locked, interruptible 20 ms tick loop, torque-off in finally,
            append-only JSONL audit log)
"""

from __future__ import annotations

import argparse
import base64
import datetime
import hashlib
import json
import math
import os
import pathlib
import random
import signal
import socket
import ssl
import struct
import sys
import threading
import time
import urllib.parse
from typing import Any, Callable, Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# System 0 — Exact E.T. (XLeRobot / SO-101) Hardware & Safety Constants
# ---------------------------------------------------------------------------

VERSION = "1.0.0"

# SO-101 2-link analytical IK geometry (meters)
L1 = 0.1159
L2 = 0.1350
D_MAX = 0.2409

# Safe 3D workspace bounds (refuse-not-clip)
WORKSPACE_R_MIN = 0.08
WORKSPACE_R_MAX = 0.235
WORKSPACE_Z_MIN = -0.08
WORKSPACE_Z_MAX = 0.24
WORKSPACE_YAW_MIN_DEG = -75.0
WORKSPACE_YAW_MAX_DEG = 75.0
WRIST_PITCH_MIN_DEG = -80.0
WRIST_PITCH_MAX_DEG = 80.0
WRIST_ROLL_MIN_DEG = -90.0
WRIST_ROLL_MAX_DEG = 90.0

SPEED_MIN = 0.1
SPEED_MAX = 1.0
MAX_SEQUENCE_STEPS = 8
PAUSE_MIN_SEC = 0.1
PAUSE_MAX_SEC = 5.0

TICKS_PER_DEG = 4096.0 / 360.0

# Hard joint tick bounds (strictly inside [200, 3900], tighter per-joint limits)
GLOBAL_TICK_MIN = 200
GLOBAL_TICK_MAX = 3900
JOINT_LIMITS: Dict[int, Tuple[int, int]] = {
    1: (600, 3500),   # Shoulder pan
    2: (700, 3300),   # Shoulder lift
    3: (700, 3400),   # Elbow flex
    4: (700, 3400),   # Wrist pitch
    5: (600, 3500),   # Wrist roll
    6: (1900, 2900),  # Gripper
}

ARM_START_POSE: Dict[int, int] = {
    1: 2049,
    2: 840,
    3: 3052,
    4: 2175,
    5: 1022,
    6: 2051,
}

ARM_READY_POSE: Dict[int, int] = {
    1: 2048,
    2: 1450,
    3: 2450,
    4: 2048,
    5: 2048,
    6: 2720,
}

HEAD_NEUTRAL: Dict[int, int] = {
    7: 2048,
    8: 1850,
}

HEAD_LIMITS: Dict[int, Tuple[int, int]] = {
    7: (1200, 2900),  # Pan
    8: (1550, 2250),  # Tilt
}

HEAD_PAN_DEG_MIN = -45.0
HEAD_PAN_DEG_MAX = 45.0
HEAD_TILT_DEG_MIN = -25.0
HEAD_TILT_DEG_MAX = 30.0

HEAD_PRESETS: Dict[str, Tuple[int, int]] = {
    "center": (2048, 1850),
    "left": (2450, 1850),
    "right": (1646, 1850),
    "up": (2048, 1680),
    "down": (2048, 2050),
}

GRIP_OPEN_POS = 2720
GRIP_CLOSED_POS = 2000
SOFT_GRIP_TORQUE = 380
FULL_TORQUE = 1000
CURRENT_MA_PER_UNIT = 6.5

MIN_VOLTAGE = 10.5
ALLOW_WHEELS = False

TICK_INTERVAL_SEC = 0.020  # 50 Hz interruptible loop
MAX_STEP_PER_TICK = 40     # max ticks per 20 ms tick at speed=1.0

DEFAULT_AUDIT_LOG = "/tmp/et_mcp_audit.jsonl"

VALID_ACTIONS = (
    "wave",
    "high_five",
    "fist_bump",
    "rock_paper_scissors",
    "shrug",
    "bow",
    "clap",
    "point_left",
    "point_right",
    "hold_object",
    "release_object",
    "nod",
    "shake_head",
)

VALID_CAMERAS = ("head", "left_wrist", "right_wrist")


class SafetyViolation(ValueError):
    """Raised by System 0 whenever a requested target violates hard safety bounds."""


def _is_finite_number(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    return math.isfinite(float(val))


def _validate_range(name: str, val: Any, lo: float, hi: float, unit: str = "") -> float:
    if not _is_finite_number(val):
        raise SafetyViolation(
            f"Invalid '{name}': expected finite number, got {val!r}."
        )
    fval = float(val)
    if fval < lo or fval > hi:
        u = f" {unit}" if unit else ""
        raise SafetyViolation(
            f"Refused '{name}'={fval:.4g}{u}: outside safe range [{lo}, {hi}]{u}."
        )
    return fval


# ---------------------------------------------------------------------------
# Pluggable Hardware Adapter Interface (wiring into et_bridge.py takes <20 lines)
# ---------------------------------------------------------------------------

class HardwareAdapter:
    """Abstract hardware interface for E.T. (Left board: Arm+Head, Right board: Arm+Wheels)."""

    mode: str = "live"

    def read_voltage(self, side: str) -> float:
        raise NotImplementedError

    def read_arm_positions(self, arm: str) -> Dict[int, int]:
        raise NotImplementedError

    def read_head_positions(self) -> Dict[int, int]:
        raise NotImplementedError

    def write_arm_positions(self, arm: str, targets: Dict[int, int]) -> None:
        raise NotImplementedError

    def write_head_positions(self, targets: Dict[int, int]) -> None:
        raise NotImplementedError

    def set_torque_enable(self, side: str, servo_ids: List[int], enabled: bool) -> None:
        """Write reg 40 (1=on, 0=off)."""
        raise NotImplementedError

    def set_torque_limit(self, arm: str, servo_id: int, limit: int) -> None:
        """Write reg 48 (0..1000)."""
        raise NotImplementedError

    def read_current_units(self, arm: str, servo_id: int) -> int:
        """Read reg 69 (6.5 mA/unit)."""
        raise NotImplementedError

    def zero_wheels(self) -> None:
        """Guaranteed stop on wheels ID 9 & 10 (reg 46 = 0)."""
        raise NotImplementedError

    def snap(self, camera: str) -> Dict[str, Any]:
        """Capture image metadata/payload from 'head', 'left_wrist', or 'right_wrist'."""
        raise NotImplementedError


class SimHardwareAdapter(HardwareAdapter):
    """Full in-memory hardware simulator for --sim mode and automated unit tests."""

    mode: str = "sim"

    def __init__(
        self,
        voltage_left: float = 12.1,
        voltage_right: float = 12.0,
        tick_sleep: float = TICK_INTERVAL_SEC,
        snap_callback: Optional[Callable[[str], Dict[str, Any]]] = None,
    ) -> None:
        self._lock = threading.Lock()
        self.voltage: Dict[str, float] = {"left": voltage_left, "right": voltage_right}
        self.tick_sleep = tick_sleep
        self.snap_callback = snap_callback
        self.arm_pos: Dict[str, Dict[int, int]] = {
            "left": dict(ARM_START_POSE),
            "right": dict(ARM_START_POSE),
        }
        self.head_pos: Dict[int, int] = dict(HEAD_NEUTRAL)
        self.torque_enabled: Dict[str, Dict[int, bool]] = {
            "left": {i: False for i in range(1, 9)},
            "right": {i: False for i in (1, 2, 3, 4, 5, 6, 9, 10)},
        }
        self.torque_limits: Dict[str, Dict[int, int]] = {
            "left": {i: FULL_TORQUE for i in range(1, 9)},
            "right": {i: FULL_TORQUE for i in (1, 2, 3, 4, 5, 6, 9, 10)},
        }
        self.wheel_speeds: Dict[int, int] = {9: 0, 10: 0}
        self.write_count: int = 0
        self.torque_limit_history: List[Tuple[str, int, int]] = []
        self.zero_wheels_calls: int = 0

    def read_voltage(self, side: str) -> float:
        with self._lock:
            return float(self.voltage[side])

    def read_arm_positions(self, arm: str) -> Dict[int, int]:
        with self._lock:
            return dict(self.arm_pos[arm])

    def read_head_positions(self) -> Dict[int, int]:
        with self._lock:
            return dict(self.head_pos)

    def write_arm_positions(self, arm: str, targets: Dict[int, int]) -> None:
        with self._lock:
            for sid, val in targets.items():
                self.arm_pos[arm][int(sid)] = int(val)
            self.write_count += 1

    def write_head_positions(self, targets: Dict[int, int]) -> None:
        with self._lock:
            for sid, val in targets.items():
                self.head_pos[int(sid)] = int(val)
            self.write_count += 1

    def set_torque_enable(self, side: str, servo_ids: List[int], enabled: bool) -> None:
        with self._lock:
            for sid in servo_ids:
                self.torque_enabled[side][int(sid)] = bool(enabled)

    def set_torque_limit(self, arm: str, servo_id: int, limit: int) -> None:
        with self._lock:
            self.torque_limits[arm][int(servo_id)] = int(limit)
            self.torque_limit_history.append((arm, int(servo_id), int(limit)))

    def read_current_units(self, arm: str, servo_id: int) -> int:
        with self._lock:
            pos = self.arm_pos[arm].get(int(servo_id), GRIP_OPEN_POS)
            lim = self.torque_limits[arm].get(int(servo_id), FULL_TORQUE)
            if pos <= GRIP_CLOSED_POS + 50:
                return 28 if lim <= SOFT_GRIP_TORQUE else 42
            return 6

    def zero_wheels(self) -> None:
        with self._lock:
            self.wheel_speeds[9] = 0
            self.wheel_speeds[10] = 0
            self.zero_wheels_calls += 1

    def snap(self, camera: str) -> Dict[str, Any]:
        if self.snap_callback is not None:
            return self.snap_callback(camera)
        return {
            "camera": camera,
            "simulated": True,
            "width": 1280,
            "height": 720,
            "format": "jpeg",
            "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "note": "Simulated camera snapshot (--sim mode). Wire snap_callback for live USB cameras.",
        }


# ---------------------------------------------------------------------------
# System 0 & System 1 — Analytical IK, Safety Validation, and Tool Executor
# ---------------------------------------------------------------------------

def compute_so101_ik(
    arm: str,
    x: Any,
    y: Any,
    z: Any,
    wrist_pitch_deg: Any = 0.0,
    wrist_roll_deg: Any = 0.0,
) -> Dict[int, int]:
    """
    Analytical 2-link SO-101 IK with strict System 0 refuse-not-clip validation.
    Returns validated joint ticks {1..5} (gripper J6 is preserved/controlled separately).
    """
    if arm not in ("left", "right"):
        raise SafetyViolation(f"Refused arm={arm!r}: must be 'left' or 'right'.")

    xf = _validate_range("x", x, -1.0, 1.0, "m")
    yf = _validate_range("y", y, -1.0, 1.0, "m")
    zf = _validate_range("z", z, WORKSPACE_Z_MIN, WORKSPACE_Z_MAX, "m")
    wp = _validate_range("wrist_pitch_deg", wrist_pitch_deg, WRIST_PITCH_MIN_DEG, WRIST_PITCH_MAX_DEG, "deg")
    wr = _validate_range("wrist_roll_deg", wrist_roll_deg, WRIST_ROLL_MIN_DEG, WRIST_ROLL_MAX_DEG, "deg")

    r_horiz = math.hypot(xf, yf)
    r_3d = math.sqrt(xf * xf + yf * yf + zf * zf)

    if r_3d < WORKSPACE_R_MIN or r_3d > WORKSPACE_R_MAX:
        raise SafetyViolation(
            f"Refused target ({xf:.3f}, {yf:.3f}, {zf:.3f}) m: 3D reach r={r_3d:.4f} m "
            f"is outside safe workspace [{WORKSPACE_R_MIN}, {WORKSPACE_R_MAX}] m (D_MAX={D_MAX} m)."
        )

    yaw_deg = math.degrees(math.atan2(yf, xf)) if r_horiz > 1e-9 else 0.0
    if yaw_deg < WORKSPACE_YAW_MIN_DEG or yaw_deg > WORKSPACE_YAW_MAX_DEG:
        raise SafetyViolation(
            f"Refused target ({xf:.3f}, {yf:.3f}, {zf:.3f}) m: yaw={yaw_deg:.1f} deg "
            f"is outside safe range [{WORKSPACE_YAW_MIN_DEG}, {WORKSPACE_YAW_MAX_DEG}] deg."
        )

    # Planar 2-link law of cosines in (r_horiz, z) plane
    d = r_3d
    cos_elbow = (d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if cos_elbow < -1.0 - 1e-6 or cos_elbow > 1.0 + 1e-6:
        raise SafetyViolation(
            f"Refused target ({xf:.3f}, {yf:.3f}, {zf:.3f}) m: unreachable by 2-link IK (d={d:.4f} m)."
        )
    cos_elbow = max(-1.0, min(1.0, cos_elbow))
    elbow_deg = math.degrees(math.acos(cos_elbow))

    cos_beta = (L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d)
    cos_beta = max(-1.0, min(1.0, cos_beta))
    alpha_deg = math.degrees(math.atan2(zf, r_horiz))
    beta_deg = math.degrees(math.acos(cos_beta))
    shoulder_deg = alpha_deg + beta_deg

    # Forearm elevation relative to horizontal; compensate J4 so gripper stays level at wp=0
    forearm_deg = shoulder_deg - elbow_deg

    # Map angles to calibrated STS3215 ticks
    j1 = int(round(2048.0 + yaw_deg * TICKS_PER_DEG))
    j2 = int(round(2048.0 - (shoulder_deg - 90.0) * TICKS_PER_DEG))
    j3 = int(round(2048.0 + (elbow_deg - 90.0) * TICKS_PER_DEG))
    j4 = int(round(2048.0 + (-forearm_deg + wp) * TICKS_PER_DEG))
    j5 = int(round(2048.0 + wr * TICKS_PER_DEG))

    ticks = {1: j1, 2: j2, 3: j3, 4: j4, 5: j5}
    validate_arm_ticks(arm, ticks)
    return ticks


def validate_arm_ticks(arm: str, ticks: Dict[int, int]) -> None:
    for jid, val in ticks.items():
        if jid not in JOINT_LIMITS:
            raise SafetyViolation(f"Refused unknown joint J{jid} on {arm} arm.")
        lo, hi = JOINT_LIMITS[jid]
        if val < GLOBAL_TICK_MIN or val > GLOBAL_TICK_MAX or val < lo or val > hi:
            raise SafetyViolation(
                f"Refused {arm} arm joint J{jid}={val}: outside safe tick bounds [{lo}, {hi}] "
                f"(global [{GLOBAL_TICK_MIN}, {GLOBAL_TICK_MAX}])."
            )


def validate_head_target(args: Dict[str, Any]) -> Tuple[Dict[int, int], float]:
    speed = _validate_range("speed", args.get("speed", 0.5), SPEED_MIN, SPEED_MAX)
    preset = args.get("preset")
    has_pan = "pan_deg" in args and args["pan_deg"] is not None
    has_tilt = "tilt_deg" in args and args["tilt_deg"] is not None

    if preset is not None and (has_pan or has_tilt):
        raise SafetyViolation(
            "Refused et_look: specify either 'preset' OR 'pan_deg'/'tilt_deg', not both."
        )

    if preset is not None:
        if preset not in HEAD_PRESETS:
            raise SafetyViolation(
                f"Refused preset={preset!r}: must be one of {list(HEAD_PRESETS.keys())}."
            )
        p7, t8 = HEAD_PRESETS[preset]
        targets = {7: p7, 8: t8}
    else:
        if not has_pan and not has_tilt:
            raise SafetyViolation(
                "Refused et_look: provide 'preset' or at least one of 'pan_deg' / 'tilt_deg'."
            )
        targets = {}
        if has_pan:
            pan_deg = _validate_range("pan_deg", args["pan_deg"], HEAD_PAN_DEG_MIN, HEAD_PAN_DEG_MAX, "deg")
            targets[7] = int(round(HEAD_NEUTRAL[7] + pan_deg * TICKS_PER_DEG))
        if has_tilt:
            tilt_deg = _validate_range("tilt_deg", args["tilt_deg"], HEAD_TILT_DEG_MIN, HEAD_TILT_DEG_MAX, "deg")
            # Tilt servo: lower tick looks up, higher tick looks down
            targets[8] = int(round(HEAD_NEUTRAL[8] - tilt_deg * TICKS_PER_DEG))

    for sid, val in targets.items():
        lo, hi = HEAD_LIMITS[sid]
        if val < lo or val > hi:
            raise SafetyViolation(
                f"Refused head servo ID {sid}={val}: outside safe tick bounds [{lo}, {hi}]."
            )

    return targets, speed


class EtMcpExecutor:
    """System 0 + System 1 executor for all 9 E.T. MCP tools."""

    def __init__(
        self,
        adapter: HardwareAdapter,
        audit_log_path: str = DEFAULT_AUDIT_LOG,
        allow_wheels: bool = ALLOW_WHEELS,
    ) -> None:
        self.adapter = adapter
        self.audit_log_path = audit_log_path
        self.allow_wheels = allow_wheels
        self.abort_event = threading.Event()
        self._motion_lock = threading.Lock()
        self._audit_lock = threading.Lock()
        self._gripper_state: Dict[str, str] = {"left": "closed", "right": "closed"}

    def _audit(
        self,
        tool: str,
        args: Dict[str, Any],
        ok: bool,
        error: Optional[str],
        duration_ms: float,
    ) -> None:
        record = {
            "ts_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "tool": tool,
            "args": args,
            "ok": ok,
            "error": error,
            "duration_ms": round(duration_ms, 2),
            "mode": self.adapter.mode,
        }
        line = json.dumps(record, ensure_ascii=False) + "\n"
        with self._audit_lock:
            try:
                p = pathlib.Path(self.audit_log_path)
                p.parent.mkdir(parents=True, exist_ok=True)
                with p.open("a", encoding="utf-8") as fh:
                    fh.write(line)
            except OSError:
                pass

    def _check_voltage(self, sides: List[str]) -> Dict[str, float]:
        voltages: Dict[str, float] = {}
        for side in sides:
            v = self.adapter.read_voltage(side)
            voltages[side] = round(v, 2)
            if v < MIN_VOLTAGE:
                raise SafetyViolation(
                    f"Refused motion: {side} board voltage is {v:.2f} V (< {MIN_VOLTAGE} V). "
                    "Please check the 12 V cable or hold the Anker SOLIX power button for 3 seconds."
                )
        return voltages

    def _tick_sleep_sec(self) -> float:
        return getattr(self.adapter, "tick_sleep", TICK_INTERVAL_SEC)

    def _move_arm_interpolated(
        self,
        arm: str,
        targets: Dict[int, int],
        speed: float,
    ) -> Dict[int, int]:
        """Interruptible 50 Hz rate-limited interpolation for arm servos."""
        validate_arm_ticks(arm, targets)
        current = self.adapter.read_arm_positions(arm)
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        servo_ids = sorted(targets.keys())

        self.adapter.set_torque_enable(arm, servo_ids, True)
        try:
            while True:
                if self.abort_event.is_set():
                    raise InterruptedError("Motion aborted by et_stop")
                step_cmd: Dict[int, int] = {}
                done = True
                for sid in servo_ids:
                    cur = current.get(sid, targets[sid])
                    tgt = targets[sid]
                    diff = tgt - cur
                    if abs(diff) <= max_step:
                        nxt = tgt
                    else:
                        nxt = cur + (max_step if diff > 0 else -max_step)
                        done = False
                    step_cmd[sid] = nxt
                    current[sid] = nxt

                self.adapter.write_arm_positions(arm, step_cmd)
                if done:
                    break
                sleep_s = self._tick_sleep_sec()
                if sleep_s > 0:
                    if self.abort_event.wait(sleep_s):
                        raise InterruptedError("Motion aborted by et_stop")
            return self.adapter.read_arm_positions(arm)
        finally:
            self.adapter.zero_wheels()
            self.adapter.set_torque_enable(arm, servo_ids, False)

    def _move_head_interpolated(
        self,
        targets: Dict[int, int],
        speed: float,
    ) -> Dict[int, int]:
        """Interruptible 50 Hz rate-limited interpolation for head servos (ID 7, 8)."""
        for sid, val in targets.items():
            lo, hi = HEAD_LIMITS[sid]
            if val < lo or val > hi:
                raise SafetyViolation(
                    f"Refused head servo ID {sid}={val}: outside safe bounds [{lo}, {hi}]."
                )

        current = self.adapter.read_head_positions()
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        servo_ids = sorted(targets.keys())

        self.adapter.set_torque_enable("left", servo_ids, True)
        try:
            while True:
                if self.abort_event.is_set():
                    raise InterruptedError("Motion aborted by et_stop")
                step_cmd: Dict[int, int] = {}
                done = True
                for sid in servo_ids:
                    cur = current.get(sid, targets[sid])
                    tgt = targets[sid]
                    diff = tgt - cur
                    if abs(diff) <= max_step:
                        nxt = tgt
                    else:
                        nxt = cur + (max_step if diff > 0 else -max_step)
                        done = False
                    step_cmd[sid] = nxt
                    current[sid] = nxt

                self.adapter.write_head_positions(step_cmd)
                if done:
                    break
                sleep_s = self._tick_sleep_sec()
                if sleep_s > 0:
                    if self.abort_event.wait(sleep_s):
                        raise InterruptedError("Motion aborted by et_stop")
            return self.adapter.read_head_positions()
        finally:
            self.adapter.zero_wheels()
            self.adapter.set_torque_enable("left", servo_ids, False)

    def _interruptible_pause(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while True:
            if self.abort_event.is_set():
                raise InterruptedError("Pause aborted by et_stop")
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            step = min(TICK_INTERVAL_SEC, remaining)
            if self.abort_event.wait(step):
                raise InterruptedError("Pause aborted by et_stop")

    # --- Tool Implementations ---

    def _tool_status(self, args: Dict[str, Any]) -> Dict[str, Any]:
        vl = round(self.adapter.read_voltage("left"), 2)
        vr = round(self.adapter.read_voltage("right"), 2)
        return {
            "ok": True,
            "mode": self.adapter.mode,
            "version": VERSION,
            "voltage_v": {"left": vl, "right": vr, "min_required_v": MIN_VOLTAGE},
            "voltage_ok": vl >= MIN_VOLTAGE and vr >= MIN_VOLTAGE,
            "servos_expected": 16,
            "wheels_locked": not self.allow_wheels,
            "abort_active": self.abort_event.is_set(),
            "arms": {
                "left": self.adapter.read_arm_positions("left"),
                "right": self.adapter.read_arm_positions("right"),
            },
            "head": self.adapter.read_head_positions(),
            "grippers": dict(self._gripper_state),
            "workspace_limits": {
                "r_m": [WORKSPACE_R_MIN, WORKSPACE_R_MAX],
                "z_m": [WORKSPACE_Z_MIN, WORKSPACE_Z_MAX],
                "yaw_deg": [WORKSPACE_YAW_MIN_DEG, WORKSPACE_YAW_MAX_DEG],
            },
        }

    def _tool_look(self, args: Dict[str, Any]) -> Dict[str, Any]:
        targets, speed = validate_head_target(args)
        self._check_voltage(["left"])
        final_pos = self._move_head_interpolated(targets, speed)
        return {"ok": True, "head": final_pos, "targets": targets, "speed": speed}

    def _tool_move_arm(self, args: Dict[str, Any]) -> Dict[str, Any]:
        arm = args.get("arm")
        speed = _validate_range("speed", args.get("speed", 0.5), SPEED_MIN, SPEED_MAX)
        ticks = compute_so101_ik(
            arm=arm,
            x=args.get("x"),
            y=args.get("y"),
            z=args.get("z"),
            wrist_pitch_deg=args.get("wrist_pitch_deg", 0.0),
            wrist_roll_deg=args.get("wrist_roll_deg", 0.0),
        )
        self._check_voltage([arm])
        final_pos = self._move_arm_interpolated(arm, ticks, speed)
        return {
            "ok": True,
            "arm": arm,
            "target_xyz_m": [float(args["x"]), float(args["y"]), float(args["z"])],
            "ik_ticks": ticks,
            "final_ticks": final_pos,
            "speed": speed,
        }

    def _tool_set_gripper(self, args: Dict[str, Any]) -> Dict[str, Any]:
        arm = args.get("arm")
        mode = args.get("mode")
        if arm not in ("left", "right"):
            raise SafetyViolation(f"Refused arm={arm!r}: must be 'left' or 'right'.")
        if mode not in ("open", "close", "soft_grip"):
            raise SafetyViolation(
                f"Refused mode={mode!r}: must be 'open', 'close', or 'soft_grip'."
            )
        self._check_voltage([arm])

        if mode == "soft_grip":
            torque_limit = SOFT_GRIP_TORQUE
            target_pos = GRIP_CLOSED_POS
        elif mode == "open":
            torque_limit = FULL_TORQUE
            target_pos = GRIP_OPEN_POS
        else:  # close
            torque_limit = FULL_TORQUE
            target_pos = GRIP_CLOSED_POS

        self.adapter.set_torque_limit(arm, 6, torque_limit)
        final_pos = self._move_arm_interpolated(arm, {6: target_pos}, speed=0.5)
        raw_current = self.adapter.read_current_units(arm, 6)
        current_ma = round(raw_current * CURRENT_MA_PER_UNIT, 1)
        self._gripper_state[arm] = mode

        return {
            "ok": True,
            "arm": arm,
            "mode": mode,
            "torque_limit_reg48": torque_limit,
            "target_tick": target_pos,
            "final_tick": final_pos[6],
            "current_raw_reg69": raw_current,
            "current_ma": current_ma,
            "object_detected": mode in ("soft_grip", "close") and current_ma >= 120.0,
        }

    def _validate_action_args(self, args: Dict[str, Any]) -> Tuple[str, float]:
        action = args.get("action")
        if action not in VALID_ACTIONS:
            raise SafetyViolation(
                f"Refused action={action!r}: must be one of {list(VALID_ACTIONS)}."
            )
        speed = _validate_range("speed", args.get("speed", 0.6), SPEED_MIN, SPEED_MAX)
        return action, speed

    def _tool_run_action(self, args: Dict[str, Any]) -> Dict[str, Any]:
        action, speed = self._validate_action_args(args)
        self._check_voltage(["left", "right"])
        extra: Dict[str, Any] = {}

        if action == "nod":
            for _ in range(2):
                self._move_head_interpolated({8: 2010}, speed)
                self._move_head_interpolated({8: 1740}, speed)
            self._move_head_interpolated(HEAD_NEUTRAL, speed)
        elif action == "shake_head":
            for _ in range(2):
                self._move_head_interpolated({7: 2350}, speed)
                self._move_head_interpolated({7: 1746}, speed)
            self._move_head_interpolated(HEAD_NEUTRAL, speed)
        elif action == "wave":
            self._move_arm_interpolated("right", {1: 2048, 2: 1550, 3: 2300, 4: 2048, 5: 2048, 6: GRIP_OPEN_POS}, speed)
            for _ in range(2):
                self._move_arm_interpolated("right", {5: 2450}, speed)
                self._move_arm_interpolated("right", {5: 1650}, speed)
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
        elif action == "high_five":
            self._move_arm_interpolated("right", {1: 2048, 2: 1650, 3: 2050, 4: 2048, 5: 2048, 6: GRIP_OPEN_POS}, speed)
            self._interruptible_pause(0.4)
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
        elif action == "fist_bump":
            self.adapter.set_torque_limit("right", 6, FULL_TORQUE)
            self._move_arm_interpolated("right", {1: 2048, 2: 1500, 3: 2250, 4: 2048, 5: 2048, 6: GRIP_CLOSED_POS}, speed)
            self._interruptible_pause(0.4)
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
        elif action == "rock_paper_scissors":
            choice = random.choice(["rock", "paper", "scissors"])
            grip_map = {"rock": GRIP_CLOSED_POS, "scissors": 2380, "paper": GRIP_OPEN_POS}
            self._move_arm_interpolated("right", {1: 2048, 2: 1450, 3: 2450, 4: 2048, 5: 2048, 6: GRIP_CLOSED_POS}, speed)
            for _ in range(3):
                self._move_arm_interpolated("right", {3: 2600}, speed)
                self._move_arm_interpolated("right", {3: 2300}, speed)
            self._move_arm_interpolated("right", {6: grip_map[choice]}, speed)
            extra["choice"] = choice
        elif action == "shrug":
            self._move_arm_interpolated("left", {1: 2250, 2: 1400, 3: 2500, 4: 2250, 5: 2400, 6: GRIP_OPEN_POS}, speed)
            self._move_arm_interpolated("right", {1: 1846, 2: 1400, 3: 2500, 4: 2250, 5: 1700, 6: GRIP_OPEN_POS}, speed)
            self._move_head_interpolated({7: 2180, 8: 1920}, speed)
            self._interruptible_pause(0.3)
            self._move_head_interpolated(HEAD_NEUTRAL, speed)
            self._move_arm_interpolated("left", ARM_START_POSE, speed)
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
        elif action == "bow":
            self._move_head_interpolated({7: 2048, 8: 2120}, speed * 0.8)
            self._interruptible_pause(0.3)
            self._move_head_interpolated(HEAD_NEUTRAL, speed * 0.8)
        elif action == "clap":
            for _ in range(2):
                self._move_arm_interpolated("left", {1: 1800, 2: 1450, 3: 2400, 4: 2048, 5: 2048, 6: GRIP_OPEN_POS}, speed)
                self._move_arm_interpolated("right", {1: 2296, 2: 1450, 3: 2400, 4: 2048, 5: 2048, 6: GRIP_OPEN_POS}, speed)
                self._move_arm_interpolated("left", {1: 2150}, speed)
                self._move_arm_interpolated("right", {1: 1946}, speed)
            self._move_arm_interpolated("left", ARM_START_POSE, speed)
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
        elif action == "point_left":
            self._move_head_interpolated({7: 2450, 8: 1850}, speed)
            self._move_arm_interpolated("left", {1: 2600, 2: 1550, 3: 2150, 4: 2048, 5: 2048, 6: GRIP_CLOSED_POS}, speed)
        elif action == "point_right":
            self._move_head_interpolated({7: 1646, 8: 1850}, speed)
            self._move_arm_interpolated("right", {1: 1496, 2: 1550, 3: 2150, 4: 2048, 5: 2048, 6: GRIP_CLOSED_POS}, speed)
        elif action == "hold_object":
            self._move_arm_interpolated("right", ARM_READY_POSE, speed)
            self._interruptible_pause(0.2)
            grip_res = self._tool_set_gripper({"arm": "right", "mode": "soft_grip"})
            extra["gripper"] = grip_res
        elif action == "release_object":
            grip_res = self._tool_set_gripper({"arm": "right", "mode": "open"})
            self._move_arm_interpolated("right", ARM_START_POSE, speed)
            extra["gripper"] = grip_res

        return {"ok": True, "action": action, "speed": speed, **extra}

    def _preflight_sequence(self, steps: Any) -> List[Tuple[str, Dict[str, Any]]]:
        """All-or-nothing System 0 preflight validation for et_run_sequence."""
        if not isinstance(steps, list) or len(steps) == 0:
            raise SafetyViolation("Refused et_run_sequence: 'steps' must be a non-empty list.")
        if len(steps) > MAX_SEQUENCE_STEPS:
            raise SafetyViolation(
                f"Refused et_run_sequence: got {len(steps)} steps, maximum allowed is {MAX_SEQUENCE_STEPS}."
            )

        validated: List[Tuple[str, Dict[str, Any]]] = []
        valid_step_tools = ("look", "move_arm", "set_gripper", "run_action", "pause", "park")

        for idx, step in enumerate(steps):
            if not isinstance(step, dict):
                raise SafetyViolation(f"Refused sequence step {idx}: expected object, got {type(step).__name__}.")
            tool = step.get("tool")
            sargs = step.get("args") if step.get("args") is not None else {}
            if tool not in valid_step_tools:
                raise SafetyViolation(
                    f"Refused sequence step {idx}: invalid tool {tool!r}; allowed: {list(valid_step_tools)}."
                )
            if not isinstance(sargs, dict):
                raise SafetyViolation(f"Refused sequence step {idx} ({tool}): 'args' must be an object.")

            try:
                if tool == "look":
                    validate_head_target(sargs)
                elif tool == "move_arm":
                    _validate_range("speed", sargs.get("speed", 0.5), SPEED_MIN, SPEED_MAX)
                    compute_so101_ik(
                        arm=sargs.get("arm"),
                        x=sargs.get("x"),
                        y=sargs.get("y"),
                        z=sargs.get("z"),
                        wrist_pitch_deg=sargs.get("wrist_pitch_deg", 0.0),
                        wrist_roll_deg=sargs.get("wrist_roll_deg", 0.0),
                    )
                elif tool == "set_gripper":
                    if sargs.get("arm") not in ("left", "right"):
                        raise SafetyViolation(f"arm={sargs.get('arm')!r} must be 'left' or 'right'.")
                    if sargs.get("mode") not in ("open", "close", "soft_grip"):
                        raise SafetyViolation(f"mode={sargs.get('mode')!r} must be 'open', 'close', or 'soft_grip'.")
                elif tool == "run_action":
                    self._validate_action_args(sargs)
                elif tool == "pause":
                    _validate_range("seconds", sargs.get("seconds"), PAUSE_MIN_SEC, PAUSE_MAX_SEC, "s")
                elif tool == "park":
                    _validate_range("speed", sargs.get("speed", 0.4), SPEED_MIN, SPEED_MAX)
            except SafetyViolation as exc:
                raise SafetyViolation(f"Preflight failed at step {idx} ({tool}): {exc}") from exc

            validated.append((tool, sargs))

        return validated

    def _tool_run_sequence(self, args: Dict[str, Any]) -> Dict[str, Any]:
        # All-or-nothing preflight BEFORE any voltage or servo write!
        validated_steps = self._preflight_sequence(args.get("steps"))
        self._check_voltage(["left", "right"])

        completed: List[Dict[str, Any]] = []
        for idx, (tool, sargs) in enumerate(validated_steps):
            if self.abort_event.is_set():
                raise InterruptedError(f"Sequence aborted by et_stop before step {idx} ({tool})")
            if tool == "look":
                res = self._tool_look(sargs)
            elif tool == "move_arm":
                res = self._tool_move_arm(sargs)
            elif tool == "set_gripper":
                res = self._tool_set_gripper(sargs)
            elif tool == "run_action":
                res = self._tool_run_action(sargs)
            elif tool == "pause":
                secs = float(sargs["seconds"])
                self._interruptible_pause(secs)
                res = {"ok": True, "paused_s": secs}
            elif tool == "park":
                res = self._tool_park(sargs)
            else:
                raise SafetyViolation(f"Unknown sequence step tool: {tool}")
            completed.append({"step": idx, "tool": tool, "result": res})

        return {
            "ok": True,
            "steps_executed": len(completed),
            "results": completed,
        }

    def _tool_park(self, args: Dict[str, Any]) -> Dict[str, Any]:
        speed = _validate_range("speed", args.get("speed", 0.4), SPEED_MIN, SPEED_MAX)
        self._check_voltage(["left", "right"])
        left_pos = self._move_arm_interpolated("left", ARM_START_POSE, speed)
        right_pos = self._move_arm_interpolated("right", ARM_START_POSE, speed)
        head_pos = self._move_head_interpolated(HEAD_NEUTRAL, speed)
        return {
            "ok": True,
            "parked": True,
            "torque_disabled": True,
            "arms": {"left": left_pos, "right": right_pos},
            "head": head_pos,
        }

    def _tool_stop(self, args: Dict[str, Any]) -> Dict[str, Any]:
        """Immediate software E-stop: bypasses motion lock to interrupt mid-motion."""
        self.abort_event.set()
        self.adapter.zero_wheels()
        self.adapter.set_torque_enable("left", [1, 2, 3, 4, 5, 6, 7, 8], False)
        self.adapter.set_torque_enable("right", [1, 2, 3, 4, 5, 6, 9, 10], False)
        return {
            "ok": True,
            "stopped": True,
            "wheels_zeroed": True,
            "torque_disabled": True,
        }

    def _tool_snap(self, args: Dict[str, Any]) -> Dict[str, Any]:
        camera = args.get("camera", "head")
        if camera not in VALID_CAMERAS:
            raise SafetyViolation(
                f"Refused camera={camera!r}: must be one of {list(VALID_CAMERAS)}."
            )
        snap_data = self.adapter.snap(camera)
        return {"ok": True, **snap_data}

    def execute_tool(self, name: str, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Public entry point used by both WebSocket client and unit tests."""
        args = args if isinstance(args, dict) else {}
        t0 = time.monotonic()

        # Fast path: et_stop MUST bypass _motion_lock to interrupt running moves immediately
        if name == "et_stop":
            try:
                res = self._tool_stop(args)
                self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                return {"ok": True, "result": res}
            except Exception as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc)}

        # Read-only fast tools
        if name == "et_status":
            try:
                res = self._tool_status(args)
                self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                return {"ok": True, "result": res}
            except Exception as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc)}

        if name == "et_snap":
            try:
                res = self._tool_snap(args)
                self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                return {"ok": True, "result": res}
            except Exception as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc)}

        handlers = {
            "et_look": self._tool_look,
            "et_move_arm": self._tool_move_arm,
            "et_set_gripper": self._tool_set_gripper,
            "et_run_action": self._tool_run_action,
            "et_run_sequence": self._tool_run_sequence,
            "et_park": self._tool_park,
        }
        handler = handlers.get(name)
        if handler is None:
            err = f"Unknown tool '{name}'."
            self._audit(name, args, False, err, (time.monotonic() - t0) * 1000.0)
            return {"ok": False, "error": err}

        with self._motion_lock:
            self.abort_event.clear()
            try:
                res = handler(args)
                self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                return {"ok": True, "result": res}
            except SafetyViolation as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc)}
            except InterruptedError as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc), "result": {"aborted": True}}
            except Exception as exc:
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": f"Internal error in {name}: {exc}"}


# ---------------------------------------------------------------------------
# Pure-Stdlib RFC 6455 wss:// WebSocket Client
# ---------------------------------------------------------------------------

class StdlibWebSocket:
    """Minimal, RFC 6455 compliant wss:// / ws:// client using only Python stdlib."""

    def __init__(self, url: str, headers: Optional[Dict[str, str]] = None, timeout: float = 15.0) -> None:
        self.url = url
        self.headers = headers or {}
        self.timeout = timeout
        self._sock: Optional[socket.socket] = None
        self._send_lock = threading.Lock()
        self._closed = False

    def connect(self) -> None:
        parsed = urllib.parse.urlparse(self.url)
        if parsed.scheme not in ("ws", "wss"):
            raise ValueError(f"Unsupported WebSocket scheme: {parsed.scheme}")
        host = parsed.hostname
        if not host:
            raise ValueError("Missing hostname in WebSocket URL")
        port = parsed.port or (443 if parsed.scheme == "wss" else 80)
        path = parsed.path or "/"
        if parsed.query:
            path = f"{path}?{parsed.query}"

        raw_sock = socket.create_connection((host, port), timeout=self.timeout)
        if parsed.scheme == "wss":
            ctx = ssl.create_default_context()
            sock: socket.socket = ctx.wrap_socket(raw_sock, server_hostname=host)
        else:
            sock = raw_sock

        ws_key = base64.b64encode(os.urandom(16)).decode("ascii")
        host_header = f"{host}:{port}" if parsed.port else host
        req_lines = [
            f"GET {path} HTTP/1.1",
            f"Host: {host_header}",
            "Upgrade: websocket",
            "Connection: Upgrade",
            f"Sec-WebSocket-Key: {ws_key}",
            "Sec-WebSocket-Version: 13",
            "User-Agent: et-mcp-client/1.0",
        ]
        for k, v in self.headers.items():
            req_lines.append(f"{k}: {v}")
        req_bytes = ("\r\n".join(req_lines) + "\r\n\r\n").encode("utf-8")
        sock.sendall(req_bytes)

        # Read HTTP 101 response header
        resp = b""
        while b"\r\n\r\n" not in resp:
            chunk = sock.recv(4096)
            if not chunk:
                sock.close()
                raise ConnectionError("Connection closed during WebSocket handshake")
            resp += chunk
            if len(resp) > 65536:
                sock.close()
                raise ConnectionError("WebSocket handshake header too large")

        header_part, leftover = resp.split(b"\r\n\r\n", 1)
        status_line = header_part.split(b"\r\n", 1)[0].decode("latin-1")
        if " 101 " not in status_line:
            sock.close()
            raise ConnectionError(f"WebSocket handshake failed: {status_line}")

        expected_accept = base64.b64encode(
            hashlib.sha1((ws_key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
        ).decode("ascii")
        resp_headers = {}
        for line in header_part.split(b"\r\n")[1:]:
            if b":" in line:
                hk, hv = line.split(b":", 1)
                resp_headers[hk.decode("latin-1").strip().lower()] = hv.decode("latin-1").strip()
        if resp_headers.get("sec-websocket-accept") != expected_accept:
            sock.close()
            raise ConnectionError("Invalid Sec-WebSocket-Accept header")

        sock.settimeout(30.0)
        self._sock = sock
        self._buf = bytearray(leftover)
        self._closed = False

    def _recv_exact(self, n: int) -> bytes:
        assert self._sock is not None
        while len(self._buf) < n:
            chunk = self._sock.recv(max(4096, n - len(self._buf)))
            if not chunk:
                raise ConnectionError("WebSocket EOF")
            self._buf.extend(chunk)
        out = bytes(self._buf[:n])
        del self._buf[:n]
        return out

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        with self._send_lock:
            if self._closed or self._sock is None:
                raise ConnectionError("WebSocket is closed")
            mask_key = os.urandom(4)
            length = len(payload)
            header = bytearray([0x80 | (opcode & 0x0F)])
            if length < 126:
                header.append(0x80 | length)
            elif length < 65536:
                header.append(0x80 | 126)
                header.extend(struct.pack("!H", length))
            else:
                header.append(0x80 | 127)
                header.extend(struct.pack("!Q", length))
            header.extend(mask_key)
            masked = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
            self._sock.sendall(bytes(header) + masked)

    def send_text(self, text: str) -> None:
        self._send_frame(0x1, text.encode("utf-8"))

    def send_json(self, obj: Dict[str, Any]) -> None:
        self.send_text(json.dumps(obj, ensure_ascii=False))

    def send_ping(self, payload: bytes = b"et") -> None:
        self._send_frame(0x9, payload)

    def recv_text(self) -> Optional[str]:
        """Receive next complete text message; returns None on clean close."""
        fragments: List[bytes] = []
        while True:
            b1, b2 = self._recv_exact(2)
            fin = (b1 & 0x80) != 0
            opcode = b1 & 0x0F
            masked = (b2 & 0x80) != 0
            length = b2 & 0x7F

            if length == 126:
                length = struct.unpack("!H", self._recv_exact(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._recv_exact(8))[0]

            mask_key = self._recv_exact(4) if masked else None
            payload = self._recv_exact(length) if length > 0 else b""
            if mask_key is not None:
                payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))

            if opcode == 0x8:  # Close
                try:
                    self._send_frame(0x8, b"")
                except Exception:
                    pass
                self.close()
                return None
            if opcode == 0x9:  # Ping -> Pong
                self._send_frame(0xA, payload)
                continue
            if opcode == 0xA:  # Pong
                continue
            if opcode in (0x1, 0x0):
                fragments.append(payload)
                if fin:
                    return b"".join(fragments).decode("utf-8")

    def close(self) -> None:
        with self._send_lock:
            self._closed = True
            if self._sock is not None:
                try:
                    self._sock.close()
                except Exception:
                    pass
                self._sock = None


class EtMcpBridgeClient:
    """Maintains an outbound wss:// link from E.T. to the Cloudflare Worker Durable Object."""

    def __init__(
        self,
        ws_url: str,
        bridge_token: str,
        executor: EtMcpExecutor,
        heartbeat_sec: float = 20.0,
    ) -> None:
        self.ws_url = ws_url
        self.bridge_token = bridge_token
        self.executor = executor
        self.heartbeat_sec = heartbeat_sec
        self.stop_event = threading.Event()
        self._ws: Optional[StdlibWebSocket] = None

    def _handle_tool_call(self, ws: StdlibWebSocket, msg: Dict[str, Any]) -> None:
        call_id = msg.get("id")
        name = str(msg.get("name", ""))
        args = msg.get("arguments") or {}
        outcome = self.executor.execute_tool(name, args)
        reply = {
            "type": "tool_result",
            "id": call_id,
            "ok": bool(outcome.get("ok")),
            "result": outcome.get("result"),
            "error": outcome.get("error"),
        }
        try:
            ws.send_json(reply)
        except Exception:
            pass

    def _heartbeat_loop(self, ws: StdlibWebSocket, done_ev: threading.Event) -> None:
        while not done_ev.wait(self.heartbeat_sec):
            if self.stop_event.is_set():
                return
            try:
                ws.send_json({"type": "ping", "ts": int(time.time() * 1000)})
            except Exception:
                return

    def run_forever(self) -> None:
        backoff = 1.0
        while not self.stop_event.is_set():
            ws = StdlibWebSocket(
                self.ws_url,
                headers={"Authorization": f"Bearer {self.bridge_token}"},
            )
            self._ws = ws
            done_ev = threading.Event()
            try:
                ws.connect()
                backoff = 1.0
                ws.send_json({
                    "type": "hello",
                    "mode": self.executor.adapter.mode,
                    "version": VERSION,
                })
                print(
                    f"[et-mcp-client] connected ({self.executor.adapter.mode} mode)",
                    flush=True,
                )
                hb = threading.Thread(
                    target=self._heartbeat_loop, args=(ws, done_ev), daemon=True
                )
                hb.start()

                while not self.stop_event.is_set():
                    try:
                        raw = ws.recv_text()
                    except socket.timeout:
                        continue
                    if raw is None:
                        break
                    try:
                        msg = json.loads(raw)
                    except ValueError:
                        continue
                    if msg.get("type") == "tool_call":
                        # Always spawn thread so et_stop can interrupt mid-motion immediately
                        t = threading.Thread(
                            target=self._handle_tool_call, args=(ws, msg), daemon=True
                        )
                        t.start()
            except Exception as exc:
                if not self.stop_event.is_set():
                    print(f"[et-mcp-client] disconnected ({exc}); reconnecting in {backoff:.0f}s", flush=True)
            finally:
                done_ev.set()
                ws.close()
                self._ws = None

            if not self.stop_event.is_set():
                self.stop_event.wait(backoff)
                backoff = min(15.0, backoff * 2.0)

    def stop(self) -> None:
        self.stop_event.set()
        if self._ws is not None:
            self._ws.close()


def _load_bridge_token(secrets_file: Optional[str]) -> str:
    env_tok = os.environ.get("BRIDGE_AUTH_TOKEN")
    if env_tok:
        return env_tok.strip()
    if secrets_file:
        p = pathlib.Path(secrets_file)
        if p.exists():
            data = json.loads(p.read_text(encoding="utf-8"))
            tok = data.get("BRIDGE_AUTH_TOKEN")
            if tok:
                return str(tok).strip()
    raise RuntimeError(
        "Missing BRIDGE_AUTH_TOKEN (set env var BRIDGE_AUTH_TOKEN or pass --secrets-file)."
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="E.T. MCP v1 outbound bridge client")
    parser.add_argument(
        "--url",
        default="wss://et-mcp.david-neuhaus.workers.dev/ws/bridge",
        help="Cloudflare Worker WebSocket bridge URL",
    )
    parser.add_argument(
        "--secrets-file",
        default="/workspace/et-mcp/.secrets.json",
        help="Path to JSON file containing BRIDGE_AUTH_TOKEN",
    )
    parser.add_argument(
        "--sim",
        action="store_true",
        help="Run with SimHardwareAdapter (no physical servos required)",
    )
    parser.add_argument(
        "--audit-log",
        default=DEFAULT_AUDIT_LOG,
        help="Path to append-only JSONL audit log",
    )
    args = parser.parse_args()

    if not args.sim:
        print(
            "Error: live hardware adapter must be wired via EtMcpExecutor(adapter) in et_bridge.py; "
            "pass --sim for standalone simulation mode.",
            file=sys.stderr,
        )
        return 2

    token = _load_bridge_token(args.secrets_file)
    adapter = SimHardwareAdapter()
    executor = EtMcpExecutor(adapter=adapter, audit_log_path=args.audit_log)
    client = EtMcpBridgeClient(ws_url=args.url, bridge_token=token, executor=executor)

    def _sig_handler(signum: int, frame: Any) -> None:
        client.stop()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    client.run_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
