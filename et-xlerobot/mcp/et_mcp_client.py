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

try:
    import et_body_model as _et_body_model
except Exception:  # pragma: no cover - body model is optional at import time
    _et_body_model = None

# ---------------------------------------------------------------------------
# System 0 — Exact E.T. (XLeRobot / SO-101) Hardware & Safety Constants
# ---------------------------------------------------------------------------

VERSION = "1.0.0"

# SO-101 2-link analytical IK geometry (meters)
L1 = 0.1159
L2 = 0.1350
D_MAX = 0.2508

# Safe 3D workspace bounds (refuse-not-clip)
WORKSPACE_R_MIN = 0.08
WORKSPACE_R_MAX = 0.2505
WORKSPACE_Z_MIN = -0.24
WORKSPACE_Z_MAX = 0.24
WORKSPACE_YAW_MIN_DEG = -75.0
WORKSPACE_YAW_MAX_DEG = 75.0
WRIST_PITCH_MIN_DEG = -80.0
WRIST_PITCH_MAX_DEG = 125.0
WRIST_ROLL_MIN_DEG = -170.0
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
    5: (200, 3500),   # Wrist roll (cup_v16 taught rim grasp uses tick 928)
    6: (1750, 3200),  # Gripper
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

# Head pan (ID 7), verified on hardware in et_bridge.py: NEGATIVE = left, POSITIVE = right.
# Head tilt (ID 8): LOWER = up, HIGHER = down.
# HETX-99: D415 sits on the pan/tilt head. Drive pose: pan centre, tilt ~25.5 deg below the 1850 straight-ahead reference
# (higher ticks = down, 4096 ticks = 360 deg) so the floor is visible from ~0.5-0.6 m
# while the room stays partly in view. Grasp/table pose stays the hand-eye calibration
# pose (pan 2048 / tilt ~1952) until the hand-eye calibration is redone for the D415.
DRIVE_HEAD_POSE: Dict[int, int] = {7: 2048, 8: 2140}
DRIVE_HEAD_SPEED = 0.3
HEAD_POSE_CACHE_PATH = os.path.expanduser("~/.et_head_pose.json")


def _cache_head_pose(head: Dict[int, int], source: str) -> None:
    try:
        if 8 not in head:
            return
        tmp = HEAD_POSE_CACHE_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump({"pan": int(head.get(7, 2048)), "tilt": int(head[8]),
                       "t_unix": time.time(), "source": source}, fh)
        os.replace(tmp, HEAD_POSE_CACHE_PATH)
    except Exception:
        pass


HEAD_PRESETS: Dict[str, Tuple[int, int]] = {
    "center": (2048, 1850),
    "left": (1528, 1850),    # 2048 - 520
    "right": (2568, 1850),   # 2048 + 520
    "up": (2048, 1680),
    "down": (2048, 2050),
}

GRIP_OPEN_POS = 3000
# Wider safe opening used for grasp approaches (SO-101 jaw; JOINT_LIMITS[6] max is 3200).
# 3000 opened only ~1/2-2/3 of the green cup diameter (cup test 2026-12-27).
GRIPPER_OPEN_TICK = 3180
# Rim grasp only needs to straddle a thin cup rim instead of the full ~9 cm opening.
# cup_v12: 2650 (~2.5 cm) landed a jaw on the rim edge in cup_v11 attempt 1; 2800 opens ~4 cm.
# cup_v26d: narrower rim opening, approximately 3 cm (interpolated between the
# recorded 2650 ~= 2.5 cm and 2800 ~= 4 cm), to keep the moving jaw near the rim.
RIM_GRIPPER_OPEN_TICK = 2700
GRIP_CLOSED_POS = 2000
# cup_v10: close further on a thin cup rim; 1900 is the inclusive lower bound of JOINT_LIMITS[6].
GRIP_RIM_CLOSED_POS = 1900
RIM_GRASP_CURRENT_MIN_MA = 35.0
RIM_GRASP_STALL_CURRENT_MIN_MA = 20.0
RIM_GRASP_STALL_TICK = 2020
SOFT_GRIP_TORQUE = 380
FULL_TORQUE = 1000
CURRENT_MA_PER_UNIT = 6.5

MIN_VOLTAGE = 10.5
ALLOW_WHEELS = False

# et_drive: LiDAR-guarded wheel driving via MCP (David, 2026-12-28).
ET_DRIVE_ENABLED = True
ET_DRIVE_DIRECTIONS = ("forward", "backward", "turn_left", "turn_right")
ET_DRIVE_DURATION_MIN_S = 0.1
ET_DRIVE_DURATION_MAX_S = 8.0
ET_DRIVE_DURATION_DEFAULT_S = 1.0
ET_DRIVE_SPEED_MIN = 200
ET_DRIVE_SPEED_MAX = 1400  # HETX-96b headroom; 2000 test 29.12. reverted
ET_DRIVE_SPEED_DEFAULT = 600
ET_DRIVE_STOP_FLOOR_M = 0.25
ET_DRIVE_STOP_DEFAULT_M = 0.30
ET_DRIVE_POLL_S = 0.04
ET_DRIVE_LIDAR_MAX_AGE_S = 1.0
ET_DRIVE_SETTLE_S = 0.35
ET_DRIVE_LIDAR_URL = "http://127.0.0.1:8767/api/lidar"

# Pose hold: after a successful MCP pose move, keep gentle holding torque on and
# auto-park + torque off if no new command arrives within the watchdog window.
HOLD_TORQUE_LIMIT = 650
HOLD_WATCHDOG_SEC = 30.0

# Quest teleop v4.4 calibrated SO-101 IK home (et_quest_teleop.py):
#   theta1 = upper-arm elevation from horizontal (CCW = up), theta2 = exterior elbow bend
#   (0 = straight, pi = folded). j2 = 840 - (theta1 - 135deg) * ticks/rad,
#   j3 = 3052 + (theta2 - 140deg) * ticks/rad. ARM_SIGNS j2=-1, j3=+1.
SO101_HOME_POS2 = 840
SO101_HOME_POS3 = 3052
SO101_THETA1_HOME = math.radians(135.0)
SO101_THETA2_HOME = math.radians(140.0)
# Forearm pitch of ARM_READY_POSE (J2=1450, J3=2450, J4=2048) -> J4 reference for a level gripper.
SO101_READY_FOREARM_RAD = (
    (SO101_THETA1_HOME - (1450 - SO101_HOME_POS2) / (4096.0 / (2.0 * math.pi)))
    - (SO101_THETA2_HOME + (2450 - SO101_HOME_POS3) / (4096.0 / (2.0 * math.pi)))
)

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

VALID_CAMERAS = ("head", "wrist_left", "wrist_right", "room")
CAMERA_ALIASES: Dict[str, str] = {
    "left_wrist": "wrist_left",
    "right_wrist": "wrist_right",
}

DEFAULT_CALIBRATION_PATH = os.path.expanduser("~/.et_hand_eye_cal.json")
DEFAULT_GRASP_RUNS_DIR = "/tmp/et_grasp_runs"
DEFAULT_Z_TABLE_M = -0.217
DEFAULT_Z_HOVER_M = 0.02
WRIST_SERVO_CENTER_TOL = 0.04
WRIST_SERVO_MAX_STEP_M = 0.03
WRIST_SERVO_DEFAULT_GAIN = 0.14
# Upright wrist-camera (J5=1024) target point where the open horizontal jaws close.
WRIST_SERVO_TARGET_CX = 0.59
WRIST_SERVO_TARGET_CY = 0.68
# Grasp wrist pitch: POSITIVE wrist_pitch_deg raises J4 and points the gripper + wrist
# camera DOWN toward table objects (verified on hardware 2026-12-26). Gentler +25/+20 deg
# preserves forward reach while keeping the box in the wrist camera FOV.
# Test #9: table pitch 25 deg projects the jaw tips ~1-2 cm further forward than 40 deg.
GRASP_HOVER_PITCH_DEG = 35.0
GRASP_TABLE_PITCH_DEG = 16.0
# Grasp wrist roll: -90 deg maps J5 -> 1024 (matching ARM_START_POSE=1022), keeping the
# wrist camera upright (horizontal horizon) and jaws opening horizontally (left-right).
GRASP_WRIST_ROLL_DEG = -90.0
# cup_v16: David's kinesthetic rim/place poses (2026-12-27) all use ID5 = 927..930.
# The older top-down pose ID5=216 -> -161.0 deg twisted the wrist ~63 deg away from
# the orientation David demonstrated. Both arms use the same tick mapping, and the
# left arm was not mirrored before, so both keep ID5 ~= 928.
# cup_v27: David's 2026-12-28 pick and place used J5=1022 and 1024.
# -90 deg keeps the wrist camera upright and opens the jaws horizontally.
GRASP_RIM_ROLL_TICK = 1024.0
GRASP_RIM_ROLL_DEG = (GRASP_RIM_ROLL_TICK - 2048.0) / TICKS_PER_DEG
# Head pose used during the 2026-12-26 4-point hand-eye calibration (fallback for old files).
CAL_HEAD_PAN_FALLBACK = 2048
CAL_HEAD_TILT_FALLBACK = 1958
HEAD_SETTLE_SEC = 0.6
HEAD_LOCK_TOL_TICKS = 12
WRIST_LOCATE_RETRIES = 2
GRIPPER_SETTLE_SEC = 0.5
# Real grasp = gripper motor draws holding current against the object.
# Empty soft-close measured 26 mA with the jaw stalled at tick 2178 (false positive via tick).
GRASP_CURRENT_MIN_MA = 80.0
# Empty soft-close stalls at ~2178..2188. A held light object stops wider (white box 2245).
# cup_v2 (2026-12-27): a missed close stopped at tick 2229 and 2205 called it a grasp.
# Real empty closes measured 2178..2229, so tick-only evidence now needs > 2280.
EMPTY_CLOSED_TICK_THRESHOLD = 2280
GRASP_TICK_ONLY_MIN_NOTE = "tick-only grasp needs final tick > 2280"
# Moderate current also counts (soft objects), below the old 80 mA rule.
GRASP_CURRENT_MODERATE_MA = 65.0
CUP_TARGET_KEYWORDS = ("becher", "cup", "mug", "glas", "glass", "tasse")
# Top-down rim grasp: steeper downward pitch, jaws at rim height, shifted to the near rim.
# True top-down: body-model FK shows wrist_pitch_deg ~= 26 puts the gripper vertical
# (elevation -90 deg, jaw tip directly below the wrist). 48..80 deg tilts PAST vertical,
# so the tips land 6..13 cm behind the wrist and hit the cup side wall (cup_v2).
# David's taught top-down rim pose (2026-12-27):
#   {1: 1755, 2: 2598, 3: 1315, 4: 3108, 5: 216, 6: 2113}
# FK wrist (0.2191, -0.1057, -0.0548), gripper elevation -101.2 deg.
# That pose is the NEGATIVE elbow-bend branch (theta2 < 0). The default IK branch
# (theta2 = +acos) reaches the same wrist with ID2/ID3/ID4 far away, and pitch=26
# on that branch leaves the jaws sideways. wrist_pitch_deg on the taught branch is 94.3.
GRASP_RIM_PITCH_DEG = 94.3
# Hover cannot stay on the taught elbow branch: lifting the wrist while keeping the
# gripper vertical drives ID4 past 3400. Hover therefore uses the default branch at a
# height where the jaw tips clear a ~10-11 cm cup rim (tip z ~= -0.104 at z=0.05).
GRASP_RIM_HOVER_PITCH_DEG = 106.0
# cup_v8: David's taught pose has gripper elevation -101.15 deg (tips ~3 cm BEHIND the
# wrist, not in front). wrist_pitch_deg is relative to the forearm, so holding the
# taught wrist_pitch_deg constant while the wrist goes down rotates the gripper in the
# world and sweeps the tips. cup_v8 instead holds the taught WORLD gripper elevation
# through hover, wrist servoing and the straight descent; the IK wrist_pitch_deg is
# solved per height (about 105 deg at hover z=+0.05 on the default branch, 94.3 deg at
# the taught rim pose on the taught branch).
RIM_TAUGHT_GRIPPER_ELEV_DEG = -101.15
# Cartesian spacing of the straight vertical rim descent waypoints.
RIM_DESCENT_WAYPOINT_STEP_M = 0.02
# A clipped rim servo request this far (m) beyond the physical envelope counts as a
# genuine reach miss; smaller overshoot is treated as alignment noise.
RIM_REACH_ABORT_MARGIN_M = 0.003
# Wrist z offsets above z_table_m. With the vertical gripper the jaw tips sit about
# 0.155 m below the wrist, the same offset as at the table grasp pose, so tip height
# above the table is ~= wrist_z - z_table_m. Hover 14.5 cm (above a 10-11 cm cup),
# rim grasp 9.0 cm above the table.
# Taught grasp wrist z = -0.0548 m = z_table_m + 0.162 m.
# cup_v27: generalize David's taught grasp point, not his wrist position.
# Taught pick: grasp z=-0.1478 m, tip z=-0.1789 m, elevation -122.77 deg.
# At -90 deg the grasp point is 0.120 m below the wrist -> wrist z=-0.0278 m.
# David asked for a straighter approach, so keep -90 deg in the core workspace.
RIM_TAUGHT_GRASP_Z_M = -0.1478
RIM_TAUGHT_PLACE_GRASP_Z_M = -0.1020
RIM_HEIGHT_ABOVE_TABLE_M = round(RIM_TAUGHT_GRASP_Z_M + 0.120 - DEFAULT_Z_TABLE_M, 3)  # 0.189 -> wrist z=-0.028 m
# z_table_m + 0.267 m = +0.050 m, high enough that vertical jaw tips clear the cup rim.
# z=-0.010 leaves the tips near z=-0.166, still below a 10 cm rim.
# cup_v26c: the jaw tip is 0.157 m from the wrist. At the old hover z=0 the tip was
# as low as z=-0.157, below a 10-11 cm cup rim (z=-0.117..-0.107).
# New hover z=+0.080 puts even a vertical tip ~3 cm above an 11 cm cup.
CUP_GRASP_VERSION = "cup_v30i_bimanual"
OBJECT_PROFILES: Dict[str, Dict[str, Any]] = {
    "cup": {
        "diameter_m": 0.072,
        "radius_m": 0.036,
        "wall_thickness_m": 0.002,
        "height_m": 0.105,
        "grasp_primitive": "static_jaw_rim_pinch",
        "pre_grasp_opening_tick": 2550,
        "plunge_depth_m": 0.053,  # cup_v29d: 2.5 cm deeper than cup_v29c (tips ~1 cm above rim)
        "clamp_tick": 1760,
        "clamp_torque": 380,
    }
}
UNLOAD_GRIP_TORQUE = 380  # gentle rim grip; restored to 1000 on release
TAUGHT_LEFT_BOWL = {1: 2468, 2: 1929, 3: 2357, 4: 2712, 5: 1024}
RIM_HOVER_ABOVE_TABLE_M = 0.297  # z_table -0.217 + 0.297 = hover z +0.080
# Tall-cup parallax: the visible cup body sits lower in the head image than the
# table-plane projection of the taught grasp. Ground the rim target above the bbox top.
# cup_v4 (2026-12-27): 0.60 pushed the grounded rim point of the cup standing low in the
# head image (bottom clipped by the frame) to (0.246, -0.098), r_horiz 0.265 m.
# 0.40 keeps cup_v3 and cup_v4 inside the reachable rim band (~0.21-0.235 m).
RIM_PARALLAX_ABOVE_TOP_FRAC = 0.40
# cup_v5: limit the upward parallax shift when the detected bbox sits too high.
RIM_PARALLAX_MIN_CY = 0.67
# Rim reach envelope: 3D reach of the wrist at z_rim and z_hover must stay <= 0.250 m.
# cup_v6: 0.245 pulled attempt 1 to r_horiz 0.2377 m, ~0.5 cm short of David's taught
# top-down pose (r_horiz 0.2433 m, r_3d 0.2494 m). 0.250 keeps r_horiz limit ~= 0.2429 m,
# still strictly inside D_MAX 0.2508 m and WORKSPACE_R_MAX 0.2505 m.
RIM_REACH_R3D_MAX_M = 0.250
# Mild overshoot (parallax / homography) up to this horizontal radius is pulled inward;
# anything farther is genuinely out of reach and stays refused.
RIM_PULL_IN_MAX_HORIZ_M = 0.36
GRIPPER_OPEN_SETTLE_SEC = 1.2
RIM_RADIAL_OFFSET_M = 0.028
# Top-down rim wrist servoing (wrist_right, pitch ~94-106 deg, ID5=216).
# The top-down wrist image is rotated vs the upright side-grasp view, so these
# constants are separate from WRIST_SERVO_*.
# cup_v6 hover wrist frames (cup opening centre) vs commanded wrist xy:
#   attempt 1: cup ~(0.27, 0.30) at (0.2185, -0.0937)
#   attempt 2: cup ~(0.285, 0.27) at (0.2174, -0.0961)
#   attempt 3: cup ~(0.11, 0.32) at (0.2095, -0.0758)
# A fixed cup moves opposite the camera. Fitting those three frames gives
# object-pixel motion dp = M @ d_robot, inverted below:
#   dx =  0.061674*dcx + 0.057860*dcy
#   dy = -0.109860*dcx + 0.021488*dcy
# where (dcx, dcy) = target - observed. +cy (cup lower / toward the jaw at the
# bottom of the image) and the cup sitting up-left of the jaw both produce +dx.
# Target is the hover pixel where the cup centre sits when the near rim is at the
# jaws: down-right of the cup_v6 hover centre, short of the jaw tip itself.
# Pixel-to-metre matrix calibrated at wrist roll ID5=216 (-161.02 deg).
RIM_WRIST_J5_216_TARGET_CX = 0.42
RIM_WRIST_J5_216_TARGET_CY = 0.52
RIM_WRIST_J5_216_DX_DCX = 0.06167442
RIM_WRIST_J5_216_DX_DCY = 0.05786047
RIM_WRIST_J5_216_DY_DCX = -0.10986047
RIM_WRIST_J5_216_DY_DCY = 0.02148837
# cup_v17: rim roll is ID5=928 (-98.44 deg), +712 ticks = +62.578 deg from ID5=216.
# The wrist camera is fixed to the roll joint, so the image rotates with it.
# Run 3/5 wrist frames are the ID5=216 view rotated by -62.578 deg in normalized
# image coordinates (cx right, cy down). A pixel-error vector therefore transforms
# as e_new = R(-62.578 deg) @ e_216, and the correction matrix becomes
# J_928 = J_216 @ R(-62.578 deg)^-1. The hover target rotates around the image
# centre by the same angle. Both arms use this roll and the same camera mounting,
# so the rotated matrix is shared.
RIM_WRIST_ROLL_DELTA_DEG = (GRASP_RIM_ROLL_TICK - 216.0) / TICKS_PER_DEG


def _rim_wrist_rotate_j5_216_to_current():
    # cup_v18: run 4/5 hardware motion showed the cup_v17 rotation sign was reversed.
    # +y / J1>2048 is outward to E.T.'s right, and the cup sat left of the gripper.
    # Rotating the ID5=216 calibration by +62.578 deg (not -62.578) makes that
    # leftward cup command dy < 0, so J1 decreases toward the basket centre.
    phi = math.radians(+RIM_WRIST_ROLL_DELTA_DEG)
    c, sn = math.cos(phi), math.sin(phi)
    # R maps an ID5=216 image vector into the current (ID5=928) image.
    r00, r01, r10, r11 = c, -sn, sn, c
    # R^-1 for a rotation is R transposed.
    i00, i01, i10, i11 = r00, r10, r01, r11
    j = (
        (RIM_WRIST_J5_216_DX_DCX, RIM_WRIST_J5_216_DX_DCY),
        (RIM_WRIST_J5_216_DY_DCX, RIM_WRIST_J5_216_DY_DCY),
    )
    dx_dcx = j[0][0] * i00 + j[0][1] * i10
    dx_dcy = j[0][0] * i01 + j[0][1] * i11
    dy_dcx = j[1][0] * i00 + j[1][1] * i10
    dy_dcy = j[1][0] * i01 + j[1][1] * i11
    tx = 0.5 + r00 * (RIM_WRIST_J5_216_TARGET_CX - 0.5) + r01 * (RIM_WRIST_J5_216_TARGET_CY - 0.5)
    ty = 0.5 + r10 * (RIM_WRIST_J5_216_TARGET_CX - 0.5) + r11 * (RIM_WRIST_J5_216_TARGET_CY - 0.5)
    return (dx_dcx, dx_dcy, dy_dcx, dy_dcy, tx, ty)


(
    RIM_WRIST_DX_DCX,
    RIM_WRIST_DX_DCY,
    RIM_WRIST_DY_DCX,
    RIM_WRIST_DY_DCY,
    RIM_WRIST_TARGET_CX,
    RIM_WRIST_TARGET_CY,
) = _rim_wrist_rotate_j5_216_to_current()
RIM_WRIST_SERVO_MAX_STEPS = 4
# cup_v17: run 3/5 head homography placed the pink cup, standing centred on the
# cardboard in front of the basket, at y=-0.0889 m in the right-arm frame.
# The gripper finished at y=-0.064 m and was ~5 cm too far right (-y), so the cup
# centre is y ~= -0.014 m. The 4-point calibration itself maps that image column
# (cx ~= 0.51, same as pt_1 cx=0.49 -> y=-0.09) to y ~= -0.09. Parallax only moves
# y by ~1 cm, and head pan/tilt were within 4 ticks of the calibration pose.
# arm_base_spacing_m = 0.285 m (half 0.1425 m) converts body y to an arm frame;
# image_to_table does not apply it, and adding +0.1425 m would land at y ~= +0.054 m,
# ~7 cm left of the observed cup. The lateral miss is therefore the calibrated
# right-arm mapping of the centred image column, corrected by the measured offset.
# cup_v18: +y is outward to E.T.'s right (run 4 ended at y=+0.0821, J1=2274, toward the chair).
# -y / J1<2048 is left, toward the basket centre. Run 3 head y=-0.0889 and the gripper
# finished ~5 cm too far right, so the cup is near y=-0.135 m. -0.085 + (-0.050) = -0.135.
# Right arm: add the negative bias. Left arm is mirrored (inward is +Y), so subtract it.
RIM_HEAD_LATERAL_BIAS_M = -0.050
# cup_v26d: David observed the left gripper 2.0-2.5 cm too far to E.T.'s left.
# +y in the arm frame moves toward E.T.'s right/centre. Right arm is unchanged.
RIM_LEFT_INWARD_CORRECTION_M = 0.020
_det = RIM_WRIST_DX_DCX * RIM_WRIST_DY_DCY - RIM_WRIST_DX_DCY * RIM_WRIST_DY_DCX
RIM_LEFT_WRIST_TARGET_CX = RIM_WRIST_TARGET_CX - RIM_WRIST_DX_DCY * RIM_LEFT_INWARD_CORRECTION_M / _det
RIM_LEFT_WRIST_TARGET_CY = RIM_WRIST_TARGET_CY + RIM_WRIST_DX_DCX * RIM_LEFT_INWARD_CORRECTION_M / _det
RIM_WRIST_SERVO_MAX_STEP_M = 0.045
# cup_v19: after a rim grasp, lift higher than the approach hover (z=0.00) so the head
# camera sees the cup clearly off the cardboard. z=0.040 is ~9.5 cm above the rim wrist
# height z=-0.055. IK sweep r=0.16..0.24: reachable or lowered by the hover solver, 0 hard hits.
RIM_POST_LIFT_Z_M = 0.040
# cup_v21: verified transit pose {1: 1677, 2: 1783, 3: 2327, 4: 2625, 5: 930}
# raised by 1.8 cm (wrist z 0.0362 -> 0.0542) while keeping gripper elevation ~-93 deg,
# so the hanging cup clears the white holder rim. IK: (0.1637, -0.1047, 0.0542),
# pitch 75.59 deg, roll -98.262 deg, elbow branch +1.
CUP_V21_TRANSIT_TICKS = {1: 1677, 2: 1745, 3: 2292, 4: 2771, 5: 930}
CUP_V21_TRANSIT_RAISE_M = 0.018
# cup_v23: David's 22:16 photos: the hanging cup still touched the front rim of the white
# bowl and hung tilted. Raise the transit pose by another 1.8 cm (wrist z 0.0542 -> 0.0722)
# and hold the gripper straight down (elevation -90 deg instead of -93 deg).
# IK: (0.1637, -0.1047, 0.0722), pitch 78.94 deg, roll -98.262 deg, elbow branch +1.
# et_body_model: 0 hard collisions with the held cup.
CUP_V23_TRANSIT_TICKS = {1: 1584, 2: 1414, 3: 2360, 4: 3259, 5: 1024}
CUP_V23_TRANSIT_RAISE_M = 0.092
# cup_v25: seamless cupholder placement straight after the post-lift check.
# cup_v24 video: after the transit lift the cup already hung centred over the white bowl
# (transit wrist FK (0.1637, -0.1047, 0.0722), elevation -90 deg). The separate place.py
# then moved to (0.072, -0.090): 9.2 cm back toward the centre column and 1.5 cm to the
# left, which pulled the cup into the rear bowl rim. Place at the transit (x, y) instead.
# et_body_model: 0 hard collisions with the held cup for transit -> above -> set-down,
# and 0 hard collisions for the vertical retreat and the park (cup released).
CUP_V25_PLACE_X_M = 0.110
# cup_v29f: v29e dropped the hanging cup ~4.5-5 cm too far forward (+X) onto the front
# bowl rim. Right-arm cupholder drop-off moves 4.75 cm back toward E.T. (-X); Y unchanged.
CUP_V29F_RIGHT_PLACE_X_M = 0.0775  # cup_v30: +1.5 cm forward into bowl centre
# cup_v29f: pre-drop transit and hover raised by 2 cm so the hanging cup clears the bowl rim.
CUP_V29F_RIGHT_RAISE_M = 0.020
RIGHT_V29F_TRANSIT_TICKS = {1: 1677, 2: 1704, 3: 2167, 4: 3066, 5: 930}
CUP_V25_PLACE_Y_M = -0.095
# cup_v26e: the cup is grasped 6 cm higher, so it hangs 6 cm lower below the wrist.
# Set-down is fully compensated (+6 cm). Transit/above/retreat are raised as far as
# the vertical wrist allows with J4 margin; horizontal placement coordinates are unchanged.
CUP_V25_ABOVE_Z_M = 0.128
# cup_v27: right-arm set-down keeps its previous offset to the grasp (+12 mm).
CUP_V25_SET_DOWN_Z_M = 0.050
# Left arm: David's taught placement grasp z=-0.1020 m -> vertical wrist z=+0.018 m.
CUP_V27_LEFT_SET_DOWN_Z_M = round(RIM_TAUGHT_PLACE_GRASP_Z_M + 0.120, 3)
# Slightly lower left transit/above height gives J4 more margin at the new, closer point.
CUP_V27_LEFT_ABOVE_Z_M = 0.120
CUP_V25_RETREAT_Z_M = 0.128
CUP_V25_PLACE_ELEV_DEG = -90.0
CUP_V25_PLACE_TARGETS = ("cupholder", "cupholder_and_unload", "unload_cupholder")
# cup_v28: the right arm keeps the proven cup_v25b (1405d8c) grasp + placement.
# cup_v26/v27 changed roll, opening, grasp height, hover and set-down globally.
RIGHT_V25B_ROLL_TICK = 928.0
RIGHT_V25B_ROLL_DEG = (RIGHT_V25B_ROLL_TICK - 2048.0) / TICKS_PER_DEG
RIGHT_V25B_OPEN_TICK = 2800
RIGHT_V25B_HEIGHT_ABOVE_TABLE_M = 0.162  # wrist z = -0.055 m
RIGHT_V25B_HOVER_ABOVE_TABLE_M = 0.217  # wrist z = 0.000 m
RIGHT_V25B_TRANSIT_TICKS = {1: 1677, 2: 1719, 3: 2242, 4: 2885, 5: 930}
RIGHT_V25B_TRANSIT_RAISE_M = 0.036
RIGHT_V25B_ABOVE_Z_M = 0.084
RIGHT_V25B_SET_DOWN_Z_M = 0.028
RIGHT_V25B_RETREAT_Z_M = 0.105
# Low-hover wrist calibration recorded at J5=928 (cup_v25b).
RIGHT_V25B_WRIST_TARGET_CX = 0.4454041107152837
RIGHT_V25B_WRIST_TARGET_CY = 0.4381996045869365
RIGHT_V25B_WRIST_DX_DCX = -0.022955787741233618
RIGHT_V25B_WRIST_DX_DCY = 0.08139164502660409
RIGHT_V25B_WRIST_DY_DCX = -0.06966892782894248
RIGHT_V25B_WRIST_DY_DCY = -0.08762027966768542

# cup_v28 left unload: David's taught bowl centre, vertical -90 deg.
UNLOAD_BOWL_X_M = 0.0908
UNLOAD_BOWL_Y_M = 0.0682
UNLOAD_BOWL_GRASP_Z_M = -0.1020
UNLOAD_BOWL_WRIST_Z_M = round(UNLOAD_BOWL_GRASP_Z_M + 0.120, 3)  # +0.018
UNLOAD_HIGH_Z_M = 0.120
UNLOAD_TRAY_X_M = 0.205  # cup_v30: +3.0 cm forward (+X), away from the back box wall
UNLOAD_TRAY_Y_M = 0.020  # cup_v30: arm +Y 4.0 cm, physical -Y, inward off the left box wall
# cup_v30: x=0.205 is unreachable at wrist z=0.120 (J4>3400); 0.105 keeps J4 margin.
UNLOAD_TRAY_HIGH_Z_M = 0.105
# Standing rim grasp on the cardboard is grasp_z=-0.1478. Set down ~4 mm higher.
UNLOAD_TRAY_GRASP_Z_M = -0.1540
UNLOAD_TRAY_WRIST_Z_M = round(UNLOAD_TRAY_GRASP_Z_M + 0.120, 3)  # -0.034
UNLOAD_RETRACT_Z_M = 0.100
UNLOAD_LATERAL_CLAMP_M = 0.020
UNLOAD_BOWL_ACCEPT_M = 0.060
UNLOAD_MIN_VOLTAGE_V = 11.0

# cup_v26: hardware-verified lateral sign (cup_v18): positive arm y / J1>2048 moves
# toward E.T.'s RIGHT on both arms. et_body_model.py still labels positive arm y as
# left, so its literal transform puts the successful right-arm placement outside the
# basket. Physical robot frame below: +X forward, +Y left; right base y=-0.1425,
# left base y=+0.1425; physical y = base y - arm y.
CUP_V26_ARM_BASE_Y_M = {"left": 0.1425, "right": -0.1425}
# Right placement (0.110, -0.095) -> physical (0.110, -0.0475). The same point would
# need left y=+0.190: that hits the central mast and the retreat exceeds J4 limits.
# cup_v26c: David asked to place 5 cm closer to the left arm. Decreasing arm-frame y
# increases physical robot y (left): +0.0925 -> physical y +0.050 m.
# cup_v27: David's taught placement put the cup in the centre of the white bowl.
# Use the taught GRASP point (0.0908, +0.0682), not the tilted wrist position.
CUP_V27_LEFT_PLACE_X_M = 0.0908
CUP_V26_LEFT_PLACE_Y_M = 0.0682
# Mirror J1 only. Both arms use the same demonstrated J5 roll (~928-930).
CUP_V23_TRANSIT_TICKS_LEFT = {1: 2468, 2: 1231, 3: 2574, 4: 3196, 5: 1024}


def cupholder_physical_xy(arm: str, x: float, y: float) -> Tuple[float, float]:
    if arm not in CUP_V26_ARM_BASE_Y_M:
        raise SafetyViolation(f"Refused cupholder arm={arm!r}: must be 'left' or 'right'.")
    return (round(float(x), 5), round(CUP_V26_ARM_BASE_Y_M[arm] - float(y), 5))


def cupholder_place_xy(arm: str) -> Tuple[float, float]:
    if arm == "right":
        return (CUP_V29F_RIGHT_PLACE_X_M, CUP_V25_PLACE_Y_M)
    if arm == "left":
        return (CUP_V27_LEFT_PLACE_X_M, CUP_V26_LEFT_PLACE_Y_M)
    raise SafetyViolation(f"Refused cupholder arm={arm!r}: must be 'left' or 'right'.")


def cupholder_place_z(arm: str) -> Tuple[float, float, float]:
    if arm == "left":
        return (CUP_V27_LEFT_ABOVE_Z_M, CUP_V27_LEFT_SET_DOWN_Z_M, CUP_V27_LEFT_ABOVE_Z_M)
    # cup_v28: right placement returns to the cup_v25b heights that placed 2/2.
    return (RIGHT_V25B_ABOVE_Z_M + CUP_V29F_RIGHT_RAISE_M, RIGHT_V25B_SET_DOWN_Z_M, RIGHT_V25B_RETREAT_Z_M)


def rim_roll_deg_for_arm(arm: str) -> float:
    if str(arm) == "right":
        return RIGHT_V25B_ROLL_DEG
    return GRASP_RIM_ROLL_DEG


def rim_open_tick_for_arm(arm: str) -> int:
    if str(arm) == "right":
        return RIGHT_V25B_OPEN_TICK
    return RIM_GRIPPER_OPEN_TICK


def rim_height_above_table_for_arm(arm: str) -> float:
    if str(arm) == "right":
        return RIGHT_V25B_HEIGHT_ABOVE_TABLE_M
    return RIM_HEIGHT_ABOVE_TABLE_M


def rim_hover_above_table_for_arm(arm: str) -> float:
    if str(arm) == "right":
        return RIGHT_V25B_HOVER_ABOVE_TABLE_M
    return RIM_HOVER_ABOVE_TABLE_M


RIM_WRIST_SERVO_TOL = 0.045
RIM_WRIST_MIN_CONFIDENCE = 0.45
# cup_v13: minimum wrist-camera confidence for a post-lift "held" to override the head camera.
POST_LIFT_WRIST_MIN_CONFIDENCE = 0.6
# cup_v9: David's rim photo (wrist_right, left jaw INSIDE the pink cup, right jaw outside)
# shows the cup-opening centre at about (0.347, 0.652); the rim wall passes between the
# jaws at x ~= 0.52. That photo is taken AT the rim. Hover wrist frames see the same cup
# higher in the image (cup_v8 hover opening centre ~(0.36, 0.53), cup_v7 hover near the
# taught wrist ~(0.37, 0.31)), so the hover servo keeps its own target and the rim-photo
# pixel is recorded for the descent view instead of being chased at hover.
RIM_PHOTO_OPENING_CX = 0.347
RIM_PHOTO_OPENING_CY = 0.652
RIM_PHOTO_WALL_X = 0.52
# cup_v9 tip-aware wrist placement. The jaw contact used for the rim straddle is
# ~11 cm from the wrist (body-model grasp point 0.120 m, jaw tip 0.157 m).
# cup_v8 commanded the WRIST onto the head-camera cup point, so the jaws landed
# ~3-5 cm short. Place the 11 cm point on that cup point instead.
RIM_TIP_LENGTH_M = 0.120  # cup_v16: body-model grasp point, so FK grasp lands on the cup
# Elevation of the tip vector used only for this placement. David's later rim poses
# measure -121.8 deg and -131.6 deg; -115 deg is inside the -108..-122 band and,
# together with the straddle yaw bias, lands the wrist on his measured wrist.
# The executed motion still holds RIM_TAUGHT_GRIPPER_ELEV_DEG (-101.15).
RIM_TIP_OFFSET_ELEV_DEG = -115.0
# The tip vector is radial. David's taught wrist is also ~2 cm further toward -Y
# (more negative yaw) than a purely radial offset from the cup_v8 head point.
RIM_STRADDLE_YAW_BIAS_DEG = 0.0
# cup_v26e: straight-down rim grasp. Keep -90 deg through the core workspace and
# lean only slightly forward beyond r=0.22 m to preserve J4 margin at high hover.
RIM_FORWARD_ELEV_NEAR_DEG = -90.0
RIM_FORWARD_ELEV_FAR_DEG = -82.0
RIM_FORWARD_ELEV_NEAR_R_M = 0.22
RIM_FORWARD_ELEV_FAR_R_M = 0.236
# cup_v26c: high hover for both arms; unreachable targets are refused, never lowered.
RIM_HOVER_Z_M = 0.080
# Far cup: vertical wrist at r=0.25 m and z=-0.055 m has r_3d 0.256 m > 0.2505 m.
# Raise the rim wrist to -0.010 m so r_3d stays inside the workspace.
RIM_FAR_DESCEND_R_M = 0.245
RIM_FAR_DESCEND_Z_M = -0.020
# Wrist-camera snap (bridge helper timeout 10 s) failed transiently on cup_v8
# attempts 1-2. Retry with a short backoff before falling back.
CAM_SNAP_RETRIES = 2
CAM_SNAP_RETRY_BACKOFF_SEC = 0.35


def normalize_camera_name(camera: Any) -> str:
    if not isinstance(camera, str):
        raise SafetyViolation(f"Refused camera={camera!r}: must be one of {list(VALID_CAMERAS)}.")
    canonical = CAMERA_ALIASES.get(camera.strip(), camera.strip())
    if canonical not in VALID_CAMERAS:
        raise SafetyViolation(f"Refused camera={camera!r}: must be one of {list(VALID_CAMERAS)}.")
    return canonical


# ---------------------------------------------------------------------------
# Hand-Eye 2D Projective Homography & Calibration (pure Python stdlib)
# ---------------------------------------------------------------------------

def _solve_linear_8x8(A: List[List[float]], b: List[float]) -> List[float]:
    """Solve an 8x8 linear system A x = b via Gaussian elimination with partial pivoting."""
    n = len(b)
    M = [list(A[i]) + [float(b[i])] for i in range(n)]
    for col in range(n):
        pivot_row = max(range(col, n), key=lambda r: abs(M[r][col]))
        if abs(M[pivot_row][col]) < 1e-12:
            raise ValueError("Singular or degenerate calibration geometry (collinear points).")
        if pivot_row != col:
            M[col], M[pivot_row] = M[pivot_row], M[col]
        piv = M[col][col]
        for j in range(col, n + 1):
            M[col][j] /= piv
        for r in range(n):
            if r == col:
                continue
            factor = M[r][col]
            if factor != 0.0:
                for j in range(col, n + 1):
                    M[r][j] -= factor * M[col][j]
    return [M[i][n] for i in range(n)]


def solve_homography(
    src_pts: List[Tuple[float, float]],
    dst_pts: List[Tuple[float, float]],
) -> List[List[float]]:
    """Compute 3x3 projective homography mapping normalized image (u, v) -> table (x, y).

    Requires >= 4 non-collinear correspondences. Solves normal equations (A^T A) h = A^T b.
    """
    if len(src_pts) != len(dst_pts) or len(src_pts) < 4:
        raise ValueError("Homography requires at least 4 (u, v) -> (x, y) point pairs.")
    rows: List[List[float]] = []
    rhs: List[float] = []
    for (u, v), (x, y) in zip(src_pts, dst_pts):
        rows.append([u, v, 1.0, 0.0, 0.0, 0.0, -x * u, -x * v])
        rhs.append(x)
        rows.append([0.0, 0.0, 0.0, u, v, 1.0, -y * u, -y * v])
        rhs.append(y)
    # Normal equations: AtA (8x8), Atb (8)
    AtA = [[0.0] * 8 for _ in range(8)]
    Atb = [0.0] * 8
    for r, y_val in zip(rows, rhs):
        for i in range(8):
            ri = r[i]
            if ri == 0.0:
                continue
            Atb[i] += ri * y_val
            for j in range(8):
                AtA[i][j] += ri * r[j]
    h = _solve_linear_8x8(AtA, Atb)
    return [
        [h[0], h[1], h[2]],
        [h[3], h[4], h[5]],
        [h[6], h[7], 1.0],
    ]


def apply_homography(H: List[List[float]], u: float, v: float) -> Tuple[float, float]:
    w = H[2][0] * u + H[2][1] * v + H[2][2]
    if abs(w) < 1e-9:
        raise ValueError("Homography projection denominator near zero.")
    x = (H[0][0] * u + H[0][1] * v + H[0][2]) / w
    y = (H[1][0] * u + H[1][1] * v + H[1][2]) / w
    return (x, y)


class HandEyeCalibration:
    """Stores head-camera -> table-plane homography & wrist servoing gains in JSON."""

    def __init__(self, path: str = DEFAULT_CALIBRATION_PATH) -> None:
        self.path = path
        self.points: List[Dict[str, Any]] = []
        self.homography: Optional[List[List[float]]] = None
        self.rms_error_mm: Optional[float] = None
        self.z_table_m: float = DEFAULT_Z_TABLE_M
        self.z_hover_m: float = DEFAULT_Z_HOVER_M
        self.head_pan: int = CAL_HEAD_PAN_FALLBACK
        self.head_tilt: int = CAL_HEAD_TILT_FALLBACK
        self.head_pose_source: str = "fallback"
        self.wrist_servo: Dict[str, Dict[str, float]] = {
            "left": {"gain_x": WRIST_SERVO_DEFAULT_GAIN, "gain_y": WRIST_SERVO_DEFAULT_GAIN, "sign_x": -1.0, "sign_y": 1.0},
            "right": {"gain_x": WRIST_SERVO_DEFAULT_GAIN, "gain_y": WRIST_SERVO_DEFAULT_GAIN, "sign_x": -1.0, "sign_y": 1.0},
        }
        self.load()

    @property
    def calibrated(self) -> bool:
        return self.homography is not None and len(self.points) >= 4

    def load(self) -> None:
        if not self.path or not os.path.isfile(self.path):
            return
        try:
            with open(self.path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            if not isinstance(data, dict):
                return
            self.points = list(data.get("points") or [])
            if _is_finite_number(data.get("z_table_m")):
                self.z_table_m = float(data["z_table_m"])
            if _is_finite_number(data.get("z_hover_m")):
                self.z_hover_m = float(data["z_hover_m"])
            if isinstance(data.get("wrist_servo"), dict):
                for side in ("left", "right"):
                    if isinstance(data["wrist_servo"].get(side), dict):
                        self.wrist_servo[side].update(data["wrist_servo"][side])
            if _is_finite_number(data.get("head_pan")) and _is_finite_number(data.get("head_tilt")):
                self.head_pan = int(data["head_pan"])
                self.head_tilt = int(data["head_tilt"])
                self.head_pose_source = "calibration_file"
            self._recompute()
        except Exception:
            pass

    def save(self) -> None:
        if not self.path:
            return
        payload = {
            "version": 1,
            "calibrated": self.calibrated,
            "z_table_m": self.z_table_m,
            "z_hover_m": self.z_hover_m,
            "rms_error_mm": self.rms_error_mm,
            "homography": self.homography,
            "wrist_servo": self.wrist_servo,
            "head_pan": self.head_pan,
            "head_tilt": self.head_tilt,
            "head_pose_source": self.head_pose_source,
            "points": self.points,
            "updated_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        }
        parent = os.path.dirname(os.path.abspath(self.path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(self.path, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=2, ensure_ascii=False)

    def _recompute(self) -> None:
        if len(self.points) < 4:
            self.homography = None
            self.rms_error_mm = None
            return
        src = [(float(p["cx"]), float(p["cy"])) for p in self.points]
        dst = [(float(p["x_m"]), float(p["y_m"])) for p in self.points]
        try:
            H = solve_homography(src, dst)
            sq_err = 0.0
            for (u, v), (tx, ty) in zip(src, dst):
                px, py = apply_homography(H, u, v)
                sq_err += (px - tx) ** 2 + (py - ty) ** 2
            self.homography = H
            self.rms_error_mm = round(math.sqrt(sq_err / len(src)) * 1000.0, 2)
        except Exception:
            self.homography = None
            self.rms_error_mm = None

    def set_head_pose(self, pan: int, tilt: int) -> None:
        self.head_pan = int(pan)
        self.head_tilt = int(tilt)
        self.head_pose_source = "recorded_at_calibration"

    def add_point(self, cx: float, cy: float, x_m: float, y_m: float, label: str = "") -> Dict[str, Any]:
        self.points.append({
            "cx": round(float(cx), 5),
            "cy": round(float(cy), 5),
            "x_m": round(float(x_m), 5),
            "y_m": round(float(y_m), 5),
            "label": str(label or f"pt_{len(self.points) + 1}")[:40],
        })
        self._recompute()
        self.save()
        return self.status()

    def set_heights(self, z_table_m: Optional[float] = None, z_hover_m: Optional[float] = None) -> Dict[str, Any]:
        if z_table_m is not None:
            self.z_table_m = float(z_table_m)
        if z_hover_m is not None:
            self.z_hover_m = float(z_hover_m)
        self.save()
        return self.status()

    def reset(self) -> Dict[str, Any]:
        self.points = []
        self.homography = None
        self.rms_error_mm = None
        self.save()
        return self.status()

    def image_to_table(self, cx: float, cy: float) -> Tuple[float, float, bool]:
        """Map head-camera normalized (cx, cy) -> (x_m, y_m, calibrated)."""
        u = max(0.0, min(1.0, float(cx)))
        v = max(0.0, min(1.0, float(cy)))
        if self.homography is not None:
            x_m, y_m = apply_homography(self.homography, u, v)
            return (round(x_m, 4), round(y_m, 4), True)
        # Sensible default linear geometry fallback for uncalibrated head camera:
        #   cx in [0, 1] (left..right) -> y in [+0.14, -0.14] m
        #   cy in [0, 1] (top..bottom) -> x in [0.21, 0.10] m
        x_m = 0.21 - 0.11 * v
        y_m = 0.14 * (1.0 - 2.0 * u)
        return (round(x_m, 4), round(y_m, 4), False)

    def status(self) -> Dict[str, Any]:
        return {
            "calibrated": self.calibrated,
            "num_points": len(self.points),
            "rms_error_mm": self.rms_error_mm,
            "z_table_m": self.z_table_m,
            "z_hover_m": self.z_hover_m,
            "wrist_servo": self.wrist_servo,
            "head_pan": self.head_pan,
            "head_tilt": self.head_tilt,
            "head_pose_source": self.head_pose_source,
            "cal_path": self.path,
            "points": list(self.points),
        }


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

    # --- et_drive hooks (right board, wheel servos ID 9 left / ID 10 right) ---
    def read_wheel_voltages(self) -> Dict[int, Optional[float]]:
        """Read reg 62 on wheel servos 9 and 10. None = no reply."""
        raise NotImplementedError

    def prepare_wheels(self) -> None:
        """Put wheels 9 & 10 into wheel mode (reg 33 = 1), gentle accel, torque on."""
        raise NotImplementedError

    def set_wheel_speeds(self, speed9: int, speed10: int) -> None:
        """Write signed speeds (sign-magnitude) to reg 46 of wheels 9 & 10."""
        raise NotImplementedError

    def stop_wheels_torque_off(self) -> None:
        """reg 46 = 0 on wheels 9 & 10, then reg 40 = 0 on wheels 9 & 10."""
        self.zero_wheels()

    def snap(self, camera: str) -> Dict[str, Any]:
        """Capture image metadata/payload from 'head', 'wrist_left', 'wrist_right', or 'room'."""
        raise NotImplementedError

    def locate_object(self, image_b64: str, target: str, camera: str) -> Dict[str, Any]:
        """Run 2D vision grounding on a JPEG base64 image and return {found, label, cx, cy, bbox, confidence, note}."""
        raise NotImplementedError

    def list_cameras(self) -> Dict[str, Any]:
        """Return currently discovered camera UIDs and metadata."""
        return {}


class SimHardwareAdapter(HardwareAdapter):
    """Full in-memory hardware simulator for --sim mode and automated unit tests."""

    mode: str = "sim"

    def __init__(
        self,
        voltage_left: float = 12.1,
        voltage_right: float = 12.0,
        tick_sleep: float = TICK_INTERVAL_SEC,
        snap_callback: Optional[Callable[[str], Dict[str, Any]]] = None,
        locate_callback: Optional[Callable[[str, str, str], Dict[str, Any]]] = None,
    ) -> None:
        self._lock = threading.Lock()
        self.voltage: Dict[str, float] = {"left": voltage_left, "right": voltage_right}
        self.tick_sleep = tick_sleep
        self.snap_callback = snap_callback
        self.locate_callback = locate_callback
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

    def read_wheel_voltages(self) -> Dict[int, Optional[float]]:
        with self._lock:
            v = float(self.voltage["right"])
            return {9: v, 10: v}

    def prepare_wheels(self) -> None:
        with self._lock:
            self.wheel_mode = {9: 1, 10: 1}
            for wid in (9, 10):
                self.torque_enabled["right"][wid] = True

    def set_wheel_speeds(self, speed9: int, speed10: int) -> None:
        with self._lock:
            self.wheel_speeds[9] = int(speed9)
            self.wheel_speeds[10] = int(speed10)
            self.wheel_speed_history = getattr(self, "wheel_speed_history", [])
            self.wheel_speed_history.append((int(speed9), int(speed10)))

    def stop_wheels_torque_off(self) -> None:
        with self._lock:
            self.wheel_speeds[9] = 0
            self.wheel_speeds[10] = 0
            self.zero_wheels_calls += 1
            for wid in (9, 10):
                self.torque_enabled["right"][wid] = False

    def snap(self, camera: str) -> Dict[str, Any]:
        if self.snap_callback is not None:
            return self.snap_callback(camera)
        dummy_b64 = base64.b64encode(b"\xff\xd8\xff\xe0SIM_JPEG\xff\xd9").decode("ascii")
        return {
            "camera": camera,
            "camera_uid": f"sim-{camera}",
            "simulated": True,
            "mime": "image/jpeg",
            "image_base64": dummy_b64,
            "bytes": len(base64.b64decode(dummy_b64)),
            "width": 1280,
            "height": 720,
            "format": "jpeg",
            "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
            "note": "Simulated camera snapshot (--sim mode). Wire snap_callback for live USB cameras.",
        }

    def locate_object(self, image_b64: str, target: str, camera: str) -> Dict[str, Any]:
        if self.locate_callback is not None:
            return self.locate_callback(image_b64, target, camera)
        return {
            "ok": True,
            "found": True,
            "label": target,
            "cx": 0.48,
            "cy": 0.52,
            "bbox": [0.40, 0.44, 0.56, 0.60],
            "confidence": 0.92,
            "note": f"Simulated vision grounding for '{target}' on '{camera}'.",
            "model": "sim-mock-vision",
        }

    def list_cameras(self) -> Dict[str, Any]:
        return {
            "head": "sim-head",
            "wrist_left": "sim-wrist_left",
            "wrist_right": "sim-wrist_right",
            "room": "sim-room",
        }


# ---------------------------------------------------------------------------
# System 0 & System 1 — Analytical IK, Safety Validation, and Tool Executor
# ---------------------------------------------------------------------------

def wrist_target_for_tip(
    x_tip: float,
    y_tip: float,
    z_tip: float,
    elev_deg: float = RIM_TIP_OFFSET_ELEV_DEG,
    length_m: float = RIM_TIP_LENGTH_M,
    yaw_bias_deg: float = 0.0,
) -> Tuple[float, float, float]:
    """Wrist position that puts the point length_m along the gripper onto the tip target.

    tip = wrist + L * [cos(elev)*cos(yaw), cos(elev)*sin(yaw), sin(elev)]
    wrist = tip - that vector.
    yaw_bias_deg rotates the resulting wrist around the arm base so the rim straddle
    can sit slightly off the radial line (David's taught poses).
    """
    yaw = math.atan2(float(y_tip), float(x_tip))
    elev = math.radians(float(elev_deg))
    length = float(length_m)
    wx = float(x_tip) - length * math.cos(elev) * math.cos(yaw)
    wy = float(y_tip) - length * math.cos(elev) * math.sin(yaw)
    wz = float(z_tip) - length * math.sin(elev)
    bias = math.radians(float(yaw_bias_deg))
    if abs(bias) > 1e-12:
        cb, sb = math.cos(bias), math.sin(bias)
        wx, wy = wx * cb - wy * sb, wx * sb + wy * cb
    return wx, wy, wz


def rim_forward_elevation_deg(r_horiz_m: float, arm: Optional[str] = None) -> float:
    """cup_v26e rim gripper elevation (deg, -90 = straight down) for a cup at r_horiz_m.

    cup_v28: the right arm keeps the cup_v25b elevation schedule that grasped and
    placed the cup 2/2.
    """
    r = float(r_horiz_m)
    if str(arm) == "right":
        if r <= 0.16:
            return -130.0
        if r < 0.20:
            t = (r - 0.16) / (0.20 - 0.16)
            return -130.0 + t * (-101.0 - (-130.0))
        if r <= 0.21:
            return -101.0
        if r < 0.23:
            t = (r - 0.21) / (0.23 - 0.21)
            return -101.0 + t * (-95.0 - (-101.0))
        if r < 0.24:
            t = (r - 0.23) / (0.24 - 0.23)
            return -95.0 + t * (-90.0 - (-95.0))
        return -90.0
    if r <= RIM_FORWARD_ELEV_NEAR_R_M:
        return RIM_FORWARD_ELEV_NEAR_DEG
    if r < RIM_FORWARD_ELEV_FAR_R_M:
        t = (r - RIM_FORWARD_ELEV_NEAR_R_M) / (RIM_FORWARD_ELEV_FAR_R_M - RIM_FORWARD_ELEV_NEAR_R_M)
        return RIM_FORWARD_ELEV_NEAR_DEG + t * (RIM_FORWARD_ELEV_FAR_DEG - RIM_FORWARD_ELEV_NEAR_DEG)
    return RIM_FORWARD_ELEV_FAR_DEG


def rim_descend_z_for_cup(r_horiz_m: float, z_rim_m: float) -> float:
    """cup_v16: keep the rim wrist height, except raise a ~25 cm cup onto the reach envelope."""
    if float(r_horiz_m) >= RIM_FAR_DESCEND_R_M:
        return max(float(z_rim_m), RIM_FAR_DESCEND_Z_M)
    return float(z_rim_m)


def rim_topdown_wrist_delta(
    cx: float,
    cy: float,
    target_cx: float = RIM_WRIST_TARGET_CX,
    target_cy: float = RIM_WRIST_TARGET_CY,
    profile: Optional[str] = None,
) -> Tuple[float, float]:
    """Map a top-down rim wrist observation to a bounded (dx, dy) correction.

    cup_v6: the pink cup sits up and left of the white jaw in the hover wrist image,
    about 3-4 cm ahead of the gripper. The calibrated mapping steps +x toward the cup.
    """
    dcx = float(target_cx) - float(cx)
    dcy = float(target_cy) - float(cy)
    if profile == "right_v25b":
        dx = RIGHT_V25B_WRIST_DX_DCX * dcx + RIGHT_V25B_WRIST_DX_DCY * dcy
        dy = RIGHT_V25B_WRIST_DY_DCX * dcx + RIGHT_V25B_WRIST_DY_DCY * dcy
    else:
        dx = RIM_WRIST_DX_DCX * dcx + RIM_WRIST_DX_DCY * dcy
        dy = RIM_WRIST_DY_DCX * dcx + RIM_WRIST_DY_DCY * dcy
    step = math.hypot(dx, dy)
    if step > RIM_WRIST_SERVO_MAX_STEP_M and step > 1e-9:
        scale = RIM_WRIST_SERVO_MAX_STEP_M / step
        dx *= scale
        dy *= scale
    return dx, dy


# cup_v26g: calibration for the high (+0.080 m), vertical (-90 deg) hover.
# cup_v26f: the cup appeared near (0.864, 0.143) when the left wrist was directly
# above the head-camera position. The old low-hover target (0.2335, 0.3784) drove
# the arm outward. The head position already includes the left 2 cm inward offset.
# Both arms have the same wrist roll and camera mounting; mirror only the yaw
# dependence of the target for the right arm.
RIM_HIGH_WRIST_TARGET_CX = 0.8640
RIM_HIGH_WRIST_TARGET_CY = 0.1427
RIM_HIGH_WRIST_REF_YAW_RAD = math.atan2(-0.0355, 0.1643)
RIM_HIGH_WRIST_CX_PER_YAW = -0.0652
RIM_HIGH_WRIST_CY_PER_YAW = 0.1268
# Image motion per metre fitted to the high-hover wrist frames:
#   dcx = -1.532*dx - 1.532*dy
#   dcy =  2.722*dx - 2.722*dy
# Inverting gives the robot correction for (target - observed). Use 60% gain.
RIM_HIGH_WRIST_GAIN = 0.60
RIM_HIGH_WRIST_DX_DCX = -0.32637
RIM_HIGH_WRIST_DX_DCY = 0.18369
RIM_HIGH_WRIST_DY_DCX = -0.32637
RIM_HIGH_WRIST_DY_DCY = -0.18369
RIM_HIGH_WRIST_MAX_STEP_M = 0.010
RIM_HIGH_WRIST_MAX_DRIFT_M = 0.020
RIM_HIGH_WRIST_TOL_M = 0.005


# cup_v27: refit the yaw dependence from the initial high-hover frames of cup_v26f
# and both cup_v26g runs. The cup_v26g coefficients had the opposite sign: at more
# negative yaw the cup appeared LOWER in the wrist image, while the target moved up,
# which drove run 2 inward to the 2 cm limit.
RIM_HIGH_WRIST_TARGET_CX = 0.8521
RIM_HIGH_WRIST_TARGET_CY = 0.1468
RIM_HIGH_WRIST_CX_PER_YAW = 0.2185
RIM_HIGH_WRIST_CY_PER_YAW = -0.4327

# The high-hover calibration above was recorded at J5=928. Rotate it to the current
# roll with the same hardware-verified sign as _rim_wrist_rotate_j5_216_to_current().
_RIM_HIGH_ROLL_PHI = math.radians((GRASP_RIM_ROLL_TICK - 928.0) / TICKS_PER_DEG)
_RIM_HIGH_C = math.cos(_RIM_HIGH_ROLL_PHI)
_RIM_HIGH_S = math.sin(_RIM_HIGH_ROLL_PHI)


def rim_high_wrist_rotate(cx: float, cy: float) -> Tuple[float, float]:
    """Rotate a normalized high-hover image point from J5=928 to the current rim roll."""
    x, y = float(cx) - 0.5, float(cy) - 0.5
    return (
        0.5 + _RIM_HIGH_C * x - _RIM_HIGH_S * y,
        0.5 + _RIM_HIGH_S * x + _RIM_HIGH_C * y,
    )


def rim_high_wrist_target(arm: str, x: float, y: float) -> Tuple[float, float]:
    yaw = math.atan2(float(y), float(x))
    if str(arm) == "right":
        yaw = -yaw
    delta = max(-0.60, min(0.60, yaw - RIM_HIGH_WRIST_REF_YAW_RAD))
    return rim_high_wrist_rotate(
        RIM_HIGH_WRIST_TARGET_CX + RIM_HIGH_WRIST_CX_PER_YAW * delta,
        RIM_HIGH_WRIST_TARGET_CY + RIM_HIGH_WRIST_CY_PER_YAW * delta,
    )


def rim_high_wrist_delta(
    cx: float, cy: float, target_cx: float, target_cy: float
) -> Tuple[float, float]:
    """Full estimated high-hover correction; the caller applies gain and bounds."""
    nx = float(target_cx) - float(cx)
    ny = float(target_cy) - float(cy)
    # Inverse rotation back into the J5=928 calibration frame.
    dcx = _RIM_HIGH_C * nx + _RIM_HIGH_S * ny
    dcy = -_RIM_HIGH_S * nx + _RIM_HIGH_C * ny
    return (
        RIM_HIGH_WRIST_DX_DCX * dcx + RIM_HIGH_WRIST_DX_DCY * dcy,
        RIM_HIGH_WRIST_DY_DCX * dcx + RIM_HIGH_WRIST_DY_DCY * dcy,
    )


def compute_so101_ik(
    arm: str,
    x: Any,
    y: Any,
    z: Any,
    wrist_pitch_deg: Any = 0.0,
    wrist_roll_deg: Any = 0.0,
    elbow_branch: Any = 1,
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

    # Planar 2-link IK in the (r_horiz, z) plane, identical to et_quest_teleop.py SO101Kinematics.
    d = r_3d
    cos_t2 = (d * d - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if cos_t2 < -1.0 - 1e-6 or cos_t2 > 1.0 + 1e-6:
        raise SafetyViolation(
            f"Refused target ({xf:.3f}, {yf:.3f}, {zf:.3f}) m: unreachable by 2-link IK (d={d:.4f} m)."
        )
    cos_t2 = max(-1.0, min(1.0, cos_t2))
    # elbow_branch=+1 (default): theta2 = +acos, the historical solution.
    # elbow_branch=-1: theta2 = -acos, the branch David taught for the top-down rim grasp.
    try:
        branch = int(elbow_branch)
    except Exception:
        branch = 1
    if branch not in (1, -1):
        raise SafetyViolation(f"Refused elbow_branch={elbow_branch!r}: must be +1 or -1.")
    theta2 = branch * math.acos(cos_t2)  # exterior elbow bend: 0 = straight, pi = folded
    beta = math.atan2(zf, r_horiz)
    gamma = math.atan2(L2 * math.sin(theta2), L1 + L2 * math.cos(theta2))
    theta1 = beta + gamma       # upper-arm elevation from horizontal (CCW = up)

    ticks_per_rad = 4096.0 / (2.0 * math.pi)
    # Calibrated tick mapping from et_quest_teleop.py (v4.4), identical for both arms:
    #   J1: +yaw (positive y = left) -> J1 increases
    #   J2: j2 sign -1 -> J2 = 840 - (theta1 - 135deg)
    #   J3: j3 sign +1 -> J3 = 3052 + (theta2 - 140deg); unfolding (theta2 down) decreases J3
    #   J4: compensate forearm pitch change with +d(theta1 - theta2) (quest j4_comp=-1 applied to -dphi)
    j1 = int(round(2048.0 + math.radians(yaw_deg) * ticks_per_rad))
    j2 = int(round(SO101_HOME_POS2 - (theta1 - SO101_THETA1_HOME) * ticks_per_rad))
    j3 = int(round(SO101_HOME_POS3 + (theta2 - SO101_THETA2_HOME) * ticks_per_rad))
    forearm = theta1 - theta2
    j4 = int(round(2048.0 + (forearm - SO101_READY_FOREARM_RAD) * ticks_per_rad + wp * TICKS_PER_DEG))
    j5 = int(round(2048.0 + wr * TICKS_PER_DEG))

    ticks = {1: j1, 2: j2, 3: j3, 4: j4, 5: j5}
    validate_arm_ticks(arm, ticks)
    return ticks


def so101_forearm_pitch_deg(ticks: Dict[int, int]) -> float:
    """Forearm pitch from horizontal (deg, CCW = up), same tick mapping as the IK."""
    tpr = 4096.0 / (2.0 * math.pi)
    th1 = SO101_THETA1_HOME - (float(ticks[2]) - SO101_HOME_POS2) / tpr
    th2 = SO101_THETA2_HOME + (float(ticks[3]) - SO101_HOME_POS3) / tpr
    return math.degrees(th1 - th2)


def so101_gripper_elevation_deg(ticks: Dict[int, int]) -> float:
    """World gripper elevation (deg, -90 = straight down), identical to et_body_model."""
    tpd = TICKS_PER_DEG
    forearm = so101_forearm_pitch_deg(ticks)
    wrist_pitch = (float(ticks[4]) - 2048.0) / tpd - (forearm - math.degrees(SO101_READY_FOREARM_RAD))
    return forearm - wrist_pitch


def rim_pitch_for_elevation(
    arm: str,
    x: float,
    y: float,
    z: float,
    elbow_branch: int,
    elev_deg: float = RIM_TAUGHT_GRIPPER_ELEV_DEG,
) -> float:
    """IK wrist_pitch_deg that puts the gripper at world elevation elev_deg at (x, y, z)."""
    base = compute_so101_ik(
        arm, x, y, z,
        wrist_pitch_deg=0.0,
        wrist_roll_deg=rim_roll_deg_for_arm(arm),
        elbow_branch=elbow_branch,
    )
    return so101_forearm_pitch_deg(base) - float(elev_deg)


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
            # Pan servo ID 7: NEGATIVE ticks = left, POSITIVE ticks = right (verified in et_bridge.py)
            targets[7] = int(round(HEAD_NEUTRAL[7] - pan_deg * TICKS_PER_DEG))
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
        calibration_path: str = DEFAULT_CALIBRATION_PATH,
        grasp_runs_dir: str = DEFAULT_GRASP_RUNS_DIR,
    ) -> None:
        self.adapter = adapter
        self.audit_log_path = audit_log_path
        self.allow_wheels = allow_wheels
        self.calibration = HandEyeCalibration(path=calibration_path)
        self.grasp_runs_dir = grasp_runs_dir
        self.abort_event = threading.Event()
        self._motion_lock = threading.Lock()
        self._audit_lock = threading.Lock()
        self._gripper_state: Dict[str, str] = {"left": "closed", "right": "closed"}
        # Pose-hold state (torque stays on after successful pose moves)
        self.hold_timeout_sec = HOLD_WATCHDOG_SEC
        self._hold_lock = threading.RLock()
        self._held: Dict[str, set] = {"left": set(), "right": set()}
        self._watchdog_timer: Optional[threading.Timer] = None
        self._watchdog_gen = 0
        self._holding_pose = False
        self._motion_started = False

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

    # --- Pose hold + 30 s safety auto-park watchdog -------------------------------

    def _all_torque_off(self) -> None:
        try:
            self.adapter.zero_wheels()
        finally:
            try:
                self.adapter.set_torque_enable("left", [1, 2, 3, 4, 5, 6, 7, 8], False)
            finally:
                self.adapter.set_torque_enable("right", [1, 2, 3, 4, 5, 6, 9, 10], False)
        with self._hold_lock:
            self._held = {"left": set(), "right": set()}
            self._holding_pose = False

    def _cancel_watchdog(self) -> None:
        with self._hold_lock:
            self._watchdog_gen += 1
            t = self._watchdog_timer
            self._watchdog_timer = None
        if t is not None:
            try:
                t.cancel()
            except Exception:
                pass

    def _arm_watchdog(self) -> None:
        with self._hold_lock:
            self._watchdog_gen += 1
            gen = self._watchdog_gen
            old = self._watchdog_timer
            t = threading.Timer(float(self.hold_timeout_sec), self._watchdog_fire, args=(gen,))
            t.daemon = True
            self._watchdog_timer = t
        if old is not None:
            try:
                old.cancel()
            except Exception:
                pass
        t.start()

    def _watchdog_guard(self):
        """Hook for host bridges to serialize watchdog parking with other robot users."""
        import contextlib
        return contextlib.nullcontext(True)

    def _watchdog_fire(self, gen: int) -> None:
        with self._hold_lock:
            if gen != self._watchdog_gen:
                return
        with self._watchdog_guard() as proceed:
            if not proceed:
                # Host is busy with another command; check again shortly.
                with self._hold_lock:
                    if gen == self._watchdog_gen:
                        t = threading.Timer(2.0, self._watchdog_fire, args=(gen,))
                        t.daemon = True
                        self._watchdog_timer = t
                        t.start()
                return
            with self._motion_lock:
                with self._hold_lock:
                    if gen != self._watchdog_gen or not self._holding_pose:
                        return
                    self._watchdog_timer = None
                self.abort_event.clear()
                try:
                    self._check_voltage(["left", "right"])
                    self._park_moves(0.3)
                except Exception:
                    pass
                finally:
                    self._cancel_watchdog()
                    self._all_torque_off()

    def _hold_servos(self, side: str, servo_ids: List[int], apply_limit: bool = True, soft_grip: bool = False) -> None:
        ids = [int(s) for s in servo_ids]
        if apply_limit:
            for sid in ids:
                if sid in (9, 10):
                    continue
                limit = (getattr(self, "_unload_grip_override", None) or SOFT_GRIP_TORQUE) if soft_grip and sid == 6 else HOLD_TORQUE_LIMIT
                self.adapter.set_torque_limit(side, sid, limit)
        self.adapter.set_torque_enable(side, ids, True)
        if soft_grip:
            # Enabling torque (reg 40) resets the STS3215 torque limit (reg 48) to 1000.
            self.adapter.set_torque_limit(side, 6, (getattr(self, "_unload_grip_override", None) or SOFT_GRIP_TORQUE))
        with self._hold_lock:
            self._held[side].update(ids)
            self._holding_pose = True

    def _finish_move(
        self,
        side: str,
        servo_ids: List[int],
        ok: bool,
        hold_after: bool,
        apply_limit: bool = True,
        soft_grip: bool = False,
    ) -> None:
        self.adapter.zero_wheels()
        if not ok:
            # Error / abort: torque off everywhere.
            self._cancel_watchdog()
            self._all_torque_off()
            return
        if hold_after:
            if soft_grip:
                self._hold_servos(side, servo_ids, apply_limit=apply_limit, soft_grip=True)
            else:
                self._hold_servos(side, servo_ids, apply_limit=apply_limit)
        else:
            self.adapter.set_torque_enable(side, list(servo_ids), False)

    def _body_model(self) -> Any:
        if _et_body_model is None:
            return None
        if getattr(self, "_body_model_obj", None) is None:
            try:
                self._body_model_obj = _et_body_model.get_body_model()
            except Exception:
                self._body_model_obj = False
        return self._body_model_obj or None

    def _log_collision(self, arm: str, info: Dict[str, Any]) -> None:
        self._last_collision = info
        try:
            self._audit("body_collision", {"arm": arm, **info}, True, None, 0.0)
        except Exception:
            pass

    def _planned_arm_waypoints(
        self,
        arm: str,
        targets: Dict[int, int],
    ) -> List[Dict[int, int]]:
        """Return intermediate joint waypoints if the body model can reroute a collision.

        Existing tool signatures stay unchanged. If the model is missing, the direct
        path is clear, or no safe reroute exists, the original target is used and the
        collision result is logged.
        """
        model = self._body_model()
        if model is None or arm not in ("left", "right"):
            return []
        if not any(j in targets for j in (1, 2, 3, 4)):
            return []
        try:
            current = self.adapter.read_arm_positions(arm)
            start = {int(k): int(v) for k, v in current.items()}
            goal = dict(start)
            goal.update({int(k): int(v) for k, v in targets.items()})
            holding = self._gripper_state.get(arm) == "soft_grip"
            if not holding:
                return []
            aco = _et_body_model.AttachedObject()
            other = "left" if arm == "right" else "right"
            try:
                other_joints = self.adapter.read_arm_positions(other)
            except Exception:
                other_joints = None
            plan = model.plan_safe_waypoints(
                arm, start, goal, attached_object=aco, other_arm_joints=other_joints
            )
        except Exception as exc:
            self._log_collision(arm, {"error": str(exc)})
            return []
        direct = plan.get("direct_path") or {}
        if direct.get("collision") or plan.get("rerouted") or not plan.get("ok", True):
            self._log_collision(arm, {
                "ok": bool(plan.get("ok")),
                "rerouted": bool(plan.get("rerouted")),
                "obstacles": direct.get("collision") and direct.get("obstacles") or [],
                "message": plan.get("message"),
                "waypoints_added": plan.get("waypoints_added", 0),
                "attached_object": bool(aco),
            })
        if plan.get("ok") and plan.get("rerouted"):
            wps = []
            for wp in plan.get("waypoints", [])[1:-1]:
                item = {int(k): int(v) for k, v in wp.items() if int(k) != 6}
                wps.append(item)
            return wps
        return []

    def _move_arm_interpolated(
        self,
        arm: str,
        targets: Dict[int, int],
        speed: float,
        hold_after: bool = True,
        apply_hold_limit: bool = True,
        _planned: bool = False,
        soft_grip: bool = False,
    ) -> Dict[int, int]:
        """Interruptible 50 Hz rate-limited interpolation for arm servos."""
        validate_arm_ticks(arm, targets)
        if not _planned:
            vias = self._planned_arm_waypoints(arm, targets)
            for via in vias:
                if soft_grip:
                    self._move_arm_interpolated(
                        arm, via, speed, hold_after=True, apply_hold_limit=apply_hold_limit,
                        _planned=True, soft_grip=True,
                    )
                else:
                    self._move_arm_interpolated(
                        arm, via, speed, hold_after=True, apply_hold_limit=apply_hold_limit, _planned=True
                    )
        current = self.adapter.read_arm_positions(arm)
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        servo_ids = sorted(targets.keys())

        ok = False
        self._motion_started = True
        self.adapter.set_torque_enable(arm, servo_ids, True)
        try:
            if soft_grip:
                # Must follow set_torque_enable and precede the first goal write.
                self.adapter.set_torque_limit(arm, 6, (getattr(self, "_unload_grip_override", None) or SOFT_GRIP_TORQUE))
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
            final = self.adapter.read_arm_positions(arm)
            ok = True
            return final
        finally:
            if soft_grip:
                self._finish_move(arm, servo_ids, ok, hold_after, apply_hold_limit, soft_grip=True)
            else:
                self._finish_move(arm, servo_ids, ok, hold_after, apply_hold_limit)

    def _wait_gripper_settled(self, arm: str, target_tick: int, max_wait_s: float = 3.0) -> int:
        """Poll servo 6 until the physical gripper reaches its target or stops moving.

        cup_v11: the close goal is re-written just before this wait, because enabling
        torque at the end of the interpolated close overwrites the goal with the
        mid-move position. Servo 6 can therefore still be standing still for a moment
        before it starts toward close_target. Do not treat that pause as settled
        until at least ~0.25 s (or 4 polls) have passed.
        """
        instant = self._tick_sleep_sec() == 0
        start = time.monotonic()
        prev: Optional[int] = None
        stable = 0
        polls = 0
        min_settle_s = 0.25
        start_pos: Optional[int] = None
        moved = False
        while True:
            raw = self.adapter.read_arm_positions(arm).get(6)
            polls += 1
            elapsed = polls * 0.08 if instant else time.monotonic() - start
            if raw is not None:
                pos = int(raw)
                if self.abort_event.is_set() or pos <= target_tick + 10:
                    return pos
                if start_pos is None:
                    start_pos = pos
                elif abs(pos - start_pos) > 3:
                    moved = True
                if prev is not None and abs(pos - prev) <= 3:
                    stable += 1
                else:
                    stable = 0
                prev = pos
                # A servo that has not moved since the re-commanded goal may still be
                # about to start, so a standstill only counts as settled after motion.
                if moved and stable >= 3 and (elapsed >= min_settle_s or polls >= 4):
                    return pos
            else:
                stable = 0
                elapsed = polls * 0.08 if instant else time.monotonic() - start
            if self.abort_event.is_set() or elapsed >= max_wait_s:
                if prev is None:
                    raise RuntimeError(f"No gripper position feedback from {arm} arm")
                return prev
            if not instant:
                self.abort_event.wait(min(0.08, max_wait_s - elapsed))


    def _move_arm_synchronized(
        self,
        arm: str,
        targets: Dict[int, int],
        speed: float,
        hold_after: bool = True,
    ) -> Dict[int, int]:
        """Joint move where all servos start and arrive together (straight joint-space line).

        _move_arm_interpolated rate-limits every servo independently, so joints with a
        small delta arrive early and the tool bends off the straight line between two
        cartesian waypoints. The rim descent uses this synchronized version so the
        gripper tips stay on the vertical line.
        """
        targets = {int(k): int(v) for k, v in targets.items()}
        validate_arm_ticks(arm, targets)
        current = {int(k): int(v) for k, v in self.adapter.read_arm_positions(arm).items()}
        servo_ids = sorted(targets.keys())
        start = {sid: int(current.get(sid, targets[sid])) for sid in servo_ids}
        max_delta = max(abs(targets[sid] - start[sid]) for sid in servo_ids)
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        n = max(1, int(math.ceil(max_delta / float(max_step))))
        ok = False
        self._motion_started = True
        self.adapter.set_torque_enable(arm, servo_ids, True)
        try:
            for i in range(1, n + 1):
                if self.abort_event.is_set():
                    raise InterruptedError("Motion aborted by et_stop")
                frac = i / float(n)
                cmd = {sid: int(round(start[sid] + (targets[sid] - start[sid]) * frac)) for sid in servo_ids}
                self.adapter.write_arm_positions(arm, cmd)
                if i < n:
                    sleep_s = self._tick_sleep_sec()
                    if sleep_s > 0:
                        if self.abort_event.wait(sleep_s):
                            raise InterruptedError("Motion aborted by et_stop")
            ok = True
            return self.adapter.read_arm_positions(arm)
        finally:
            self._finish_move(arm, servo_ids, ok, hold_after, True)

    def _move_head_interpolated(
        self,
        targets: Dict[int, int],
        speed: float,
        hold_after: bool = True,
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

        ok = False
        self._motion_started = True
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
            final = self.adapter.read_head_positions()
            ok = True
            return final
        finally:
            self._finish_move("left", servo_ids, ok, hold_after)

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
            "cup_grasp_version": CUP_GRASP_VERSION,
            "right_arm_profile": "cup_v25b",
            "bimanual_place_targets": ["cupholder_and_unload", "unload_cupholder"],
            "rim_hover_above_table_m": RIM_HOVER_ABOVE_TABLE_M,
            "left_cupholder_y_m": CUP_V26_LEFT_PLACE_Y_M,
            "left_cupholder_x_m": CUP_V27_LEFT_PLACE_X_M,
            "voltage_v": {"left": vl, "right": vr, "min_required_v": MIN_VOLTAGE},
            "voltage_ok": vl >= MIN_VOLTAGE and vr >= MIN_VOLTAGE,
            "servos_expected": 16,
            "wheels_locked": not (self.allow_wheels or ET_DRIVE_ENABLED),
            "et_drive_enabled": ET_DRIVE_ENABLED,
            "lidar_guard_required": True,
            **self._nav_waypoints_summary(),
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
        # Keep the gripper's own torque limit (e.g. soft grip 380) and never drop arm torque.
        final_pos = self._move_arm_interpolated(arm, {6: target_pos}, speed=0.5, hold_after=True, apply_hold_limit=False)
        if mode in ("close", "soft_grip"):
            # Same hold-time goal overwrite as the grasp close (cup_v11).
            self.adapter.set_torque_limit(arm, 6, torque_limit)
            self.adapter.write_arm_positions(arm, {6: target_pos})
            settled = self._wait_gripper_settled(arm, target_pos)
            final_pos = dict(final_pos)
            final_pos[6] = int(settled)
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
            self._move_head_interpolated({7: 1528, 8: 1850}, speed)  # pan negative = left
            self._move_arm_interpolated("left", {1: 2600, 2: 1550, 3: 2150, 4: 2048, 5: 2048, 6: GRIP_CLOSED_POS}, speed)
        elif action == "point_right":
            self._move_head_interpolated({7: 2568, 8: 1850}, speed)  # pan positive = right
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
        raw_steps = args.get("steps")
        if isinstance(raw_steps, list) and any(
            isinstance(st, dict) and isinstance(st.get("args"), dict) and "d415_calibration" in st["args"]
            for st in raw_steps
        ):
            if len(raw_steps) != 1 or raw_steps[0].get("tool") != "pause":
                raise SafetyViolation("D415 calibration must be a single dedicated sequence step.")
            ca = raw_steps[0]["args"]
            if ca.get("d415_calibration") not in ("execute", "wrist_probe") or ca.get("confirm") != "david_go":
                raise SafetyViolation("D415 calibration requires David's explicit Go.")
            self._preflight_sequence(raw_steps)
            import et_d415_grasp
            if ca.get("d415_calibration") == "wrist_probe":
                return et_d415_grasp.wrist_probe(sys.modules[__name__], self)
            return et_d415_grasp.calibrate(sys.modules[__name__], self)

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

    def _park_moves(
        self, speed: float, active_arm: Optional[str] = None, keep_head: bool = False
    ) -> Tuple[Dict[int, int], Dict[int, int], Dict[int, int]]:
        positions: Dict[str, Dict[int, int]] = {}
        for side in ("left", "right"):
            # cup_v26: after a single-arm grasp, leave the unused arm alone if it is
            # already folded near the park pose. If it is elsewhere (or unreadable),
            # park it as before. Torque is still disabled on every servo afterwards.
            if active_arm in ("left", "right") and side != active_arm:
                try:
                    current = {int(k): int(v) for k, v in self.adapter.read_arm_positions(side).items()}
                except Exception:
                    current = {}
                if current and all(
                    k in current and abs(current[k] - int(v)) <= 120
                    for k, v in ARM_START_POSE.items()
                ):
                    positions[side] = current
                    continue
            positions[side] = self._move_arm_interpolated(side, ARM_START_POSE, speed, hold_after=False)
        if keep_head:
            head_pos = self.adapter.read_head_positions()
        else:
            head_pos = self._move_head_interpolated(HEAD_NEUTRAL, speed, hold_after=False)
        return positions["left"], positions["right"], head_pos

    def _tool_park(self, args: Dict[str, Any]) -> Dict[str, Any]:
        speed = _validate_range("speed", args.get("speed", 0.4), SPEED_MIN, SPEED_MAX)
        self._cancel_watchdog()
        self._check_voltage(["left", "right"])
        try:
            active_arm = args.get("arm")
            if active_arm in ("left", "right"):
                if args.get("_handover") and active_arm == "right":
                    left_pos, right_pos, head_pos = self._park_moves(speed, active_arm=active_arm, keep_head=True)
                else:
                    left_pos, right_pos, head_pos = self._park_moves(speed, active_arm=active_arm)
            else:
                left_pos, right_pos, head_pos = self._park_moves(speed)
        finally:
            self._cancel_watchdog()
            self._all_torque_off()
        return {
            "ok": True,
            "parked": True,
            "torque_disabled": True,
            "arms": {"left": left_pos, "right": right_pos},
            "head": head_pos,
        }

    # --- et_drive: LiDAR-guarded wheel driving -------------------------------------

    def _fetch_lidar_snapshot(self) -> Optional[Dict[str, Any]]:
        """GET the bridge's local LiDAR API. Returns dict or None on failure."""
        import urllib.request
        try:
            req = urllib.request.Request(ET_DRIVE_LIDAR_URL, headers={"Host": "127.0.0.1:8767"})
            with urllib.request.urlopen(req, timeout=0.4) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            return data if isinstance(data, dict) else None
        except Exception:
            return None

    @staticmethod
    def _lidar_cone_min(points: Any, center_deg: float, half_width_deg: float) -> Optional[float]:
        """Same semantics as et_lidar.cone_min_distance (points: [angle_deg, dist_m, intensity])."""
        try:
            import et_lidar  # sibling pure-stdlib module
            return et_lidar.cone_min_distance(points, center_deg, half_width_deg)
        except Exception:
            pass
        best = None
        for p in points or []:
            try:
                ang, dist = float(p[0]), float(p[1])
            except Exception:
                continue
            delta = (ang - center_deg + 180.0) % 360.0 - 180.0
            if abs(delta) <= half_width_deg + 1e-9:
                if best is None or dist < best:
                    best = dist
        return best

    def _lidar_travel_check(self, direction: str, stop_m: Optional[float]) -> Dict[str, Any]:
        """Evaluate LiDAR in the travel cone. state: clear | blocked | lost."""
        snap = self._fetch_lidar_snapshot()
        out: Dict[str, Any] = {"state": "lost", "min_m": None, "stop_m": stop_m, "config_stop_m": None}
        if not isinstance(snap, dict):
            out["reason"] = "LiDAR API nicht erreichbar"
            return out
        cfg = snap.get("config") if isinstance(snap.get("config"), dict) else {}
        try:
            cfg_stop = snap.get("stop_distance_m", cfg.get("stop_distance_m"))
            out["config_stop_m"] = float(cfg_stop) if cfg_stop is not None else None
        except Exception:
            out["config_stop_m"] = None
        if snap.get("connected") is not True:
            out["reason"] = "LiDAR nicht verbunden"
            return out
        try:
            age = float(snap.get("age_sec"))
        except Exception:
            out["reason"] = "LiDAR-Alter unbekannt"
            return out
        if age > ET_DRIVE_LIDAR_MAX_AGE_S:
            out["reason"] = f"LiDAR-Daten zu alt ({age:.2f} s)"
            return out
        threshold = stop_m
        if threshold is None:
            threshold = out["config_stop_m"] if out["config_stop_m"] is not None else ET_DRIVE_STOP_DEFAULT_M
        threshold = max(ET_DRIVE_STOP_FLOOR_M, float(threshold))
        out["stop_m"] = threshold
        try:
            cone = float(cfg.get("travel_cone_deg", 40.0))
        except Exception:
            cone = 40.0
        center = 0.0 if direction == "forward" else 180.0
        md = self._lidar_cone_min(snap.get("points") or [], center, cone)
        out["min_m"] = round(float(md), 3) if md is not None else None
        out["state"] = "blocked" if (md is not None and float(md) < threshold) else "clear"
        return out

    @staticmethod
    def _parse_drive_args(args: Dict[str, Any]) -> Dict[str, Any]:
        direction = args.get("direction")
        if not isinstance(direction, str) or direction.strip().lower() not in ET_DRIVE_DIRECTIONS:
            raise SafetyViolation(
                f"Refused et_drive: direction={direction!r} must be one of {list(ET_DRIVE_DIRECTIONS)}."
            )
        direction = direction.strip().lower()

        def num(name: str, default: float) -> float:
            v = args.get(name, None)
            if v is None:
                return float(default)
            if isinstance(v, bool):
                raise SafetyViolation(f"Refused et_drive: {name}={v!r} must be a number.")
            try:
                f = float(v)
            except Exception:
                raise SafetyViolation(f"Refused et_drive: {name}={v!r} must be a number.")
            if not math.isfinite(f):
                raise SafetyViolation(f"Refused et_drive: {name}={v!r} must be finite.")
            return f

        duration = num("duration_s", ET_DRIVE_DURATION_DEFAULT_S)
        duration = max(ET_DRIVE_DURATION_MIN_S, min(ET_DRIVE_DURATION_MAX_S, duration))
        speed = num("speed", ET_DRIVE_SPEED_DEFAULT)
        speed = int(round(max(ET_DRIVE_SPEED_MIN, min(ET_DRIVE_SPEED_MAX, speed))))
        stop_m = None
        if args.get("stop_distance_m", None) is not None:
            stop_m = max(ET_DRIVE_STOP_FLOOR_M, num("stop_distance_m", ET_DRIVE_STOP_DEFAULT_M))
        return {"direction": direction, "duration_s": duration, "speed": speed, "stop_distance_m": stop_m}

    @staticmethod
    def _drive_wheel_speeds(direction: str, speed: int) -> Tuple[int, int]:
        # E.T. forward: wheel 9 negative, wheel 10 positive.
        return {
            "forward": (-speed, speed),
            "backward": (speed, -speed),
            "turn_left": (speed, speed),     # counter-clockwise
            "turn_right": (-speed, -speed),  # clockwise
        }[direction]

    def _tool_drive(self, args: Dict[str, Any]) -> Dict[str, Any]:
        p = self._parse_drive_args(args)  # validation first: no servo access on bad input
        direction = p["direction"]
        duration = p["duration_s"]
        speed = p["speed"]
        guarded = direction in ("forward", "backward")
        adapter = self.adapter

        # Voltage gate on both wheel servos (reg 62) before any wheel write.
        try:
            volts = adapter.read_wheel_voltages()
        except Exception as exc:
            raise SafetyViolation(
                f"Refused et_drive: Rad-Spannung nicht lesbar ({exc}). "
                "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
            )
        for wid in (9, 10):
            v = volts.get(wid) if isinstance(volts, dict) else None
            if v is None:
                raise SafetyViolation(
                    f"Refused et_drive: Rad {wid} antwortet nicht (Spannung). "
                    "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
                )
            if float(v) < MIN_VOLTAGE:
                raise SafetyViolation(
                    f"Refused et_drive: Rad {wid} Spannung {float(v):.2f} V (< {MIN_VOLTAGE} V). "
                    "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
                )

        stop_m = p["stop_distance_m"]
        start_m = None
        if guarded:
            chk = self._lidar_travel_check(direction, stop_m)
            stop_m = chk.get("stop_m") if chk.get("stop_m") is not None else stop_m
            start_m = chk.get("min_m")
            if chk["state"] != "clear":
                return {
                    "ok": True,
                    "direction": direction,
                    "stopped_by": "lidar_collision_stop" if chk["state"] == "blocked" else "lidar_lost",
                    "moved": False,
                    "start_m": start_m,
                    "trigger_m": chk.get("min_m"),
                    "settled_m": chk.get("min_m"),
                    "stop_distance_m": stop_m,
                    "elapsed_s": 0.0,
                    "reason": chk.get("reason"),
                }
        elif stop_m is None:
            stop_m = None

        s9, s10 = self._drive_wheel_speeds(direction, speed)
        wheel_health = None
        wheel_fault = None
        try:
            _nav_h = self._load_et_nav()
            wheel_health = _nav_h.WheelHealthMonitor(
                _nav_h.read_wheel_health_via_bridge_bus, _nav_h._read_wheel_position_via_bridge_bus
            )
        except Exception:
            wheel_health = None
        stopped_by = "duration"
        trigger_m = None
        reason = None
        t0 = time.monotonic()
        setup_s = 0.0
        moved = False
        cam_live = None
        cam_stop_info = None
        cam_trace: List[Dict[str, Any]] = []
        cam_slow_active = False
        cam_ticks = 0
        if direction == "forward":
            try:
                cam_live = self._load_et_nav().start_live_floor_guard()
            except Exception:
                cam_live = None
        try:
            self._motion_started = True
            adapter.prepare_wheels()
            moved = True
            # Camera startup and wheel preparation must not consume the driving time.
            setup_s = time.monotonic() - t0
            t0 = time.monotonic()
            adapter.set_wheel_speeds(s9, s10)
            while True:
                if self.abort_event.is_set():
                    stopped_by = "et_stop"
                    break
                elapsed = time.monotonic() - t0
                if elapsed >= duration:
                    break
                if guarded:
                    chk = self._lidar_travel_check(direction, stop_m)
                    if chk["state"] != "clear":
                        stopped_by = "lidar_collision_stop" if chk["state"] == "blocked" else "lidar_lost"
                        trigger_m = chk.get("min_m")
                        reason = chk.get("reason")
                        break
                if wheel_health is not None:
                    try:
                        wheel_fault = wheel_health.poll(time.monotonic(), s9, s10)
                    except Exception:
                        wheel_fault = None
                    if wheel_fault:
                        stopped_by = "wheel_health_stop"
                        reason = wheel_fault.get("reason_de")
                        break
                if cam_live is not None:
                    cam_ticks += 1
                    try:
                        nav_c = self._load_et_nav()
                        n9, n10, cam_stop_info = nav_c.camera_guard_apply(
                            cam_live, s9, s10, "forward", False, None, cam_ticks, cam_trace)
                    except Exception:
                        n9, n10, cam_stop_info = s9, s10, None
                    if cam_stop_info is not None:
                        stopped_by = "camera_floor_obstacle"
                        reason = cam_stop_info.get("reason_de")
                        break
                    if (n9, n10) != (s9, s10):
                        adapter.set_wheel_speeds(n9, n10)
                        cam_slow_active = True
                    elif cam_slow_active:
                        adapter.set_wheel_speeds(s9, s10)
                        cam_slow_active = False
                remaining = duration - (time.monotonic() - t0)
                time.sleep(max(0.0, min(ET_DRIVE_POLL_S, remaining)))
        finally:
            try:
                adapter.set_wheel_speeds(0, 0)
            except Exception:
                pass
            try:
                adapter.zero_wheels()
            except Exception:
                pass
            try:
                adapter.stop_wheels_torque_off()
            except Exception:
                pass
            if cam_live is not None:
                try:
                    cam_live.stop()
                except Exception:
                    pass
        elapsed = time.monotonic() - t0
        settled_m = None
        if guarded:
            time.sleep(ET_DRIVE_SETTLE_S)
            settled_m = self._lidar_travel_check(direction, stop_m).get("min_m")
        res = {
            "ok": True,
            "direction": direction,
            "duration_s": duration,
            "speed": speed,
            "wheel_speeds": {"9": s9, "10": s10},
            "moved": moved,
            "stopped_by": stopped_by,
            "start_m": start_m,
            "trigger_m": trigger_m,
            "settled_m": settled_m,
            "stop_distance_m": stop_m,
            "elapsed_s": round(elapsed, 3),
            "setup_s": round(setup_s, 3),
            "lidar_guard": guarded,
            "wheel_voltage_v": {str(k): v for k, v in volts.items()},
        }
        if wheel_health is not None:
            try:
                res["wheel_health"] = wheel_health.summary()
            except Exception:
                pass
        if wheel_fault:
            res["ok"] = False
            res["wheel_fault"] = wheel_fault
            res["error_de"] = wheel_fault.get("reason_de")
        if reason:
            res["reason"] = reason
        if direction == "forward":
            try:
                res["camera_floor_guard"] = cam_live.summary() if cam_live is not None else {"enabled": False}
            except Exception:
                pass
            if cam_stop_info is not None:
                res["camera_stop"] = cam_stop_info
                res["reason_de"] = cam_stop_info.get("reason_de")
        try:
            print("[ET-Drive] " + json.dumps({k: res.get(k) for k in (
                "direction", "speed", "duration_s", "elapsed_s", "setup_s", "stopped_by",
                "start_m", "settled_m", "wheel_health", "camera_floor_guard")},
                ensure_ascii=False), flush=True)
        except Exception:
            pass
        return res

    def _tool_stop(self, args: Dict[str, Any]) -> Dict[str, Any]:
        """Immediate software E-stop: bypasses motion lock to interrupt mid-motion."""
        self.abort_event.set()
        self._cancel_watchdog()
        self._all_torque_off()
        return {
            "ok": True,
            "stopped": True,
            "wheels_zeroed": True,
            "torque_disabled": True,
        }

    def _tool_snap(self, args: Dict[str, Any]) -> Dict[str, Any]:
        camera = normalize_camera_name(args.get("camera", "head"))
        snap_data = self.adapter.snap(camera)
        return {"ok": True, **snap_data}

    def _d415_active(self) -> bool:
        if getattr(self.adapter, "mode", None) != "hardware":
            return False
        try:
            import et_realsense
            cfg = et_realsense.load_camera_config()
            return cfg.get("head_preferred") == "realsense_d415"
        except Exception:
            return False

    def _d415_locate(self) -> Dict[str, Any]:
        import et_d415_grasp
        f = et_d415_grasp.capture(self.adapter)
        return et_d415_grasp.locate_pink(f, et_d415_grasp.load_cal())

    def _tool_locate_object(self, args: Dict[str, Any]) -> Dict[str, Any]:
        target = str(args.get("target") or "").strip()
        if not target:
            raise SafetyViolation("Refused locate_object: 'target' must be a non-empty string.")
        camera = normalize_camera_name(args.get("camera", "head"))
        if camera == "head" and self._d415_active():
            import et_d415_grasp
            if et_d415_grasp.is_pink_target(target):
                loc = self._d415_locate()
                out = dict(loc)
                out["target"] = target
                out["camera"] = "head"
                out["camera_uid"] = "0x20000080860ad3"
                if loc.get("found"):
                    out["table_xy_m"] = list(loc["right_arm_xy_m"])
                    out["table_xy_frame"] = "right arm; see left_arm_xy_m for left arm"
                    out["depth_3d"] = {
                        "depth_m": loc["depth_m"],
                        "robot_xyz_m": loc["robot_xyz_m"],
                        "source": "d415_depth",
                    }
                return out
        snap_data = self.adapter.snap(camera)
        image_b64 = snap_data.get("image_base64") or ""
        if not image_b64:
            raise RuntimeError(f"Camera '{camera}' returned no image_base64 payload.")
        loc = self.adapter.locate_object(image_b64, target, camera)
        out: Dict[str, Any] = {
            "ok": True,
            "target": target,
            "camera": camera,
            "camera_uid": snap_data.get("camera_uid"),
            "found": bool(loc.get("found", False)),
            "label": loc.get("label", target),
            "cx": loc.get("cx", 0.5),
            "cy": loc.get("cy", 0.5),
            "bbox": loc.get("bbox", [0.0, 0.0, 0.0, 0.0]),
            "confidence": loc.get("confidence", 0.0),
            "note": loc.get("note", ""),
            "model": loc.get("model", ""),
        }
        if camera == "head" and out["found"] and self._d415_active():
            import et_d415_grasp
            f = et_d415_grasp.capture(self.adapter)
            cal = et_d415_grasp.load_cal()
            d415_dx, d415_dy, z = et_d415_grasp.color_depth_at(f, float(out["cx"]), float(out["cy"]))
            out["calibrated"] = False
            out["head_live"] = f["head"]
            if z > 0:
                cam_p = et_d415_grasp.depth_deproject(f, d415_dx, d415_dy, z)
                pp = et_d415_grasp.apply(cal or et_d415_grasp.nominal_cal(), et_d415_grasp.level(cam_p, f["head"]))
                out["depth_3d"] = {"depth_m": round(z, 4), "camera_xyz_m": [round(v, 4) for v in cam_p],
                                   "robot_xyz_m": [round(v, 4) for v in pp], "source": "d415_depth"}
                if cal:
                    out["table_xy_m"] = [round(v, 4) for v in et_d415_grasp.robot_to_arm("right", pp)]
                    out["table_xy_frame"] = "right arm"
                    out["calibrated"] = True
            return out
        if camera == "head" and out["found"]:
            tx, ty, cal_flag = self.calibration.image_to_table(out["cx"], out["cy"])
            out["table_xy_m"] = [tx, ty]
            out["calibrated"] = cal_flag
            # Optional 3D depth localisation when D415 depth.enabled is true in ~/.et_camera.json
            try:
                import et_realsense
                d3 = et_realsense.try_locate_3d(float(out["cx"]), float(out["cy"]))
                if d3:
                    out["depth_3d"] = d3
            except Exception:
                pass
        return out


    # --- Phase-1 LiDAR Navigation (et_nav.py: map_graph, localize, go_home) -------

    @staticmethod
    def _load_et_nav():
        here = os.path.dirname(os.path.abspath(__file__))
        for cand in (here, os.path.expanduser("~")):
            if os.path.isfile(os.path.join(cand, "et_nav.py")) and cand not in sys.path:
                sys.path.insert(0, cand)
        import et_nav  # pure-stdlib sibling module
        return et_nav

    def _nav_waypoints_summary(self) -> Dict[str, Any]:
        try:
            nav = self._load_et_nav()
            return {"waypoints": nav.list_waypoints(), "rooms": nav.list_rooms()}
        except Exception:
            return {"waypoints": [], "rooms": []}

    def _tool_save_waypoint(self, args: Dict[str, Any]) -> Dict[str, Any]:
        nav = self._load_et_nav()
        name = args.get("name", "home")
        room = args.get("room_id") or args.get("room") or "start_room"
        scan_count = args.get("scan_count", 5)
        try:
            return nav.save_waypoint(
                name=str(name),
                room=str(room),
                scan_count=int(scan_count),
                lidar_url=ET_DRIVE_LIDAR_URL,
            )
        except ValueError as exc:
            raise SafetyViolation(f"Refused et_save_waypoint: {exc}")

    def _tool_map_start(self, args: Dict[str, Any]) -> Dict[str, Any]:
        nav = self._load_et_nav()
        reset = bool(args.get("reset", False))
        seed_home = bool(args.get("seed_home", True))
        try:
            return nav.map_start(
                reset=reset,
                seed_home=seed_home,
                lidar_url=ET_DRIVE_LIDAR_URL,
            )
        except ValueError as exc:
            raise SafetyViolation(f"Refused et_map_start: {exc}")

    def _tool_map_stop(self, args: Dict[str, Any]) -> Dict[str, Any]:
        nav = self._load_et_nav()
        save = bool(args.get("save", True))
        render_png = bool(args.get("render_png", True))
        try:
            return nav.map_stop(save=save, render_png=render_png)
        except ValueError as exc:
            raise SafetyViolation(f"Refused et_map_stop: {exc}")

    def _tool_map_status(self, args: Dict[str, Any]) -> Dict[str, Any]:
        nav = self._load_et_nav()
        render_png = bool(args.get("render_png", False))
        try:
            return nav.map_status(render_png=render_png)
        except ValueError as exc:
            raise SafetyViolation(f"Refused et_map_status: {exc}")

    def _prepare_wheels_for_continuous_nav(self) -> None:
        """Voltage gate (reg 62 >= MIN_VOLTAGE) + enable wheel mode (reg 33 = 1) once up front."""
        adapter = self.adapter
        try:
            volts = adapter.read_wheel_voltages()
        except Exception as exc:
            raise SafetyViolation(
                f"Refused navigation: Rad-Spannung nicht lesbar ({exc}). "
                "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
            )
        for wid in (9, 10):
            v = volts.get(wid) if isinstance(volts, dict) else None
            if v is None:
                raise SafetyViolation(
                    f"Refused navigation: Rad {wid} antwortet nicht (Spannung). "
                    "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
                )
            if float(v) < MIN_VOLTAGE:
                raise SafetyViolation(
                    f"Refused navigation: Rad {wid} Spannung {float(v):.2f} V (< {MIN_VOLTAGE} V). "
                    "Bitte den Power-Knopf der Anker SOLIX 3 Sekunden halten."
                )
        self._motion_started = True
        adapter.prepare_wheels()

    def _set_drive_head_pose(self) -> Dict[str, Any]:
        """HETX-99: gently put the head (pan/tilt only) into the drive pose before driving."""
        info: Dict[str, Any] = {"target": {str(k): v for k, v in DRIVE_HEAD_POSE.items()}}
        try:
            self._check_voltage(["left"])
            before = self.adapter.read_head_positions()
            info["before"] = {str(k): v for k, v in before.items()}
            if all(abs(int(before.get(sid, -9999)) - v) <= 25 for sid, v in DRIVE_HEAD_POSE.items()):
                final = before
                info["moved"] = False
            else:
                final = self._move_head_interpolated(dict(DRIVE_HEAD_POSE), DRIVE_HEAD_SPEED, hold_after=True)
                info["moved"] = True
            info["after"] = {str(k): v for k, v in final.items()}
            info["ok"] = all(abs(int(final.get(sid, -9999)) - v) <= 40 for sid, v in DRIVE_HEAD_POSE.items())
            _cache_head_pose({int(k): int(v) for k, v in final.items()}, "drive_pose")
        except InterruptedError:
            raise
        except Exception as exc:
            # Never block driving because of the head; the floor guard stays conservative
            # if the tilt is unknown or the floor is not visible.
            info["ok"] = False
            info["error"] = f"{type(exc).__name__}: {exc}"[:200]
        return info

    def _scan_head_for_gaps(self, first_side: int = 1) -> Dict[str, Any]:
        """Look left and right while the wheels are stopped; return robot-frame obstacles."""
        import et_realsense
        import et_depth_corridor

        self.adapter.set_wheel_speeds(0, 0)
        self._check_voltage(["left"])
        cfg = et_realsense.load_camera_config()
        first = 35.0 if first_side >= 0 else -35.0
        obstacles = []
        single_frame_obstacles = []
        views = []
        aborted = False

        def move(pan_deg):
            targets, _ = validate_head_target({"pan_deg": pan_deg})
            pan = max(HEAD_LIMITS[7][0], min(HEAD_LIMITS[7][1], int(targets[7])))
            # Send both joints: the bridge caches the head pose when tilt is included.
            final = self._move_head_interpolated(
                {7: pan, 8: DRIVE_HEAD_POSE[8]}, DRIVE_HEAD_SPEED, hold_after=True)
            _cache_head_pose({int(k): int(v) for k, v in final.items()}, "gap_scan")
            return final

        try:
            for angle in (first, -first, 0.0):
                if self.abort_event.is_set():
                    raise InterruptedError("Motion aborted by et_stop")
                final = move(angle)
                expected = max(HEAD_LIMITS[7][0], min(
                    HEAD_LIMITS[7][1],
                    int(validate_head_target({"pan_deg": angle})[0][7])))
                view = {"pan_deg": angle, "frames": 0, "obstacles": 0}
                if abs(int(final.get(7, -9999)) - expected) > 80:
                    view["error"] = "head did not reach scan angle"
                    views.append(view)
                    continue
                settled = time.time()
                self._interruptible_pause(0.25)
                seen = set()
                deadline = time.monotonic() + 1.2
                cells = {}
                while view["frames"] < 2 and time.monotonic() < deadline:
                    if self.abort_event.is_set():
                        raise InterruptedError("Motion aborted by et_stop")
                    latest, _legacy = et_depth_corridor.fetch(cfg)
                    if latest is not None:
                        key = (latest.get("seq"), latest.get("t_unix"))
                        hp = (latest.get("head") or {}).get("pan")
                        stamp = latest.get("t_unix")
                        fresh = stamp is None or float(stamp) >= settled
                        aligned = hp is not None and abs(int(hp) - expected) <= 80
                        if key not in seen and fresh and aligned:
                            seen.add(key)
                            analysis = et_depth_corridor.analyze(latest, cfg)
                            if analysis.get("ok") and analysis.get("valid_fraction", 0.0) >= 0.15:
                                view["frames"] += 1
                                frame_cells = set()
                                for x, y, z in analysis.get("obstacles") or []:
                                    cell = (int(math.floor(float(x) / 0.08)),
                                            int(math.floor(float(y) / 0.08)))
                                    frame_cells.add(cell)
                                    old = cells.get(cell, (x, y, 0))
                                    cells[cell] = (x, y, old[2] + 1)
                    if view["frames"] < 2:
                        self._interruptible_pause(0.15)
                # One valid view is still kept briefly: missing a low obstacle is worse.
                for x, y, count in cells.values():
                    point = [round(float(x), 3), round(float(y), 3)]
                    obstacles.append(point)
                    if count < 2:
                        single_frame_obstacles.append(point)
                view["obstacles"] = len(cells)
                views.append(view)
        except InterruptedError:
            aborted = True
        finally:
            if not aborted and not self.abort_event.is_set():
                try:
                    current = self.adapter.read_head_positions()
                    if abs(int(current.get(7, -9999)) - DRIVE_HEAD_POSE[7]) > 40:
                        move(0.0)
                except InterruptedError:
                    aborted = True
                except Exception:
                    aborted_restore = True
                    views.append({"pan_deg": 0.0, "frames": 0,
                                  "error": "could not restore drive head pose"})
            self.adapter.set_wheel_speeds(0, 0)

        centered = False
        try:
            current = self.adapter.read_head_positions()
            centered = abs(int(current.get(7, -9999)) - DRIVE_HEAD_POSE[7]) <= 80
        except Exception:
            pass
        return {
            "ok": (not aborted and centered and
                   sum(1 for v in views if v.get("frames", 0) > 0) >= 2),
            "views": views,
            "obstacles": obstacles,
            "single_frame_obstacles": single_frame_obstacles,
            "centered": centered,
        }

    def _stop_wheels_safe(self) -> None:
        """Guaranteed stop: reg 46 = 0 on wheels 9 & 10, then reg 40 = 0 (torque off)."""
        adapter = self.adapter
        try:
            adapter.set_wheel_speeds(0, 0)
        except Exception:
            pass
        try:
            adapter.zero_wheels()
        except Exception:
            pass
        try:
            adapter.stop_wheels_torque_off()
        except Exception:
            pass

    def _run_nav_to_waypoint(
        self,
        tool_name: str,
        target: str,
        mode: str,
        max_steps: int,
        pos_tol_m: float,
        yaw_tol_deg: float,
        wall_timeout_s: float,
    ) -> Dict[str, Any]:
        head_drive_pose = self._set_drive_head_pose()
        nav = self._load_et_nav()
        mode_norm = str(mode or "continuous").strip().lower()
        if mode_norm not in ("continuous", "step"):
            raise SafetyViolation(f"Refused {tool_name}: mode={mode!r} must be 'continuous' or 'step'.")
        try:
            if mode_norm == "continuous":
                res_nav = nav.go_to_waypoint_continuous(
                    set_wheels_fn=self.adapter.set_wheel_speeds,
                    stop_wheels_fn=self._stop_wheels_safe,
                    prepare_wheels_fn=self._prepare_wheels_for_continuous_nav,
                    lidar_guard_fn=lambda direction: self._lidar_travel_check(direction, None),
                    waypoint=str(target),
                    pos_tol_m=float(pos_tol_m),
                    yaw_tol_deg=float(yaw_tol_deg),
                    wall_timeout_s=float(wall_timeout_s),
                    lidar_url=ET_DRIVE_LIDAR_URL,
                    abort_check=self.abort_event.is_set,
                    **({"head_scan_fn": self._scan_head_for_gaps}
                       if getattr(self.adapter, "mode", None) == "hardware" else {}),
                )
                if isinstance(res_nav, dict) and res_nav.get("stopped_by") == "side_sweep_obstacle":
                    if not res_nav.get("reason_de"):
                        hit = None
                        for event in reversed(res_nav.get("trace") or []):
                            if event.get("action") == "side_sweep_obstacle":
                                hit = event.get("hit_xy_robot")
                                break
                        res_nav["reason_de"] = nav.side_sweep_reason_de(hit)
                    res_nav["message"] = res_nav["reason_de"]
                self._audit_nav_result(tool_name, res_nav)
                if isinstance(res_nav, dict):
                    res_nav["head_drive_pose"] = head_drive_pose
                return res_nav
            res_nav = nav.go_to_waypoint(
                drive_fn=self._tool_drive,
                waypoint=str(target),
                max_steps=int(max_steps),
                pos_tol_m=float(pos_tol_m),
                yaw_tol_deg=float(yaw_tol_deg),
                wall_timeout_s=float(wall_timeout_s),
                lidar_url=ET_DRIVE_LIDAR_URL,
                abort_check=self.abort_event.is_set,
            )
            self._audit_nav_result(tool_name, res_nav)
            if isinstance(res_nav, dict):
                res_nav["head_drive_pose"] = head_drive_pose
            return res_nav
        except ValueError as exc:
            raise SafetyViolation(f"Refused {tool_name}: {exc}")

    def _audit_nav_result(self, tool_name: str, res: Any) -> None:
        """Append arrived / stopped_by / dist_to_goal_m for nav runs to the audit log."""
        try:
            if not isinstance(res, dict):
                return
            dist = res.get("dist_to_goal_m")
            fp = res.get("final_pose")
            if dist is None and isinstance(fp, dict):
                dist = fp.get("dist_to_goal_m")
            record = {
                "ts_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "tool": tool_name,
                "event": "nav_result",
                "waypoint": res.get("waypoint"),
                "mode": res.get("mode"),
                "arrived": res.get("arrived"),
                "stopped_by": res.get("stopped_by"),
                "dist_to_goal_m": dist,
                "elapsed_s": res.get("elapsed_s"),
                "high_confidence": fp.get("high_confidence") if isinstance(fp, dict) else None,
                "local_tracked": fp.get("local_tracked") if isinstance(fp, dict) else None,
                "wall_too_close": fp.get("wall_too_close") if isinstance(fp, dict) else None,
                "min_clearance_m": fp.get("min_clearance_m") if isinstance(fp, dict) else None,
                "pose_rejected_reason": fp.get("pose_rejected_reason") if isinstance(fp, dict) else None,
                "odom_fallback_steps": res.get("odom_fallback_steps"),
            }
            if res.get("stopped_by") == "side_sweep_obstacle":
                record["reason_de"] = res.get("reason_de")
            if res.get("side_sweep_escapes"):
                record["side_sweep_escapes"] = [
                    {"direction": e.get("direction"), "moved_m": e.get("moved_m"), "status": e.get("status")}
                    for e in res["side_sweep_escapes"]
                ]
            with self._audit_lock:
                with open(self.audit_log_path, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(record, ensure_ascii=False) + chr(10))
        except Exception:
            pass

    def _tool_go_to(self, args: Dict[str, Any]) -> Dict[str, Any]:
        target = args.get("target") or args.get("waypoint") or "home"
        mode = args.get("mode", "continuous")
        max_steps = args.get("max_steps", 12)
        pos_tol_m = args.get("pos_tol_m", 0.06)
        yaw_tol_deg = args.get("yaw_tol_deg", 6.0)
        return self._run_nav_to_waypoint(
            tool_name="et_go_to",
            target=str(target),
            mode=str(mode),
            max_steps=int(max_steps),
            pos_tol_m=float(pos_tol_m),
            yaw_tol_deg=float(yaw_tol_deg),
            wall_timeout_s=120.0,
        )

    def _tool_localize(self, args: Dict[str, Any]) -> Dict[str, Any]:
        nav = self._load_et_nav()
        reference = args.get("reference", "home")
        try:
            return nav.localize_against_waypoint(
                reference=str(reference),
                lidar_url=ET_DRIVE_LIDAR_URL,
            )
        except ValueError as exc:
            raise SafetyViolation(f"Refused et_localize: {exc}")

    def stationary_sweep_analysis(self, target: str = "vor_kueche") -> Dict[str, Any]:
        """Check turn clearance and escape options without moving the robot."""
        nav = self._load_et_nav()
        return nav.stationary_sweep_analysis(destination=target, lidar_url=ET_DRIVE_LIDAR_URL)

    def _tool_go_home(self, args: Dict[str, Any]) -> Dict[str, Any]:
        waypoint = args.get("waypoint", "home")
        mode = args.get("mode", "continuous")
        max_steps = args.get("max_steps", 8)
        pos_tol_m = args.get("pos_tol_m", 0.06)
        yaw_tol_deg = args.get("yaw_tol_deg", 6.0)
        return self._run_nav_to_waypoint(
            tool_name="et_go_home",
            target=str(waypoint),
            mode=str(mode),
            max_steps=int(max_steps),
            pos_tol_m=float(pos_tol_m),
            yaw_tol_deg=float(yaw_tol_deg),
            wall_timeout_s=120.0,
        )

    def _tool_calibration_status(self, args: Dict[str, Any]) -> Dict[str, Any]:
        if self._d415_active():
            import et_d415_grasp
            return et_d415_grasp.status(self)
        return {
            "ok": True,
            **self.calibration.status(),
            "cameras": self.adapter.list_cameras(),
        }

    def _tool_calibrate_point(self, args: Dict[str, Any]) -> Dict[str, Any]:
        action = str(args.get("action") or "add").strip()
        if self._d415_active():
            raise SafetyViolation(
                "D415 benötigt eine neue 3D-Kalibrierung. Start nur nach Davids Go: "
                "et_run_sequence mit einem pause-Schritt und d415_calibration='execute'."
            )
        if action == "reset":
            return {"ok": True, "action": "reset", **self.calibration.reset()}
        if action == "set_heights":
            z_t = args.get("z_table_m")
            z_h = args.get("z_hover_m")
            if z_t is not None:
                z_t = _validate_range("z_table_m", z_t, WORKSPACE_Z_MIN, 0.15, " m")
            if z_h is not None:
                z_h = _validate_range("z_hover_m", z_h, 0.0, 0.22, " m")
            return {"ok": True, "action": "set_heights", **self.calibration.set_heights(z_t, z_h)}
        if action == "add":
            cx = _validate_range("cx", args.get("cx"), 0.0, 1.0)
            cy = _validate_range("cy", args.get("cy"), 0.0, 1.0)
            x_m = _validate_range("x_m", args.get("x_m"), 0.04, 0.25, " m")
            y_m = _validate_range("y_m", args.get("y_m"), -0.22, 0.22, " m")
            if args.get("z_table_m") is not None or args.get("z_hover_m") is not None:
                z_t = _validate_range("z_table_m", args["z_table_m"], WORKSPACE_Z_MIN, 0.15, " m") if args.get("z_table_m") is not None else None
                z_h = _validate_range("z_hover_m", args["z_hover_m"], 0.0, 0.22, " m") if args.get("z_hover_m") is not None else None
                self.calibration.set_heights(z_t, z_h)
            try:
                hp = self.adapter.read_head_positions()
                if 7 in hp and 8 in hp:
                    self.calibration.set_head_pose(hp[7], hp[8])
            except Exception:
                pass
            status = self.calibration.add_point(cx, cy, x_m, y_m, label=str(args.get("label") or ""))
            return {"ok": True, "action": "add", **status}
        raise SafetyViolation(f"Refused action={action!r}: must be 'add', 'reset', or 'set_heights'.")

    def _save_run_image(self, run_dir: str, filename: str, snap_data: Dict[str, Any]) -> Optional[str]:
        b64 = snap_data.get("image_base64")
        if not b64:
            return None
        try:
            path = os.path.join(run_dir, filename)
            with open(path, "wb") as fh:
                fh.write(base64.b64decode(b64))
            return path
        except Exception:
            return None


    def _snap_eval_room(self, run_dir: str, label: str, eval_room_images: Dict[str, Any]) -> None:
        """Passive room-camera keyframe. Never raises and never affects grasp control."""
        if getattr(self, "_eval_room_unavailable", False):
            return
        try:
            snap = self.adapter.snap("room")
            path = self._save_run_image(run_dir, f"eval_room_{label}.jpg", snap)
            if path:
                eval_room_images[label] = path
            else:
                self._eval_room_unavailable = True
        except Exception as exc:
            self._eval_room_unavailable = True
            eval_room_images["error"] = str(exc)[:200]

    def _tall_object_table_xy(self, head_loc: Dict[str, Any], cx: float, cy: float) -> Tuple[float, float, Dict[str, Any]]:
        """Ground a tall object using a point above the bbox top.

        cup_v3 bbox center mapped to x=0.135, then the table-height reach pull and the
        rim radial shift moved it to x=0.078. The taught cup/wrist is x=0.219.
        cy = y1 - 0.60*(y2-y1) maps the same bbox to about (0.216, -0.096).
        """
        info: Dict[str, Any] = {"used": False}
        bbox = head_loc.get("bbox")
        if not (isinstance(bbox, (list, tuple)) and len(bbox) == 4):
            x, y, _ = self.calibration.image_to_table(cx, cy)
            return x, y, info
        try:
            x1, y1, x2, y2 = [float(v) for v in bbox]
        except Exception:
            x, y, _ = self.calibration.image_to_table(cx, cy)
            return x, y, info
        if y2 <= y1 + 0.02:
            x, y, _ = self.calibration.image_to_table(cx, cy)
            return x, y, info
        cy_g = y1 - RIM_PARALLAX_ABOVE_TOP_FRAC * (y2 - y1)
        cy_g = max(0.0, min(1.0, cy_g))
        x, y, _ = self.calibration.image_to_table(cx, cy_g)
        if cy_g < RIM_PARALLAX_MIN_CY:
            # Correct only mild overshoot; preserve the original projection of far targets
            # so the reach check still refuses them.
            if (x > 0.02 and abs(y) < 0.22
                    and math.hypot(x, y) <= RIM_PULL_IN_MAX_HORIZ_M):
                cy_g = RIM_PARALLAX_MIN_CY
                x, y, _ = self.calibration.image_to_table(cx, cy_g)
        info = {
            "used": True,
            "cx": round(cx, 4),
            "cy_center": round(cy, 4),
            "cy_ground": round(cy_g, 4),
            "bbox": [round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4)],
        }
        return x, y, info

    def _compute_table_ticks(
        self, arm: str, x: float, y: float, z_table_m: float
    ) -> Tuple[Dict[int, int], float]:
        """Compute table-descent IK ticks strictly preserving z_table_m within WORKSPACE_R_MAX
        so visual servoing never trades away grasp depth for horizontal overshoot."""
        if getattr(self, "_rim_hold_elevation", False) and float(z_table_m) > -0.15:
            return self._compute_rim_table_ticks(arm, x, y, z_table_m)
        ticks = compute_so101_ik(
            arm, x, y, z_table_m,
            wrist_pitch_deg=getattr(self, "_grasp_table_pitch", GRASP_TABLE_PITCH_DEG),
            wrist_roll_deg=getattr(self, "_grasp_roll", GRASP_WRIST_ROLL_DEG),
            elbow_branch=getattr(self, "_grasp_table_elbow", 1),
        )
        validate_arm_ticks(arm, ticks)
        return ticks, round(z_table_m, 4)

    def _compute_hover_ticks(
        self, arm: str, x: float, y: float, z_hover_m: float, z_floor_m: float
    ) -> Tuple[Dict[int, int], float, Optional[float]]:
        """Compute hover IK ticks, stepping hover z downward if needed to stay inside [R_MIN, R_MAX]."""
        if getattr(self, "_rim_hold_elevation", False):
            return self._compute_rim_hover_ticks(arm, x, y, z_hover_m, z_floor_m)
        try:
            ticks = compute_so101_ik(
                arm, x, y, z_hover_m,
                wrist_pitch_deg=getattr(self, "_grasp_hover_pitch", GRASP_HOVER_PITCH_DEG),
                wrist_roll_deg=getattr(self, "_grasp_hover_roll", GRASP_WRIST_ROLL_DEG),
                elbow_branch=getattr(self, "_grasp_hover_elbow", 1),
            )
            validate_arm_ticks(arm, ticks)
            return ticks, round(z_hover_m, 4), None
        except SafetyViolation:
            z_try = z_hover_m - 0.01
            while z_try >= z_floor_m + 0.03 - 1e-9:
                try:
                    ticks = compute_so101_ik(
                        arm, x, y, z_try,
                        wrist_pitch_deg=getattr(self, "_grasp_hover_pitch", GRASP_HOVER_PITCH_DEG),
                        wrist_roll_deg=getattr(self, "_grasp_hover_roll", GRASP_WRIST_ROLL_DEG),
                        elbow_branch=getattr(self, "_grasp_hover_elbow", 1),
                    )
                    validate_arm_ticks(arm, ticks)
                    return ticks, round(z_try, 4), round(z_try, 4)
                except SafetyViolation:
                    z_try -= 0.01
            raise

    def _rim_elevation_deg(self) -> float:
        """World gripper elevation held by the rim grasp (cup_v14 adaptive forward lean)."""
        return float(getattr(self, "_rim_elev_deg", RIM_FORWARD_ELEV_NEAR_DEG))

    def _set_rim_elevation_for_cup(self, cup_x: float, cup_y: float, arm: Optional[str] = None) -> float:
        elev = rim_forward_elevation_deg(math.hypot(float(cup_x), float(cup_y)), arm=arm)
        self._rim_elev_deg = round(elev, 3)
        return self._rim_elev_deg

    def _compute_rim_table_ticks(
        self, arm: str, x: float, y: float, z_rim: float
    ) -> Tuple[Dict[int, int], float]:
        """Rim grasp ticks holding the cup_v14 world gripper elevation (-85..-75 deg).

        Without a cup radius (direct calls) the historical taught elevation -101.15 is kept.

        Prefers the taught elbow branch (-1), which reproduces David's taught ticks at
        his taught wrist position. Where that branch cannot hold the elevation within
        J4 <= 3400, the default branch (+1) reaches the same wrist with the same
        gripper elevation, so the jaw tips land in the same place.
        """
        last: Optional[Exception] = None
        # cup_v14: the forward lean (-85..-75 deg) is reachable on the default branch (+1)
        # everywhere in the rim envelope, and the descent waypoints are on +1. Trying the
        # taught branch (-1) first would switch elbow configuration at the rim height and
        # sweep the forward-leaning tips ~3 cm sideways. Prefer +1, keep -1 as fallback.
        # cup_v16: David's demonstrated pick is elbow branch +1 (J3=1830). Branch -1
        # cannot hold the -130 deg near-cup lean inside JOINT_LIMITS. Prefer +1.
        branches = (1, -1)
        for branch in branches:
            try:
                pitch = rim_pitch_for_elevation(arm, x, y, z_rim, branch, elev_deg=self._rim_elevation_deg())
                ticks = compute_so101_ik(
                    arm, x, y, z_rim,
                    wrist_pitch_deg=pitch,
                    wrist_roll_deg=rim_roll_deg_for_arm(arm),
                    elbow_branch=branch,
                )
                validate_arm_ticks(arm, ticks)
                self._grasp_table_pitch = round(pitch, 2)
                self._rim_table_pitch_used = round(pitch, 2)
                self._rim_table_branch_used = branch
                return ticks, round(z_rim, 4)
            except SafetyViolation as exc:
                last = exc
        assert last is not None
        raise last

    def _rim_hover_pitch(self, arm: str, x: float, y: float, z: float) -> float:
        """Hover wrist_pitch_deg on the default branch holding the taught gripper elevation."""
        try:
            return rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=self._rim_elevation_deg())
        except SafetyViolation:
            return GRASP_RIM_HOVER_PITCH_DEG

    def _compute_rim_hover_ticks(
        self, arm: str, x: float, y: float, z_hover_m: float, z_floor_m: float
    ) -> Tuple[Dict[int, int], float, Optional[float]]:
        """Rim hover on the default elbow branch with the taught world gripper elevation."""
        def solve(z: float) -> Dict[int, int]:
            pitch = rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=self._rim_elevation_deg())
            ticks = compute_so101_ik(
                arm, x, y, z,
                wrist_pitch_deg=pitch,
                wrist_roll_deg=rim_roll_deg_for_arm(arm),
                elbow_branch=1,
            )
            validate_arm_ticks(arm, ticks)
            self._rim_hover_pitch_used = round(pitch, 2)
            return ticks

        # cup_v26c: never lower a rim hover to make an unreachable point fit.
        return solve(z_hover_m), round(z_hover_m, 4), None

    def _rim_approach_via(self, arm: str, x: float, y: float) -> Dict[int, int]:
        """High, retracted waypoint close to the robot, aligned with the target yaw."""
        yaw = math.atan2(float(y), float(x))
        vx, vy = 0.10 * math.cos(yaw), 0.10 * math.sin(yaw)
        pitch = rim_pitch_for_elevation(arm, vx, vy, 0.120, 1, elev_deg=-60.0)
        ticks = compute_so101_ik(
            arm, vx, vy, 0.120,
            wrist_pitch_deg=pitch,
            wrist_roll_deg=rim_roll_deg_for_arm(arm),
            elbow_branch=1,
        )
        validate_arm_ticks(arm, ticks)
        return ticks

    def _move_rim_high_approach(
        self, arm: str, x: float, y: float, hover_ticks: Dict[int, int]
    ) -> None:
        via = self._rim_approach_via(arm, x, y)
        for ticks in (via, hover_ticks):
            viol = self._rim_body_violation(arm, ticks)
            if viol:
                raise SafetyViolation(f"Refused high rim approach: {viol}")
        self._move_arm_synchronized(arm, via, speed=0.45, hold_after=True)
        self._move_arm_synchronized(arm, hover_ticks, speed=0.45, hold_after=True)

    def _rim_descent_waypoints(
        self, arm: str, x: float, y: float, z_hover_m: float, z_descend_m: float
    ) -> List[Dict[str, Any]]:
        """Straight vertical rim descent at constant taught gripper elevation.

        Waypoints keep the wrist at (x, y) on the default elbow branch and only lower z.
        The taught elbow branch (-1) cannot hold the taught elevation above about
        z=-0.025 m (J4 would exceed 3400), so the branch change to David's taught pose
        happens only at the rim height, where both branches give the same wrist and tip.
        """
        out: List[Dict[str, Any]] = []
        span = float(z_hover_m) - float(z_descend_m)
        if span <= 0.005:
            return out
        n = max(1, int(math.ceil(span / RIM_DESCENT_WAYPOINT_STEP_M)))
        for i in range(1, n):
            z = round(z_hover_m - span * i / n, 4)
            try:
                pitch = rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=self._rim_elevation_deg())
                ticks = compute_so101_ik(
                    arm, x, y, z,
                    wrist_pitch_deg=pitch,
                    wrist_roll_deg=rim_roll_deg_for_arm(arm),
                    elbow_branch=1,
                )
                validate_arm_ticks(arm, ticks)
            except SafetyViolation:
                continue
            out.append({
                "z_m": z,
                "wrist_pitch_deg": round(pitch, 2),
                "gripper_elev_deg": round(so101_gripper_elevation_deg(ticks), 2),
                "ticks": ticks,
            })
        return out

    def _open_gripper_wide(self, arm: str, open_tick: Optional[int] = None) -> int:
        """Open gripper to open_tick (default GRIPPER_OPEN_TICK) and wait until it gets there.

        cup_v2 read the position immediately after the last interpolated goal, while the
        servo (speed 450, gentle accel) was still moving, and reported 2687 of 3180.
        """
        target_open = int(GRIPPER_OPEN_TICK if open_tick is None else open_tick)
        self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
        self._move_arm_interpolated(arm, {6: target_open}, speed=0.55, hold_after=True, apply_hold_limit=False)
        deadline = time.monotonic() + GRIPPER_OPEN_SETTLE_SEC
        pos = int(self.adapter.read_arm_positions(arm).get(6, 0))
        recommands = 0
        while abs(pos - target_open) > 25 and time.monotonic() < deadline:
            if self.abort_event.is_set():
                raise InterruptedError("Grasp aborted by et_stop while opening gripper.")
            if recommands < 2:
                self.adapter.write_arm_positions(arm, {6: target_open})
                recommands += 1
            self._interruptible_pause(0.12)
            pos = int(self.adapter.read_arm_positions(arm).get(6, pos))
        self._gripper_state[arm] = "open"
        return pos

    @staticmethod
    def _side_by_side_jpeg_b64(before_b64: str, after_b64: str) -> Optional[str]:
        """cup_v20: put the BEFORE head image (left) and AFTER head image (right) into one JPEG.

        The vision endpoint accepts a single image, so both photos travel in one request.
        Returns None when the images cannot be decoded (e.g. simulated frames) or no JPEG
        encoder is available, so the caller falls back to the single-image check.
        """
        try:
            before = base64.b64decode(before_b64)
            after = base64.b64decode(after_b64)
        except Exception:
            return None
        try:
            import io
            from PIL import Image  # optional; present on the robot Macs, never required
            a = Image.open(io.BytesIO(before)).convert("RGB")
            b = Image.open(io.BytesIO(after)).convert("RGB")
            h = 540
            a = a.resize((max(1, round(a.width * h / a.height)), h))
            b = b.resize((max(1, round(b.width * h / b.height)), h))
            gap = 12
            canvas = Image.new("RGB", (a.width + gap + b.width, h), (255, 255, 255))
            canvas.paste(a, (0, 0))
            canvas.paste(b, (a.width + gap, 0))
            buf = io.BytesIO()
            canvas.save(buf, format="JPEG", quality=85)
            return base64.b64encode(buf.getvalue()).decode("ascii")
        except Exception:
            pass
        try:
            import subprocess
            import tempfile
            with tempfile.TemporaryDirectory() as td:
                pa, pb, po = (os.path.join(td, n) for n in ("before.jpg", "after.jpg", "pair.jpg"))
                with open(pa, "wb") as fh:
                    fh.write(before)
                with open(pb, "wb") as fh:
                    fh.write(after)
                subprocess.run(
                    ["ffmpeg", "-v", "error", "-y", "-i", pa, "-i", pb, "-filter_complex",
                     "[0:v]scale=-2:540[a];[1:v]scale=-2:540[b];[a][b]hstack=inputs=2", "-q:v", "3", po],
                    check=True, timeout=8, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
                with open(po, "rb") as fh:
                    data = fh.read()
            return base64.b64encode(data).decode("ascii") if data[:2] == b"\xff\xd8" else None
        except Exception:
            return None

    @staticmethod
    def _tray_bottom_crop_b64(pair_b64: str) -> Optional[str]:
        """cup_v21: enlarge the cardboard tray at the bottom of the side-by-side image."""
        try:
            import io
            from PIL import Image
            im = Image.open(io.BytesIO(base64.b64decode(pair_b64))).convert("RGB")
            crop = im.crop((0, int(im.height * 0.58), im.width, im.height))
            crop = crop.resize((crop.width * 2, crop.height * 2))
            buf = io.BytesIO()
            crop.save(buf, format="JPEG", quality=90)
            return base64.b64encode(buf.getvalue()).decode("ascii")
        except Exception:
            return None

    @staticmethod
    def _pink_still_at_tray_spot(pair_b64: str) -> Optional[bool]:
        """cup_v21: True if pink pixels remain at the BEFORE cup spot on the RIGHT half.

        The vision model called the cup_v20 miss "gone" when the arm overlapped the cup.
        A remaining pink blob at the original tray spot is a hard "still on table".
        Returns None when the left half has no clear pink cup, so other targets are unchanged.
        """
        try:
            import io
            from PIL import Image
            im = Image.open(io.BytesIO(base64.b64decode(pair_b64))).convert("RGB")
        except Exception:
            return None
        w, h = im.size
        if w < 40 or h < 40:
            return None
        mid = w // 2
        left = im.crop((0, 0, max(1, mid - 6), h))
        right = im.crop((min(w - 1, mid + 6), 0, w, h))

        def is_pink(rgb):
            r, g, b = rgb
            return r > 110 and r > g + 30 and r > b + 10 and g < 150 and b < 180

        def pink_points(img):
            px = img.load()
            ww, hh = img.size
            pts = []
            for y in range(int(hh * 0.62), hh):
                for x in range(ww):
                    if is_pink(px[x, y]):
                        pts.append((x, y))
            return pts

        lp = pink_points(left)
        if len(lp) < 250:
            return None
        xs = sorted(p[0] for p in lp)
        ys = sorted(p[1] for p in lp)

        def pct(vals, p):
            return vals[int((len(vals) - 1) * p)]

        pad = 8
        lw, lh = left.size
        x0 = max(0, pct(xs, 0.05) - pad)
        y0 = max(0, pct(ys, 0.05) - pad)
        x1 = min(lw - 1, pct(xs, 0.95) + pad)
        y1 = min(lh - 1, pct(ys, 0.95) + pad)

        def count(img, box):
            px = img.load()
            c = 0
            for y in range(box[1], box[3] + 1):
                for x in range(box[0], box[2] + 1):
                    if is_pink(px[x, y]):
                        c += 1
            return c

        left_pink = count(left, (x0, y0, x1, y1))
        rw, rh = right.size
        sx = rw / float(lw)
        sy = rh / float(lh)
        rbox = (int(x0 * sx), int(y0 * sy), int(x1 * sx), int(y1 * sy))
        right_pink = count(right, rbox)
        if left_pink < 250:
            return None
        # cup_v22: 200 px, so a cup ~80% covered by the raised arm (367 px in cup_v21) still vetoes.
        if not (right_pink >= 200 and right_pink >= 0.12 * left_pink):
            return False
        # cup_v24: a lifted cup hangs LOWER in the head image and can overlap only the
        # bottom of the old spot (cup_v22: 1356 px, cup_v23 run 5: 1145 px, both held).
        # A cup still standing on the tray keeps pink in the UPPER part of its old spot.
        # So pink only at the bottom of the old spot is not "still on table".
        upper_end = y0 + max(1, (y1 - y0 + 1) // 2)
        upper_pink = count(right, (rbox[0], rbox[1], rbox[2], min(rbox[3], int(upper_end * sy))))
        return upper_pink >= 40

    @staticmethod
    def _before_after_note_verdict(note: str) -> Optional[bool]:
        """cup_v20: read the before/after head comparison from the model's note."""
        low = str(note or "").lower()
        if not low:
            return None
        # cup_v21: only the tray spot decides. Words like "shifted"/"held by" fooled
        # cup_v20 when the black arm overlapped a cup that was still standing.
        negative = (
            "still on table", "still sitting", "still on the tray", "still on the cardboard",
            "not held", "not lifted",
        )
        positive = ("gone from tray", "gone from its spot", "gone from the tray", "gone from the cardboard")
        if any(k in low for k in negative):
            return False
        if any(k in low for k in positive):
            return True
        return None

    def _post_lift_vision_check(self, target: str, wrist_cam: str, run_dir: str, prefix: str, saved_images: Dict[str, Optional[str]], before_head_b64: Optional[str] = None) -> Dict[str, Any]:
        """Ask vision whether the target is actually held after the lift.

        cup_v20: when the head image from BEFORE the grasp is available, the head check
        compares that image with the post-lift head image in one vision request.
        """
        question = (
            f"VERIFICATION QUESTION: Is the '{target}' currently hanging in the air, lifted by the "
            f"robot gripper jaws (it may hang slightly tilted), or is it still standing firmly on "
            f"the cardboard/table? Set found=true if the {target} is in the air or held up by the "
            f"gripper jaws, even if it hangs slightly tilted. Set found=false ONLY if the {target} "
            f"is still standing firmly on the cardboard or table, and write 'still on table' in the note."
        )
        out: Dict[str, Any] = {"checked": False, "held": None, "views": {}}
        # cup_v25: the head and wrist_right checks are independent OpenAI calls. In cup_v24
        # they ran one after the other and the arm hovered ~20-40 s over the bowl.
        # Capture + prepare both images first (sequential, camera/CPU work), then run the
        # two vision requests in parallel (stdlib ThreadPoolExecutor). The evaluation of
        # each answer and the combination rules are unchanged.
        prepared: Dict[str, Dict[str, Any]] = {}
        for cam in ("head", wrist_cam):
            try:
                snap = self.adapter.snap(cam)
                saved_images[prefix + "post_lift_" + cam] = self._save_run_image(
                    run_dir, prefix + "post_lift_" + cam + ".jpg", snap
                )
                b64 = snap.get("image_base64") or ""
                if not b64:
                    continue
                cam_question = question
                compared = False
                pink_still = None
                if cam == "head" and before_head_b64:
                    pair = self._side_by_side_jpeg_b64(before_head_b64, b64)
                    if pair:
                        saved_images[prefix + "post_lift_head_compare"] = self._save_run_image(
                            run_dir, prefix + "post_lift_head_compare.jpg", {"image_base64": pair}
                        )
                        b64 = pair
                        compared = True
                        cropped = self._tray_bottom_crop_b64(pair)
                        if cropped:
                            b64 = cropped
                            saved_images[prefix + "post_lift_head_compare_crop"] = self._save_run_image(
                                run_dir, prefix + "post_lift_head_compare_crop.jpg", {"image_base64": cropped}
                            )
                        pink_still = self._pink_still_at_tray_spot(pair)
                        cam_question = (
                            "LEFT = BEFORE grasp. RIGHT = AFTER the arm lifted high away from the tray. "
                            "Look ONLY at the spot on the cardboard tray/table where the target object "
                            f"('{target}') stood in the LEFT photo. "
                            "Is the target object STILL sitting on the cardboard tray/table in the RIGHT photo? "
                            "If it is STILL on the tray/table, even if the black arm partly covers it, "
                            "write 'still on table' and set found=false. "
                            "Only if it is completely GONE from its spot on the tray/table (lifted high away), "
                            "write 'gone from tray' and set found=true."
                        )
                prepared[cam] = {"b64": b64, "question": cam_question, "compared": compared, "pink_still": pink_still}
            except Exception as exc:
                out["views"][cam] = {"error": str(exc)[:200]}

        answers: Dict[str, Any] = {}
        errors: Dict[str, Exception] = {}
        if prepared:
            import concurrent.futures
            _t_par = time.monotonic()
            with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
                futures = {
                    cam: pool.submit(self.adapter.locate_object, p["b64"], p["question"], cam)
                    for cam, p in prepared.items()
                }
                for cam, fut in futures.items():
                    try:
                        answers[cam] = fut.result()
                    except Exception as exc:
                        errors[cam] = exc
            out["parallel_vision"] = True
            out["vision_wall_sec"] = round(time.monotonic() - _t_par, 3)

        for cam in ("head", wrist_cam):
            if cam not in prepared:
                continue
            if cam in errors:
                out["views"][cam] = {"error": str(errors[cam])[:200]}
                continue
            try:
                compared = prepared[cam]["compared"]
                pink_still = prepared[cam]["pink_still"]
                loc = answers[cam]
                view_found = bool(loc.get("found"))
                note_verdict = None
                if compared:
                    # cup_v20: on the side-by-side image the vision model returns found=false
                    # even when its note says the cup is tilted and held (checked on the
                    # run-5 and cup_v19 pairs). The note separates held from still-on-table.
                    note_verdict = self._before_after_note_verdict(str(loc.get("note", "")))
                    if note_verdict is not None:
                        view_found = note_verdict
                    if compared and pink_still is True:
                        view_found = False
                        note_verdict = False
                        loc = dict(loc)
                        loc["model_note"] = str(loc.get("note", ""))
                        loc["note"] = "still on table; pink cup remains at its spot on the tray. " + str(loc.get("note", ""))
                out["views"][cam] = {
                    "found": view_found,
                    "note": str(loc.get("note", ""))[:200],
                    "confidence": loc.get("confidence"),
                    "model": loc.get("model"),
                }
                if compared:
                    out["views"][cam]["model_found"] = bool(loc.get("found"))
                    out["views"][cam]["note_verdict"] = note_verdict
                    # cup_v24: expose the deterministic pink-pixel tray check to the caller.
                    out["views"][cam]["pink_still"] = pink_still
                    out["views"][cam]["model_note"] = str(loc.get("model_note", loc.get("note", "")))[:300].lower()
                if cam == "head":
                    out["views"][cam]["before_after_compare"] = compared
                    out["head_before_after_compare"] = compared
                out["checked"] = True
            except Exception as exc:
                out["views"][cam] = {"error": str(exc)[:200]}
        out.update(self._combine_post_lift_views(out["views"], wrist_cam))
        return out

    @staticmethod
    def _post_lift_view_verdict(view: Optional[Dict[str, Any]]) -> Optional[bool]:
        """Per-camera post-lift verdict: True held, False not held, None unavailable."""
        if not isinstance(view, dict) or "error" in view or "found" not in view:
            return None
        note = str(view.get("note", "")).lower()
        if any(k in note for k in ("still on table", "still sitting", "not held", "not lifted")):
            return False
        if view.get("found") is False:
            return False
        if view.get("found") is True:
            return True
        return None

    @staticmethod
    def _wrist_clearly_not_held(view: Optional[Dict[str, Any]]) -> bool:
        """True when the active wrist camera explicitly reports the cup is not held.

        cup_v27: recognize paraphrases such as "still standing firmly on the
        table/cardboard and is not being held or lifted". Confidence is ignored for
        a negative verdict. An unavailable camera or a bare out-of-view report is
        not an explicit negative.
        """
        if not isinstance(view, dict) or "error" in view:
            return False
        import re
        note = " ".join(str(view.get("note", "")).lower().replace("’", "'").split())
        patterns = (
            r"\bstill\s+(?:(?:is|firmly|just|there|upright)\s+)*(?:on|standing|sitting|resting|placed)\b",
            r"\b(?:not|never)\s+(?:(?:being|been|currently|actually|yet)\s+)*(?:held|lifted|grasped|grabbed|picked|gripped|holding|carrying)\b",
            r"\b(?:isn't|wasn't|isnt|wasn't)\s+(?:being\s+)?(?:held|lifted|in the air|in the gripper)\b",
            r"\b(?:doesn't|does not|didn't|did not)\s+(?:hold|have|grasp)\b",
            r"\bempty\s+(?:gripper|jaws?)\b",
            r"\b(?:gripper|jaws?)\s+(?:is|are)\s+empty\b",
            r"\bremains?\s+(?:\w+\s+){0,2}?on\s+(?:the\s+)?(?:table|cardboard|tray|surface|box)\b",
            r"\b(?:left|remained|stayed)\s+(?:behind\s+)?on\s+(?:the\s+)?(?:table|cardboard|tray|surface|box)\b",
            r"\b(?:standing|sitting|resting)\s+(?:\w+\s+){0,2}?on\s+(?:the\s+)?(?:table|cardboard|tray|surface|box)\b",
            r"\b(?:dropped|fell|fallen)\b",
        )
        # Ignore negated statements such as "no longer standing on the table".
        for pattern in patterns:
            for match in re.finditer(pattern, note):
                before = note[max(0, match.start() - 24):match.start()]
                if re.search(r"(?:no longer|not|isn't|is not|wasn't)\s*$", before):
                    continue
                return True
        return False

    def _combine_post_lift_views(self, views: Dict[str, Any], wrist_cam: str) -> Dict[str, Any]:
        """cup_v13: combine head and wrist post-lift verdicts.

        The legacy verdict (any negative note, else the head camera) is kept in
        "held". "wrist_confirms_held" is True only when the active wrist camera
        clearly sees the target held; the caller may then override a head-camera
        top-down false negative when the gripper current also confirms holding.
        """
        notes = " ".join(str(v.get("note", "")).lower() for v in views.values())
        head = views.get("head") or {}
        held: Optional[bool] = None
        if "still on table" in notes or "still sitting" in notes or "not held" in notes or "not lifted" in notes:
            held = False
        elif head.get("found") is False:
            held = False
        elif head.get("found") is True:
            held = True
        head_verdict = self._post_lift_view_verdict(views.get("head"))
        wrist_view = views.get(wrist_cam)
        wrist_verdict = self._post_lift_view_verdict(wrist_view)
        wrist_veto = self._wrist_clearly_not_held(wrist_view)
        if wrist_veto:
            held = False
            wrist_verdict = False
        wrist_confirms = False
        if wrist_verdict is True:
            conf = (wrist_view or {}).get("confidence")
            try:
                wrist_confirms = conf is None or float(conf) >= POST_LIFT_WRIST_MIN_CONFIDENCE
            except (TypeError, ValueError):
                wrist_confirms = False
        return {
            "held": held,
            "head_held": head_verdict,
            "wrist_held": wrist_verdict,
            "wrist_confirms_held": wrist_confirms,
        }

    def _cup_v24_wrist_held_and_tray_gone(self, post_lift: Dict[str, Any], wrist_cam: str) -> bool:
        """cup_v24: clear wrist held + cup gone from its tray spot beats the head text veto.

        The deterministic pink-pixel check is a hard veto when it still sees the cup
        standing at its old spot (pink in the upper part of that spot). The head LLM
        text "still on table" is ignored only when the wrist camera clearly sees the
        cup held AND the tray spot is gone (pixel check False, or the model's own
        note says gone from / completely gone / not visible on the tray).
        """
        views = post_lift.get("views") or {}
        wrist_view = views.get(wrist_cam)
        if self._wrist_clearly_not_held(wrist_view):
            return False
        if post_lift.get("wrist_confirms_held") is not True and post_lift.get("wrist_held") is not True:
            return False
        head = views.get("head") or {}
        pink_still = head.get("pink_still")
        if pink_still is True:
            return False
        model_note = str(head.get("model_note") or head.get("note") or "").lower()
        text_gone = any(k in model_note for k in (
            "completely gone", "gone from", "not visible on the tray", "spot where the pink cup stood is empty",
            "spot is empty",
        ))
        return pink_still is False or text_gone

    def _grasp_style_for(self, target: str, grasp_style: str, attempt: int) -> str:
        if grasp_style == "rim":
            return "rim"
        if grasp_style == "side":
            return "side"
        low = target.lower()
        if any(k in low for k in CUP_TARGET_KEYWORDS):
            return "rim"
        # After an empty close, switch to the top-down rim strategy on the retry.
        if attempt > 1:
            return "rim"
        return "side"


    def _rim_reach_limit_horiz(self, z_rim: float, z_hover: float) -> float:
        lim = RIM_REACH_R3D_MAX_M
        return min(
            math.sqrt(max(0.0, lim * lim - z_rim * z_rim)),
            math.sqrt(max(0.0, lim * lim - z_hover * z_hover)),
        ) - 0.001

    def _clip_rim_servo_xy(
        self, cur_x: float, cur_y: float, cand_x: float, cand_y: float, z_rim: float, z_hover: float
    ) -> Tuple[float, float, bool]:
        """Keep a rim servo candidate inside the rim reach envelope along the step."""
        rh_lim = self._rim_reach_limit_horiz(z_rim, z_hover)
        if math.hypot(cand_x, cand_y) <= rh_lim + 1e-9:
            return cand_x, cand_y, False
        # Walk back along the step until the candidate is inside the envelope.
        for i in range(20, -1, -1):
            frac = i / 20.0
            sx = cur_x + (cand_x - cur_x) * frac
            sy = cur_y + (cand_y - cur_y) * frac
            if math.hypot(sx, sy) <= rh_lim + 1e-9:
                return round(sx, 4), round(sy, 4), True
        return cur_x, cur_y, True

    def _rim_body_violation(self, arm: str, ticks: Dict[int, int]) -> Optional[str]:
        model = self._body_model()
        if model is None:
            return None
        try:
            return model.target_violation(arm, ticks)
        except Exception:
            return None

    def _snap_with_retry(self, camera: str, retries: int = CAM_SNAP_RETRIES) -> Dict[str, Any]:
        """Snap a camera, retrying transient et_cam_snap timeouts with a short backoff."""
        last: Optional[Exception] = None
        attempts = max(0, int(retries)) + 1
        for i in range(attempts):
            try:
                snap = self.adapter.snap(camera)
                if snap and snap.get("image_base64"):
                    if i:
                        snap = dict(snap)
                        snap["snap_attempts"] = i + 1
                    return snap
                last = RuntimeError(f"{camera} snap returned no image_base64")
            except InterruptedError:
                raise
            except Exception as exc:
                last = exc
            if i + 1 < attempts:
                self._interruptible_pause(CAM_SNAP_RETRY_BACKOFF_SEC * (i + 1))
        if last is None:
            last = RuntimeError(f"{camera} snap failed")
        raise last

    def _yaw_straddle_at_reach_limit(
        self,
        arm: str,
        tip_x: float,
        tip_y: float,
        z_rim: float,
        z_hover: float,
        info: Dict[str, Any],
    ) -> Tuple[float, float, Dict[str, Any]]:
        """cup_v12: apply only the lateral straddle yaw when the radial tip offset is out of reach.

        Rotates (tip_x, tip_y) around the arm base by RIM_STRADDLE_YAW_BIAS_DEG (right arm:
        toward -Y, inward to E.T.'s chest; left arm mirrored toward +Y) and keeps the
        horizontal radius, clamped to the safe rim reach envelope. The radial 11 cm tip
        offset itself stays skipped.
        """
        bias_deg = float(RIM_STRADDLE_YAW_BIAS_DEG)
        if str(arm) == "left":
            bias_deg = -bias_deg
        rh = math.hypot(tip_x, tip_y)
        rh_lim = self._rim_reach_limit_horiz(z_rim, z_hover)
        rh_use = min(rh, rh_lim) if rh_lim > 0.04 else rh
        scale = (rh_use / rh) if rh > 1e-9 else 1.0
        bias = math.radians(bias_deg)
        cb, sb = math.cos(bias), math.sin(bias)
        nx = (tip_x * cb - tip_y * sb) * scale
        ny = (tip_x * sb + tip_y * cb) * scale
        nx, ny = round(nx, 4), round(ny, 4)
        info["fallback"] = "yaw_straddle_at_reach_limit"
        info["fallback_yaw_bias_deg"] = bias_deg
        info["fallback_from_xy_m"] = [round(tip_x, 4), round(tip_y, 4)]
        info["fallback_xy_m"] = [nx, ny]
        info["fallback_r_horiz_m"] = round(math.hypot(nx, ny), 4)
        info["r_horiz_limit_m"] = round(rh_lim, 4)
        info["radial_tip_offset_skipped"] = "tip offset would leave the rim reach envelope"
        try:
            self._compute_table_ticks(arm, nx, ny, z_rim)
            self._compute_hover_ticks(arm, nx, ny, z_hover, z_rim)
        except SafetyViolation as exc:
            info["unreachable"] = str(exc)[:180]
            info["applied"] = False
            info["skipped"] = "tip offset would leave the rim reach envelope"
            return tip_x, tip_y, info
        info["applied"] = True
        info["wrist_xy_m"] = [nx, ny]
        return nx, ny, info

    def _apply_rim_tip_offset(
        self, arm: str, tip_x: float, tip_y: float, z_rim: float, z_hover: float
    ) -> Tuple[float, float, Dict[str, Any]]:
        """Translate the calibrated left rim grasp inward, preserving its elevation."""
        if str(arm) != "left" or not RIM_LEFT_INWARD_CORRECTION_M:
            return self._apply_rim_tip_offset_base(arm, tip_x, tip_y, z_rim, z_hover)
        shift = RIM_LEFT_INWARD_CORRECTION_M
        x, y, info = self._apply_rim_tip_offset_base(arm, tip_x, tip_y - shift, z_rim, z_hover)
        y = round(float(y) + shift, 4)
        # Never silently drop the requested correction or lower the hover.
        self._compute_table_ticks(arm, x, y, z_rim)
        self._compute_hover_ticks(arm, x, y, z_hover, z_rim)
        info["tip_xy_m"] = [round(tip_x, 4), round(tip_y, 4)]
        info["tip_r_horiz_m"] = round(math.hypot(tip_x, tip_y), 4)
        info["wrist_xy_m"] = [round(x, 4), round(y, 4)]
        info["wrist_r_horiz_m"] = round(math.hypot(x, y), 4)
        info["left_inward_correction_m"] = shift
        return x, y, info

    def _apply_rim_tip_offset_base(
        self, arm: str, tip_x: float, tip_y: float, z_rim: float, z_hover: float
    ) -> Tuple[float, float, Dict[str, Any]]:
        """Move the wrist so the 11 cm jaw point, not the wrist, sits on the cup point.

        cup_v14: the placement uses the same forward elevation (-85..-75 deg) that the
        rim motion executes, so the jaw point is in front of the wrist and the wrist is
        closer to E.T. than the cup. If the offset wrist would still pass the rim reach
        envelope, it is clamped radially onto that envelope (radial_tip_offset_clamped)
        instead of dropping the whole radial offset.
        """
        elev = self._set_rim_elevation_for_cup(tip_x, tip_y, arm=arm)
        wx, wy, wz = wrist_target_for_tip(
            tip_x, tip_y, z_rim,
            elev_deg=elev,
            length_m=RIM_TIP_LENGTH_M,
            yaw_bias_deg=RIM_STRADDLE_YAW_BIAS_DEG,
        )
        tip_rh = math.hypot(tip_x, tip_y)
        info: Dict[str, Any] = {
            "tip_xy_m": [round(tip_x, 4), round(tip_y, 4)],
            "wrist_xy_m": [round(wx, 4), round(wy, 4)],
            "tip_length_m": RIM_TIP_LENGTH_M,
            "offset_elev_deg": elev,
            "executed_elev_deg": elev,
            "tip_r_horiz_m": round(tip_rh, 4),
            "wrist_r_horiz_m": round(math.hypot(wx, wy), 4),
            "straddle_yaw_bias_deg": RIM_STRADDLE_YAW_BIAS_DEG,
            "predicted_wrist_z_m": round(wz, 4),
            "commanded_rim_z_m": round(z_rim, 4),
        }
        cx, cy, reach = self._clamp_rim_reach_xy(wx, wy, z_rim, z_hover)
        if reach.get("refused"):
            info["reach"] = reach
            return self._yaw_straddle_at_reach_limit(arm, tip_x, tip_y, z_rim, z_hover, info)
        if reach.get("pulled"):
            # cup_v14: keep as much of the radial offset as the envelope allows.
            info["reach"] = reach
            info["radial_tip_offset_clamped"] = "tip offset wrist exceeded the rim reach envelope; clamped to the edge"
            info["from_xy"] = [round(wx, 4), round(wy, 4)]
            info["to_xy"] = [round(cx, 4), round(cy, 4)]
            info["r_horiz_limit_m"] = reach.get("r_horiz_limit_m")
        try:
            self._compute_table_ticks(arm, cx, cy, z_rim)
            self._compute_hover_ticks(arm, cx, cy, z_hover, z_rim)
        except SafetyViolation as exc:
            info["unreachable"] = str(exc)[:180]
            if reach.get("pulled"):
                # Clamped edge pose not solvable at this elevation: old lateral fallback.
                return self._yaw_straddle_at_reach_limit(arm, tip_x, tip_y, z_rim, z_hover, info)
            info["applied"] = False
            return tip_x, tip_y, info
        info["applied"] = True
        info["wrist_xy_m"] = [round(cx, 4), round(cy, 4)]
        info["wrist_r_horiz_m"] = round(math.hypot(cx, cy), 4)
        return cx, cy, info

    def _rim_topdown_wrist_servo(
        self,
        arm: str,
        wrist_cam: str,
        target: str,
        cur_x: float,
        cur_y: float,
        z_hover_m: float,
        z_descend_m: float,
        hover_pitch: float,
        max_steps: int,
        run_dir: str,
        prefix: str,
        saved_images: Dict[str, Optional[str]],
    ) -> Tuple[float, float, bool, List[Dict[str, Any]]]:
        """Bounded top-down wrist alignment for rim grasps. Falls back if the cup is not seen."""
        log: List[Dict[str, Any]] = []
        centered = False
        try:
            w_snap = self._snap_with_retry(wrist_cam)
            saved_images[prefix + "wrist_topdown"] = self._save_run_image(
                run_dir, prefix + "wrist_topdown.jpg", w_snap
            )
        except Exception as exc:
            log.append({"step": 0, "found": False, "fallback": "wrist snap failed", "note": str(exc)[:160],
                        "xy_m": [round(cur_x, 4), round(cur_y, 4)], "moved": False})
            return cur_x, cur_y, False, log

        steps = max(0, int(max_steps))
        high_hover = float(z_hover_m) >= 0.060
        anchor_x, anchor_y = float(cur_x), float(cur_y)
        high_target = rim_high_wrist_target(arm, anchor_x, anchor_y)
        previous_high_error = None
        for step in range(1, steps + 1):
            if self.abort_event.is_set():
                raise InterruptedError("Grasp aborted by et_stop during rim wrist servoing.")
            if step > 1:
                try:
                    w_snap = self._snap_with_retry(wrist_cam)
                    saved_images[f"{prefix}wrist_rim_step_{step}"] = self._save_run_image(
                        run_dir, f"{prefix}wrist_rim_step_{step}.jpg", w_snap
                    )
                except Exception as exc:
                    log.append({"step": step, "found": False, "fallback": "wrist snap failed",
                                "note": str(exc)[:160], "xy_m": [round(cur_x, 4), round(cur_y, 4)], "moved": False})
                    break
            w_b64 = (w_snap or {}).get("image_base64") or ""
            try:
                w_loc = self.adapter.locate_object(w_b64, target, wrist_cam) if w_b64 else {"found": False}
            except Exception as exc:
                w_loc = {"found": False, "note": str(exc)[:160]}
            retries = 0
            while not w_loc.get("found") and retries < WRIST_LOCATE_RETRIES:
                retries += 1
                try:
                    self._interruptible_pause(0.15)
                    w_snap = self._snap_with_retry(wrist_cam)
                    w_b64 = (w_snap or {}).get("image_base64") or ""
                    if w_b64:
                        w_loc = self.adapter.locate_object(w_b64, target, wrist_cam)
                except Exception as exc:
                    w_loc = {"found": False, "note": str(exc)[:160]}
                    break
            conf = w_loc.get("confidence")
            low_conf = conf is not None and float(conf) < RIM_WRIST_MIN_CONFIDENCE
            if not w_loc.get("found") or low_conf:
                log.append({
                    "step": step,
                    "found": bool(w_loc.get("found")),
                    "confidence": conf,
                    "fallback": "wrist_right did not see the rim target clearly",
                    "note": str(w_loc.get("note", "wrist_lost"))[:160],
                    "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    "moved": False,
                    "mode": "rim_topdown",
                })
                break
            try:
                w_cx = float(w_loc.get("cx"))
                w_cy = float(w_loc.get("cy"))
            except Exception:
                log.append({"step": step, "found": True, "fallback": "wrist pixel missing",
                            "xy_m": [round(cur_x, 4), round(cur_y, 4)], "moved": False, "mode": "rim_topdown"})
                break
            rim_target_cx, rim_target_cy = RIM_WRIST_TARGET_CX, RIM_WRIST_TARGET_CY
            if str(arm) == "left":
                rim_target_cx, rim_target_cy = RIM_LEFT_WRIST_TARGET_CX, RIM_LEFT_WRIST_TARGET_CY
            elif str(arm) == "right" and not high_hover:
                # cup_v28: right arm uses the cup_v25b low-hover target at J5=928.
                rim_target_cx, rim_target_cy = RIGHT_V25B_WRIST_TARGET_CX, RIGHT_V25B_WRIST_TARGET_CY
            if high_hover:
                rim_target_cx, rim_target_cy = high_target
            err_x = w_cx - rim_target_cx
            err_y = w_cy - rim_target_cy
            high_aligned = False
            if high_hover:
                full_dx, full_dy = rim_high_wrist_delta(w_cx, w_cy, rim_target_cx, rim_target_cy)
                high_error = math.hypot(full_dx, full_dy)
                high_aligned = high_error <= RIM_HIGH_WRIST_TOL_M
                if (
                    not high_aligned
                    and previous_high_error is not None
                    and high_error > previous_high_error + 0.003
                ):
                    log.append({
                        "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                        "xy_m": [round(cur_x, 4), round(cur_y, 4)], "moved": False,
                        "mode": "rim_topdown", "note": "high-hover wrist error increased; stopped",
                        "target_cx": rim_target_cx, "target_cy": rim_target_cy,
                        "calibration": "high_hover_v27",
                    })
                    break
                previous_high_error = high_error
            aligned = high_aligned if high_hover else (
                abs(err_x) < RIM_WRIST_SERVO_TOL and abs(err_y) < RIM_WRIST_SERVO_TOL
            )
            if aligned:
                centered = True
                entry: Dict[str, Any] = {
                    "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                    "centered": True, "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    "moved": False, "mode": "rim_topdown",
                }
                if high_hover:
                    entry.update({
                        "target_cx": rim_target_cx, "target_cy": rim_target_cy,
                        "calibration": "high_hover_v27",
                        "drift_m": round(math.hypot(cur_x - anchor_x, cur_y - anchor_y), 4),
                    })
                log.append(entry)
                break
            drift_clipped = False
            if high_hover:
                dx = RIM_HIGH_WRIST_GAIN * full_dx
                dy = RIM_HIGH_WRIST_GAIN * full_dy
                length = math.hypot(dx, dy)
                if length > RIM_HIGH_WRIST_MAX_STEP_M:
                    dx *= RIM_HIGH_WRIST_MAX_STEP_M / length
                    dy *= RIM_HIGH_WRIST_MAX_STEP_M / length
            else:
                if str(arm) == "right":
                    dx, dy = rim_topdown_wrist_delta(
                        w_cx, w_cy, rim_target_cx, rim_target_cy, profile="right_v25b"
                    )
                else:
                    dx, dy = rim_topdown_wrist_delta(w_cx, w_cy, rim_target_cx, rim_target_cy)
            cand_x = round(cur_x + dx, 4)
            cand_y = round(cur_y + dy, 4)
            req_x, req_y = cand_x, cand_y
            if high_hover:
                def within_high_bounds(x: float, y: float) -> bool:
                    if math.hypot(x - anchor_x, y - anchor_y) > RIM_HIGH_WRIST_MAX_DRIFT_M - 0.0002:
                        return False
                    # Preserve -90 deg when the head-camera position is in the vertical region.
                    left_shift = RIM_LEFT_INWARD_CORRECTION_M if str(arm) == "left" else 0.0
                    for shift in (0.0, left_shift):
                        limit = max(RIM_FORWARD_ELEV_NEAR_R_M, math.hypot(anchor_x, anchor_y - shift))
                        if math.hypot(x, y - shift) > limit + 1e-9:
                            return False
                    return True

                if not within_high_bounds(cand_x, cand_y):
                    drift_clipped = True
                    lo, hi = 0.0, 1.0
                    for _ in range(16):
                        mid = (lo + hi) / 2.0
                        if within_high_bounds(cur_x + dx * mid, cur_y + dy * mid):
                            lo = mid
                        else:
                            hi = mid
                    cand_x = round(cur_x + dx * lo, 4)
                    cand_y = round(cur_y + dy * lo, 4)
            if high_hover and drift_clipped:
                # cup_v27: a wrist correction that exceeds the bound disagrees with the
                # head camera. Do not descend at the clipped boundary; return to this
                # attempt's fresh head-camera position.
                restored = math.hypot(cur_x - anchor_x, cur_y - anchor_y) < 1e-6
                if not restored:
                    anchor_hover, _, _ = self._compute_hover_ticks(arm, anchor_x, anchor_y, z_hover_m, z_descend_m)
                    viol = self._rim_body_violation(arm, anchor_hover)
                    if viol:
                        raise SafetyViolation(f"Refused return to head-camera hover: {viol}")
                    self._move_arm_synchronized(arm, anchor_hover, speed=0.30, hold_after=True)
                    restored = True
                log.append({
                    "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                    "err_x": round(err_x, 4), "err_y": round(err_y, 4),
                    "xy_m": [round(anchor_x, 4), round(anchor_y, 4)],
                    "moved": not (cur_x == anchor_x and cur_y == anchor_y),
                    "mode": "rim_topdown", "drift_clipped": True,
                    "servo_requested_xy_m": [req_x, req_y],
                    "drift_limit_m": RIM_HIGH_WRIST_MAX_DRIFT_M,
                    "drift_m": 0.0, "restored_head_position": restored,
                    "note": "wrist correction exceeded limit; restored fresh head-camera position",
                    "calibration": "high_hover_v27",
                })
                cur_x, cur_y = anchor_x, anchor_y
                break
            cand_x, cand_y, reach_clipped = self._clip_rim_servo_xy(
                cur_x, cur_y, cand_x, cand_y, z_descend_m, z_hover_m
            )
            clip_info: Dict[str, Any] = {}
            if reach_clipped:
                clip_info = {
                    "requested_xy_m": [req_x, req_y],
                    "requested_r_horiz_m": round(math.hypot(req_x, req_y), 4),
                    "r_horiz_limit_m": round(self._rim_reach_limit_horiz(z_descend_m, z_hover_m), 4),
                }
            dx = round(cand_x - cur_x, 4)
            dy = round(cand_y - cur_y, 4)
            if drift_clipped:
                clip_info.update({
                    "drift_clipped": True,
                    "servo_requested_xy_m": [req_x, req_y],
                    "drift_limit_m": RIM_HIGH_WRIST_MAX_DRIFT_M,
                })
            if math.hypot(dx, dy) < 0.0015:
                log.append({
                    "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                    "reach_clipped": reach_clipped, "delta_xy_m": [dx, dy],
                    "xy_m": [round(cur_x, 4), round(cur_y, 4)], "moved": False,
                    "mode": "rim_topdown",
                    "note": ("step clipped to high-hover wrist correction limit" if drift_clipped
                             else "step clipped to rim reach limit"),
                    **clip_info,
                })
                break
            try:
                cand_table, cand_z_descend = self._compute_table_ticks(arm, cand_x, cand_y, z_descend_m)
                cand_hover, cand_z_hover, _hover_lowered = self._compute_hover_ticks(
                    arm, cand_x, cand_y, z_hover_m, cand_z_descend
                )
            except SafetyViolation as exc:
                log.append({
                    "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                    "bounds_clamped": str(exc)[:180], "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    "moved": False, "mode": "rim_topdown",
                })
                break
            # Rim descent intentionally lowers the vertical gripper into the basket/box.
            # The body model flags that taught rim pose as the basket floor, so only
            # the hover pose is checked here. Reach is already clamped above.
            viol = self._rim_body_violation(arm, cand_hover)
            if viol:
                log.append({
                    "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                    "body_blocked": str(viol)[:180], "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    "moved": False, "mode": "rim_topdown",
                })
                break
            self._move_arm_synchronized(arm, cand_hover, speed=0.30, hold_after=True)
            before_x, before_y = cur_x, cur_y
            cur_x, cur_y = cand_x, cand_y
            if high_hover:
                clip_info.update({
                    "before_xy_m": [round(before_x, 4), round(before_y, 4)],
                    "drift_m": round(math.hypot(cur_x - anchor_x, cur_y - anchor_y), 4),
                    "calibration": "high_hover_v27",
                })
            log.append({
                "step": step, "found": True, "cx": round(w_cx, 4), "cy": round(w_cy, 4),
                "err_x": round(err_x, 4), "err_y": round(err_y, 4),
                "delta_xy_m": [round(dx, 4), round(dy, 4)],
                "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                "reach_clipped": reach_clipped, "moved": True, "mode": "rim_topdown",
                "target_cx": rim_target_cx, "target_cy": rim_target_cy,
                "hover_pitch_deg": getattr(self, "_rim_hover_pitch_used", None) or hover_pitch,
                **clip_info,
            })
            if drift_clipped:
                break
        return cur_x, cur_y, centered, log

    def _clamp_rim_reach_xy(
        self, x: float, y: float, z_rim: float, z_hover: float
    ) -> Tuple[float, float, Dict[str, Any]]:
        """Pull a mildly overshooting rim target radially onto the reachable rim envelope.

        cup_v4: grounded rim point (0.246, -0.098), r_horiz 0.265 m, gave r_3d 0.270 m at
        z_rim=-0.055 and was refused because the old pull-in only accepted r_horiz <= 0.25.
        The fallback then retried at z_table=-0.217 (r_3d 0.342) and raised.
        Keeps r_3d <= RIM_REACH_R3D_MAX_M at BOTH z_rim and z_hover. Targets farther than
        RIM_PULL_IN_MAX_HORIZ_M (or behind the arm base) are left unchanged so the IK refuses.
        """
        rh = math.hypot(x, y)
        lim = RIM_REACH_R3D_MAX_M
        r3_rim = math.sqrt(rh * rh + z_rim * z_rim)
        r3_hover = math.sqrt(rh * rh + z_hover * z_hover)
        info: Dict[str, Any] = {
            "pulled": False,
            "r_horiz_m": round(rh, 4),
            "r3_rim_m": round(r3_rim, 4),
            "r3_hover_m": round(r3_hover, 4),
        }
        if rh < 1e-6 or (r3_rim <= lim and r3_hover <= lim):
            return x, y, info
        if rh > RIM_PULL_IN_MAX_HORIZ_M or x <= 0.02 or abs(y) >= 0.22:
            info["refused"] = True
            return x, y, info
        rh_lim = min(
            math.sqrt(max(0.0, lim * lim - z_rim * z_rim)),
            math.sqrt(max(0.0, lim * lim - z_hover * z_hover)),
        ) - 0.001
        if rh_lim <= 0.04:
            info["refused"] = True
            return x, y, info
        scale = rh_lim / rh
        nx, ny = round(x * scale, 4), round(y * scale, 4)
        info.update({
            "pulled": True,
            "from_xy": [round(x, 4), round(y, 4)],
            "to_xy": [nx, ny],
            "r_horiz_limit_m": round(rh_lim, 4),
        })
        return nx, ny, info

    def _rim_honest_reach_miss(
        self,
        servo_log: List[Dict[str, Any]],
        cur_x: float,
        cur_y: float,
        z_rim: float,
        z_hover: float,
    ) -> Optional[Dict[str, Any]]:
        """Detect a rim attempt whose wrist alignment was clipped beyond physical reach.

        Returns None when the requested alignment was reachable (then normal retries
        apply). Otherwise returns the missing distance so the caller can stop after
        attempt 1 instead of repeating blind misses.
        """
        clipped = [s for s in servo_log if s.get("reach_clipped") and s.get("requested_xy_m")]
        if not clipped:
            return None
        req = clipped[-1]["requested_xy_m"]
        req_rh = math.hypot(float(req[0]), float(req[1]))
        lim = self._rim_reach_limit_horiz(z_rim, z_hover)
        missing = req_rh - lim
        if missing <= RIM_REACH_ABORT_MARGIN_M:
            return None
        achieved_rh = math.hypot(cur_x, cur_y)
        return {
            "requested_xy_m": [round(float(req[0]), 4), round(float(req[1]), 4)],
            "requested_r_horiz_m": round(req_rh, 4),
            "achieved_r_horiz_m": round(achieved_rh, 4),
            "r_horiz_limit_m": round(lim, 4),
            "missing_cm": round(missing * 100.0, 1),
            "message": (
                f"reach abort after attempt 1: wrist alignment requested r_horiz {req_rh:.4f} m, "
                f"physical rim envelope allows {lim:.4f} m (achieved {achieved_rh:.4f} m); "
                f"the requested wrist position is {missing * 100.0:.1f} cm beyond the envelope. "
                f"Stopped after attempt 1 instead of blind retries."
            ),
        }

    def _rim_target_xy(self, x: float, y: float) -> Tuple[float, float]:
        """Shift the grasp point from the cup center toward the near rim (toward the arm base)
        so one jaw drops inside the cup and the other stays outside."""
        rh = math.hypot(x, y)
        if rh < 1e-6:
            return x, y
        new_rh = max(WORKSPACE_R_MIN + 0.01, rh - RIM_RADIAL_OFFSET_M)
        scale = new_rh / rh
        return round(x * scale, 4), round(y * scale, 4)

    def _cupholder_place_ticks(self, arm: str, z: float) -> Dict[int, int]:
        """IK ticks for the cupholder place column at wrist height z, gripper straight down."""
        x, y = cupholder_place_xy(arm)
        pitch = rim_pitch_for_elevation(
            arm, x, y, float(z),
            elbow_branch=1, elev_deg=CUP_V25_PLACE_ELEV_DEG,
        )
        ticks = compute_so101_ik(
            arm, x, y, float(z),
            wrist_pitch_deg=pitch,
            wrist_roll_deg=rim_roll_deg_for_arm(arm),
            elbow_branch=1,
        )
        return {int(k): int(v) for k, v in ticks.items()}

    def _move_arm_synchronized_soft(
        self,
        arm: str,
        targets: Dict[int, int],
        speed: float,
        soft_grip: bool = True,
    ) -> Dict[int, int]:
        """One continuous joint-synchronised move (all joints start and arrive together).

        cup_v25: _move_arm_interpolated rate-limits every joint separately, so on a long
        vertical move J2/J3 finish early while J4 still turns and the straight-down cup
        swings back (place.py split the descent into 14 stops to avoid that). Moving all
        joints proportionally keeps the elevation within ~0.3 deg of -90 deg and x/y
        within ~3 mm over the whole descent, in one uninterrupted 50 Hz motion.
        soft_grip keeps the gripper torque limit (reg 48) low while the cup is held.
        """
        targets = {int(k): int(v) for k, v in targets.items()}
        validate_arm_ticks(arm, targets)
        current = {int(k): int(v) for k, v in self.adapter.read_arm_positions(arm).items()}
        servo_ids = sorted(targets.keys())
        start = {sid: int(current.get(sid, targets[sid])) for sid in servo_ids}
        max_delta = max(abs(targets[sid] - start[sid]) for sid in servo_ids)
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        n = max(1, int(math.ceil(max_delta / float(max_step))))
        ok = False
        self._motion_started = True
        self.adapter.set_torque_enable(arm, servo_ids, True)
        try:
            if soft_grip:
                # Enabling torque (reg 40) resets the STS3215 torque limit (reg 48) to 1000.
                self.adapter.set_torque_limit(arm, 6, SOFT_GRIP_TORQUE)
            for i in range(1, n + 1):
                if self.abort_event.is_set():
                    raise InterruptedError("Motion aborted by et_stop")
                frac = i / float(n)
                cmd = {sid: int(round(start[sid] + (targets[sid] - start[sid]) * frac)) for sid in servo_ids}
                self.adapter.write_arm_positions(arm, cmd)
                if i < n:
                    sleep_s = self._tick_sleep_sec()
                    if sleep_s > 0:
                        if self.abort_event.wait(sleep_s):
                            raise InterruptedError("Motion aborted by et_stop")
            ok = True
            return self.adapter.read_arm_positions(arm)
        finally:
            if soft_grip:
                self._finish_move(arm, servo_ids, ok, True, True, soft_grip=True)
            else:
                self._finish_move(arm, servo_ids, ok, True, True)

    def _place_in_cupholder(self, arm: str) -> Dict[str, Any]:
        """cup_v25: straight-down cupholder placement from the transit pose, then park.

        transit (x, y) -> above z=0.084 -> set down z=0.028 (one smooth synchronised
        descent) -> open gripper (reg 48 = 1000) -> vertical retreat z=0.105 -> park
        (torque off on every servo, wheels zeroed).
        """
        if arm == "auto":
            arm = getattr(self, "_last_grasp_arm", None)
        out: Dict[str, Any] = {"ok": False, "target": "cupholder", "arm": arm, "steps": []}
        released = False
        try:
            place_x, place_y = cupholder_place_xy(arm)
            self._check_voltage([arm])
            self.adapter.set_torque_limit(arm, 6, SOFT_GRIP_TORQUE)
            above_z, seat_z, retreat_z = cupholder_place_z(arm)
            above = self._cupholder_place_ticks(arm, above_z)
            seat = self._cupholder_place_ticks(arm, seat_z)
            retreat = self._cupholder_place_ticks(arm, retreat_z)
            out["waypoints"] = {
                "xy_m": [place_x, place_y],
                "robot_xy_m": list(cupholder_physical_xy(arm, place_x, place_y)),
                "robot_frame": "+X forward, +Y left (hardware-verified lateral sign)",
                "above": {"z_m": above_z, "ticks": above},
                "set_down": {"z_m": seat_z, "ticks": seat},
                "retreat": {"z_m": retreat_z, "ticks": retreat},
            }
            fin = self._move_arm_synchronized_soft(arm, above, speed=0.3, soft_grip=True)
            out["steps"].append({"step": "above_holder", "final_ticks": fin})
            fin = self._move_arm_synchronized_soft(arm, seat, speed=0.25, soft_grip=True)
            out["steps"].append({"step": "set_down", "final_ticks": fin})
            # Release: restore full gripper torque limit (reg 48 = 1000) and open.
            self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
            opened = self._tool_set_gripper({"arm": arm, "mode": "open"})
            released = True
            out["steps"].append({"step": "open_gripper", "final_tick": opened.get("final_tick"),
                                 "torque_limit_reg48": opened.get("torque_limit_reg48")})
            self._interruptible_pause(0.3)
            fin = self._move_arm_synchronized_soft(arm, retreat, speed=0.3, soft_grip=False)
            out["steps"].append({"step": "retreat", "final_ticks": fin})
            out["released"] = True
            out["ok"] = True
            return out
        except InterruptedError:
            raise
        except Exception as exc:
            out["error"] = str(exc)[:300]
            out["released"] = released
            return out
        finally:
            # Always park and switch torque off so nothing twitches or holds afterwards.
            try:
                park_args: Dict[str, Any] = {"speed": 0.3}
                if arm in ("left", "right"):
                    park_args["arm"] = arm
                park = self._tool_park(park_args)
                out["park"] = {"parked": bool(park.get("parked")), "torque_disabled": bool(park.get("torque_disabled"))}
            except Exception as exc:
                out["park"] = {"parked": False, "error": str(exc)[:200]}
                try:
                    self._cancel_watchdog()
                    self._all_torque_off()
                except Exception:
                    pass
            try:
                self.adapter.zero_wheels()
            except Exception:
                pass

    def _read_torque_enable(self, side: str, servo_ids: List[int]) -> Dict[int, Optional[int]]:
        """Read reg 40 (torque enable) when the adapter or bridge bus supports it."""
        reader = getattr(self.adapter, "read_torque_enable", None)
        if callable(reader):
            raw = reader(side, list(servo_ids))
            return {int(k): (None if v is None else int(v)) for k, v in dict(raw).items()}
        bus_owner = getattr(self.adapter, "ctrl", None)
        if bus_owner is not None and hasattr(bus_owner, "_bus"):
            bus = bus_owner._bus(side)
            if not getattr(bus_owner, "sim", False) and getattr(bus, "fd", None) is None and hasattr(bus, "open"):
                bus.open()
            out: Dict[int, Optional[int]] = {}
            for sid in servo_ids:
                data = bus.read_bytes(int(sid), 40, 1)
                out[int(sid)] = None if not data else int(data[0])
            return out
        sim_state = getattr(self.adapter, "torque_enabled", None)
        if isinstance(sim_state, dict):
            side_state = sim_state.get(side) or {}
            return {int(sid): (1 if side_state.get(int(sid)) else 0) for sid in servo_ids}
        return {int(sid): None for sid in servo_ids}

    def _other_arm_parked(self, arm: str) -> Dict[str, Any]:
        other = "right" if arm == "left" else "left"
        torque = self._read_torque_enable(other, [1, 2, 3, 4, 5, 6])
        pos = {int(k): int(v) for k, v in self.adapter.read_arm_positions(other).items()}
        near_park = all(
            sid in pos and abs(pos[sid] - int(val)) <= 120
            for sid, val in ARM_START_POSE.items()
        )
        known = [v for v in torque.values() if v is not None]
        torque_off = bool(known) and all(v == 0 for v in known) and len(known) == len(torque)
        return {
            "other_arm": other,
            "torque_reg40": torque,
            "torque_off": torque_off,
            "near_park_pose": near_park,
            "positions": pos,
            "parked": bool(torque_off and near_park),
        }

    def _vertical_ticks(self, arm: str, x: float, y: float, z: float, gripper: Optional[int] = None) -> Dict[int, int]:
        pitch = rim_pitch_for_elevation(arm, x, y, float(z), 1, elev_deg=-90.0)
        ticks = compute_so101_ik(
            arm, x, y, float(z),
            wrist_pitch_deg=pitch,
            wrist_roll_deg=GRASP_RIM_ROLL_DEG,
            elbow_branch=1,
        )
        ticks = {int(k): int(v) for k, v in ticks.items()}
        if gripper is not None:
            ticks[6] = int(gripper)
        validate_arm_ticks(arm, ticks)
        return ticks

    def _bowl_camera_center(self, arm: str, target: str) -> Dict[str, Any]:
        """Head-camera check that the cup is in the white bowl, with a small lateral correction."""
        info: Dict[str, Any] = {
            "taught_xy_m": [UNLOAD_BOWL_X_M, UNLOAD_BOWL_Y_M],
            "used_xy_m": [UNLOAD_BOWL_X_M, UNLOAD_BOWL_Y_M],
            "correction_m": [0.0, 0.0],
            "cup_visible": False,
        }
        snap = self.adapter.snap("head")
        b64 = snap.get("image_base64") or ""
        if not b64:
            info["error"] = "head camera returned no image"
            return info
        loc = self.adapter.locate_object(b64, target, "head")
        info["locate"] = {
            "found": bool(loc.get("found")),
            "cx": loc.get("cx"),
            "cy": loc.get("cy"),
            "confidence": loc.get("confidence"),
            "note": str(loc.get("note", ""))[:240],
        }
        if not loc.get("found"):
            info["error"] = "cup not visible in the head camera"
            return info
        info["cup_visible"] = True
        tx, ty, calibrated = self.calibration.image_to_table(float(loc.get("cx", 0.5)), float(loc.get("cy", 0.5)))
        info["detected_xy_m"] = [round(tx, 4), round(ty, 4)]
        info["calibrated"] = bool(calibrated)
        dx = float(tx) - UNLOAD_BOWL_X_M
        dy = float(ty) - UNLOAD_BOWL_Y_M
        dist = math.hypot(dx, dy)
        info["detected_offset_m"] = round(dist, 4)
        if dist > UNLOAD_BOWL_ACCEPT_M:
            info["error"] = (
                f"detected cup is {dist:.3f} m from the taught bowl centre; not treating it as inside the white bowl"
            )
            info["cup_visible"] = False
            return info
        if dist > UNLOAD_LATERAL_CLAMP_M and dist > 1e-9:
            scale = UNLOAD_LATERAL_CLAMP_M / dist
            dx *= scale
            dy *= scale
        info["correction_m"] = [round(dx, 4), round(dy, 4)]
        info["used_xy_m"] = [round(UNLOAD_BOWL_X_M + dx, 4), round(UNLOAD_BOWL_Y_M + dy, 4)]
        info["arm"] = arm
        return info

    def _move_vertical_column(
        self,
        arm: str,
        x: float,
        y: float,
        z_from: float,
        z_to: float,
        speed: float,
        gripper: Optional[int] = None,
        soft_grip: bool = False,
    ) -> Dict[int, int]:
        """Move straight up or down by re-solving IK at the same x/y every 1 cm."""
        span = float(z_to) - float(z_from)
        n = max(1, int(math.ceil(abs(span) / 0.010)))
        final: Dict[int, int] = {}
        for i in range(1, n + 1):
            z = float(z_from) + span * i / n
            ticks = self._vertical_ticks(arm, x, y, z, gripper)
            if soft_grip:
                final = self._move_arm_synchronized_soft(arm, ticks, speed=speed, soft_grip=True)
            else:
                final = self._move_arm_synchronized(arm, ticks, speed=speed, hold_after=True)
        return final

    def _detect_pink_local(self, jpg_bytes: bytes, largest_component: bool = False, min_ratio: float = 0.015) -> Dict[str, Any]:
        """Local pink-pixel detection using macOS built-in sips; no cloud calls."""
        import subprocess, tempfile, struct
        t0 = time.monotonic()
        with tempfile.TemporaryDirectory(prefix="et_pink_") as td:
            src = os.path.join(td, "in.jpg")
            dst = os.path.join(td, "out.bmp")
            with open(src, "wb") as fh:
                fh.write(jpg_bytes)
            subprocess.run(
                ["/usr/bin/sips", "-s", "format", "bmp", "-Z", "160", src, "--out", dst],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=5,
            )
            with open(dst, "rb") as fh:
                bmp = fh.read()
        if len(bmp) < 54 or bmp[:2] != b"BM":
            raise RuntimeError("sips did not produce a BMP image")
        offset = struct.unpack_from("<I", bmp, 10)[0]
        width, height = struct.unpack_from("<ii", bmp, 18)
        bpp, compression = struct.unpack_from("<HI", bmp, 28)
        if bpp not in (24, 32) or compression not in (0, 3) or width <= 0 or height == 0:
            raise RuntimeError(f"unsupported BMP: bpp={bpp}, compression={compression}")
        h = abs(height)
        step = bpp // 8
        stride = ((width * bpp + 31) // 32) * 4
        count = 0
        sx = sy = 0
        xs: List[int] = []
        ys: List[int] = []
        for row in range(h):
            y = h - 1 - row if height > 0 else row
            base = offset + row * stride
            for x in range(width):
                i = base + x * step
                b, g, r = bmp[i], bmp[i + 1], bmp[i + 2]
                if r > 155 and (r - g) > 40 and b > 75 and r > b - 20:
                    count += 1
                    sx += x
                    sy += y
                    xs.append(x)
                    ys.append(y)
        jaw_total = 0
        jaw_pink = 0
        for row in range(h):
            y = h - 1 - row if height > 0 else row
            if (y + 0.5) / float(h) < 0.45:
                continue
            base = offset + row * stride
            for x in range(int(math.ceil(0.25 * width)), int(math.ceil(0.85 * width))):
                i = base + x * step
                b, g, r = bmp[i], bmp[i + 1], bmp[i + 2]
                jaw_total += 1
                if r > 155 and (r - g) > 40 and b > 75 and r > b - 20:
                    jaw_pink += 1
        jaw_ratio = jaw_pink / float(jaw_total) if jaw_total else 0.0
        if largest_component and count:
            # Ignore scattered background pink (Christmas decorations, clothing).
            remaining = set(zip(xs, ys))
            best = []
            neighbors = [(dx, dy) for dx in (-2, -1, 0, 1, 2) for dy in (-2, -1, 0, 1, 2) if dx or dy]
            while remaining:
                seed = remaining.pop()
                comp = [seed]
                stack = [seed]
                while stack:
                    px, py = stack.pop()
                    for dx, dy in neighbors:
                        q = (px + dx, py + dy)
                        if q in remaining:
                            remaining.remove(q)
                            comp.append(q)
                            stack.append(q)
                if len(comp) > len(best):
                    best = comp
            xs = [q[0] for q in best]
            ys = [q[1] for q in best]
            count = len(best)
            sx, sy = sum(xs), sum(ys)
        ratio = count / float(width * h)
        bbox = None
        if count:
            xs.sort()
            ys.sort()
            lo = int(0.05 * (count - 1))
            hi = int(0.95 * (count - 1))
            bbox = [
                round(xs[lo] / float(width), 4),
                round(ys[lo] / float(h), 4),
                round((xs[hi] + 1) / float(width), 4),
                round((ys[hi] + 1) / float(h), 4),
            ]
        return {
            "found": ratio > min_ratio,
            "pink_ratio": round(ratio, 4),
            "cx": round(sx / float(count) / width, 4) if count else None,
            "cy": round(sy / float(count) / h, 4) if count else None,
            "bbox": bbox,
            "width_norm": round(bbox[2] - bbox[0], 4) if bbox else 0.0,
            "height_norm": round(bbox[3] - bbox[1], 4) if bbox else 0.0,
            "jaw_pink_ratio": round(jaw_ratio, 4),
            "jaw_region": [0.25, 0.45, 0.85, 1.0],
            "ms": round((time.monotonic() - t0) * 1000.0, 1),
        }

    def _fast_unload_path(
        self, arm: str, waypoints: List[Dict[int, int]], speed: float = 0.25,
        soft_grip: bool = False,
        fast_timing: bool = False,
    ) -> Dict[int, int]:
        """Continuous interpolated path through the given waypoints."""
        for wp in waypoints:
            validate_arm_ticks(arm, wp)
        ids = sorted(waypoints[0].keys())
        current = self.adapter.read_arm_positions(arm)
        start = {sid: int(current[sid]) for sid in ids}
        max_step = max(2, int(round(MAX_STEP_PER_TICK * speed)))
        ok = False
        self._motion_started = True
        if soft_grip and 6 in ids:
            self._unload_clamp_goal = int(waypoints[-1][6])
        self.adapter.set_torque_enable(arm, ids, True)
        try:
            if soft_grip:
                self.adapter.set_torque_limit(arm, 6, UNLOAD_GRIP_TORQUE)
            last_cmd = None
            for wp in waypoints:
                delta = max(abs(int(wp[sid]) - start[sid]) for sid in ids)
                n = max(1, int(math.ceil(delta / float(max_step))))
                for i in range(1, n + 1):
                    if self.abort_event.is_set():
                        raise InterruptedError("Motion aborted by et_stop")
                    frac = i / float(n)
                    cmd = {sid: int(round(start[sid] + (int(wp[sid]) - start[sid]) * frac)) for sid in ids}
                    if soft_grip and 6 in cmd:
                        cmd[6] = int(wp[6])
                    tick_started = time.monotonic()
                    if fast_timing and last_cmd is not None:
                        changed = {sid: v for sid, v in cmd.items() if last_cmd.get(sid) != v}
                        if changed:
                            self.adapter.write_arm_positions(arm, changed)
                    else:
                        self.adapter.write_arm_positions(arm, cmd)
                    last_cmd = cmd
                    sleep_s = self._tick_sleep_sec()
                    if fast_timing and sleep_s > 0:
                        sleep_s = max(0.0, sleep_s - (time.monotonic() - tick_started))
                    if sleep_s > 0 and self.abort_event.wait(sleep_s):
                        raise InterruptedError("Motion aborted by et_stop")
                start = {sid: int(wp[sid]) for sid in ids}
            self._interruptible_pause(0.15 if self._tick_sleep_sec() > 0 else 0.0)
            final = self.adapter.read_arm_positions(arm)
            ok = True
            return final
        finally:
            self._finish_move(arm, ids, ok, True, True, soft_grip=soft_grip)
            if ok and soft_grip and 6 in ids:
                self.adapter.set_torque_limit(arm, 6, UNLOAD_GRIP_TORQUE)
                self.adapter.write_arm_positions(arm, {6: int(waypoints[-1][6])})

    def unload_cup_from_cupholder(
        self,
        arm: str = "left",
        target: str = "pink cup",
        max_retries: int = 1,
        fast_handover: bool = False,
    ) -> Dict[str, Any]:
        """Lift the cup out of the white bowl and set it back on the cardboard tray.

        Camera-guided around David's taught left bowl centre. Does not move the other arm.
        """
        if arm not in ("left", "right"):
            raise SafetyViolation(f"Refused unload arm={arm!r}: must be 'left' or 'right'.")
        max_retries = int(max(0, min(3, max_retries)))
        out: Dict[str, Any] = {
            "ok": False,
            "action": "unload_cup_from_cupholder",
            "cup_grasp_version": CUP_GRASP_VERSION,
            "arm": arm,
            "steps": [],
            "attempts": [],
        }
        moved = False
        started = time.monotonic()
        try:
            volts = {}
            for side in ("left", "right"):
                v = float(self.adapter.read_voltage(side))
                volts[side] = round(v, 2)
                if v < UNLOAD_MIN_VOLTAGE_V:
                    raise SafetyViolation(
                        f"Refused unload: {side} board voltage is {v:.2f} V (< {UNLOAD_MIN_VOLTAGE_V:.1f} V). "
                        "Please hold the Anker SOLIX power button for 3 seconds."
                    )
            out["voltage_v"] = volts
            parked = self._other_arm_parked(arm)
            out["other_arm_park"] = parked
            if not parked["parked"]:
                raise SafetyViolation(
                    f"Refused unload: the {parked['other_arm']} arm is not parked with reg 40 = 0."
                )

            # The base must be stationary before the arm moves.
            wheel_state = {}
            bus_owner = getattr(self.adapter, "ctrl", None)
            if bus_owner is not None and hasattr(bus_owner, "_bus"):
                bus = bus_owner._bus("right")
                for wid in (9, 10):
                    data = bus.read_bytes(wid, 46, 2)
                    if not data or len(data) != 2:
                        raise SafetyViolation(f"Refused unload: wheel {wid} speed is unreadable.")
                    wheel_state[wid] = int.from_bytes(data, "little")
            else:
                sim_wheels = getattr(self.adapter, "wheel_speeds", None)
                if isinstance(sim_wheels, dict):
                    wheel_state = {wid: int(sim_wheels.get(wid, 0)) for wid in (9, 10)}
            out["wheel_goal_speed_reg46"] = wheel_state
            if any(v != 0 for v in wheel_state.values()):
                raise SafetyViolation(f"Refused unload: wheels are not stopped ({wheel_state}).")

            if arm != "left":
                raise SafetyViolation("Refused unload: the taught bowl pose is for the left arm.")
            open_tick = RIM_GRIPPER_OPEN_TICK
            close_tick = 1750  # cup_v30h: maximum rim clamp, lower bound of JOINT_LIMITS[6]
            # cup_v30: v29f left unload aimed at the taught bowl centre and David saw the
            # static jaw on the wrong rim side. Shift 5.5 cm along the jaw-lateral axis
            # toward the robot-left rim (arm direction with a -Y component), so the
            # static jaw enters the cup and the moving jaw clamps from outside.
            _yaw_base = math.atan2(0.1163, 0.1549)
            _lat_left = (math.sin(_yaw_base), -math.cos(_yaw_base))
            # cup_v30e: keep the taught bowl pose as the base target.
            _rim_shift = 0.0
            bowl_gx = 0.0908 + _lat_left[0] * _rim_shift
            bowl_gy = 0.0682 + _lat_left[1] * _rim_shift
            bowl_wx = 0.1549 + _lat_left[0] * _rim_shift
            bowl_wy = 0.1163 + _lat_left[1] * _rim_shift
            self._unload_grip_override = UNLOAD_GRIP_TORQUE
            ts_slug = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
            run_dir = os.path.join(self.grasp_runs_dir, f"{ts_slug}_unload")
            os.makedirs(run_dir, exist_ok=True)
            saved_images: Dict[str, Optional[str]] = {}
            out["saved_images"] = saved_images

            def hover(z: float) -> Dict[int, int]:
                # -131.9 deg is unreachable this high; use the closest reachable
                # elevation while keeping the wrist directly above the taught pose.
                for elev in (-131.9, -105.0, -100.0, -95.0, -90.0):
                    try:
                        pitch = rim_pitch_for_elevation(arm, bowl_wx, bowl_wy, z, 1, elev_deg=elev)
                        t = compute_so101_ik(arm, bowl_wx, bowl_wy, z, wrist_pitch_deg=pitch,
                                             wrist_roll_deg=GRASP_RIM_ROLL_DEG, elbow_branch=1)
                        t = {int(k): int(v) for k, v in t.items()}
                        t[5] = TAUGHT_LEFT_BOWL[5]
                        t[6] = open_tick
                        validate_arm_ticks(arm, t)
                        return t
                    except SafetyViolation:
                        continue
                raise SafetyViolation(f"No reachable hover pose above the taught bowl pose at z={z:.3f}")

            def line(a: Dict[int, int], b: Dict[int, int], n: int = 4) -> List[Dict[int, int]]:
                return [
                    {k: int(round(a[k] + (b[k] - a[k]) * i / float(n))) for k in a}
                    for i in range(1, n + 1)
                ]

            def rebuild_bowl_waypoints() -> None:
                nonlocal high, lift_high, low, pre, plunge, straight_lift, straight_lift_log, yaw, grasp_len
                high = hover(0.115)
                lift_high = hover(0.110)
                low = aligned(-0.0127)
                low[6] = open_tick
                pre = aligned(0.065)
                plunge = [aligned(0.065 + (-0.0127 - 0.065) * i / 4.0) for i in range(1, 4)] + [dict(low)]
                straight_lift = []
                straight_lift_log = []
                lift_heights = [-0.102 + (-0.045 + 0.102) * i / 6.0 for i in range(1, 7)]
                lift_heights += [-0.045 + (0.015 + 0.045) * i / 12.0 for i in range(1, 13)]
                yaw = math.atan2(bowl_wy - bowl_gy, bowl_wx - bowl_gx)
                grasp_len = math.sqrt((bowl_wx - bowl_gx) ** 2 + (bowl_wy - bowl_gy) ** 2 + (-0.0127 + 0.102) ** 2)
                for gz in lift_heights:
                    if gz <= -0.030:
                        elev = -131.9
                    else:
                        elev = -131.9 + (-90.0 + 131.9) * (gz + 0.030) / (0.015 + 0.030)
                    a = math.radians(elev)
                    wx = bowl_gx - grasp_len * math.cos(a) * math.cos(yaw)
                    wy = bowl_gy - grasp_len * math.cos(a) * math.sin(yaw)
                    wz = gz - grasp_len * math.sin(a)
                    pitch = rim_pitch_for_elevation(arm, wx, wy, wz, 1, elev_deg=elev)
                    t = compute_so101_ik(arm, wx, wy, wz, wrist_pitch_deg=pitch,
                                         wrist_roll_deg=GRASP_RIM_ROLL_DEG, elbow_branch=1)
                    t = {int(k): int(v) for k, v in t.items()}
                    t[6] = open_tick
                    validate_arm_ticks(arm, t)
                    if t[4] > 3400:
                        raise SafetyViolation(f"wrist pitch J4={t[4]} above 3400")
                    straight_lift.append(t)
                    straight_lift_log.append({
                        "grasp_xyz_m": [round(bowl_gx, 4), round(bowl_gy, 4), round(gz, 4)],
                        "wrist_xyz_m": [round(wx, 4), round(wy, 4), round(wz, 4)],
                        "elevation_deg": round(elev, 1),
                    })
                lift_high = dict(straight_lift[-1])
                for t in (high, pre, low, *plunge, *straight_lift):
                    if int(t[4]) > 3400:
                        raise SafetyViolation(f"wrist pitch J4={t[4]} above 3400")
                if math.hypot(bowl_gx, bowl_gy) > 0.2505:
                    raise SafetyViolation(f"bowl target r={math.hypot(bowl_gx, bowl_gy):.3f} exceeds 0.2505 m")

            high = hover(0.115)
            lift_high = hover(0.110)
            def aligned(z: float) -> Dict[int, int]:
                # Keep the gripper's world orientation constant at -131.9 deg.
                # J4 compensates for shoulder and elbow motion to preserve it.
                pitch = rim_pitch_for_elevation(arm, bowl_wx, bowl_wy, z, 1, elev_deg=-131.9)
                t = compute_so101_ik(arm, bowl_wx, bowl_wy, z, wrist_pitch_deg=pitch,
                                     wrist_roll_deg=GRASP_RIM_ROLL_DEG, elbow_branch=1)
                t = {int(k): int(v) for k, v in t.items()}
                t[5] = TAUGHT_LEFT_BOWL[5]
                t[6] = open_tick
                validate_arm_ticks(arm, t)
                return t

            # cup_v30c: compute the low bowl pose only after aligned() is defined.
            low = aligned(-0.0127)
            low[6] = open_tick

            pre = aligned(0.065)
            plunge = [aligned(0.065 + (-0.0127 - 0.065) * i / 4.0) for i in range(1, 4)] + [dict(low)]
            # Lift the grasped cup straight up. When the wrist must rotate at
            # higher positions, move the wrist so the grasp point itself stays fixed.
            straight_lift: List[Dict[int, int]] = []
            straight_lift_log: List[Dict[str, Any]] = []
            lift_heights = [-0.102 + (-0.045 + 0.102) * i / 6.0 for i in range(1, 7)]
            lift_heights += [-0.045 + (0.015 + 0.045) * i / 12.0 for i in range(1, 13)]
            yaw = math.atan2(bowl_wy - bowl_gy, bowl_wx - bowl_gx)
            grasp_len = math.sqrt((bowl_wx - bowl_gx) ** 2 + (bowl_wy - bowl_gy) ** 2 + (-0.0127 + 0.102) ** 2)
            for gz in lift_heights:
                if gz <= -0.030:
                    elev = -131.9
                else:
                    elev = -131.9 + (-90.0 + 131.9) * (gz + 0.030) / (0.015 + 0.030)
                a = math.radians(elev)
                wx = bowl_gx - grasp_len * math.cos(a) * math.cos(yaw)
                wy = bowl_gy - grasp_len * math.cos(a) * math.sin(yaw)
                wz = gz - grasp_len * math.sin(a)
                pitch = rim_pitch_for_elevation(arm, wx, wy, wz, 1, elev_deg=elev)
                t = compute_so101_ik(arm, wx, wy, wz, wrist_pitch_deg=pitch,
                                     wrist_roll_deg=GRASP_RIM_ROLL_DEG, elbow_branch=1)
                t = {int(k): int(v) for k, v in t.items()}
                t[6] = open_tick
                validate_arm_ticks(arm, t)
                straight_lift.append(t)
                straight_lift_log.append({
                    "grasp_xyz_m": [round(bowl_gx, 4), round(bowl_gy, 4), round(gz, 4)],
                    "wrist_xyz_m": [round(wx, 4), round(wy, 4), round(wz, 4)],
                    "elevation_deg": round(elev, 1),
                })
            lift_high = dict(straight_lift[-1])

            tray_high = self._vertical_ticks(arm, UNLOAD_TRAY_X_M, UNLOAD_TRAY_Y_M, UNLOAD_TRAY_HIGH_Z_M, open_tick)
            tray_down = self._vertical_ticks(arm, UNLOAD_TRAY_X_M, UNLOAD_TRAY_Y_M, UNLOAD_TRAY_WRIST_Z_M, open_tick)
            tray_up = self._vertical_ticks(arm, UNLOAD_TRAY_X_M, UNLOAD_TRAY_Y_M, UNLOAD_RETRACT_Z_M, open_tick)
            out["waypoints"] = {
                "taught_left_bowl": dict(TAUGHT_LEFT_BOWL),
                "high": high, "pre_plunge": pre, "lift_high": lift_high,
                "high_z_m": 0.115, "pre_plunge_z_m": 0.065, "lift_grasp_z_m": 0.015, "straight_lift": straight_lift_log,
                "tray_wrist_z_m": UNLOAD_TRAY_WRIST_Z_M, "tray_grasp_z_m": UNLOAD_TRAY_GRASP_Z_M,
                "plunge_elevation_deg": -131.9,
                "high_elevation_deg": round(so101_gripper_elevation_deg(high), 1),
                "lift_elevation_deg": round(so101_gripper_elevation_deg(lift_high), 1),
                "tray_xy_m": [UNLOAD_TRAY_X_M, UNLOAD_TRAY_Y_M],
            }

            def local_view(filename: str) -> Dict[str, Any]:
                snap = self.adapter.snap("wrist_left")
                saved_images[filename] = self._save_run_image(run_dir, filename, snap)
                b64 = snap.get("image_base64") or ""
                if not b64:
                    raise RuntimeError("wrist_left camera returned no image")
                return self._detect_pink_local(base64.b64decode(b64))

            held = False
            for attempt in range(1, 2):  # One grasp attempt per run.
                attempt_log: Dict[str, Any] = {"attempt": attempt}
                moved = True
                self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
                if fast_handover:
                    fin = self._fast_unload_path(arm, [high], speed=0.40, fast_timing=True)
                else:
                    fin = self._fast_unload_path(arm, [high], speed=0.25)
                out["steps"].append({"step": "high_above_bowl", "attempt": attempt, "final_ticks": fin})
                filename = "unload_wrist_above_bowl.jpg" if attempt == 1 else f"unload_wrist_above_bowl_{attempt}.jpg"
                bowl = local_view(filename)
                out["bowl_camera"] = bowl
                if not bowl["found"]:
                    out["error"] = "cup not confirmed inside the white bowl by local wrist_left detection"
                    return out

                # cup_v30f: bounded wrist_left centering over the white bowl.
                # Sweet spot from the successful cup_v29f wrist_left frame: (0.5396, 0.5333).
                # Empirical map from the fixed white-bowl rim between
                # v29f (0.0908, 0.0682) and v30d (0.1238, 0.0242):
                # bowl image moved (+0.079, +0.128) while the arm moved (+0.033, -0.044).
                # Width-normalized similarity (aspect 576/1024) gives
                # arm_delta = Minv @ (du, dv * aspect), so the correction follows the cup.
                _u_tgt, _v_tgt = 0.5396, 0.5333
                _aspect = 576.0 / 1024.0
                _inv = ((-0.04910284, 0.51221007), (-0.51221007, -0.04910284))
                center_steps = []
                out["centering"] = {"target_uv": [_u_tgt, _v_tgt], "steps": center_steps,
                                    "shift_m": [0.0, 0.0], "base_xy_m": [round(bowl_gx, 4), round(bowl_gy, 4)]}
                shift_x = 0.0
                shift_y = 0.0
                base_gx, base_gy = bowl_gx, bowl_gy
                base_wx, base_wy = bowl_wx, bowl_wy
                for _ci in range(2):
                    if bowl.get("cx") is None or bowl.get("cy") is None:
                        break
                    du = _u_tgt - float(bowl["cx"])
                    dv = _v_tgt - float(bowl["cy"])
                    if abs(du) <= 0.06 and abs(dv) <= 0.06:
                        center_steps.append({"step": _ci, "cx": bowl.get("cx"), "cy": bowl.get("cy"),
                                             "du": round(du, 4), "dv": round(dv, 4), "action": "within_tolerance"})
                        break
                    du_w = du
                    dv_w = dv * _aspect
                    dx = _inv[0][0] * du_w + _inv[0][1] * dv_w
                    dy = _inv[1][0] * du_w + _inv[1][1] * dv_w
                    step_len = math.hypot(dx, dy)
                    if step_len > 0.025 and step_len > 1e-9:
                        dx *= 0.025 / step_len
                        dy *= 0.025 / step_len
                    nx = shift_x + dx
                    ny = shift_y + dy
                    total = math.hypot(nx, ny)
                    if total > 0.045 and total > 1e-9:
                        # Keep the step direction but stop at the 4.5 cm total bound.
                        # Scale the proposed increment so the total lands on 4.5 cm if possible.
                        # If already at the bound, stop.
                        if math.hypot(shift_x, shift_y) >= 0.0445:
                            center_steps.append({"step": _ci, "action": "total_shift_bound", "shift_m": [round(shift_x, 4), round(shift_y, 4)]})
                            break
                        scale = 0.045 / total
                        nx *= scale
                        ny *= scale
                        dx = nx - shift_x
                        dy = ny - shift_y
                    if math.hypot(dx, dy) < 0.001:
                        break
                    prev = (bowl_gx, bowl_gy, bowl_wx, bowl_wy, shift_x, shift_y)
                    bowl_gx = base_gx + nx
                    bowl_gy = base_gy + ny
                    bowl_wx = base_wx + nx
                    bowl_wy = base_wy + ny
                    accepted = True
                    try:
                        rebuild_bowl_waypoints()
                    except Exception:
                        accepted = False
                    if not accepted:
                        # The ideal pixel correction can point farther forward than the
                        # tilted bowl plunge can reach. Keep the reachable candidate
                        # that most reduces the predicted wrist_left error.
                        _fwd = ((-0.18545453, -1.93454544), (1.93454544, -0.18545453))
                        def _pred_err(sx: float, sy: float) -> float:
                            ddx, ddy = sx - shift_x, sy - shift_y
                            pu = float(bowl["cx"]) + _fwd[0][0] * ddx + _fwd[0][1] * ddy
                            pv = float(bowl["cy"]) + (_fwd[1][0] * ddx + _fwd[1][1] * ddy) / _aspect
                            return math.hypot(_u_tgt - pu, _v_tgt - pv)
                        best = None
                        best_err = _pred_err(shift_x, shift_y)
                        for ix in range(-25, 26):
                            for iy in range(-25, 26):
                                cx_s = shift_x + ix * 0.001
                                cy_s = shift_y + iy * 0.001
                                step_d = math.hypot(cx_s - shift_x, cy_s - shift_y)
                                if step_d < 0.003 or step_d > 0.025:
                                    continue
                                if math.hypot(cx_s, cy_s) > 0.045:
                                    continue
                                err = _pred_err(cx_s, cy_s)
                                if err >= best_err - 0.005:
                                    continue
                                bowl_gx = base_gx + cx_s
                                bowl_gy = base_gy + cy_s
                                bowl_wx = base_wx + cx_s
                                bowl_wy = base_wy + cy_s
                                try:
                                    rebuild_bowl_waypoints()
                                except Exception:
                                    continue
                                best_err = err
                                best = (cx_s, cy_s)
                        if best is None:
                            bowl_gx, bowl_gy, bowl_wx, bowl_wy, shift_x, shift_y = prev
                            rebuild_bowl_waypoints()
                            center_steps.append({"step": _ci, "action": "ik_rejected",
                                                 "proposed_shift_m": [round(nx, 4), round(ny, 4)]})
                            break
                        nx, ny = best
                        dx, dy = nx - shift_x, ny - shift_y
                        bowl_gx = base_gx + nx
                        bowl_gy = base_gy + ny
                        bowl_wx = base_wx + nx
                        bowl_wy = base_wy + ny
                        rebuild_bowl_waypoints()
                        center_steps.append({"step": _ci, "action": "reachable_compromise",
                                             "shift_m": [round(nx, 4), round(ny, 4)],
                                             "predicted_error": round(best_err, 4)})
                    shift_x, shift_y = nx, ny
                    fin = self._fast_unload_path(arm, [high], speed=0.20)
                    out["steps"].append({"step": "wrist_left_center", "attempt": attempt, "center_index": _ci + 1,
                                         "shift_m": [round(shift_x, 4), round(shift_y, 4)],
                                         "bowl_xy_m": [round(bowl_gx, 4), round(bowl_gy, 4)],
                                         "final_ticks": fin})
                    bowl = local_view(f"unload_wrist_center_{_ci + 1}.jpg")
                    center_steps.append({
                        "step": _ci + 1,
                        "cx_before": None,
                        "observed_after": {"cx": bowl.get("cx"), "cy": bowl.get("cy"), "found": bowl.get("found")},
                        "command_du": round(du, 4),
                        "command_dv": round(dv, 4),
                        "step_m": [round(dx, 4), round(dy, 4)],
                        "shift_m": [round(shift_x, 4), round(shift_y, 4)],
                        "bowl_xy_m": [round(bowl_gx, 4), round(bowl_gy, 4)],
                    })
                    if not bowl.get("found"):
                        break
                out["centering"]["shift_m"] = [round(shift_x, 4), round(shift_y, 4)]
                out["centering"]["used_xy_m"] = [round(bowl_gx, 4), round(bowl_gy, 4)]
                out["centering"]["final_uv"] = [bowl.get("cx"), bowl.get("cy")]
                out["waypoints"]["centered_bowl_xy_m"] = [round(bowl_gx, 4), round(bowl_gy, 4)]
                out["waypoints"]["high"] = high
                out["waypoints"]["pre_plunge"] = pre
                out["waypoints"]["lift_high"] = lift_high
                out["waypoints"]["straight_lift"] = straight_lift_log

                # Finish rotating the wrist well above the cup before descending.
                fin = self._fast_unload_path(arm, [pre], speed=0.25)
                self._interruptible_pause(0.20)
                out["steps"].append({"step": "aligned_pre_plunge", "attempt": attempt, "final_ticks": fin})
                fin = self._fast_unload_path(arm, plunge, speed=0.20)
                out["steps"].append({"step": "vertical_plunge_bowl", "attempt": attempt, "final_ticks": fin})

                self.adapter.set_torque_limit(arm, 6, UNLOAD_GRIP_TORQUE)
                self._move_arm_interpolated(
                    arm, {6: close_tick}, speed=0.40, hold_after=True,
                    apply_hold_limit=False, soft_grip=True,
                )
                self.adapter.set_torque_limit(arm, 6, UNLOAD_GRIP_TORQUE)
                self.adapter.write_arm_positions(arm, {6: close_tick})
                self._interruptible_pause(0.35)
                grip_tick = int(self.adapter.read_arm_positions(arm)[6])
                attempt_log["gripper_tick"] = grip_tick

                low_closed = dict(low)
                low_closed[6] = close_tick
                lifted = dict(lift_high)
                lifted[6] = close_tick
                lift_path = [dict(t) for t in straight_lift]
                for t in lift_path:
                    t[6] = close_tick
                # Keep the grasp point fixed in x/y until the cup is clear of the bowl.
                fin = self._fast_unload_path(arm, lift_path, speed=0.22, soft_grip=True)
                out["steps"].append({"step": "vertical_lift_out_of_bowl", "attempt": attempt, "final_ticks": fin})

                post: Dict[str, Any] = {"camera": "wrist_left"}
                try:
                    post.update(local_view(f"unload_{attempt}_post_lift_wrist_left.jpg"))
                except InterruptedError:
                    raise
                except Exception as exc:
                    post["error"] = str(exc)[:200]
                lift_grip = int(fin.get(6, grip_tick))
                post["gripper_tick"] = lift_grip
                pink_roi = (
                    bool(post.get("found"))
                    and post.get("cx") is not None and post.get("cy") is not None
                    and 0.20 <= float(post["cx"]) <= 0.80
                    and 0.35 <= float(post["cy"]) <= 0.95
                )
                jaw_ratio = float(post.get("jaw_pink_ratio") or 0.0)
                held = jaw_ratio >= 0.045
                post["j6_after_close"] = grip_tick
                post["j6_after_lift"] = lift_grip
                print(f"[cup_v28h_fast] j6_after_close={grip_tick} j6_after_lift={lift_grip} pink_ratio={post.get('pink_ratio')} held={held}", flush=True)
                post["held"] = held
                attempt_log["post_lift"] = post
                attempt_log["held"] = held
                out["attempts"].append(attempt_log)
                if held:
                    break
                # No confirmed grasp: park immediately without transiting to the tray.
                out["error"] = f"no confirmed grasp (J6={lift_grip}); parking without transiting to tray"
                return out

            if not held:
                out["error"] = "cup was not lifted out of the white bowl"
                return out

            carry = dict(tray_high)
            carry[6] = close_tick
            fin = self._fast_unload_path(arm, [carry], speed=0.40, soft_grip=True, fast_timing=True)
            out["steps"].append({"step": "transit_over_tray", "final_ticks": fin})
            seat = dict(tray_down)
            seat[6] = close_tick
            near_tray = self._vertical_ticks(arm, UNLOAD_TRAY_X_M, UNLOAD_TRAY_Y_M,
                                             UNLOAD_TRAY_WRIST_Z_M + 0.010, close_tick)
            self._fast_unload_path(arm, line(carry, near_tray, 8), speed=0.50, soft_grip=True, fast_timing=True)
            fin = self._fast_unload_path(arm, line(near_tray, seat, 2), speed=0.25, soft_grip=True, fast_timing=True)
            self._interruptible_pause(0.20)
            out["steps"].append({"step": "vertical_set_down_tray", "final_ticks": fin})
            self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
            self._move_arm_interpolated(arm, {6: open_tick}, speed=0.50, hold_after=True, apply_hold_limit=False)
            self._interruptible_pause(0.15)
            fin = self._fast_unload_path(arm, line(tray_down, tray_up, 4), speed=0.25)
            out["steps"].append({"step": "vertical_retract", "final_ticks": fin})
            out["ok"] = True
            out["released"] = True
            return out
        except InterruptedError:
            raise
        except Exception as exc:
            out["error"] = str(exc)[:300]
            return out
        finally:
            try:
                self.adapter.zero_wheels()
            except Exception:
                pass
            if moved:
                try:
                    park = self._tool_park({"speed": 0.5, "arm": arm})
                    out["park"] = {
                        "parked": bool(park.get("parked")),
                        "torque_disabled": bool(park.get("torque_disabled")),
                    }
                except Exception as exc:
                    out["park"] = {"parked": False, "error": str(exc)[:200]}
                    try:
                        self._all_torque_off()
                    except Exception:
                        pass
            else:
                try:
                    self._all_torque_off()
                except Exception:
                    pass
            try:
                self.adapter.zero_wheels()
            except Exception:
                pass
            if moved:
                try:
                    self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
                except Exception:
                    pass
            try:
                self._all_torque_off()
            except Exception as exc:
                out["cleanup_error"] = str(exc)[:200]
            self._unload_grip_override = None
            if out.get("run_dir"):
                try:
                    out["elapsed_sec"] = round(time.monotonic() - started, 3)
                    with open(os.path.join(out["run_dir"], "unload_result.json"), "w") as fh:
                        json.dump(out, fh, indent=2, default=str)
                except Exception:
                    pass


    def _right_cup_rim_pinch(
        self, target: str, place_target: str, max_retries: int = 2, z_table_m: float = DEFAULT_Z_TABLE_M
    ) -> Dict[str, Any]:
        """Right-arm static-jaw rim pinch using only local colour detection."""
        arm = "right"
        profile = OBJECT_PROFILES["cup"]
        opened = int(profile["pre_grasp_opening_tick"])
        clamp = int(profile["clamp_tick"])
        started = time.monotonic()
        ts = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        run_dir = os.path.join(self.grasp_runs_dir, f"{ts}_right_rim")
        os.makedirs(run_dir, exist_ok=True)
        out: Dict[str, Any] = {
            "ok": False, "action": "right_cup_rim_pinch", "cup_grasp_version": CUP_GRASP_VERSION,
            "arm": arm, "place_target": place_target, "object_profile": dict(profile),
            "run_dir": run_dir, "steps": [], "attempts": [], "saved_images": {},
            "grasp_detected": False,
        }
        moved = False

        def view(cam: str, name: str) -> Dict[str, Any]:
            snap = self._snap_with_retry(cam)
            out["saved_images"][name] = self._save_run_image(run_dir, name, snap)
            b64 = snap.get("image_base64") or ""
            if not b64:
                raise RuntimeError(f"{cam} camera returned no image")
            return self._detect_pink_local(
                base64.b64decode(b64), largest_component=True,
                min_ratio=0.003 if cam == "head" else 0.015,
            )

        def ik(x: float, y: float, z: float, elev: float, grip: int) -> Dict[int, int]:
            pitch = rim_pitch_for_elevation(arm, x, y, z, 1, elev_deg=elev)
            t = compute_so101_ik(arm, x, y, z, wrist_pitch_deg=pitch,
                                 wrist_roll_deg=RIGHT_V25B_ROLL_DEG, elbow_branch=1)
            t = {int(k): int(v) for k, v in t.items()}
            t[6] = int(grip)
            validate_arm_ticks(arm, t)
            return t

        rim_z = float(z_table_m) + float(profile["height_m"])
        grasp_z = rim_z - float(profile["plunge_depth_m"])  # cup_v29d: -0.165 m at default table
        hover_z = float(z_table_m) + 0.162                  # -0.055 m tip clearance
        lift_z = hover_z

        # cup_v30c: the high-clearance transfer from the wrist observation pose to the
        # rim used a fixed -105 deg lean. Coming from the +2 cm forward observation pose
        # that lean drove J4 to 3665 (live cup_v30b run at cup (0.145, -0.134) m), and at
        # centre-tray cups it exceeded the reach. Choose, per cup position, the steepest
        # clearance elevation and the observation offset whose observation pose, lateral
        # transfer, vertical descent and pitch to the grasp elevation are all valid.
        obs_elev_c = -90.0
        obs_z_c = 0.090

        def _obs_candidates(cx: float, cy: float) -> List[Tuple[float, Optional[Dict[int, int]]]]:
            res: List[Tuple[float, Optional[Dict[int, int]]]] = []
            for dx in (0.020, 0.0, -0.010, -0.020, -0.030):
                try:
                    res.append((dx, ik(cx + dx, cy, obs_z_c, obs_elev_c, opened)))
                except SafetyViolation:
                    continue
            return res

        def _tip_ok(tx: float, ty: float, tz: float, e: float) -> Dict[int, int]:
            t = ik(*wrist_target_for_tip(tx, ty, tz, elev_deg=e, length_m=RIM_TIP_LENGTH_M), e, opened)
            if t[4] > JOINT_LIMITS[4][1]:
                raise SafetyViolation(f"wrist pitch J4={t[4]} above {JOINT_LIMITS[4][1]}")
            viol = self._rim_body_violation(arm, t)
            if viol:
                raise SafetyViolation(str(viol))
            return t

        def _approach_ok(cx: float, cy: float, rx: float, ry: float, obs: Optional[Dict[int, int]],
                         clear_elev: float, e_steep: float, high_z: float) -> None:
            clear_z = -0.030
            if obs is not None:
                g_obs = self._body_model()
                if g_obs is not None:
                    geo = g_obs.fk(arm, obs)
                    sx, sy, _sz = g_obs.robot_to_arm(arm, geo.grasp)
                else:
                    sx, sy = cx, cy
            else:
                _tip_ok(rx, ry, clear_z, clear_elev)
                sx, sy = rx, ry
            n = max(1, int(math.ceil(math.hypot(rx - sx, ry - sy) / 0.010)))
            for i in range(1, n + 1):
                f = i / float(n)
                _tip_ok(sx + (rx - sx) * f, sy + (ry - sy) * f, clear_z, clear_elev)
            n = max(1, int(math.ceil(abs(high_z - clear_z) / 0.010)))
            for i in range(1, n + 1):
                z = clear_z + (high_z - clear_z) * i / float(n)
                _tip_ok(rx, ry, z, clear_elev)
            n = max(1, int(math.ceil(abs(e_steep - clear_elev) / 3.0)))
            for i in range(1, n + 1):
                e = clear_elev + (e_steep - clear_elev) * i / float(n)
                _tip_ok(rx, ry, high_z, e)

        def _choose_clearance(cx: float, cy: float, rx: float, ry: float, e_steep: float,
                              high_z: float) -> Tuple[float, Optional[float]]:
            last_err: Optional[Exception] = None
            obs_list = _obs_candidates(cx, cy)
            for clear_elev in (-105.0, -102.0, -100.0, -98.0, -95.0, -92.0, -90.0):
                for dx, obs in obs_list:
                    try:
                        _approach_ok(cx, cy, rx, ry, obs, clear_elev, e_steep, high_z)
                        return clear_elev, dx
                    except SafetyViolation as exc:
                        last_err = exc
                if not obs_list:
                    try:
                        _approach_ok(cx, cy, rx, ry, None, clear_elev, e_steep, high_z)
                        return clear_elev, None
                    except SafetyViolation as exc:
                        last_err = exc
            raise SafetyViolation(f"no safe high-clearance approach: {last_err}")

        def plan(cx: float, cy: float) -> Dict[str, Any]:
            radius = math.hypot(cx, cy)
            if cx <= 0.02 or radius < 0.08 or radius > 0.30 or abs(cy) > 0.22:
                raise SafetyViolation(
                    f"Cup at ({cx:.3f}, {cy:.3f}) m is outside the safe right-arm workspace."
                )
            # J5=928: jaws open laterally. +Y is the outer side (moving jaw outside,
            # static jaw inside the cup). Keep X centered on the cup.
            rx, ry = cx, cy + 0.032
            if math.hypot(rx, ry) > 0.2505 or abs(ry) > 0.22:
                raise SafetyViolation(
                    f"Rim target ({rx:.3f}, {ry:.3f}) m is outside the safe right-arm workspace."
                )
            previous = rim_forward_elevation_deg(radius, arm="right")
            if previous < -90.0:
                preferred = min(-90.0, previous + 12.0)
            else:
                preferred = previous - 12.0
            # cup_v29d: David's side photo of cup_v29c (commanded -103 deg) shows the jaws
            # ~43 deg forward of vertical. -90 deg is straight down in the model and lies
            # further FORWARD, so rotate the wrist backward (more negative elevation).
            # -126 deg is the steepest backward lean reachable from the rim hover down to
            # grasp_z=-0.165 with J4 <= 3350; the fully compensating ~-146 deg puts the
            # wrist beyond full arm extension (r > 0.25 m).
            # cup_v30c: a cup dead centre on the tray (e.g. (0.170, -0.154) m) pushes the
            # backward-leaning wrist past WORKSPACE_R_MAX / J4 at -126..-108 deg. Try a
            # descending list of steep elevations and keep the steepest one whose hover,
            # plunge, clamp and lift column all stay inside r <= WORKSPACE_R_MAX and
            # JOINT_LIMITS. The tip target z is identical for every elevation
            # (wrist_target_for_tip), so a less steep plunge reaches the same rim depth.
            candidates = [-126.0, -124.0, -122.0, -120.0, -118.0, -116.0, -114.0, -112.0,
                          -110.0, -108.0, -106.0, -104.0, -102.0, -100.0, -98.0, -96.0,
                          -94.0, -92.0, -90.0]
            last = None
            for elev in candidates:
                try:
                    # cup_v29d: rim hover tip z=-0.075 m (~3.7 cm above the modelled rim),
                    # low enough that the backward -126 deg lean keeps J4 <= 3350.
                    high_z = float(z_table_m) + 0.142
                    def column(z0: float, z1: float, grip: int) -> List[Dict[int, int]]:
                        n = max(1, int(math.ceil(abs(z1 - z0) / 0.010)))
                        result = []
                        for i in range(n + 1):
                            z = z0 + (z1 - z0) * i / float(n)
                            wx, wy, wz = wrist_target_for_tip(rx, ry, z, elev_deg=elev, length_m=RIM_TIP_LENGTH_M)
                            t = ik(wx, wy, wz, elev, grip)
                            if t[4] > 3350:
                                raise SafetyViolation("wrist pitch too close to its limit")
                            result.append(t)
                        return result
                    down = column(high_z, grasp_z, opened)
                    up = column(grasp_z, high_z, clamp)
                    for t in down + up[1:]:
                        viol = self._rim_body_violation(arm, t)
                        if viol:
                            raise SafetyViolation(str(viol))
                    clear_choice = _choose_clearance(cx, cy, rx, ry, float(elev), high_z)
                    return {
                        "rim_xy_m": [round(rx, 4), round(ry, 4)],
                        "rim_offset_xy_m": [round(rx - cx, 4), round(ry - cy, 4)],
                        "rim_clamped": False,
                        "previous_elevation_deg": round(previous, 2),
                        "elevation_deg": round(elev, 2),
                        "hover_z_m": round(high_z, 4),
                        "down": down, "up": up,
                        "clear_elev_deg": clear_choice[0],
                        "obs_dx_m": clear_choice[1],
                    }
                except SafetyViolation as exc:
                    last = exc
            raise SafetyViolation(
                f"Cup at ({cx:.3f}, {cy:.3f}) m has no safe right-arm rim trajectory: {last}"
            )

        try:
            volts = {}
            for side in ("left", "right"):
                v = float(self.adapter.read_voltage(side))
                volts[side] = round(v, 2)
                if v < UNLOAD_MIN_VOLTAGE_V:
                    raise SafetyViolation(
                        f"Refused rim grasp: {side} board voltage is {v:.2f} V. "
                        "Please hold the Anker SOLIX power button for 3 seconds."
                    )
            out["voltage_v"] = volts
            parked = self._other_arm_parked(arm)
            if not parked["parked"]:
                raise SafetyViolation("Refused rim grasp: the left arm is not parked with torque off.")
            self.adapter.zero_wheels()
            self._unload_grip_override = int(profile["clamp_torque"])

            cal_head = {}
            d415 = self._d415_active()
            initial_head = ((7, self.calibration.head_pan), (8, self.calibration.head_tilt))
            if d415:
                import et_d415_grasp
                dcal = et_d415_grasp.load_cal()
                if dcal is None:
                    raise SafetyViolation("D415-Hand-Auge-Kalibrierung fehlt.")
                initial_head = ((7, int(dcal["head_pan"])), (8, int(dcal["head_tilt"])))
            moved = True
            for sid, val in initial_head:
                lo, hi = HEAD_LIMITS[sid]
                cal_head[sid] = max(lo, min(hi, int(val)))
            if d415:
                et_d415_grasp.set_head(sys.modules[__name__], self, cal_head)
            else:
                self._move_head_interpolated(cal_head, speed=0.35, hold_after=True)
            for _ in range(4):
                self._interruptible_pause(0.25)
                hp = self.adapter.read_head_positions()
                if all(abs(int(hp.get(sid, -9999)) - val) <= HEAD_LOCK_TOL_TICKS for sid, val in cal_head.items()):
                    break
                self.adapter.write_head_positions(dict(cal_head))
            hp = self.adapter.read_head_positions()
            if any(abs(int(hp.get(sid, -9999)) - val) > 40 for sid, val in cal_head.items()):
                raise SafetyViolation(f"Head did not reach its calibrated pose: {hp}")

            held = False
            chosen = None
            max_attempts = max(1, min(3, int(max_retries)))
            for attempt in range(1, max_attempts + 1):
                prefix = "" if attempt == 1 else f"attempt_{attempt}_"
                log: Dict[str, Any] = {"attempt": attempt}
                out["attempts"].append(log)
                if d415:
                    dframe = et_d415_grasp.capture(self.adapter)
                    head = et_d415_grasp.locate_pink(dframe, et_d415_grasp.load_cal())
                    out["saved_images"][prefix + "head.jpg"] = self._save_run_image(
                        run_dir, prefix + "head.jpg",
                        {"image_base64": base64.b64encode(dframe["jpeg"]).decode("ascii")},
                    )
                else:
                    head = view("head", prefix + "head.jpg")
                log["head"] = head
                out["head"] = head
                if not head["found"]:
                    out["error"] = "pink cup not found by local head-camera detection"
                    break

                if d415:
                    cx, cy = float(head["right_arm_xy_m"][0]), float(head["right_arm_xy_m"][1])
                    parallax = {"used": False, "source": "d415_depth",
                                "robot_xyz_m": head["robot_xyz_m"], "head_live": head["head_live"]}
                else:
                    # Use the existing tall-object parallax correction and right-arm bias.
                    cx, cy, parallax = self._tall_object_table_xy(head, float(head["cx"]), float(head["cy"]))
                    cy = float(cy) + float(RIM_HEAD_LATERAL_BIAS_M)
                    cx = float(cx)
                log["cup_xy_m"] = [round(cx, 4), round(cy, 4)]
                log["parallax"] = parallax
                out["cup_xy_m"] = log["cup_xy_m"]
                p = plan(cx, cy)
                log["initial_rim_xy_m"] = p["rim_xy_m"]

                self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
                via = self._rim_approach_via(arm, cx, cy)
                via = dict(via)
                via[6] = opened
                self._fast_unload_path(arm, [via], speed=0.35)

                # The right wrist-camera calibration was recorded with the wrist over
                # the cup point. Align there, then transfer to the rim pre-grasp pose.
                # cup_v29e: the v29d observation pose (wrist z=0.000, elevation ~-113..-122)
                # put the jaw tips at z~-0.134..-0.144, below the rim top (-0.112), and the
                # joint-space move from the high via waypoint down into it swept the tips
                # through the cup (David: first approach shifted the cup). Observe from a
                # raised wrist (z=0.090) at -105 deg: jaw grasp point z~-0.026, tips z~-0.062,
                # i.e. >= 5 cm above the rim top. The wrist stays over the cup point.
                # cup_v30b: at -105 deg the jaw tips sit ~3 cm behind the wrist (-X),
                # and the wrist camera (mounted behind/above the jaws) looked back onto
                # the white bowl. The cup was only a sliver at the top edge
                # (run 3 pink_ratio 0.0017). Straighten observation to -90 deg so the
                # tips sit under the wrist, over the cup, and shift the wrist +2.0 cm
                # forward (+X) so the camera footprint moves off the bowl onto the cup.
                # Wrist stays at z=0.090: tip z~-0.067, ~4.5 cm above the rim top (-0.112).
                # +X offset is dropped if that pose is unreachable, then the unshifted
                # -90 deg pose is tried before the high-clearance fallback.
                obs_elev = -90.0
                obs_z = 0.090
                obs_dx = 0.020

                def observation(x: float, y: float, dx: Optional[float] = None) -> Dict[int, int]:
                    if dx is not None:
                        return ik(x + dx, y, obs_z, obs_elev, opened)
                    try:
                        return ik(x + obs_dx, y, obs_z, obs_elev, opened)
                    except SafetyViolation:
                        return ik(x, y, obs_z, obs_elev, opened)

                try:
                    obs = observation(cx, cy, p.get("obs_dx_m", obs_dx))
                except SafetyViolation:
                    obs = None
                if obs is not None:
                    self._fast_unload_path(arm, [obs], speed=0.30)
                    out["steps"].append({"step": "wrist_observation", "attempt": attempt})
                else:
                    # cup_v29e: fallback also stays high above the rim (grasp z=-0.030, -105 deg).
                    frx, fry = p["rim_xy_m"]
                    self._fast_unload_path(
                        arm,
                        [ik(*wrist_target_for_tip(frx, fry, -0.030, elev_deg=float(p.get("clear_elev_deg", -105.0)), length_m=RIM_TIP_LENGTH_M), float(p.get("clear_elev_deg", -105.0)), opened)],
                        speed=0.30,
                    )
                    out["steps"].append({"step": "rim_high_clearance", "attempt": attempt, "tip_z_m": -0.030})

                servo = []
                log["wrist_servo"] = servo
                seen = False
                for step in range(1, 3):
                    w = view("wrist_right", f"{prefix}wrist_right_step_{step}.jpg")
                    # cup_v30b: a partial cup at the top edge can be below the strict
                    # 0.015 visibility cut (run 1/2 ~0.011, run 3 0.0017) and still be
                    # the cup. Accept it for centering only. The rim-hover check below
                    # still uses view(), which keeps min_ratio 0.015.
                    if not w.get("found") and w.get("cx") is not None:
                        ratio = float(w.get("pink_ratio") or 0.0)
                        bbox = w.get("bbox") or [0.0, 1.0, 0.0, 1.0]
                        near_edge = float(w.get("cy") or 1.0) <= 0.16 or float(bbox[1]) <= 0.02
                        if ratio >= 0.003 or (ratio >= 0.0015 and near_edge):
                            w = dict(w)
                            w["found"] = True
                            w["edge_sliver"] = True
                    entry: Dict[str, Any] = {"step": step, "vision": w, "moved": False}
                    servo.append(entry)
                    if not w["found"]:
                        break
                    seen = True
                    if obs is None:
                        break
                    dx, dy = rim_topdown_wrist_delta(
                        float(w["cx"]), float(w["cy"]),
                        RIGHT_V25B_WRIST_TARGET_CX, RIGHT_V25B_WRIST_TARGET_CY,
                        profile="right_v25b",
                    )
                    dx = max(-0.025, min(0.025, dx))
                    dy = max(-0.025, min(0.025, dy))
                    entry["delta_xy_m"] = [round(dx, 4), round(dy, 4)]
                    if math.hypot(dx, dy) < 0.003:
                        break
                    nx, ny = cx + dx, cy + dy
                    try:
                        next_plan = plan(nx, ny)
                        next_obs = observation(nx, ny, next_plan.get("obs_dx_m", obs_dx))
                    except SafetyViolation as exc:
                        entry["refused"] = str(exc)[:200]
                        break
                    self._fast_unload_path(arm, [next_obs], speed=0.25)
                    cx, cy, p = nx, ny, next_plan
                    entry["moved"] = True

                if not seen:
                    out["error"] = "pink cup not seen by right wrist camera; not descending"
                    break

                transfer_z = float(p["hover_z_m"])
                # cup_v29e: every lateral move happens high (grasp point z=-0.030, -105 deg,
                # tips z~-0.066, ~4.6 cm above the rim top). Only once directly above the rim
                # target does the arm descend vertically to the -0.075 rim hover, pitch in
                # place to the steep grasp elevation, and then plunge straight down.
                clear_elev = float(p.get("clear_elev_deg", -105.0))
                clear_z = -0.030
                e_steep = float(p["elevation_deg"])
                rx, ry = p["rim_xy_m"]

                def tip_ticks(tx: float, ty: float, tz: float, e: float) -> Dict[int, int]:
                    t = ik(*wrist_target_for_tip(tx, ty, tz, elev_deg=e, length_m=RIM_TIP_LENGTH_M), e, opened)
                    # cup_v30c: clearance waypoints were pre-validated against JOINT_LIMITS
                    # (J4 <= 3400) by the planner; the old 3350 margin rejected valid poses.
                    if t[4] > JOINT_LIMITS[4][1]:
                        raise SafetyViolation("wrist pitch too close to its limit")
                    viol = self._rim_body_violation(arm, t)
                    if viol:
                        raise SafetyViolation(str(viol))
                    return t

                if obs is not None:
                    g_obs = self._body_model()
                    if g_obs is not None:
                        geo = g_obs.fk(arm, obs)
                        sx, sy, _sz = g_obs.robot_to_arm(arm, geo.grasp)
                    else:
                        yaw = math.atan2(cy, cx)
                        sx = cx + RIM_TIP_LENGTH_M * math.cos(math.radians(obs_elev)) * math.cos(yaw)
                        sy = cy + RIM_TIP_LENGTH_M * math.cos(math.radians(obs_elev)) * math.sin(yaw)
                else:
                    sx, sy = cx, cy
                transfer = []
                n = max(1, int(math.ceil(math.hypot(rx - sx, ry - sy) / 0.010)))
                for i in range(1, n + 1):
                    f = i / float(n)
                    transfer.append(tip_ticks(sx + (rx - sx) * f, sy + (ry - sy) * f, clear_z, clear_elev))
                self._fast_unload_path(arm, transfer, speed=0.25)
                out["steps"].append({
                    "step": "high_clearance_transfer", "attempt": attempt,
                    "tip_z_m": clear_z, "elevation_deg": clear_elev,
                })

                descend = []
                n = max(1, int(math.ceil(abs(transfer_z - clear_z) / 0.010)))
                for i in range(1, n + 1):
                    z = clear_z + (transfer_z - clear_z) * i / float(n)
                    descend.append(tip_ticks(rx, ry, z, clear_elev))
                self._fast_unload_path(arm, descend, speed=0.20)
                out["steps"].append({
                    "step": "vertical_descend_over_rim", "attempt": attempt,
                    "tip_z_m": round(transfer_z, 4), "elevation_deg": clear_elev,
                })

                pitch = []
                n = max(1, int(math.ceil(abs(e_steep - clear_elev) / 3.0)))
                for i in range(1, n + 1):
                    e = clear_elev + (e_steep - clear_elev) * i / float(n)
                    pitch.append(tip_ticks(rx, ry, transfer_z, e))
                pitch[-1] = dict(p["down"][0])
                self._fast_unload_path(arm, pitch, speed=0.20)
                out["steps"].append({
                    "step": "pitch_to_steep_over_rim", "attempt": attempt,
                    "tip_z_m": round(transfer_z, 4), "elevation_deg": round(e_steep, 2),
                })
                aligned = view("wrist_right", "right_rim_aligned_wrist.jpg")
                log["aligned_wrist"] = aligned
                log["aligned_cup_xy_m"] = [round(cx, 4), round(cy, 4)]
                log["rim_xy_m"] = p["rim_xy_m"]
                log["rim_offset_xy_m"] = p["rim_offset_xy_m"]
                log["rim_clamped"] = p["rim_clamped"]
                log["previous_elevation_deg"] = p["previous_elevation_deg"]
                log["elevation_deg"] = p["elevation_deg"]
                log["grasp_z_m"] = round(grasp_z, 4)
                log["hover_z_m"] = round(transfer_z, 4)
                out["rim_xy_m"] = p["rim_xy_m"]
                out["steps"].append({"step": "rim_hover_aligned", "attempt": attempt})
                if not aligned["found"]:
                    out["error"] = "pink cup not seen from the rim hover pose; not descending"
                    break

                self._fast_unload_path(arm, p["down"][1:], speed=0.18)
                out["steps"].append({"step": "vertical_plunge", "attempt": attempt})

                self.adapter.set_torque_limit(arm, 6, int(profile["clamp_torque"]))
                self._move_arm_interpolated(
                    arm, {6: clamp}, speed=0.40, hold_after=True,
                    apply_hold_limit=False, soft_grip=True,
                )
                self.adapter.set_torque_limit(arm, 6, int(profile["clamp_torque"]))
                self.adapter.write_arm_positions(arm, {6: clamp})
                self._interruptible_pause(0.35)
                log["j6_after_close"] = int(self.adapter.read_arm_positions(arm)[6])

                fin = self._fast_unload_path(arm, p["up"][1:], speed=0.20, soft_grip=True)
                out["steps"].append({"step": "vertical_lift", "attempt": attempt})
                # cup_v30: v29f lifted only to the rim hover (grasp z=-0.075) and then
                # pulled diagonally toward the bowl. Continue straight up at the same
                # rim XY, easing the steep grasp elevation toward -90 deg, to grasp
                # z=0.000 before any lateral move.
                extra_lift = []
                extra_top = None
                for top_z in (0.000, -0.010, -0.020, -0.030):
                    trial = []
                    try:
                        n_extra = 8
                        for i in range(1, n_extra + 1):
                            f = i / float(n_extra)
                            z = float(transfer_z) + (top_z - float(transfer_z)) * f
                            e = e_steep + (-90.0 - e_steep) * f
                            t = ik(*wrist_target_for_tip(rx, ry, z, elev_deg=e, length_m=RIM_TIP_LENGTH_M), e, clamp)
                            # cup_v30c: straight-up clearance is limited by JOINT_LIMITS (J4 <= 3400).
                            if t[4] > JOINT_LIMITS[4][1]:
                                raise SafetyViolation("wrist pitch too close to its limit")
                            viol = self._rim_body_violation(arm, t)
                            if viol:
                                raise SafetyViolation(str(viol))
                            trial.append(t)
                        extra_lift = trial
                        extra_top = top_z
                        break
                    except SafetyViolation:
                        continue
                if extra_lift:
                    fin = self._fast_unload_path(arm, extra_lift, speed=0.18, soft_grip=True)
                    out["steps"].append({
                        "step": "straight_up_clearance",
                        "attempt": attempt,
                        "grasp_z_m": extra_top,
                        "rim_xy_m": [round(rx, 4), round(ry, 4)],
                        "final_ticks": fin,
                    })
                else:
                    out["steps"].append({
                        "step": "straight_up_clearance_skipped",
                        "attempt": attempt,
                        "reason": "no higher straight-up pose reachable at the rim XY",
                    })
                post = view("wrist_right", prefix + "post_lift_wrist_right.jpg")
                j6 = int(fin.get(6, 0))
                post["j6_after_lift"] = j6
                try:
                    post["current_ma"] = round(self.adapter.read_current_units(arm, 6) * CURRENT_MA_PER_UNIT, 1)
                except Exception:
                    post["current_ma"] = None
                # Compare with the head camera to see whether the cup left the tray.
                try:
                    head_after = view("head", prefix + "post_lift_head.jpg")
                    post["head_after"] = head_after
                except InterruptedError:
                    raise
                except Exception as exc:
                    head_after = None
                    post["head_error"] = str(exc)[:160]
                still_on_tray = False
                if head_after and head_after.get("found"):
                    still_on_tray = math.hypot(
                        float(head_after["cx"]) - float(head["cx"]),
                        float(head_after["cy"]) - float(head["cy"]),
                    ) < 0.06
                jaw_ratio = float(post.get("jaw_pink_ratio") or 0.0)
                # A thin cup wall gives nearly the same J6 as an empty close;
                # therefore pink directly between the jaws is mandatory.
                # cup_v30d: the head camera can see a lifted cup overlapping its
                # original tray position. A clear wrist view plus a closed gripper
                # confirms the grasp independently. Keep the existing closed-gripper
                # bounds so an open gripper cannot be mistaken for a held cup.
                confirmed_wrist_hold = (
                    j6 >= clamp + 120
                    and 1960 <= j6 <= 2350
                    and jaw_ratio >= 0.08
                )
                held = confirmed_wrist_hold or (
                    jaw_ratio >= 0.025
                    and 1960 <= j6 <= 2350
                    and not still_on_tray
                )
                post["still_on_tray"] = still_on_tray
                post["hold_confirmation"] = (
                    "j6_and_wrist_jaw" if confirmed_wrist_hold else "wrist_and_head_guard"
                )
                print(
                    f"[{CUP_GRASP_VERSION}] right arm post-lift: J6={j6}, "
                    f"pink ratio between jaws={jaw_ratio:.4f}, "
                    f"still_on_tray={still_on_tray}, held={held}, "
                    f"confirmation={post['hold_confirmation']}",
                    flush=True,
                )
                post["held"] = held
                log["post_lift"] = post
                log["held"] = held
                if held:
                    chosen = p
                    break

                failure = (
                    f"right arm did not confirm a held cup: J6={j6}, "
                    f"pink ratio between jaws={jaw_ratio:.4f}, still_on_tray={still_on_tray}"
                )
                log["error"] = failure
                if attempt < max_attempts:
                    if self.abort_event.is_set():
                        raise InterruptedError("Retry aborted by et_stop")
                    self._unload_grip_override = None
                    self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
                    self._move_arm_interpolated(
                        arm, {6: opened}, speed=0.45, hold_after=True, apply_hold_limit=False,
                    )
                    self.adapter.write_arm_positions(arm, {6: opened})
                    retry_high = dict(self._rim_approach_via(arm, cx, cy))
                    retry_high[6] = opened
                    viol = self._rim_body_violation(arm, retry_high)
                    if viol:
                        raise SafetyViolation(f"Refused retry retraction: {viol}")
                    self._fast_unload_path(arm, [retry_high], speed=0.25)
                    self._interruptible_pause(0.25)
                    self._unload_grip_override = int(profile["clamp_torque"])
                    log["retry"] = True
                    out["steps"].append({"step": "retry_high_clearance", "attempt": attempt})
                    out.pop("error", None)
                    continue
                # Not held after the final attempt: park in finally.
                out["error"] = failure
                break

            if not held or chosen is None:
                out.setdefault("error", "right arm did not confirm a held cup")
                return out
            out["grasp_detected"] = True

            # The new grasp is higher on the cup than the previous right-arm grasp;
            # raise the placement by that difference so the cup is not pushed down.
            previous_grasp_z = float(z_table_m) + RIGHT_V25B_HEIGHT_ABOVE_TABLE_M - RIM_TIP_LENGTH_M * math.sin(math.radians(130.0))
            compensation = max(0.0, min(0.030, grasp_z - previous_grasp_z))
            above_z, seat_z, retreat_z = cupholder_place_z(arm)
            above_z += compensation
            seat_z += compensation
            retreat_z = max(retreat_z, above_z)

            def place(z: float, grip: int) -> Dict[int, int]:
                t = self._cupholder_place_ticks(arm, z)
                t[6] = grip
                validate_arm_ticks(arm, t)
                return t

            transit = dict(RIGHT_V29F_TRANSIT_TICKS)
            transit[6] = clamp
            above = place(above_z, clamp)
            seat = place(seat_z, clamp)
            retreat = place(retreat_z, 2700)
            self._fast_unload_path(arm, [transit, above], speed=0.25, soft_grip=True)
            out["steps"].append({"step": "transit_to_white_bowl", "place_xy_m": list(cupholder_place_xy(arm))})

            def line(a: Dict[int, int], b: Dict[int, int], n: int) -> List[Dict[int, int]]:
                return [{k: int(round(a[k] + (b[k] - a[k]) * i / float(n))) for k in a} for i in range(1, n + 1)]

            self._fast_unload_path(arm, line(above, seat, 6), speed=0.15, soft_grip=True)
            out["steps"].append({"step": "set_down_white_bowl", "wrist_z_m": round(seat_z, 4)})
            self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
            self._move_arm_interpolated(arm, {6: 2700}, speed=0.45, hold_after=True, apply_hold_limit=False)
            self._interruptible_pause(0.25)
            out["released"] = True
            seat_open = dict(seat)
            seat_open[6] = 2700
            self._fast_unload_path(arm, line(seat_open, retreat, 4), speed=0.22)
            out["steps"].append({"step": "vertical_retract", "attempt": len(out["attempts"])})
            out["ok"] = True
            out["stage"] = "placed"
            return out
        except InterruptedError:
            out["error"] = "interrupted"
            raise
        except Exception as exc:
            out["error"] = str(exc)[:300]
            return out
        finally:
            try:
                self.adapter.zero_wheels()
            except Exception:
                pass
            try:
                if moved:
                    if place_target == "cupholder_and_unload" and out.get("ok") and not self.abort_event.is_set():
                        park = self._tool_park({"speed": 0.65, "arm": arm, "_handover": True})
                    else:
                        park = self._tool_park({"speed": 0.4, "arm": arm})
                    out["park"] = {"parked": bool(park.get("parked")), "torque_disabled": bool(park.get("torque_disabled"))}
            except Exception as exc:
                out["park"] = {"parked": False, "error": str(exc)[:200]}
            try:
                self.adapter.set_torque_limit(arm, 6, FULL_TORQUE)
            except Exception:
                pass
            try:
                self._all_torque_off()
            except Exception as exc:
                out["cleanup_error"] = str(exc)[:200]
            self._unload_grip_override = None
            out["elapsed_sec"] = round(time.monotonic() - started, 3)
            try:
                with open(os.path.join(run_dir, "telemetry.json"), "w", encoding="utf-8") as fh:
                    json.dump(out, fh, indent=2, default=str)
            except Exception:
                pass

    def _tool_grasp_object(self, args: Dict[str, Any]) -> Dict[str, Any]:
        _t_grasp_start = time.monotonic()
        _timings: Dict[str, float] = {}
        target = str(args.get("target") or "").strip()
        if not target:
            raise SafetyViolation("Refused grasp_object: 'target' must be a non-empty string.")
        if self._d415_active() and str(args.get("place_target") or "").strip().lower() != "unload_cupholder":
            import et_d415_grasp
            if et_d415_grasp.load_cal() is None:
                raise SafetyViolation("D415-Hand-Auge-Kalibrierung fehlt; die alte Kamera-Kalibrierung ist veraltet.")
        arm_arg = str(args.get("arm", "auto")).strip()
        if arm_arg not in ("auto", "left", "right"):
            raise SafetyViolation(f"Refused arm={arm_arg!r}: must be 'auto', 'left', or 'right'.")

        z_table_m = _validate_range(
            "z_table_m",
            args.get("z_table_m", self.calibration.z_table_m),
            WORKSPACE_Z_MIN,
            0.15,
            " m",
        )
        max_servo_steps = int(_validate_range("max_servo_steps", args.get("max_servo_steps", 4), 0, 6))
        verify_with_room_cam = bool(args.get("verify_with_room_cam", True))
        z_hover_default = max(z_table_m + 0.04, min(WORKSPACE_Z_MAX - 0.01, self.calibration.z_hover_m))
        max_retries = int(_validate_range("max_retries", args.get("max_retries", 2), 0, 3))
        grasp_style = str(args.get("grasp_style", "auto")).strip().lower()
        if grasp_style not in ("auto", "side", "rim"):
            raise SafetyViolation(f"Refused grasp_style={grasp_style!r}: must be 'auto', 'side', or 'rim'.")
        # cup_v25: optional seamless placement after a confirmed grasp (default None = cup_v24 behaviour).
        place_target_raw = args.get("place_target", None)
        place_target = None if place_target_raw is None else str(place_target_raw).strip().lower()
        if place_target in ("", "none", "null"):
            place_target = None
        if place_target is not None and place_target not in CUP_V25_PLACE_TARGETS:
            raise SafetyViolation(
                f"Refused place_target={place_target_raw!r}: must be one of {list(CUP_V25_PLACE_TARGETS)} or omitted."
            )
        # cup_v28: right arm places into the white bowl, then the left arm unloads it.
        if place_target == "cupholder_and_unload":
            arm_arg = "right"
        if place_target == "unload_cupholder":
            unload_arm = arm_arg if arm_arg in ("left", "right") else "left"
            return self.unload_cup_from_cupholder(
                arm=unload_arm,
                target=target,
                max_retries=max_retries,
            )

        if (
            arm_arg == "right"
            and place_target in ("cupholder", "cupholder_and_unload")
            and grasp_style in ("auto", "rim")
            and any(k in target.lower() for k in ("pink", "rosa", "cup", "becher"))
        ):
            result = self._right_cup_rim_pinch(target, place_target, max_retries=max_retries, z_table_m=z_table_m)
            if place_target == "cupholder_and_unload" and result.get("ok"):
                t_unload = time.monotonic()
                if self.abort_event.is_set():
                    raise InterruptedError("Handover aborted by et_stop")
                unload = self.unload_cup_from_cupholder(arm="left", target=target, max_retries=1, fast_handover=True)
                unload["unload_sec"] = round(time.monotonic() - t_unload, 3)
                result["unload"] = unload
                result["ok"] = bool(unload.get("ok"))
                try:
                    with open(os.path.join(result["run_dir"], "telemetry.json"), "w", encoding="utf-8") as fh:
                        json.dump(result, fh, indent=2, default=str)
                except Exception:
                    pass
            return result

        if self._d415_active():
            raise SafetyViolation(
                "Mit der D415 wird der pinke Becher über den rechten Arm und das Ziel "
                "cupholder bzw. cupholder_and_unload gegriffen."
            )

        # Prepare run directory for images & telemetry
        ts_slug = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S")
        safe_slug = "".join(c if c.isalnum() else "_" for c in target.lower()).strip("_")[:24] or "obj"
        run_dir = os.path.join(self.grasp_runs_dir, f"{ts_slug}_{safe_slug}")
        os.makedirs(run_dir, exist_ok=True)
        saved_images: Dict[str, Optional[str]] = {}
        eval_room_images: Dict[str, Any] = {}
        self._eval_room_unavailable = False
        self._snap_eval_room(run_dir, "start", eval_room_images)

        # Step 0: Lock the head to the exact pose used during hand-eye calibration so the
        # head-camera geometry matches the saved homography 1:1.
        self._check_voltage(["left"])
        cal_head = {7: int(self.calibration.head_pan), 8: int(self.calibration.head_tilt)}
        for sid, val in cal_head.items():
            lo, hi = HEAD_LIMITS[sid]
            cal_head[sid] = max(lo, min(hi, val))
        head_before = self.adapter.read_head_positions()
        head_locked = self._move_head_interpolated(cal_head, speed=0.35, hold_after=True)
        # Grasp Test #2: the tilt servo stopped ~64 ticks short (1894 vs 1958) because the
        # interpolated goal stream outran the gentle servo speed. Re-command the goal and
        # wait (closed loop) until the head really sits at the calibration pose.
        head_lock_attempts = 0
        for head_lock_attempts in range(1, 7):
            self._interruptible_pause(0.35)
            head_locked = self.adapter.read_head_positions()
            if all(abs(int(head_locked.get(sid, -9999)) - cal_head[sid]) <= HEAD_LOCK_TOL_TICKS for sid in (7, 8)):
                break
            self.adapter.set_torque_enable("left", [7, 8], True)
            self.adapter.write_head_positions(dict(cal_head))
        self._interruptible_pause(HEAD_SETTLE_SEC)
        head_locked = self.adapter.read_head_positions()
        head_lock_ok = all(abs(int(head_locked.get(sid, -9999)) - cal_head[sid]) <= HEAD_LOCK_TOL_TICKS for sid in (7, 8))

        _timings["head_lock_sec"] = round(time.monotonic() - _t_grasp_start, 3)

        attempt_logs: List[Dict[str, Any]] = []
        retry_reasons: List[str] = []
        stop_reason: Optional[str] = None
        summary: Optional[Dict[str, Any]] = None
        head_loc: Dict[str, Any] = {}
        chosen_arm: Optional[str] = None
        attempts_used = 0
        prev_rim_xy: Optional[Tuple[float, float]] = None
        prev_rim_failed = False

        for attempt in range(1, max_retries + 2):
            attempts_used = attempt
            _t_attempt = time.monotonic()
            style = self._grasp_style_for(target, grasp_style, attempt)
            if style == "rim":
                hover_pitch = GRASP_RIM_HOVER_PITCH_DEG
                table_pitch = GRASP_RIM_PITCH_DEG
                self._grasp_hover_roll = GRASP_RIM_ROLL_DEG
                self._grasp_roll = GRASP_RIM_ROLL_DEG
                self._rim_profile_arm = None
                self._grasp_hover_elbow = 1
                self._grasp_table_elbow = -1
            else:
                hover_pitch = GRASP_HOVER_PITCH_DEG
                table_pitch = GRASP_TABLE_PITCH_DEG
                self._grasp_hover_roll = GRASP_WRIST_ROLL_DEG
                self._grasp_roll = GRASP_WRIST_ROLL_DEG
                self._grasp_hover_elbow = 1
                self._grasp_table_elbow = 1
            self._grasp_hover_pitch = hover_pitch
            self._grasp_table_pitch = table_pitch
            self._rim_hold_elevation = style == "rim"
            self._rim_elev_deg = RIM_FORWARD_ELEV_NEAR_DEG if style == "rim" else RIM_TAUGHT_GRIPPER_ELEV_DEG
            self._rim_hover_pitch_used = None
            z_hover_m = z_hover_default
            if style == "rim":
                z_hover_m = min(WORKSPACE_Z_MAX - 0.01, z_table_m + RIM_HOVER_ABOVE_TABLE_M)
            prefix = "" if attempt == 1 else f"attempt_{attempt}_"
            rim_tip_reference = None

            # Step 1: Coarse head-camera localization (fresh photo on every attempt)
            _t0 = time.monotonic()
            head_snap = self.adapter.snap("head")
            head_snap_sec = round(time.monotonic() - _t0, 3)
            saved_images[prefix + "head"] = self._save_run_image(run_dir, prefix + "head.jpg", head_snap)
            head_b64 = head_snap.get("image_base64") or ""
            if not head_b64:
                raise RuntimeError("Head camera returned no image_base64 payload.")
            _t0 = time.monotonic()
            head_loc = self.adapter.locate_object(head_b64, target, "head")
            head_vision_sec = round(time.monotonic() - _t0, 3)
            if attempt == 1:
                _timings["head_snap_sec"] = head_snap_sec
                _timings["head_vision_sec"] = head_vision_sec
            if not head_loc.get("found"):
                if attempt == 1:
                    telemetry = {
                        "ok": False,
                        "stage": "head_locate",
                        "target": target,
                        "head_locate": head_loc,
                        "saved_images": saved_images,
                    }
                    with open(os.path.join(run_dir, "telemetry.json"), "w", encoding="utf-8") as fh:
                        json.dump(telemetry, fh, indent=2, ensure_ascii=False)
                    return {
                        "ok": False,
                        "stage": "head_locate",
                        "target": target,
                        "error": f"Target '{target}' not found in head camera.",
                        "head_locate": head_loc,
                        "run_dir": run_dir,
                    }
                stop_reason = f"target '{target}' no longer found in fresh head photo on attempt {attempt}"
                attempt_logs.append({
                    "attempt": attempt,
                    "style": style,
                    "head_locate": head_loc,
                    "grasp_detected": False,
                    "stop_reason": stop_reason,
                    "duration_sec": round(time.monotonic() - _t_attempt, 3),
                })
                break

            cx_head = float(head_loc.get("cx", 0.5))
            cy_head = float(head_loc.get("cy", 0.5))
            parallax_info = {"used": False}
            if style == "rim":
                coarse_x, coarse_y, parallax_info = self._tall_object_table_xy(head_loc, cx_head, cy_head)
                is_calibrated = self.calibration.calibrated
                # cup_v18: remember the raw head y; apply the arm-specific lateral bias
                # after the arm is known.
                y_before = coarse_y
                parallax_info = dict(parallax_info or {})
                parallax_info["y_before_lateral_bias_m"] = round(float(y_before), 4)
            else:
                coarse_x, coarse_y, is_calibrated = self.calibration.image_to_table(cx_head, cy_head)
            if chosen_arm is None:
                chosen_arm = ("left" if coarse_y >= 0.0 else "right") if arm_arg == "auto" else arm_arg
            if style == "rim" and chosen_arm in ("left", "right"):
                # cup_v28: right arm restores cup_v25b hover height and J5=928.
                z_hover_m = min(
                    WORKSPACE_Z_MAX - 0.01,
                    z_table_m + rim_hover_above_table_for_arm(chosen_arm),
                )
                self._grasp_hover_roll = rim_roll_deg_for_arm(chosen_arm)
                self._grasp_roll = rim_roll_deg_for_arm(chosen_arm)
            if style == "rim":
                # cup_v18: right arm -y is toward the basket centre; left arm is mirrored.
                bias = float(RIM_HEAD_LATERAL_BIAS_M)
                if str(chosen_arm) == "left":
                    bias = -bias + RIM_LEFT_INWARD_CORRECTION_M
                coarse_y = float(coarse_y) + bias
                parallax_info = dict(parallax_info or {})
                parallax_info["lateral_bias_correction_m"] = round(bias, 4)
                parallax_info["y_after_lateral_bias_m"] = round(float(coarse_y), 4)

            # Pre-flight voltage & workspace validation (refuse-not-clip BEFORE moving!)
            self._check_voltage([chosen_arm])
            # Rim descent keeps the wrist well above the table, so judge reach at that height.
            # Using z_table_m=-0.217 made r3 exceed 0.2505 for ordinary table points and
            # pulled cup_v3 from x=0.135 inward to x=0.099.
            reach_z = z_table_m
            if style == "rim":
                reach_z = z_table_m + rim_height_above_table_for_arm(chosen_arm)
            located_r3 = math.sqrt(coarse_x * coarse_x + coarse_y * coarse_y + reach_z * reach_z)
            # Same reach rule as attempt 1: a coarse projection slightly beyond the envelope
            # (r_horiz <= 0.25 m) is radially pulled onto the reachable disk; only a target
            # that cannot be pulled in counts as moved outside safe reach.
            pull_possible = False
            if located_r3 > WORKSPACE_R_MAX and abs(reach_z) < WORKSPACE_R_MAX - 0.01:
                _rh = math.hypot(coarse_x, coarse_y)
                _rl = math.sqrt(max(0.0, WORKSPACE_R_MAX * WORKSPACE_R_MAX - reach_z * reach_z)) * 0.92
                _rh_max = RIM_PULL_IN_MAX_HORIZ_M if style == "rim" else 0.25
                pull_possible = _rh > 1e-6 and _rl > 0.04 and _rh <= _rh_max and (style != "rim" or (coarse_x > 0.02 and abs(coarse_y) < 0.22))
            if attempt > 1 and located_r3 > WORKSPACE_R_MAX and not pull_possible:
                stop_reason = (
                    f"target moved outside safe reach on attempt {attempt}: "
                    f"r={located_r3:.4f} m > {WORKSPACE_R_MAX} m"
                )
                attempt_logs.append({
                    "attempt": attempt,
                    "style": style,
                    "coarse_xy": [round(coarse_x, 4), round(coarse_y, 4)],
                    "located_r_m": round(located_r3, 4),
                    "grasp_detected": False,
                    "stop_reason": stop_reason,
                    "duration_sec": round(time.monotonic() - _t_attempt, 3),
                })
                break
            # If coarse homography (calibrated at a shallower plane) projects beyond the
            # spherical reach envelope at z_table_m, radially pull onto the reachable z_table_m disk
            # (preserving yaw) so visual servoing starts directly over the reachable grasp zone.
            r3_table = located_r3
            rim_reach = None
            if style == "rim":
                # Rim: judge reach at the rim/hover wrist heights and pull mild overshoot
                # (r_horiz <= 0.36 m, in front of E.T.) onto the reachable rim envelope.
                _z_rim_pre = round(min(z_table_m + rim_height_above_table_for_arm(chosen_arm), z_hover_m - 0.03), 4)
                _z_rim_pre = round(rim_descend_z_for_cup(math.hypot(coarse_x, coarse_y), _z_rim_pre), 4)
                coarse_x, coarse_y, rim_reach = self._clamp_rim_reach_xy(
                    coarse_x, coarse_y, _z_rim_pre, z_hover_m
                )
                # cup_v26e: every retry uses the fresh head-camera detection, even if
                # the cup moved inward. Never restore coordinates from a failed attempt.
                if attempt > 1:
                    rim_reach = dict(rim_reach or {})
                    rim_reach["retry_fresh_head_detection"] = {
                        "detected_xy": [round(coarse_x, 4), round(coarse_y, 4)],
                    }
            elif r3_table > WORKSPACE_R_MAX and abs(reach_z) < WORKSPACE_R_MAX - 0.01:
                r_horiz_cur = math.hypot(coarse_x, coarse_y)
                r_horiz_lim = math.sqrt(max(0.0, WORKSPACE_R_MAX * WORKSPACE_R_MAX - reach_z * reach_z)) * 0.92
                if r_horiz_cur > 1e-6 and r_horiz_lim > 0.04 and r_horiz_cur <= 0.25:
                    scale = r_horiz_lim / r_horiz_cur
                    coarse_x = round(coarse_x * scale, 4)
                    coarse_y = round(coarse_y * scale, 4)

            rim_shift = None
            if style == "rim":
                z_rim = round(min(z_table_m + rim_height_above_table_for_arm(chosen_arm), z_hover_m - 0.03), 4)
                z_rim = round(rim_descend_z_for_cup(math.hypot(coarse_x, coarse_y), z_rim), 4)
                # cup_v26e: choose the near-vertical gripper elevation before the hover.
                elevation_y = coarse_y - (RIM_LEFT_INWARD_CORRECTION_M if str(chosen_arm) == "left" else 0.0)
                self._set_rim_elevation_for_cup(coarse_x, elevation_y, arm=chosen_arm)
                # Taught wrist is already the rim-grasp wrist. Do not shift radially inward:
                # cup_v3 moved x from 0.099 to 0.078, away from the taught wrist x=0.219.
                rx, ry = round(coarse_x, 4), round(coarse_y, 4)
                try:
                    table_ticks, z_descend_m = self._compute_table_ticks(chosen_arm, rx, ry, z_rim)
                    rim_shift = {"from_xy": [round(coarse_x, 4), round(coarse_y, 4)], "rim_xy": [rx, ry], "z_rim_m": z_rim, "radial_offset_m": 0.0, "parallax": parallax_info, "reach": rim_reach}
                except SafetyViolation:
                    # Taught elbow branch unreachable here: try the default branch with a downward pitch.
                    try:
                        saved_elbow = getattr(self, "_grasp_table_elbow", 1)
                        saved_pitch = getattr(self, "_grasp_table_pitch", GRASP_RIM_PITCH_DEG)
                        self._grasp_table_elbow = 1
                        self._grasp_table_pitch = 82.6
                        table_ticks, z_descend_m = self._compute_table_ticks(chosen_arm, rx, ry, z_rim)
                        rim_shift = {"fallback": "taught elbow branch unreachable, default branch downward", "z_rim_m": z_rim, "parallax": parallax_info}
                        self._grasp_table_elbow = saved_elbow
                        self._grasp_table_pitch = saved_pitch
                    except SafetyViolation:
                        # cup_v26c: do not fall back to a low side grasp for a cup.
                        raise SafetyViolation("Refused rim grasp: no reachable high rim pose; low side-grasp fallback disabled.")
            else:
                table_ticks, z_descend_m = self._compute_table_ticks(chosen_arm, coarse_x, coarse_y, z_table_m)
            hover_ticks, z_hover_m, _ = self._compute_hover_ticks(chosen_arm, coarse_x, coarse_y, z_hover_m, z_descend_m)

            # Step 2: Open gripper wide & move to pre-grasp hover
            if attempt == 1:
                _timings["first_arm_motion_from_start_sec"] = round(time.monotonic() - _t_grasp_start, 3)
            _t_hover = time.monotonic()
            open_tick_target = rim_open_tick_for_arm(chosen_arm) if style == "rim" else GRIPPER_OPEN_TICK
            gripper_open_tick = self._open_gripper_wide(chosen_arm, open_tick_target)
            if style == "rim" and getattr(self, "_rim_hold_elevation", False):
                self._move_rim_high_approach(chosen_arm, coarse_x, coarse_y, hover_ticks)
            else:
                self._move_arm_interpolated(chosen_arm, hover_ticks, speed=0.45, hold_after=True)
            self._snap_eval_room(run_dir, f"attempt_{attempt}_hover", eval_room_images)
            hover_move_sec = round(time.monotonic() - _t_hover, 3)
            _t_servo = time.monotonic()
            _wrist_vision_sec = 0.0

            # Step 3: Fine eye-in-hand wrist-camera visual servoing
            wrist_cam = "wrist_left" if chosen_arm == "left" else "wrist_right"
            cur_x, cur_y = coarse_x, coarse_y
            servo_cfg = self.calibration.wrist_servo.get(chosen_arm, {})
            gain_x = float(servo_cfg.get("gain_x", WRIST_SERVO_DEFAULT_GAIN))
            gain_y = float(servo_cfg.get("gain_y", WRIST_SERVO_DEFAULT_GAIN))
            sign_x = float(servo_cfg.get("sign_x", -1.0))
            sign_y = float(servo_cfg.get("sign_y", 1.0))
            target_cx = float(servo_cfg.get("target_cx", WRIST_SERVO_TARGET_CX))
            target_cy = float(servo_cfg.get("target_cy", WRIST_SERVO_TARGET_CY))

            servo_log: List[Dict[str, Any]] = []
            centered = False
            servo_steps_this = 0 if style == "rim" else max_servo_steps
            if style == "rim":
                # Top-down rim alignment uses its own wrist calibration (not the side-grasp
                # target cy~0.68, which drove cup_v2 forward into the reach limit).
                cur_x, cur_y, centered, rim_servo_log = self._rim_topdown_wrist_servo(
                    chosen_arm, wrist_cam, target, cur_x, cur_y,
                    z_hover_m, z_descend_m, hover_pitch,
                    min(RIM_WRIST_SERVO_MAX_STEPS, max_servo_steps),
                    run_dir, prefix, saved_images,
                )
                servo_log.extend(rim_servo_log)
                if any(item.get("moved") for item in rim_servo_log):
                    try:
                        table_ticks, z_descend_m = self._compute_table_ticks(chosen_arm, cur_x, cur_y, z_descend_m)
                        hover_ticks, z_hover_m, _ = self._compute_hover_ticks(
                            chosen_arm, cur_x, cur_y, z_hover_m, z_descend_m
                        )
                    except SafetyViolation:
                        pass
                # cup_v9: the head/wrist alignment above is the cup point. Command the
                # wrist so the 11 cm jaw point lands there, then hover above that wrist
                # before the straight vertical descent.
                tip_x, tip_y = float(cur_x), float(cur_y)
                rim_tip_reference = (tip_x, tip_y)
                elev_before_offset = self._rim_elevation_deg()
                new_x, new_y, tip_info = self._apply_rim_tip_offset(
                    chosen_arm, tip_x, tip_y, z_descend_m, z_hover_m
                )
                # cup_v16: wrist-camera servo can change the cup radius, which changes
                # the elevation. If the wrist xy stays put (vertical -90 deg), still
                # recompute hover/rim so the descent keeps one elevation.
                elev_changed = abs(self._rim_elevation_deg() - elev_before_offset) > 0.2
                tip_shift = math.hypot(new_x - cur_x, new_y - cur_y)
                if tip_info.get("applied") and (
                    abs(new_x - cur_x) > 0.001 or abs(new_y - cur_y) > 0.001 or tip_shift > 0.0005
                    or elev_changed
                ):
                    try:
                        new_table, new_z_desc = self._compute_table_ticks(chosen_arm, new_x, new_y, z_descend_m)
                        new_hover, new_z_hover, _ = self._compute_hover_ticks(
                            chosen_arm, new_x, new_y, z_hover_m, new_z_desc
                        )
                        self._move_arm_synchronized(chosen_arm, new_hover, speed=0.30, hold_after=True)
                        cur_x, cur_y = new_x, new_y
                        table_ticks, z_descend_m = new_table, new_z_desc
                        hover_ticks, z_hover_m = new_hover, new_z_hover
                        tip_info["tip_offset_moved"] = True
                    except SafetyViolation as exc:
                        tip_info["applied"] = False
                        tip_info["tip_offset_moved"] = False
                        tip_info["move_refused"] = str(exc)[:180]
                else:
                    tip_info["tip_offset_moved"] = False
                servo_log.append({"step": "tip_offset", "mode": "cup_v9_tip_offset", **tip_info})
            for step in range(1, servo_steps_this + 1):
                if self.abort_event.is_set():
                    raise InterruptedError("Grasp aborted by et_stop during visual servoing.")
                w_snap = self._snap_with_retry(wrist_cam)
                w_img_path = self._save_run_image(run_dir, f"{prefix}wrist_step_{step}.jpg", w_snap)
                saved_images[f"{prefix}wrist_step_{step}"] = w_img_path
                w_b64 = w_snap.get("image_base64") or ""
                _twv = time.monotonic()
                w_loc = self.adapter.locate_object(w_b64, target, wrist_cam) if w_b64 else {"found": False}
                _wrist_vision_sec += time.monotonic() - _twv
                # Grasp Test #2: gpt-4.1 once reported the visible white box as "not visible" in the
                # wrist view; re-snap and re-ask before giving up on visual servoing.
                retries = 0
                while not w_loc.get("found") and retries < WRIST_LOCATE_RETRIES:
                    retries += 1
                    self._interruptible_pause(0.2)
                    w_snap = self._snap_with_retry(wrist_cam)
                    w_img_path = self._save_run_image(run_dir, f"{prefix}wrist_step_{step}_retry_{retries}.jpg", w_snap)
                    saved_images[f"{prefix}wrist_step_{step}_retry_{retries}"] = w_img_path
                    w_b64 = w_snap.get("image_base64") or ""
                    if w_b64:
                        w_loc = self.adapter.locate_object(w_b64, target, wrist_cam)
                if not w_loc.get("found"):
                    servo_log.append({
                        "step": step,
                        "found": False,
                        "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                        "note": w_loc.get("note", "wrist_lost"),
                    })
                    break

                w_cx = float(w_loc.get("cx", target_cx))
                w_cy = float(w_loc.get("cy", target_cy))
                err_x = w_cx - target_cx
                err_y = w_cy - target_cy
                if abs(err_x) < WRIST_SERVO_CENTER_TOL and abs(err_y) < WRIST_SERVO_CENTER_TOL:
                    centered = True
                    servo_log.append({
                        "step": step,
                        "found": True,
                        "cx": round(w_cx, 4),
                        "cy": round(w_cy, 4),
                        "err_x": round(err_x, 4),
                        "err_y": round(err_y, 4),
                        "centered": True,
                        "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    })
                    break

                dx = max(-WRIST_SERVO_MAX_STEP_M, min(WRIST_SERVO_MAX_STEP_M, -gain_y * err_y * sign_y))
                dy = max(-WRIST_SERVO_MAX_STEP_M, min(WRIST_SERVO_MAX_STEP_M, -gain_x * err_x * sign_x))
                cand_x = round(cur_x + dx, 4)
                cand_y = round(cur_y + dy, 4)
                hover_lowered_to = None
                z_goal_descend = z_descend_m
                try:
                    cand_table, cand_z_descend = self._compute_table_ticks(chosen_arm, cand_x, cand_y, z_goal_descend)
                    cand_hover, cand_z_hover, hover_lowered_to = self._compute_hover_ticks(
                        chosen_arm, cand_x, cand_y, z_hover_m, cand_z_descend
                    )
                except SafetyViolation as exc:
                    scaled = None
                    scaled_hover_lowered = None
                    for frac_i in range(9, 0, -1):
                        frac = frac_i / 10.0
                        sx = round(cur_x + dx * frac, 4)
                        sy = round(cur_y + dy * frac, 4)
                        if abs(sx - cur_x) < 0.002 and abs(sy - cur_y) < 0.002:
                            continue
                        try:
                            st_table, st_z_descend = self._compute_table_ticks(chosen_arm, sx, sy, z_goal_descend)
                            st_hover, st_z_hover, st_lowered = self._compute_hover_ticks(
                                chosen_arm, sx, sy, z_hover_m, st_z_descend
                            )
                            scaled = (frac, sx, sy, st_table, st_z_descend, st_hover, st_z_hover)
                            scaled_hover_lowered = st_lowered
                            break
                        except SafetyViolation:
                            continue
                    if scaled is None:
                        servo_log.append({
                            "step": step,
                            "found": True,
                            "cx": round(w_cx, 4),
                            "cy": round(w_cy, 4),
                            "err_x": round(err_x, 4),
                            "err_y": round(err_y, 4),
                            "bounds_clamped": str(exc),
                            "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                        })
                        break
                    frac, cand_x, cand_y, cand_table, cand_z_descend, cand_hover, cand_z_hover = scaled
                    hover_lowered_to = scaled_hover_lowered
                    dx = round(cand_x - cur_x, 4)
                    dy = round(cand_y - cur_y, 4)
                    reach_scaled = frac
                else:
                    reach_scaled = None

                cur_x, cur_y = cand_x, cand_y
                table_ticks = cand_table
                z_descend_m = cand_z_descend
                hover_ticks = cand_hover
                if hover_lowered_to is not None:
                    z_hover_m = hover_lowered_to
                self._move_arm_interpolated(chosen_arm, hover_ticks, speed=0.35, hold_after=True)
                servo_log.append({
                    "step": step,
                    "found": True,
                    "cx": round(w_cx, 4),
                    "cy": round(w_cy, 4),
                    "err_x": round(err_x, 4),
                    "err_y": round(err_y, 4),
                    "delta_xy_m": [round(dx, 4), round(dy, 4)],
                    "xy_m": [round(cur_x, 4), round(cur_y, 4)],
                    "hover_lowered_to": hover_lowered_to,
                    "reach_scaled": reach_scaled,
                })

            if self.abort_event.is_set():
                raise InterruptedError("Grasp aborted by et_stop before descent.")

            wrist_servo_sec = round(time.monotonic() - _t_servo, 3)
            _t_desc = time.monotonic()

            # Step 4: vertical descent, soft-grip, verify, lift
            descent_path: List[Dict[str, Any]] = []
            rim_vertical = style == "rim" and getattr(self, "_rim_hold_elevation", False)
            if rim_vertical:
                # cup_v8: straight vertical descent at the constant taught gripper
                # elevation. cup_v7 went hover (106 deg) -> mid (100.2 deg) -> rim and
                # switched elbow branch mid-descent, sweeping the tips ~2-3 cm back.
                try:
                    hover_now = self.adapter.read_arm_positions(chosen_arm)
                    descent_path.append({
                        "z_m": round(z_hover_m, 4),
                        "gripper_elev_deg": round(so101_gripper_elevation_deg(hover_now), 2),
                        "ticks": {int(k): int(v) for k, v in hover_now.items() if int(k) in (1, 2, 3, 4, 5)},
                        "phase": "hover",
                    })
                except Exception:
                    pass
                for wp in self._rim_descent_waypoints(chosen_arm, cur_x, cur_y, z_hover_m, z_descend_m):
                    if self.abort_event.is_set():
                        raise InterruptedError("Grasp aborted by et_stop during descent.")
                    self._move_arm_synchronized(chosen_arm, wp["ticks"], speed=0.30, hold_after=True)
                    descent_path.append({**wp, "phase": "descent"})
            else:
                # Side grasp: 2-step vertical descent (hover -> mid -> z_descend)
                z_mid = round((z_hover_m + z_descend_m) / 2.0, 4)
                pitch_mid = round((hover_pitch + table_pitch) / 2.0, 1)
                try:
                    mid_ticks = compute_so101_ik(
                        chosen_arm, cur_x, cur_y, z_mid,
                        wrist_pitch_deg=pitch_mid,
                        wrist_roll_deg=getattr(self, "_grasp_hover_roll", GRASP_WRIST_ROLL_DEG),
                        elbow_branch=getattr(self, "_grasp_hover_elbow", 1),
                    )
                    validate_arm_ticks(chosen_arm, mid_ticks)
                    self._move_arm_interpolated(chosen_arm, mid_ticks, speed=0.35, hold_after=True)
                except SafetyViolation:
                    pass
            # Keep the jaws wide open through descent; re-command if they sagged.
            try:
                now6 = int(self.adapter.read_arm_positions(chosen_arm).get(6, open_tick_target))
                if now6 < open_tick_target - 40:
                    gripper_open_tick = self._open_gripper_wide(chosen_arm, open_tick_target)
            except InterruptedError:
                raise
            except Exception:
                pass
            if rim_vertical:
                self._move_arm_synchronized(chosen_arm, table_ticks, speed=0.30, hold_after=True)
            else:
                self._move_arm_interpolated(chosen_arm, table_ticks, speed=0.30, hold_after=True)
            if rim_vertical:
                descent_path.append({
                    "z_m": round(z_descend_m, 4),
                    "wrist_pitch_deg": round(float(getattr(self, "_rim_table_pitch_used", None) or table_pitch), 2),
                    "elbow_branch": getattr(self, "_rim_table_branch_used", None),
                    "gripper_elev_deg": round(so101_gripper_elevation_deg(table_ticks), 2),
                    "ticks": {int(k): int(v) for k, v in table_ticks.items()},
                    "phase": "rim",
                })
            try:
                d_snap = self.adapter.snap(wrist_cam)
                saved_images[prefix + "wrist_at_descent"] = self._save_run_image(run_dir, prefix + "wrist_at_descent.jpg", d_snap)
            except Exception:
                pass
            self._snap_eval_room(run_dir, f"attempt_{attempt}_at_descent", eval_room_images)
            self.adapter.set_torque_limit(chosen_arm, 6, SOFT_GRIP_TORQUE)
            close_target = GRIP_RIM_CLOSED_POS if style == "rim" else GRIP_CLOSED_POS
            grip_final = self._move_arm_interpolated(
                chosen_arm, {6: close_target}, speed=0.45, hold_after=True, apply_hold_limit=False,
                soft_grip=True,
            )
            self._gripper_state[chosen_arm] = "soft_grip"
            # cup_v11: _finish_move -> _hold_servos enables torque on servo 6, and
            # et_bridge.prepare_position_servo() rewrites REG_GOAL_POSITION to the
            # present mid-close position (~2180). Re-command close_target afterwards
            # so the jaws keep closing under SOFT_GRIP_TORQUE.
            self.adapter.set_torque_limit(chosen_arm, 6, SOFT_GRIP_TORQUE)
            self.adapter.write_arm_positions(chosen_arm, {6: close_target})
            self._wait_gripper_settled(chosen_arm, close_target)
            if self.abort_event.is_set():
                raise InterruptedError("Grasp aborted by et_stop while closing gripper.")
            current_samples = []
            for _ in range(5):
                current_samples.append(round(self.adapter.read_current_units(chosen_arm, 6) * CURRENT_MA_PER_UNIT, 1))
                self._interruptible_pause(0.06)
            current_ma = max(current_samples) if current_samples else 0.0
            grip_tick = int(self.adapter.read_arm_positions(chosen_arm).get(6, grip_final[6]))
            # Position + current verification: an empty soft-close stalls in the empty-closed band
            # (~2178..2188). A light object (white box: tick 2245, 6.5 mA) stops clearly wider
            # without drawing >= 80 mA, so a wider final tick also counts as a grasp.
            if current_ma >= GRASP_CURRENT_MIN_MA:
                grasp_detected = True
                grasp_reason = f"gripper holding current {current_ma} mA >= {GRASP_CURRENT_MIN_MA} mA"
            elif current_ma >= GRASP_CURRENT_MODERATE_MA and grip_tick > 2229:
                grasp_detected = True
                grasp_reason = (
                    f"gripper holding current {current_ma} mA >= {GRASP_CURRENT_MODERATE_MA} mA "
                    f"and final tick {grip_tick} > empty-close band 2229"
                )
            elif grip_tick > EMPTY_CLOSED_TICK_THRESHOLD:
                grasp_detected = True
                grasp_reason = (
                    f"gripper stopped at tick {grip_tick} > empty-closed threshold {EMPTY_CLOSED_TICK_THRESHOLD} "
                    f"(object between jaws; holding current {current_ma} mA)"
                )
            elif style == "rim" and (
                current_ma >= RIM_GRASP_CURRENT_MIN_MA
                or (
                    close_target == GRIP_RIM_CLOSED_POS
                    and grip_tick > RIM_GRASP_STALL_TICK
                    and current_ma >= RIM_GRASP_STALL_CURRENT_MIN_MA
                )
            ):
                # Candidate thin-rim pinch; post-lift vision decides whether the cup is held.
                grasp_detected = True
                grasp_reason = (
                    f"rim grasp candidate: final tick {grip_tick}, holding current {current_ma} mA"
                )
            else:
                grasp_detected = False
                grasp_reason = (
                    f"no gripper resistance: empty close at tick {grip_tick} <= {EMPTY_CLOSED_TICK_THRESHOLD} "
                    f"and holding current {current_ma} mA < {GRASP_CURRENT_MIN_MA} mA"
                )

            transit_lift = None
            # Lift back to hover while keeping soft-grip torque limit on servo 6
            self.adapter.set_torque_limit(chosen_arm, 6, SOFT_GRIP_TORQUE)
            lift_ticks = hover_ticks
            post_lift_z_m = z_hover_m
            if style == "rim" and float(z_hover_m) < RIM_POST_LIFT_Z_M - 1e-6:
                # cup_v19: lift the held rim ~4 cm higher than the approach hover so the
                # head camera can see the cup hanging in the air. Fall back to hover on failure.
                try:
                    cand_lift, cand_lift_z, _ = self._compute_rim_hover_ticks(
                        chosen_arm, cur_x, cur_y, RIM_POST_LIFT_Z_M, z_descend_m
                    )
                    if float(cand_lift_z) > float(z_hover_m) + 1e-6:
                        lift_ticks, post_lift_z_m = cand_lift, cand_lift_z
                except Exception:
                    lift_ticks, post_lift_z_m = hover_ticks, z_hover_m
            self._move_arm_interpolated(chosen_arm, lift_ticks, speed=0.4, hold_after=True, soft_grip=True)
            # cup_v21: after the ~4 cm vertical lift, pull up to the raised transit pose
            # so the arm leaves the cardboard area of the head camera before the check.
            transit_lift = None
            if style == "rim" and grasp_detected:
                try:
                    self.adapter.set_torque_limit(chosen_arm, 6, SOFT_GRIP_TORQUE)
                    if chosen_arm == "left":
                        transit_ticks = dict(CUP_V23_TRANSIT_TICKS_LEFT)
                    else:
                        # cup_v28: proven cup_v25b right transit.
                        transit_ticks = dict(RIGHT_V25B_TRANSIT_TICKS)
                    self._last_grasp_arm = chosen_arm
                    self._move_arm_interpolated(
                        chosen_arm, transit_ticks, speed=0.35, hold_after=True, soft_grip=True
                    )
                    transit_lift = {
                        "ok": True,
                        "ticks": transit_ticks,
                        "raise_m": CUP_V23_TRANSIT_RAISE_M,
                    }
                except InterruptedError:
                    raise
                except Exception as exc:
                    transit_lift = {"ok": False, "error": str(exc)[:200]}
            self._snap_eval_room(run_dir, f"attempt_{attempt}_post_lift", eval_room_images)
            self.adapter.set_torque_limit(chosen_arm, 6, SOFT_GRIP_TORQUE)
            descent_grip_lift_sec = round(time.monotonic() - _t_desc, 3)

            post_lift = None
            if grasp_detected:
                post_lift = self._post_lift_vision_check(
                    target, wrist_cam, run_dir, prefix, saved_images, before_head_b64=head_b64
                )
                head_note = str(((post_lift.get("views") or {}).get("head") or {}).get("note", "")).lower()
                head_says_on_table = any(
                    k in head_note for k in ("still on table", "still sitting", "not held", "not lifted")
                )
                empty_closed = int(grip_tick) < 2220
                if self._wrist_clearly_not_held((post_lift.get("views") or {}).get(wrist_cam)):
                    # cup_v27: evaluate the active wrist veto before every other branch.
                    # Neither the head camera nor gripper current can override it.
                    grasp_detected = False
                    post_lift["held"] = False
                    post_lift["wrist_held"] = False
                    post_lift["wrist_confirms_held"] = False
                    post_lift["override"] = "wrist_not_held_veto"
                    grasp_reason = (
                        "post-lift wrist vision: target still on table / not held in gripper "
                        "(head camera cannot override the wrist veto) "
                        f"(sensor said: {grasp_reason})"
                    )
                elif (
                    post_lift.get("held") is False
                    and post_lift.get("wrist_confirms_held")
                    and current_ma >= GRASP_CURRENT_MIN_MA
                    and not empty_closed
                    and not head_says_on_table
                ):
                    # cup_v13: the head camera looks down from above and can see the lifted
                    # cup overlapping the box/table. A confident wrist "held" plus a real
                    # holding current confirms the grasp despite that false negative.
                    post_lift["held"] = True
                    post_lift["override"] = "wrist_vision_and_holding_current"
                    grasp_reason = (
                        "post-lift wrist vision + holding current confirmed grasp "
                        "(head camera top-down false-negative ignored) "
                        f"(sensor said: {grasp_reason})"
                    )
                elif self._cup_v24_wrist_held_and_tray_gone(post_lift, wrist_cam):
                    # cup_v24: cup_v23 run 5. wrist_right clearly said held and the head
                    # model said the old tray spot was empty ("gone from tray"), but the
                    # pink-pixel check counted the lifted cup hanging into the bottom of
                    # the old spot and prepended "still on table". A clear wrist "held"
                    # plus a tray that is gone (pixel check or the model's own words)
                    # confirms the grasp. A clear wrist "not held" was already handled
                    # above? No: it is handled below, so check it here too.
                    if self._wrist_clearly_not_held((post_lift.get("views") or {}).get(wrist_cam)):
                        grasp_detected = False
                        post_lift["held"] = False
                        post_lift["override"] = "wrist_not_held_veto"
                        grasp_reason = (
                            "post-lift wrist vision: target still on table / not held in gripper "
                            "(head camera cannot override the wrist veto) "
                            f"(sensor said: {grasp_reason})"
                        )
                    else:
                        grasp_detected = True
                        post_lift["held"] = True
                        post_lift["override"] = "cup_v24_wrist_held_tray_gone"
                        grasp_reason = (
                            "post-lift wrist vision held + cup gone from tray spot "
                            "(head text veto ignored) "
                            f"(sensor said: {grasp_reason})"
                        )
                elif head_says_on_table or post_lift.get("head_held") is False:
                    # cup_v21: head camera "still on table" is a hard veto.
                    # Wrist vision and holding current must not turn this into a grasp.
                    grasp_detected = False
                    post_lift["held"] = False
                    post_lift["override"] = "head_still_on_table_veto"
                    grasp_reason = (
                        "post-lift head vision: target still on table, not held in gripper "
                        f"(sensor said: {grasp_reason})"
                    )
                elif self._wrist_clearly_not_held((post_lift.get("views") or {}).get(wrist_cam)):
                    # cup_v22: the active wrist camera has a hard veto. In cup_v21 the raised
                    # black arm hid the standing cup from the head camera ("gone from tray"),
                    # while wrist_right correctly said "still on table" (4/4 real runs right).
                    # The head camera must never turn a clear wrist "not held" into a grasp.
                    grasp_detected = False
                    post_lift["held"] = False
                    post_lift["override"] = "wrist_not_held_veto"
                    grasp_reason = (
                        "post-lift wrist vision: target still on table / not held in gripper "
                        "(head camera cannot override the wrist veto) "
                        f"(sensor said: {grasp_reason})"
                    )
                elif post_lift.get("head_held") is True:
                    # cup_v19/v21: the head camera confirms the cup is gone from the tray.
                    # A thin rim closes to tick ~1997, so the tick must not veto this.
                    # cup_v22: only when the wrist camera is not clearly "not held".
                    grasp_detected = True
                    post_lift["held"] = True
                    post_lift["override"] = "head_confirms_held"
                elif post_lift.get("held") is False:
                    grasp_detected = False
                    grasp_reason = (
                        "post-lift vision: target still on table, not held in gripper "
                        f"(sensor said: {grasp_reason})"
                    )

            if attempt == 1:
                _timings["hover_move_sec"] = hover_move_sec
                _timings["wrist_servo_sec"] = wrist_servo_sec
                _timings["wrist_vision_total_sec"] = round(_wrist_vision_sec, 3)
                _timings["descent_grip_lift_sec"] = descent_grip_lift_sec

            attempt_logs.append({
                "attempt": attempt,
                "style": style,
                "rim_shift": rim_shift,
                "coarse_xy": [round(coarse_x, 4), round(coarse_y, 4)],
                "final_xy": [round(cur_x, 4), round(cur_y, 4)],
                "z_descend_m": z_descend_m,
                "z_hover_m": round(z_hover_m, 4),
                "wrist_pitch_deg": {
                    "hover": (self._rim_hover_pitch_used if style == "rim" and getattr(self, "_rim_hover_pitch_used", None) is not None else hover_pitch),
                    "table": (getattr(self, "_rim_table_pitch_used", None) if style == "rim" and getattr(self, "_rim_hold_elevation", False) and getattr(self, "_rim_table_pitch_used", None) is not None else table_pitch),
                },
                "descent_path": descent_path if rim_vertical else None,
                "servo_log": list(servo_log),
                "gripper_open_tick": gripper_open_tick,
                "gripper_final_tick": grip_tick,
                "gripper_current_ma": current_ma,
                "grasp_detected": grasp_detected,
                "grasp_reason": grasp_reason,
                "post_lift_vision": post_lift,
                "transit_lift": transit_lift,
                "centered": centered,
                "servo_steps": len(servo_log),
                "timings_sec": {
                    "head_snap_sec": head_snap_sec,
                    "head_vision_sec": head_vision_sec,
                    "hover_move_sec": hover_move_sec,
                    "wrist_servo_sec": wrist_servo_sec,
                    "descent_grip_lift_sec": descent_grip_lift_sec,
                    "attempt_sec": round(time.monotonic() - _t_attempt, 3),
                },
            })

            summary = {
                "ok": True,
                "stage": "completed",
                "arm": chosen_arm,
                "target": target,
                "calibrated": is_calibrated,
                "coarse_xy": [round(coarse_x, 4), round(coarse_y, 4)],
                "final_xy": [round(cur_x, 4), round(cur_y, 4)],
                "z_table_m": z_table_m,
                "z_descend_m": z_descend_m,
                "z_hover_m": round(z_hover_m, 4),
                "centered": centered,
                "servo_steps": len(servo_log),
                "servo_log": servo_log,
                "grasp_detected": grasp_detected,
                "grasp_reason": grasp_reason,
                "gripper_final_tick": grip_tick,
                "gripper_current_ma": current_ma,
                "gripper_current_samples_ma": current_samples,
                "gripper_open_tick": gripper_open_tick,
                "gripper_open_target_tick": open_tick_target,
                "grasp_style_requested": grasp_style,
                "grasp_style_used": style,
                "head_calibration_pose": cal_head,
                "head_before": {str(k): v for k, v in head_before.items()},
                "head_locked": {str(k): v for k, v in head_locked.items()},
                "head_pose_source": self.calibration.head_pose_source,
                "head_lock_ok": head_lock_ok,
                "head_lock_attempts": head_lock_attempts,
                "wrist_pitch_deg": {
                    "hover": (self._rim_hover_pitch_used if style == "rim" and getattr(self, "_rim_hover_pitch_used", None) is not None else hover_pitch),
                    "table": (getattr(self, "_rim_table_pitch_used", None) if style == "rim" and getattr(self, "_rim_hold_elevation", False) and getattr(self, "_rim_table_pitch_used", None) is not None else table_pitch),
                },
                "wrist_roll_deg": getattr(self, "_grasp_roll", GRASP_WRIST_ROLL_DEG),
                "hover_ticks": hover_ticks,
                "post_lift_z_m": post_lift_z_m,
                "table_ticks": table_ticks,
            }

            if style == "rim":
                # Keep the uncompensated cup point so a retry does not add the tip offset twice.
                prev_rim_xy = tuple(rim_tip_reference) if rim_tip_reference is not None else (float(cur_x), float(cur_y))
                prev_rim_failed = not grasp_detected
            if grasp_detected:
                break
            if self.abort_event.is_set():
                raise InterruptedError("Grasp aborted by et_stop after empty close.")
            if style == "rim" and attempt <= max_retries:
                reach_miss = self._rim_honest_reach_miss(servo_log, cur_x, cur_y, z_descend_m, z_hover_m)
                if reach_miss is not None:
                    # cup_v26f: wrist alignment hitting the reach limit does not prove the
                    # cup itself is unreachable. Retract and re-detect with the head camera
                    # when that camera placed the cup inside the reachable envelope.
                    head_reach = (rim_shift or {}).get("reach") or {}
                    head_r = math.hypot(float(coarse_x), float(coarse_y))
                    head_reachable = (
                        not head_reach.get("pulled")
                        and not head_reach.get("refused")
                        and head_r <= self._rim_reach_limit_horiz(z_descend_m, z_hover_m)
                    )
                    if head_reachable:
                        reach_miss = dict(reach_miss)
                        reach_miss["message"] = (
                            f"wrist alignment reached the rim reach limit on attempt {attempt}; "
                            "retrying with a fresh head-camera detection."
                        )
                        reach_miss["retry_with_fresh_head_detection"] = True
                        attempt_logs[-1]["reach_retry"] = reach_miss
                    else:
                        stop_reason = reach_miss["message"].replace(
                            "reach abort after attempt 1", f"reach abort after attempt {attempt}"
                        )
                        attempt_logs[-1]["reach_abort"] = reach_miss
                        retry_reasons.append(f"attempt {attempt}: {grasp_reason}")
                        break
            if attempt <= max_retries:
                retry_reasons.append(f"attempt {attempt}: {grasp_reason}")
                # Release, open wide and retract to the ready/observe pose so the head camera
                # gets an unobstructed fresh view of a possibly shifted object.
                self.adapter.set_torque_limit(chosen_arm, 6, FULL_TORQUE)
                self._move_arm_interpolated(chosen_arm, {6: open_tick_target}, speed=0.55, hold_after=True, apply_hold_limit=False)
                self._gripper_state[chosen_arm] = "open"
                observe = dict(ARM_READY_POSE)
                observe[6] = open_tick_target
                self._move_arm_interpolated(chosen_arm, observe, speed=0.4, hold_after=True)
            else:
                retry_reasons.append(f"attempt {attempt}: {grasp_reason}")

        # cup_v25: place into the cupholder inside this call (no second MCP roundtrip,
        # no separate place.py), then park with torque off.
        placement = None
        if (
            place_target in ("cupholder", "cupholder_and_unload")
            and summary is not None
            and summary.get("grasp_detected")
            and not stop_reason
        ):
            _t_place = time.monotonic()
            # auto: place with the arm that actually executed the successful grasp.
            placing_arm = summary.get("arm") or chosen_arm
            self._last_grasp_arm = placing_arm
            placement = self._place_in_cupholder(placing_arm)
            placement["place_sec"] = round(time.monotonic() - _t_place, 3)
            summary["placement"] = placement
            if place_target == "cupholder_and_unload" and placement.get("ok"):
                unload_arm = "left" if placing_arm == "right" else "right"
                _t_unload = time.monotonic()
                unload = self.unload_cup_from_cupholder(
                    arm=unload_arm,
                    target=target,
                    max_retries=1,
                )
                unload["unload_sec"] = round(time.monotonic() - _t_unload, 3)
                summary["unload"] = unload

        parked_after_failure = False
        if summary is None or not summary.get("grasp_detected") or stop_reason:
            # Nothing held: park safely (arms folded, torque off) and report why.
            try:
                park_args_failed: Dict[str, Any] = {"speed": 0.35}
                if chosen_arm in ("left", "right"):
                    park_args_failed["arm"] = chosen_arm
                self._tool_park(park_args_failed)
                parked_after_failure = True
            except Exception:
                self._all_torque_off()

        _t_room = time.monotonic()
        room_cam_used = False
        room_camera_uid = None
        room_error = None
        if verify_with_room_cam and summary is not None and summary.get("grasp_detected"):
            try:
                room_snap = self.adapter.snap("room")
                saved_images["room"] = self._save_run_image(run_dir, "room.jpg", room_snap)
                room_cam_used = True
                room_camera_uid = room_snap.get("camera_uid")
            except Exception as exc:
                room_error = str(exc)
        _timings["room_cam_sec"] = round(time.monotonic() - _t_room, 3)
        _timings["total_sec"] = round(time.monotonic() - _t_grasp_start, 3)

        if summary is not None and placement is not None:
            summary["place_target"] = place_target
            if placement.get("ok"):
                summary["stage"] = "placed"
            else:
                summary["stage"] = "place_failed"
        elif summary is not None:
            summary["place_target"] = place_target
        if summary is None:
            summary = {
                "ok": False,
                "stage": "retry_stopped",
                "arm": chosen_arm,
                "target": target,
                "grasp_detected": False,
                "grasp_reason": stop_reason,
                "head_calibration_pose": cal_head,
            }
        if stop_reason:
            # Keep ok=True like the completed stage (callers check grasp_detected);
            # stage + stop_reason explain why the retry loop stopped early.
            summary["stage"] = "retry_stopped"
            summary["stop_reason"] = stop_reason
        elif not summary.get("grasp_detected"):
            summary["stage"] = "grasp_failed"
        summary.update({
            "timings_sec": _timings,
            "max_retries": max_retries,
            "attempts_used": attempts_used,
            "attempt_logs": attempt_logs,
            "retry_reason": retry_reasons,
            "parked_after_failure": parked_after_failure,
            "room_cam_used": room_cam_used,
            "room_camera_uid": room_camera_uid,
            "room_error": room_error,
            "run_dir": run_dir,
            "saved_images": saved_images,
            "eval_room_images": eval_room_images,
        })
        with open(os.path.join(run_dir, "telemetry.json"), "w", encoding="utf-8") as fh:
            json.dump({"head_locate": head_loc, **summary}, fh, indent=2, ensure_ascii=False)
        return summary

    def _tool_find_and_point(self, args: Dict[str, Any]) -> Dict[str, Any]:
        """Find a described object with the head camera + LiDAR, optionally approach safely, and point at it."""
        here = os.path.dirname(os.path.abspath(__file__))
        for cand in (here, os.path.expanduser("~")):
            if os.path.isfile(os.path.join(cand, "et_find_point.py")) and cand not in sys.path:
                sys.path.insert(0, cand)
        import et_find_point  # pure-stdlib sibling module
        try:
            res = et_find_point.find_and_point(self, args)
        except et_find_point.FindPointError as exc:
            raise SafetyViolation(str(exc))
        if isinstance(res, dict) and res.get("ok") is False and not res.get("aborted"):
            err = res.get("error") or "et_find_and_point fehlgeschlagen"
            raise SafetyViolation(str(err))
        if isinstance(res, dict) and res.get("aborted"):
            raise InterruptedError(str(res.get("error") or "Abgebrochen durch et_stop."))
        if self._motion_started is False and isinstance(res, dict):
            pass
        self._holding_pose = False
        return res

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

        # Read-only / non-motion fast tools
        fast_tools = {
            "et_status": self._tool_status,
            "et_snap": self._tool_snap,
            "et_locate_object": self._tool_locate_object,
            "et_calibration_status": self._tool_calibration_status,
            "et_calibrate_point": self._tool_calibrate_point,
            "et_save_waypoint": self._tool_save_waypoint,
            "et_localize": self._tool_localize,
            "et_map_start": self._tool_map_start,
            "et_map_stop": self._tool_map_stop,
            "et_map_status": self._tool_map_status,
        }
        if name in fast_tools:
            try:
                res = fast_tools[name](args)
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
            "et_grasp_object": self._tool_grasp_object,
            "et_drive": self._tool_drive,
            "et_go_home": self._tool_go_home,
            "et_go_to": self._tool_go_to,
            "et_find_and_point": self._tool_find_and_point,
        }
        handler = handlers.get(name)
        if handler is None:
            err = f"Unknown tool '{name}'."
            self._audit(name, args, False, err, (time.monotonic() - t0) * 1000.0)
            return {"ok": False, "error": err}

        with self._motion_lock:
            self.abort_event.clear()
            # Pause the auto-park watchdog while this command runs; it is re-armed afterwards
            # if a pose is still being held.
            self._cancel_watchdog()
            self._motion_started = False
            try:
                res = handler(args)
                if name != "et_park" and self._holding_pose:
                    self._arm_watchdog()
                if isinstance(res, dict):
                    res["holding_pose"] = bool(self._holding_pose)
                self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                return {"ok": True, "result": res}
            except SafetyViolation as exc:
                # A refusal before any servo write must not drop a pose that is being held.
                moved = self._motion_started
                if moved:
                    self._cancel_watchdog()
                    self._all_torque_off()
                elif self._holding_pose:
                    self._arm_watchdog()
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc)}
            except InterruptedError as exc:
                self._cancel_watchdog()
                self._all_torque_off()
                self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                return {"ok": False, "error": str(exc), "result": {"aborted": True}}
            except Exception as exc:
                self._cancel_watchdog()
                self._all_torque_off()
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
