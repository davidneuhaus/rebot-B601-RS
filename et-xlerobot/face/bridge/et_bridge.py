#!/usr/bin/env python3
"""
E.T. (XLeRobot 0.4.0) Local WebSocket Bridge for the Galaxy A15 AMOLED Face App.

Listens on ws://0.0.0.0:8765 and executes robot gestures sent by the browser app:
  {"type": "action", "action": "wave" | "wave_left" | "wave_both" | "raise_right_arm" | "raise_left_arm"
                                   | "nod" | "shake_head" | "look_around" | "happy_dance" | "park"
                                   | "hold_object" | "release_object" | "high_five" | "fist_bump"
                                   | "rock_paper_scissors" | "shrug" | "bow" | "clap"
                                   | "point_left" | "point_right"}

Gesture policy (since 24.12.2026):
  * Every gesture except "park" first reads the ACTUAL current position of each servo it will
    touch (start_pos) and moves relative to it; at the end it returns exactly to start_pos and
    waits (polling) until the servos are back before torque is switched off.
  * Single-arm isolation: wave / raise_right_arm only touch the right board, wave_left /
    raise_left_arm only the left board. Head gestures only touch head IDs 7 & 8.
  * Left and right arm joints 2, 3, 5 move with the SAME sign (verified in et_breakfast_show.py:
    j2=+ lifts, j3=- unfolds, both arms).

Uses zero-install Python stdlib termios/fcntl for Feetech STS3215 servos at 1,000,000 baud
on macOS (IOSSIOSPEED 0x80045402 with 4-byte arg, fallback 0x80085402 with 8-byte arg)
and a minimal RFC-6455 WebSocket server (no pip packages needed!).

Before every physical gesture the supply voltage (reg 62) is checked on each board the
gesture uses. Missing ports / no response / < 9.0 V -> no servo is moved, error ack is sent.

Usage:
  python3 et_bridge.py                  # Real hardware mode
  python3 et_bridge.py --sim            # Simulation mode (no hardware required)
  python3 et_bridge.py --check-voltage  # Read-only: print ports + voltage, never moves a servo
  python3 et_bridge.py --host 0.0.0.0 --port 8765
"""

import argparse
import asyncio
import base64
import fcntl
import hashlib
import json
import os
import random
import select
import struct
import subprocess
import sys
import tempfile
import urllib.error
import urllib.request
import termios
import threading
import time

# Verified XLeRobot 0.4.0 ports & constants
LEFT_PORT = "/dev/cu.usbmodem5B790144191"   # Left arm IDs 1..6, Head pan=7 tilt=8
RIGHT_PORT = "/dev/cu.usbmodem5C940864321"  # Right arm IDs 1..6, Wheels IDs 9..10

# macOS ioctl for custom baud rate. 0x80045402 (_IOW('T',2,4-byte)) worked on SH-0000-0223;
# 0x80085402 is the 8-byte speed_t variant.
IOSSIOSPEED_CANDIDATES = ((0x80045402, "I"), (0x80085402, "Q"))
BAUD_RATE = 1_000_000

POS_MIN = 200
POS_MAX = 3900

MIN_VOLTAGE = 9.0  # Volts; below -> refuse to move
RPS_HOLD_TORQUE_LIMIT = 650  # Gentle holding torque while E.T. holds RPS hand up
RPS_HOLD_TIMEOUT_SEC = 30.0  # Auto-park safety watchdog timeout
DEFAULT_MCP_URL = "wss://et-mcp.david-neuhaus.workers.dev/ws/bridge"
DEFAULT_MCP_TOKEN_FILE = os.path.expanduser("~/.et_mcp_bridge_token")

# Verified safe folded rest poses
ARM_REST = {1: 2048, 2: 1526, 3: 3051, 4: 2209, 5: 2001, 6: 2053}
HEAD_REST = {7: 2048, 8: 2048}

# STS3215 registers
REG_TORQUE_ENABLE = 40
REG_ACCELERATION = 41
REG_GOAL_POSITION = 42
REG_GOAL_SPEED = 46
REG_TORQUE_LIMIT = 48
REG_PRESENT_POSITION = 56
REG_PRESENT_VOLTAGE = 62
REG_PRESENT_CURRENT = 69      # 2 bytes LE, magnitude = raw & 0x7FFF, 1 unit = 6.5 mA

GENTLE_ACC = 20  # STS3215 acceleration units (gentle ramp)

POWER_HINT = "Bitte den Power-Knopf der Anker SOLIX C300 ca. 3 Sekunden halten und pruefen, ob E.T. eingeschaltet ist."

# Which boards each gesture uses (single-arm isolation: never open the other arm's board)
ACTION_BOARDS = {
    "wave": ("right",),                 # right arm only
    "wave_left": ("left",),             # left arm only
    "wave_both": ("left", "right"),
    "raise_right_arm": ("right",),
    "raise_left_arm": ("left",),
    "nod": ("left",),
    "shake_head": ("left",),
    "look_around": ("left",),
    "happy_dance": ("left", "right"),
    "park": ("left", "right"),
    # Paket 1: Hand & Soft-Grip (right arm + right gripper)
    "hold_object": ("right",),
    "release_object": ("right",),
    "high_five": ("right",),
    "fist_bump": ("right",),
    # Paket 2: Games & expressive gestures
    "rock_paper_scissors": ("right",),
    "shrug": ("left", "right"),
    "bow": ("left", "right"),
    "clap": ("left", "right"),
    "point_left": ("left",),
    "point_right": ("right",),      # head is on the left board; opened separately, see HEAD_ACTIONS
}

# Which servos each gesture touches: {side: (ids...)} -- start positions are read for exactly these
ACTION_SERVOS = {
    "wave": {"right": (2, 3, 4, 5)},
    "wave_left": {"left": (2, 3, 4, 5)},
    "wave_both": {"left": (2, 3, 4, 5), "right": (2, 3, 4, 5)},
    "raise_right_arm": {"right": (2, 3)},
    "raise_left_arm": {"left": (2, 3)},
    "nod": {"left": (8,)},
    "shake_head": {"left": (7,)},
    "look_around": {"left": (7, 8)},
    "happy_dance": {"left": (2, 3, 4, 5, 7, 8), "right": (2, 3, 4, 5)},
    "park": {"left": (1, 2, 3, 4, 5, 6, 7, 8), "right": (1, 2, 3, 4, 5, 6)},
    "hold_object": {"right": (1, 2, 3, 4, 5, 6)},
    "release_object": {"right": (1, 2, 3, 4, 5, 6)},
    "high_five": {"right": (1, 2, 3, 4, 5, 6)},
    "fist_bump": {"right": (1, 2, 3, 4, 5, 6)},
    "rock_paper_scissors": {"right": (1, 2, 3, 4, 5, 6)},
    "shrug": {"left": (1, 2, 3, 4, 5, 7, 8), "right": (1, 2, 3, 4, 5)},
    "bow": {"left": (1, 2, 3, 4, 5, 7, 8), "right": (1, 2, 3, 4, 5)},
    "clap": {"left": (1, 2, 3, 4, 5), "right": (1, 2, 3, 4, 5)},
    "point_left": {"left": (1, 2, 3, 4, 5, 6, 7, 8)},
    "point_right": {"left": (7, 8), "right": (1, 2, 3, 4, 5, 6)},
}

# Actions that move the head although the head board is not implied by the arm side alone.
# point_right uses the right arm, but the head (IDs 7 & 8) sits on the left board.
HEAD_ACTIONS = {"point_right"}

# Gripper (ID 6): higher ticks = OPEN (verified, et_breakfast_show GRIP_OPEN_DELTA = +500)
GRIP_OPEN = 2720
GRIP_CLOSED = 2000
GRIP_HALF = 2380          # scissors
GRIP_REST = 2051
GRIP_SOFT_LIMIT = 380     # reg 48 while softly holding
GRIP_FULL_LIMIT = 1000
CURRENT_UNIT_MA = 6.5
SOFT_CONTACT_MA = 140.0   # stop closing when present current reaches this

# Base yaw (ID 1). Breakfast-show "Tadaa, Arme auf" opens the arms OUTWARD with
# left j1=+350 and right j1=-350, so OUTWARD is left +, right -, and INWARD (clap) is the opposite.
YAW_OUT_LEFT = +1
YAW_OUT_RIGHT = -1

HEAD_PAN_CENTER = 2048
HEAD_TILT_CENTER = 1850
HEAD_PAN_MIN, HEAD_PAN_MAX = 1200, 2900
HEAD_TILT_MIN, HEAD_TILT_MAX = 1550, 2250

# Forward presentation pose, relative to the verified folded start
# folded {2: 840, 3: 3052, 4: 2175, 5: 1022} -> ready {2: 1450, 3: 2450, 4: 2048, 5: 2048}
FWD_ID2_DELTA = 610
FWD_ID3_DELTA = -600
PRESENT_ID4 = 2048
PRESENT_ID5 = 2048

RPS_CHOICES = ("Stein", "Schere", "Papier")

# Arm lift / wave offsets (same sign on both arms, see et_breakfast_show.py)
LIFT_ID2_DELTA = 750      # bigger shoulder lift: ID2 increases
LIFT_ID2_MIN = 1700       # ... at least up to this absolute value (folded rest has ID2 ~= 850)
UNFOLD_ID3_DELTA = -650   # fuller elbow unfold: ID3 decreases
WAVE_ID5_AMP = 380        # lively forearm/wrist wave amplitude around start
WAVE_ID4_AMP = 160        # subtle wrist/elbow pitch during waving

# Head tilt (ID 8) -- CONFIRMED ON REAL HARDWARE by David's photos (24.12.2026 11:5x):
#   LOWER ticks (-) = TILT UP (look forward / up at people), HIGHER ticks (+) = TILT DOWN.
#   Commanding 2610 (+560) pitched the camera ~90 deg straight down onto the phone/tray.
# Rest (~2050) looks forward and slightly down.
HEAD_EYE_UP_DELTA = 200     # eye-level / straight ahead: start - 200
HEAD_UP_EXTRA = 170        # "Oben": look a bit up at faces/room: eye-level - 170
HEAD_DOWN_DELTA = 130      # "Unten": slightly down toward table/hands, still seeing the room
HEAD_DANCE_UP_DELTA = 180  # happy dance: head up
HEAD_DANCE_DOWN_DELTA = 70 # happy dance: head bob slightly down
# Head pan (ID 7), verified in et_breakfast_show.py: NEGATIVE = left, POSITIVE = right
SEE_PAN_DELTA = 520
CAM_HELPER_VERSION = "v5-d415-uvc-enhance"
CAMERA_CONFIG_PATH = os.path.expanduser("~/.et_camera.json")
D415_UVC_BIN = "/tmp/et_d415_uvc"

# Built-in E.T. head USB camera fallback (old USB2.0_CAM1 on hub); D415 preferred when connected
DEFAULT_CAMERA_UID = "0x11100005a39230"
D415_DEFAULT_UID = "0x20000080860ad3"
BUILTIN_MACBOOK_CAM_UID = "6C707041-05AC-0011-0002-000000000001"
CAMERA_ROLES = ("head", "wrist_left", "wrist_right", "room")


def load_camera_config(path: str = None) -> dict:
    """Load ~/.et_camera.json (head camera preference, rotate_180, exposure, mount, depth)."""
    p = path or CAMERA_CONFIG_PATH
    try:
        with open(p, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            return data
    except Exception:
        pass
    return {}


def _is_realsense_cam(cam: dict) -> bool:
    name = (cam.get("name") or "").lower()
    model = (cam.get("model_id") or "").lower()
    uid = (cam.get("uid") or "").lower()
    return ("realsense" in name) or ("vendorid_32902" in model and "productid_2771" in model) or ("80860ad3" in uid)


def parse_system_profiler_cameras(text: str) -> list:
    """Parse `system_profiler SPCameraDataType` output into a list of camera dicts.

    Supports both English and German macOS labels (Model ID / Modell-ID, Unique ID / Eindeutige ID).
    """
    cameras = []
    cur = None
    for raw_line in (text or "").splitlines():
        line = raw_line.rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        # Top-level section header like "Camera:" or "Kamera:"
        if indent == 0 and stripped.endswith(":"):
            continue
        # Camera name header (typically indent 4, ends with ":")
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


def _is_et_usb_cam(cam: dict) -> bool:
    name = (cam.get("name") or "").lower()
    model = (cam.get("model_id") or "").lower()
    return ("usb2.0_cam1" in name) or ("vendorid_1443" in model and "productid_37424" in model)


def _is_builtin_or_virtual_cam(cam: dict) -> bool:
    name = (cam.get("name") or "").lower()
    model = (cam.get("model_id") or "").lower()
    uid = (cam.get("uid") or "").upper()
    if uid == BUILTIN_MACBOOK_CAM_UID or uid.startswith("6C707041-05AC-"):
        return True
    for kw in ("macbook", "facetime", "appleh13", "continuity", "iphone", "ipad", "desk view", "schreibtischansicht", "obs ", "virtual"):
        if kw in name or kw in model:
            return True
    return False


def _uid_sort_key(cam: dict):
    uid = (cam.get("uid") or "").strip().lower()
    try:
        return (0, int(uid, 16), uid)
    except ValueError:
        return (1, 0, uid)


def discover_cameras(profiler_output: str = None, overrides: dict = None) -> dict:
    """Auto-discover E.T.'s 4 cameras (head, wrist_left, wrist_right, room).

    Returns {"uids": {role: uid_or_None}, "details": {role: cam_dict}, "all": [...]}.
    """
    if profiler_output is None:
        try:
            res = subprocess.run(
                ["/usr/sbin/system_profiler", "SPCameraDataType"],
                capture_output=True, text=True, timeout=8,
            )
            profiler_output = res.stdout or ""
        except Exception:
            profiler_output = ""

    cam_cfg = load_camera_config()
    cams = parse_system_profiler_cameras(profiler_output)
    rs_cams = sorted([c for c in cams if _is_realsense_cam(c)], key=_uid_sort_key)
    et_cams = sorted([c for c in cams if _is_et_usb_cam(c)], key=_uid_sort_key)
    other_cams = [c for c in cams if not _is_et_usb_cam(c) and not _is_realsense_cam(c)]

    uids = {role: None for role in CAMERA_ROLES}
    details = {}

    # Prefer Intel RealSense D415 as head camera when present (unless config disables it)
    prefer_rs = str(cam_cfg.get("head_preferred", "realsense_d415")).lower() in ("realsense_d415", "realsense", "d415", "auto")
    cfg_head_uid = str(cam_cfg.get("head_uid") or "").strip()
    matched_rs = None
    if prefer_rs and rs_cams:
        matched_rs = next((c for c in rs_cams if c.get("uid") == cfg_head_uid), None) or rs_cams[0]

    if matched_rs is not None:
        uids["head"] = matched_rs["uid"]
        details["head"] = {**matched_rs, "source": "realsense_d415"}
        # Remaining USB2.0_CAM1 cameras are the wrist cameras (2 when old head cam is unplugged,
        # or take the two highest UIDs if all 3 USB2.0_CAM1 cams are still plugged in).
        wrist_cams = et_cams[-2:] if len(et_cams) >= 2 else et_cams
        if len(wrist_cams) >= 1:
            uids["wrist_left"] = wrist_cams[0]["uid"]
            details["wrist_left"] = wrist_cams[0]
        if len(wrist_cams) >= 2:
            uids["wrist_right"] = wrist_cams[1]["uid"]
            details["wrist_right"] = wrist_cams[1]
    else:
        # Fallback: 3x USB2.0_CAM1 sorted by Unique ID: lowest=head, middle=wrist_left, highest=wrist_right
        if len(et_cams) >= 1:
            uids["head"] = et_cams[0]["uid"]
            details["head"] = et_cams[0]
        if len(et_cams) >= 2:
            uids["wrist_left"] = et_cams[1]["uid"]
            details["wrist_left"] = et_cams[1]
        if len(et_cams) >= 3:
            uids["wrist_right"] = et_cams[2]["uid"]
            details["wrist_right"] = et_cams[2]

    # Room camera: prefer the Logitech C920 by name (UID changes with the USB port,
    # e.g. 0x1120000046d08e5 -> 0x3120000046d08e5), then any other external USB webcam,
    # and only then the built-in MacBook camera.
    def _is_logitech_c920(cam: dict) -> bool:
        blob = " ".join([
            str(cam.get("name") or ""),
            str(cam.get("model_id") or ""),
            str(cam.get("uid") or ""),
        ]).lower()
        return ("c920" in blob) or ("logitech" in blob) or ("046d08e5" in blob) or (
            "vendorid_1133" in blob and "productid_2277" in blob
        )
    external_cams = [c for c in other_cams if not _is_builtin_or_virtual_cam(c)]
    logitech_cams = [c for c in external_cams if _is_logitech_c920(c)]
    if logitech_cams:
        external_cams = logitech_cams + [c for c in external_cams if c not in logitech_cams]
    builtin_cams = [
        c for c in other_cams
        if (c.get("uid", "").upper() == BUILTIN_MACBOOK_CAM_UID)
        or ("macbook" in (c.get("name") or "").lower())
        or ("facetime" in (c.get("name") or "").lower())
    ]
    if external_cams:
        uids["room"] = external_cams[0]["uid"]
        details["room"] = {**external_cams[0], "source": "external_usb"}
    elif builtin_cams:
        uids["room"] = builtin_cams[0]["uid"]
        details["room"] = {**builtin_cams[0], "source": "builtin_macbook"}
    elif other_cams:
        uids["room"] = other_cams[0]["uid"]
        details["room"] = {**other_cams[0], "source": "other"}

    # Apply explicit CLI overrides when provided (ignore empty or "auto")
    for role, val in (overrides or {}).items():
        if role in CAMERA_ROLES and val and str(val).strip().lower() != "auto":
            uids[role] = str(val).strip()
            details[role] = {"name": f"override:{role}", "model_id": "", "uid": uids[role], "source": "override"}

    return {"uids": uids, "details": details, "all": cams}
CAM_SNAP_BIN = "/tmp/et_cam_snap"

# Tiny 1x1 JPEG for --sim mode
SIM_DUMMY_JPEG_B64 = (
    "/9j/4AAQSkZJRgABAQEASABIAAD/2wBDAP////////////////////////////////////////////"
    "//////////////////////////////////////////wgALCAABAAEBAREA/8QAFAABAAAAAAAAAAAA"
    "AAAAAAAACf/aAAgBAQAAAABT/9k="
)

SWIFT_CAM_SOURCE = r'''
import AVFoundation
import CoreImage
import ImageIO
import Foundation

let args = CommandLine.arguments
guard args.count >= 3 else {
    fputs("Usage: et_cam_snap <uid_or_auto> <out_jpg_path>\n", stderr)
    exit(2)
}
let wantedUid = args[1]
let outPath = args[2]

let status = AVCaptureDevice.authorizationStatus(for: .video)
guard status == .authorized else {
    fputs("CAMERA_AUTH_DENIED:\(status.rawValue)\n", stderr)
    exit(3)
}

let discovery = AVCaptureDevice.DiscoverySession(
    deviceTypes: [.external, .builtInWideAngleCamera],
    mediaType: .video,
    position: .unspecified
)

var chosen: AVCaptureDevice? = nil
if wantedUid != "auto" && !wantedUid.isEmpty {
    chosen = discovery.devices.first(where: { $0.uniqueID == wantedUid })
}
if chosen == nil && (wantedUid == "auto" || wantedUid.isEmpty) {
    // Only in explicit "auto" mode fall back to any USB camera; otherwise fail loudly
    // instead of silently using a wrist camera.
    chosen = discovery.devices.first(where: { $0.localizedName.contains("USB2.0_CAM1") || $0.uniqueID.hasPrefix("0x") })
}
guard let dev = chosen else {
    fputs("CAMERA_NOT_FOUND\n", stderr)
    exit(4)
}

final class Snapper: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    let sem = DispatchSemaphore(value: 0)
    var frames = 0
    var saved = false
    let outPath: String
    init(_ outPath: String) { self.outPath = outPath }
    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        frames += 1
        if frames < 12 || saved { return }
        guard let imgBuf = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let env = ProcessInfo.processInfo.environment
        let rot180 = env["ET_CAM_ROTATE_180"] == "1"
        let enhance = env["ET_CAM_ENHANCE"] == "1"
        let shadowAmt = Double(env["ET_CAM_SHADOW"] ?? "") ?? 0.72
        let hiAmt = Double(env["ET_CAM_HIGHLIGHT"] ?? "") ?? 0.78
        let targetLuma = Double(env["ET_CAM_TARGET_LUMA"] ?? "") ?? 100.0
        var ci = CIImage(cvPixelBuffer: imgBuf)
        if rot180 { ci = ci.oriented(.down) }
        let scale = min(1.0, 1024.0 / ci.extent.width)
        if scale < 1.0 { ci = ci.transformed(by: CGAffineTransform(scaleX: scale, y: scale)) }
        let ctx = CIContext()
        if enhance {
            if let avgF = CIFilter(name: "CIAreaAverage", parameters: [kCIInputImageKey: ci, kCIInputExtentKey: CIVector(cgRect: ci.extent)]),
               let avgOut = avgF.outputImage {
                var px = [UInt8](repeating: 0, count: 4)
                ctx.render(avgOut, toBitmap: &px, rowBytes: 4, bounds: CGRect(x: 0, y: 0, width: 1, height: 1), format: .RGBA8, colorSpace: CGColorSpaceCreateDeviceRGB())
                let meanLuma = 0.299 * Double(px[0]) + 0.587 * Double(px[1]) + 0.114 * Double(px[2])
                if meanLuma < targetLuma {
                    if let hs = CIFilter(name: "CIHighlightShadowAdjust", parameters: [
                        kCIInputImageKey: ci,
                        "inputShadowAmount": shadowAmt,
                        "inputHighlightAmount": hiAmt
                    ]), let hsOut = hs.outputImage { ci = hsOut }
                    let gammaPower = max(0.62, min(0.95, meanLuma / max(60.0, targetLuma)))
                    if let gm = CIFilter(name: "CIGammaAdjust", parameters: [
                        kCIInputImageKey: ci,
                        "inputPower": gammaPower
                    ]), let gmOut = gm.outputImage { ci = gmOut }
                    if let cc = CIFilter(name: "CIColorControls", parameters: [
                        kCIInputImageKey: ci,
                        kCIInputContrastKey: 1.06
                    ]), let ccOut = cc.outputImage { ci = ccOut }
                }
            }
        }
        guard let cg = ctx.createCGImage(ci, from: ci.extent) else { return }
        let url = URL(fileURLWithPath: outPath) as CFURL
        guard let dest = CGImageDestinationCreateWithURL(url, "public.jpeg" as CFString, 1, nil) else { return }
        let opts: [CFString: Any] = [kCGImageDestinationLossyCompressionQuality: 0.88]
        CGImageDestinationAddImage(dest, cg, opts as CFDictionary)
        if CGImageDestinationFinalize(dest) {
            saved = true
            sem.signal()
        }
    }
}

let session = AVCaptureSession()
if session.canSetSessionPreset(.hd1280x720) {
    session.sessionPreset = .hd1280x720
} else if session.canSetSessionPreset(.high) {
    session.sessionPreset = .high
} else {
    session.sessionPreset = .vga640x480
}
do {
    let input = try AVCaptureDeviceInput(device: dev)
    if session.canAddInput(input) { session.addInput(input) }
    let output = AVCaptureVideoDataOutput()
    let snapper = Snapper(outPath)
    let q = DispatchQueue(label: "et.cam.snap")
    output.setSampleBufferDelegate(snapper, queue: q)
    if session.canAddOutput(output) { session.addOutput(output) }
    session.startRunning()
    let waitRes = snapper.sem.wait(timeout: .now() + 4.5)
    session.stopRunning()
    if waitRes == .success {
        print("OK:\(dev.uniqueID)")
        exit(0)
    } else {
        fputs("CAMERA_TIMEOUT\n", stderr)
        exit(5)
    }
} catch {
    fputs("CAMERA_ERROR:\(error)\n", stderr)
    exit(6)
}
'''

RETURN_SPEED = 320
RETURN_TOLERANCE = 35     # ticks
RETURN_TIMEOUT = 3.0      # seconds
RETURN_POLL = 0.1
RETURN_SETTLE = 0.2


def clamp_pos(val: int) -> int:
    return max(POS_MIN, min(POS_MAX, int(val)))


class PortError(Exception):
    pass


class PowerError(Exception):
    pass


class FeetechBus:
    """Zero-install macOS termios/fcntl serial driver for Feetech STS3215 servos."""

    def __init__(self, port: str, name: str, sim: bool = False):
        self.port = port
        self.name = name
        self.sim = sim
        self.fd = None
        self.baud_ioctl = None
        # Simulation state (never touches serial hardware)
        self.sim_pos = {}
        self.sim_torque = {}
        self.sim_limit = {}
        self.sim_goal = {}
        self.sim_wheel = {}
        self.sim_current_ma = 0.0
        self.sim_writes = []
        # Optional LiDAR collision-stop hook (set by ETRobotController for the right board).
        self.wheel_guard = None
        self.wheel_cmd = {9: 0, 10: 0}
        self.last_collision = None

    @property
    def is_open(self) -> bool:
        return self.sim or self.fd is not None

    def open(self):
        if self.sim or self.fd is not None:
            return
        if not os.path.exists(self.port):
            raise PortError(f"{self.name}: Port {self.port} nicht gefunden (USB-Kabel / Board pruefen).")
        try:
            fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            raise PortError(f"{self.name}: Port {self.port} konnte nicht geoeffnet werden: {e}")
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0  # iflag
            attrs[1] = 0  # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
            attrs[3] = 0  # lflag
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 1
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            errors = []
            for req, fmt in IOSSIOSPEED_CANDIDATES:
                try:
                    fcntl.ioctl(fd, req, struct.pack(fmt, BAUD_RATE))
                    self.baud_ioctl = hex(req)
                    break
                except (OSError, ValueError) as e:
                    errors.append(f"{hex(req)}/{fmt}: {e}")
            else:
                raise PortError(f"{self.name}: 1.000.000 Baud konnte nicht gesetzt werden ({'; '.join(errors)})")
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None

    def _packet(self, servo_id: int, instruction: int, params: bytes) -> bytes:
        length = len(params) + 2
        body = bytes([servo_id, length, instruction]) + params
        checksum = (~sum(body)) & 0xFF
        return b"\xFF\xFF" + body + bytes([checksum])

    def write_bytes(self, servo_id: int, reg: int, data: bytes):
        if (
            self.wheel_guard is not None
            and reg == REG_GOAL_SPEED
            and servo_id in (9, 10)
            and len(data) >= 2
        ):
            data = self._guard_wheel_write(servo_id, data)
        if self.sim:
            self._sim_write(servo_id, reg, data)
            return
        if self.fd is None:
            return
        pkt = self._packet(servo_id, 0x03, bytes([reg]) + data)
        try:
            os.write(self.fd, pkt)
        except OSError:
            return
        time.sleep(0.003)

    def read_bytes(self, servo_id: int, reg: int, n: int, timeout: float = 0.08):
        """READ (0x02) n bytes from reg. Returns bytes or None if no valid reply."""
        if self.sim:
            return self._sim_read(servo_id, reg, n)
        if self.fd is None:
            return None
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
            os.write(self.fd, self._packet(servo_id, 0x02, bytes([reg, n])))
        except OSError:
            return None
        buf = b""
        deadline = time.time() + timeout
        want = 6 + n  # FF FF ID LEN ERR data[n] CHK
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], max(0.0, deadline - time.time()))
            if r:
                try:
                    chunk = os.read(self.fd, 64)
                except (BlockingIOError, OSError):
                    chunk = b""
                buf += chunk
            # Scan for a status packet (skip a possible echoed request packet)
            i = 0
            while True:
                i = buf.find(b"\xFF\xFF", i)
                if i < 0 or len(buf) - i < 4:
                    break
                pid, ln = buf[i + 2], buf[i + 3]
                total = ln + 4
                if pid == servo_id and ln == n + 2:
                    if len(buf) - i < total:
                        break  # wait for rest
                    pkt = buf[i:i + total]
                    if ((~sum(pkt[2:-1])) & 0xFF) == pkt[-1]:
                        return pkt[5:5 + n]
                i += 2
            if len(buf) >= want + 8 and time.time() > deadline:
                break
        return None

    def _sim_default_pos(self, servo_id: int) -> int:
        folded = {1: 2049, 2: 840, 3: 3052, 4: 2175, 5: 1022, 6: 2051, 7: 2048, 8: 1850}
        return folded.get(servo_id, 2048)

    def _guard_wheel_write(self, servo_id: int, data: bytes) -> bytes:
        """Zero both wheels if the LiDAR sees an obstacle in the active travel cone."""
        try:
            raw = struct.unpack("<H", data[:2])[0]
            signed = decode_wheel_raw(raw)
            self.wheel_cmd[servo_id] = signed
            if signed == 0:
                return data
            decision = self.wheel_guard(self.wheel_cmd.get(9, 0), self.wheel_cmd.get(10, 0))
            if decision.get("collision_stopped"):
                self.last_collision = decision
                self.wheel_cmd[9] = 0
                self.wheel_cmd[10] = 0
                print(
                    f"[ET-Bridge] LiDAR collision stop: obstacle {decision.get('obstacle_m')} m "
                    f"({decision.get('motion')}) -> wheels 0, 0",
                    flush=True,
                )
                return struct.pack("<H", 0) + data[2:]
        except Exception:
            return data
        return data

    def _sim_write(self, servo_id: int, reg: int, data: bytes):
        self.sim_writes.append((servo_id, reg, bytes(data)))
        if reg == REG_GOAL_POSITION and len(data) >= 2:
            pos = struct.unpack("<H", data[:2])[0] & 0x0FFF
            self.sim_goal[servo_id] = pos
            self.sim_pos[servo_id] = pos
        elif reg == REG_TORQUE_ENABLE and data:
            self.sim_torque[servo_id] = 1 if data[0] else 0
        elif reg == REG_TORQUE_LIMIT and data:
            self.sim_limit[servo_id] = struct.unpack("<H", data[:2])[0] if len(data) >= 2 else data[0]
        elif reg == REG_GOAL_SPEED and len(data) >= 2:
            self.sim_wheel[servo_id] = struct.unpack("<H", data[:2])[0]

    def _sim_read(self, servo_id: int, reg: int, n: int):
        if reg == REG_PRESENT_VOLTAGE:
            return bytes([120])  # 12.0 V
        if reg == REG_PRESENT_POSITION:
            pos = self.sim_pos.get(servo_id, self._sim_default_pos(servo_id))
            return struct.pack("<H", int(pos) & 0x0FFF)
        if reg == REG_PRESENT_CURRENT:
            raw = int(round(self.sim_current_ma / CURRENT_UNIT_MA)) & 0x7FFF
            return struct.pack("<H", raw)
        if reg == REG_TORQUE_ENABLE:
            return bytes([self.sim_torque.get(servo_id, 0)])
        if reg == REG_TORQUE_LIMIT:
            return struct.pack("<H", self.sim_limit.get(servo_id, GRIP_FULL_LIMIT))
        return bytes(n)

    def set_torque_limit(self, servo_id: int, limit: int):
        self.write_bytes(servo_id, REG_TORQUE_LIMIT, struct.pack("<H", int(limit)))

    def read_current_ma(self, servo_id: int):
        data = self.read_bytes(servo_id, REG_PRESENT_CURRENT, 2)
        if data and len(data) == 2:
            return (struct.unpack("<H", data)[0] & 0x7FFF) * CURRENT_UNIT_MA
        return None

    def read_voltage(self, servo_id: int):
        for _ in range(2):
            data = self.read_bytes(servo_id, REG_PRESENT_VOLTAGE, 1)
            if data:
                return data[0] / 10.0
        return None

    def set_torque(self, servo_id: int, enable: bool):
        self.write_bytes(servo_id, REG_TORQUE_ENABLE, bytes([1 if enable else 0]))

    def move_to(self, servo_id: int, position: int, speed: int = 400):
        pos = clamp_pos(position)
        spd = max(50, min(1500, int(speed)))
        payload = struct.pack("<HHH", pos, 0, spd)
        self.write_bytes(servo_id, REG_GOAL_POSITION, payload)

    def read_position(self, servo_id: int):
        for _ in range(2):
            data = self.read_bytes(servo_id, REG_PRESENT_POSITION, 2)
            if data and len(data) == 2:
                return struct.unpack("<H", data)[0] & 0x0FFF
        return None

    def prepare_position_servo(self, servo_id: int):
        """Set goal = current position (no jump), gentle acceleration, then torque on."""
        cur = self.read_position(servo_id)
        if cur is not None:
            self.write_bytes(servo_id, REG_GOAL_POSITION, struct.pack("<HHH", cur, 0, 300))
        self.write_bytes(servo_id, REG_ACCELERATION, bytes([GENTLE_ACC]))
        self.set_torque(servo_id, True)

    def stop_wheel(self, servo_id: int):
        self.write_bytes(servo_id, REG_GOAL_SPEED, struct.pack("<H", 0))
        self.set_torque(servo_id, False)


# ---------------------------------------------------------------------------
# LD19 LiDAR Phase 1 (optional, lazy). No LiDAR / missing module => no effect.
# ---------------------------------------------------------------------------
_ET_LIDAR = None
_ET_LIDAR_TRIED = False
_ET_LIDAR_LOCK = threading.Lock()
LIDAR_WATCH_MAX_AGE_SEC = 1.0


def _load_et_lidar():
    """Import et_lidar from this folder, ~/ or the repo et-xlerobot folder. None if unavailable."""
    global _ET_LIDAR, _ET_LIDAR_TRIED
    with _ET_LIDAR_LOCK:
        if _ET_LIDAR_TRIED:
            return _ET_LIDAR
        _ET_LIDAR_TRIED = True
        here = os.path.dirname(os.path.abspath(__file__))
        for cand in (here, os.path.expanduser("~"), os.path.abspath(os.path.join(here, "..", ".."))):
            if os.path.isfile(os.path.join(cand, "et_lidar.py")) and cand not in sys.path:
                sys.path.insert(0, cand)
        try:
            import et_lidar  # noqa: F401  (pure stdlib)
            _ET_LIDAR = et_lidar
        except Exception as exc:
            print(f"[ET-Bridge] LiDAR module unavailable ({exc!r}) - collision stop inactive", flush=True)
            _ET_LIDAR = None
        return _ET_LIDAR


def lidar_status_summary() -> dict:
    mod = _load_et_lidar()
    if mod is None:
        return {"connected": False, "available": False, "collision_stop_enabled": False}
    try:
        summary = dict(mod.lidar_status_summary())
        summary["available"] = True
        return summary
    except Exception as exc:
        return {"connected": False, "available": True, "error": repr(exc)}


def attach_lidar_status(response):
    """Add a 'lidar' summary to an et_status response (top level and inside result)."""
    try:
        summary = lidar_status_summary()
        if isinstance(response, dict):
            response["lidar"] = summary
            if isinstance(response.get("result"), dict):
                response["result"]["lidar"] = summary
    except Exception:
        pass
    return response


LIDAR_HTTP_HOST = "127.0.0.1"
LIDAR_HTTP_PORT = 8767
LIDAR_CONFIG_KEYS = (
    "yaw_offset_deg", "masked_sectors_deg", "stop_distance_m",
    "collision_stop_enabled", "mount_x_m", "mount_y_m", "travel_cone_deg", "port",
)


_CAM_STREAM_CONTROLLER = []


def start_lidar_http(port: int = LIDAR_HTTP_PORT, controller=None):
    """Serve the bridge's single LiDAR reader to local clients only."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import urlparse

    class LidarHandler(BaseHTTPRequestHandler):
        timeout = 3

        def log_message(self, fmt, *args):
            pass

        def _reply(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _local(self):
            actual = self.server.server_address[1]
            allowed = {"127.0.0.1:%d" % actual, "localhost:%d" % actual}
            host = (self.headers.get("Host") or "").lower()
            if (self.client_address[0] != "127.0.0.1" or host not in allowed
                    or self.headers.get("Origin") is not None
                    or (self.headers.get("Sec-Fetch-Site") or "").lower() in ("cross-site", "same-site")):
                self.close_connection = True
                self._reply(403, {"ok": False, "error": "LiDAR API is local server-to-server only"})
                return False
            return True

        def do_GET(self):
            if not self._local():
                return
            _p = urlparse(self.path).path
            if _p == "/api/head":
                try:
                    self._reply(200, get_head_pose(_CAM_STREAM_CONTROLLER[0] if _CAM_STREAM_CONTROLLER else controller))
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except Exception as exc:
                    self._reply(503, {"ok": False, "error": str(exc)[:200]})
                return
            if _p.startswith("/api/camstream/"):
                stream = get_head_cam_stream(_CAM_STREAM_CONTROLLER[0]) if _CAM_STREAM_CONTROLLER else None
                if stream is None:
                    self._reply(503, {"ok": False, "error": "camera stream unavailable"})
                    return
                try:
                    from urllib.parse import parse_qs
                    q = parse_qs(urlparse(self.path).query)
                    if _p == "/api/camstream/start":
                        res = stream.start(width=int(q.get("width", ["384"])[0]),
                                           fps=float(q.get("fps", ["10"])[0]))
                    elif _p == "/api/camstream/stop":
                        res = stream.stop(force=q.get("force", ["0"])[0] == "1")
                    elif _p == "/api/camstream/status":
                        res = stream.status()
                    else:
                        self._reply(404, {"ok": False, "error": "not found"})
                        return
                    self._reply(200, res)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except Exception as exc:
                    self._reply(503, {"ok": False, "error": str(exc)[:200]})
                return
            if _p not in ("/api/lidar", "/lidar"):
                self._reply(404, {"ok": False, "error": "not found"})
                return
            mod = _load_et_lidar()
            if mod is None:
                self._reply(503, {"ok": False, "connected": False, "available": False,
                                  "message": "et_lidar.py nicht gefunden", "points": []})
                return
            try:
                reader = mod.get_shared_reader()
                snap = dict(reader.get_snapshot())
                snap["available"] = True
                snap["source"] = "et_bridge"
                snap["owner_pid"] = os.getpid()
                parser = getattr(reader, "_parser", None)
                if parser is not None:
                    snap["packets_ok"] = parser.packets_ok
                    snap["packets_bad"] = parser.packets_bad
                self._reply(200, snap)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:
                self._reply(503, {"ok": False, "connected": False, "available": False,
                                  "error": str(exc)[:200], "points": []})

        def do_POST(self):
            if not self._local():
                return
            if urlparse(self.path).path != "/api/lidar/config":
                self.close_connection = True
                self._reply(404, {"ok": False, "error": "not found"})
                return
            ctype = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            try:
                length = int(self.headers.get("Content-Length") or 0)
                if ctype != "application/json" or length < 0 or length > 8192 or self.headers.get("Transfer-Encoding"):
                    raise ValueError("Ungueltige Anfrage.")
                body = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
                if not isinstance(body, dict):
                    raise ValueError("JSON-Objekt erwartet")
                allowed = {k: body[k] for k in LIDAR_CONFIG_KEYS if k in body}
            except Exception as exc:
                self.close_connection = True
                self._reply(400, {"ok": False, "error": str(exc)[:200]})
                return
            mod = _load_et_lidar()
            if mod is None:
                self._reply(503, {"ok": False, "error": "et_lidar.py nicht gefunden"})
                return
            try:
                cfg = mod.get_shared_reader().update_config(allowed, persist=True)
            except (ValueError, TypeError) as exc:
                self._reply(400, {"ok": False, "error": str(exc)[:200]})
                return
            except Exception as exc:
                self._reply(503, {"ok": False, "error": str(exc)[:200]})
                return
            self._reply(200, {"ok": True, "config": cfg})

    httpd = ThreadingHTTPServer((LIDAR_HTTP_HOST, port), LidarHandler)
    httpd.daemon_threads = True
    thread = threading.Thread(target=httpd.serve_forever, name="et-lidar-http", daemon=True)
    thread.start()
    return httpd



# ---- HETX-97: persistent head-camera stream for the local floor guard ----------
CAM_STREAM_BIN = "/tmp/et_cam_stream_helper"
CAM_STREAM_DIR = "/tmp/et_cam_stream"
CAM_STREAM_VERSION = "v1-persistent-bmp"
SWIFT_CAM_STREAM_SOURCE = r'''
// Persistent head-camera stream helper for the E.T. floor guard (HETX-97).
// Keeps the head camera open and writes the latest small frame atomically:
//   <dir>/latest.bmp  (24-bit BMP, readable by pure-stdlib Python, no sips needed)
//   <dir>/latest.jpg  (small JPEG)
//   <dir>/latest.json {"seq", "t_unix", "t_mono", "width", "height", "pid", "fps"}
// Exits when <dir>/stop exists, when the parent process died, or after max_s seconds.
// Never calls AVCaptureDevice.requestAccess: if the camera is not already authorized
// for the responsible app it exits with CAMERA_AUTH_DENIED (no permission prompt).
import AVFoundation
import CoreImage
import ImageIO
import Foundation

let args = CommandLine.arguments
guard args.count >= 3 else {
    fputs("Usage: et_cam_stream <uid> <out_dir> [width=384] [fps=10] [parent_pid=0] [max_s=900]\n", stderr)
    exit(2)
}
let wantedUid = args[1]
let outDir = args[2]
let targetW = args.count > 3 ? (Double(args[3]) ?? 384.0) : 384.0
let targetFps = args.count > 4 ? (Double(args[4]) ?? 10.0) : 10.0
let parentPid = args.count > 5 ? (Int32(args[5]) ?? 0) : 0
let maxSeconds = args.count > 6 ? (Double(args[6]) ?? 900.0) : 900.0

let status = AVCaptureDevice.authorizationStatus(for: .video)
guard status == .authorized else {
    fputs("CAMERA_AUTH_DENIED:\(status.rawValue)\n", stderr)
    exit(3)
}

let discovery = AVCaptureDevice.DiscoverySession(
    deviceTypes: [.external, .builtInWideAngleCamera],
    mediaType: .video,
    position: .unspecified
)
var chosen: AVCaptureDevice? = nil
if wantedUid != "auto" && !wantedUid.isEmpty {
    chosen = discovery.devices.first(where: { $0.uniqueID == wantedUid })
}
guard let dev = chosen else {
    fputs("CAMERA_NOT_FOUND\n", stderr)
    exit(4)
}

try? FileManager.default.createDirectory(atPath: outDir, withIntermediateDirectories: true)
let devUid = dev.uniqueID
let stopPath = outDir + "/stop"

func atomicWrite(_ data: Data, _ path: String) {
    let tmp = path + ".tmp\(getpid())"
    if FileManager.default.createFile(atPath: tmp, contents: data) {
        if rename(tmp, path) != 0 { try? FileManager.default.removeItem(atPath: tmp) }
    }
}

func bmpData(_ cg: CGImage) -> Data? {
    let w = cg.width
    let h = cg.height
    let bpr = w * 4
    var buf = [UInt8](repeating: 0, count: bpr * h)
    let cs = CGColorSpaceCreateDeviceRGB()
    let ok: Bool = buf.withUnsafeMutableBytes { ptr -> Bool in
        guard let ctx = CGContext(data: ptr.baseAddress, width: w, height: h, bitsPerComponent: 8,
                                  bytesPerRow: bpr, space: cs,
                                  bitmapInfo: CGImageAlphaInfo.noneSkipFirst.rawValue | CGBitmapInfo.byteOrder32Little.rawValue) else { return false }
        ctx.draw(cg, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    if !ok { return nil }
    let rowBytes = w * 3
    let stride = ((rowBytes + 3) / 4) * 4
    let pixSize = stride * h
    var out = Data(capacity: 54 + pixSize)
    func u16(_ v: Int) { out.append(UInt8(v & 0xff)); out.append(UInt8((v >> 8) & 0xff)) }
    func u32(_ v: Int) { for i in 0..<4 { out.append(UInt8((v >> (8 * i)) & 0xff)) } }
    out.append(0x42); out.append(0x4d)
    u32(54 + pixSize); u16(0); u16(0); u32(54)
    u32(40); u32(w); u32(h); u16(1); u16(24); u32(0); u32(pixSize); u32(2835); u32(2835); u32(0); u32(0)
    // CGContext rows are top-down here; BMP stores bottom-up.
    var pix = [UInt8](repeating: 0, count: pixSize)
    for y in 0..<h {
        let srcRow = y * bpr
        let dstRow = (h - 1 - y) * stride
        for x in 0..<w {
            pix[dstRow + x * 3] = buf[srcRow + x * 4]
            pix[dstRow + x * 3 + 1] = buf[srcRow + x * 4 + 1]
            pix[dstRow + x * 3 + 2] = buf[srcRow + x * 4 + 2]
        }
    }
    out.append(contentsOf: pix)
    return out
}

func jpegData(_ cg: CGImage) -> Data? {
    let d = NSMutableData()
    guard let dest = CGImageDestinationCreateWithData(d, "public.jpeg" as CFString, 1, nil) else { return nil }
    let opts: [CFString: Any] = [kCGImageDestinationLossyCompressionQuality: 0.8]
    CGImageDestinationAddImage(dest, cg, opts as CFDictionary)
    if CGImageDestinationFinalize(dest) { return d as Data }
    return nil
}

final class Streamer: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    var frames = 0
    var seq = 0
    var lastWrite = 0.0
    var stamps: [Double] = []
    let ctx = CIContext()
    let minInterval: Double
    init(fps: Double) { self.minInterval = 1.0 / max(1.0, fps) }
    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        frames += 1
        if frames < 5 { return }  // let exposure settle
        let now = ProcessInfo.processInfo.systemUptime
        if now - lastWrite < minInterval * 0.85 { return }
        lastWrite = now
        guard let imgBuf = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let env = ProcessInfo.processInfo.environment
        let rot180 = env["ET_CAM_ROTATE_180"] == "1"
        let enhance = env["ET_CAM_ENHANCE"] == "1"
        let shadowAmt = Double(env["ET_CAM_SHADOW"] ?? "") ?? 0.72
        let hiAmt = Double(env["ET_CAM_HIGHLIGHT"] ?? "") ?? 0.78
        let targetLuma = Double(env["ET_CAM_TARGET_LUMA"] ?? "") ?? 100.0
        var ci = CIImage(cvPixelBuffer: imgBuf)
        if rot180 { ci = ci.oriented(.down) }
        let scale = min(1.0, CGFloat(targetW) / ci.extent.width)
        if scale < 1.0 { ci = ci.transformed(by: CGAffineTransform(scaleX: scale, y: scale)) }
        if enhance {
            if let avgF = CIFilter(name: "CIAreaAverage", parameters: [kCIInputImageKey: ci, kCIInputExtentKey: CIVector(cgRect: ci.extent)]),
               let avgOut = avgF.outputImage {
                var px = [UInt8](repeating: 0, count: 4)
                ctx.render(avgOut, toBitmap: &px, rowBytes: 4, bounds: CGRect(x: 0, y: 0, width: 1, height: 1), format: .RGBA8, colorSpace: CGColorSpaceCreateDeviceRGB())
                let meanLuma = 0.299 * Double(px[0]) + 0.587 * Double(px[1]) + 0.114 * Double(px[2])
                if meanLuma < targetLuma {
                    if let hs = CIFilter(name: "CIHighlightShadowAdjust", parameters: [
                        kCIInputImageKey: ci,
                        "inputShadowAmount": shadowAmt,
                        "inputHighlightAmount": hiAmt
                    ]), let hsOut = hs.outputImage { ci = hsOut }
                    let gammaPower = max(0.62, min(0.95, meanLuma / max(60.0, targetLuma)))
                    if let gm = CIFilter(name: "CIGammaAdjust", parameters: [
                        kCIInputImageKey: ci,
                        "inputPower": gammaPower
                    ]), let gmOut = gm.outputImage { ci = gmOut }
                }
            }
        }
        guard let cg = ctx.createCGImage(ci, from: ci.extent) else { return }
        guard let bmp = bmpData(cg) else { return }
        atomicWrite(bmp, outDir + "/latest.bmp")
        if let jpg = jpegData(cg) { atomicWrite(jpg, outDir + "/latest.jpg") }
        seq += 1
        stamps.append(now)
        if stamps.count > 30 { stamps.removeFirst(stamps.count - 30) }
        var fps = 0.0
        if stamps.count > 1 { fps = Double(stamps.count - 1) / max(0.001, stamps.last! - stamps.first!) }
        let meta = "{\"seq\":\(seq),\"t_unix\":\(Date().timeIntervalSince1970),\"width\":\(cg.width),\"height\":\(cg.height),\"pid\":\(getpid()),\"fps\":\(String(format: "%.2f", fps)),\"uid\":\"\(devUid)\"}\n"
        atomicWrite(meta.data(using: .utf8)!, outDir + "/latest.json")
    }
}

let session = AVCaptureSession()
if session.canSetSessionPreset(.vga640x480) {
    session.sessionPreset = .vga640x480
} else if session.canSetSessionPreset(.hd1280x720) {
    session.sessionPreset = .hd1280x720
}
do {
    let input = try AVCaptureDeviceInput(device: dev)
    if session.canAddInput(input) { session.addInput(input) }
    let output = AVCaptureVideoDataOutput()
    output.alwaysDiscardsLateVideoFrames = true
    let streamer = Streamer(fps: targetFps)
    let q = DispatchQueue(label: "et.cam.stream")
    output.setSampleBufferDelegate(streamer, queue: q)
    if session.canAddOutput(output) { session.addOutput(output) }
    session.startRunning()
    print("STREAM_STARTED:\(dev.uniqueID)")
    fflush(stdout)
    let t0 = Date()
    var reason = "max_time"
    while true {
        Thread.sleep(forTimeInterval: 0.1)
        if FileManager.default.fileExists(atPath: stopPath) { reason = "stop_file"; break }
        if parentPid > 1 && getppid() != parentPid { reason = "parent_gone"; break }
        if Date().timeIntervalSince(t0) > maxSeconds { reason = "max_time"; break }
        if Date().timeIntervalSince(t0) > 8.0 && streamer.seq == 0 { reason = "no_frames"; break }
    }
    session.stopRunning()
    let st = "{\"running\":false,\"reason\":\"\(reason)\",\"seq\":\(streamer.seq),\"pid\":\(getpid())}\n"
    atomicWrite(st.data(using: .utf8)!, outDir + "/stream_exit.json")
    print("STREAM_EXIT:\(reason):\(streamer.seq)")
    exit(reason == "no_frames" ? 5 : 0)
} catch {
    fputs("CAMERA_ERROR:\(error)\n", stderr)
    exit(6)
}
'''


class HeadCamStream(object):
    """Owns the long-running Swift stream helper (child of the bridge, like et_cam_snap)."""

    def __init__(self, controller):
        self.ctrl = controller
        self.lock = threading.Lock()
        self.proc = None
        self.started_at = None
        self.last_error = None
        self.clients = 0

    def _ensure_helper(self):
        src_path = CAM_STREAM_BIN + ".swift"
        if os.path.isfile(CAM_STREAM_BIN) and os.access(CAM_STREAM_BIN, os.X_OK) and os.path.isfile(src_path):
            try:
                with open(src_path, "r", encoding="utf-8") as f:
                    if f.read() == SWIFT_CAM_STREAM_SOURCE:
                        return CAM_STREAM_BIN
            except Exception:
                pass
        with open(src_path, "w", encoding="utf-8") as f:
            f.write(SWIFT_CAM_STREAM_SOURCE)
        t0 = time.time()
        res = subprocess.run(["/usr/bin/swiftc", "-O", src_path, "-o", CAM_STREAM_BIN],
                             capture_output=True, text=True, timeout=180)
        if res.returncode == 0 and os.path.isfile(CAM_STREAM_BIN):
            print(f"[ET-Bridge] Compiled Swift camera stream helper ({time.time() - t0:.1f}s)", flush=True)
            return CAM_STREAM_BIN
        self.last_error = "swiftc failed: " + (res.stderr or "")[:300]
        return None

    def _alive(self):
        return self.proc is not None and self.proc.poll() is None

    def _latest_meta(self):
        try:
            with open(os.path.join(CAM_STREAM_DIR, "latest.json")) as f:
                m = json.load(f)
            m["age_s"] = round(max(0.0, time.time() - float(m.get("t_unix", 0))), 3)
            return m
        except Exception:
            return None

    def head_uid(self):
        try:
            return self.ctrl.get_camera_uid("head") or ""
        except Exception:
            return ""

    def start(self, width=384, fps=10, wait_s=6.0):
        with self.lock:
            if self.ctrl.sim:
                return {"ok": False, "running": False, "error": "sim mode"}
            if not self._alive():
                helper = self._ensure_helper()
                if not helper:
                    return {"ok": False, "running": False, "error": self.last_error or "helper unavailable"}
                uid = self.head_uid()
                if not uid:
                    return {"ok": False, "running": False, "error": "head camera uid unknown"}
                os.makedirs(CAM_STREAM_DIR, exist_ok=True)
                for n in ("stop", "latest.json", "stream_exit.json"):
                    try:
                        os.unlink(os.path.join(CAM_STREAM_DIR, n))
                    except OSError:
                        pass
                try:
                    get_head_pose(self.ctrl)   # HETX-99: refresh head tilt at stream start
                except Exception:
                    pass
                self.ctrl.apply_d415_uvc_if_needed("head")
                env = self.ctrl._cam_helper_env("head")
                log = open(os.path.join(CAM_STREAM_DIR, "helper.log"), "ab")
                self.proc = subprocess.Popen(
                    [helper, uid, CAM_STREAM_DIR, str(int(width)), str(float(fps)), str(os.getpid()), "900"],
                    stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=False, env=env)
                self.started_at = time.time()
                self.clients = 0
            self.clients += 1
            proc = self.proc
        t0 = time.time()
        while time.time() - t0 < wait_s:
            m = self._latest_meta()
            if m and m.get("pid") == proc.pid and m.get("age_s", 99) < 1.0:
                return {"ok": True, "running": True, "pid": proc.pid, "head_uid": self.head_uid(),
                        "first_frame_s": round(time.time() - t0, 2), "latest": m, "dir": CAM_STREAM_DIR}
            if proc.poll() is not None:
                err = ""
                try:
                    with open(os.path.join(CAM_STREAM_DIR, "helper.log")) as f:
                        err = f.read()[-300:]
                except Exception:
                    pass
                self.last_error = "helper exited rc=%s %s" % (proc.returncode, err.strip())
                return {"ok": False, "running": False, "error": self.last_error}
            time.sleep(0.05)
        return {"ok": False, "running": self._alive(), "error": "no frame within %.1fs" % wait_s}

    def stop(self, force=False):
        with self.lock:
            self.clients = 0 if force else max(0, self.clients - 1)
            if self.clients > 0:
                return {"ok": True, "running": self._alive(), "clients": self.clients}
            proc = self.proc
            if proc is None or proc.poll() is not None:
                self.proc = None
                return {"ok": True, "running": False}
            try:
                with open(os.path.join(CAM_STREAM_DIR, "stop"), "w") as f:
                    f.write("stop\n")
            except Exception:
                pass
        try:
            proc.wait(timeout=2.0)
        except Exception:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        with self.lock:
            self.proc = None
        return {"ok": True, "running": False, "exit_code": proc.returncode}

    def status(self):
        alive = self._alive()
        return {"ok": True, "running": alive, "pid": self.proc.pid if alive else None,
                "clients": self.clients, "head_uid": self.head_uid(), "latest": self._latest_meta(),
                "last_error": self.last_error, "version": CAM_STREAM_VERSION, "dir": CAM_STREAM_DIR}


_HEAD_CAM_STREAM = None



# --- HETX-99: head pose cache for the floor guard (D415 rides on the pan/tilt head) ---
HEAD_POSE_CACHE_PATH = os.path.expanduser("~/.et_head_pose.json")
_HEAD_POSE_CACHE = {"pan": None, "tilt": None, "t_unix": 0.0, "source": None}
_HEAD_POSE_LOCK = threading.Lock()


def note_head_pose(pan, tilt, source="bridge"):
    if tilt is None:
        return
    with _HEAD_POSE_LOCK:
        _HEAD_POSE_CACHE.update(pan=None if pan is None else int(pan), tilt=int(tilt),
                                t_unix=time.time(), source=source)
        snap = dict(_HEAD_POSE_CACHE)
    try:
        tmp = HEAD_POSE_CACHE_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(snap, f)
        os.replace(tmp, HEAD_POSE_CACHE_PATH)
    except Exception:
        pass


def get_head_pose(controller, allow_live=True):
    """Live head read if the serial bus is free (never blocks motion), else cached pose."""
    if allow_live and controller is not None and not getattr(controller, "sim", False):
        lock = controller._serial_lock
        if lock.acquire(blocking=False):
            try:
                if not controller._busy:
                    bus = controller.left
                    opened = False
                    try:
                        if bus.fd is None:
                            bus.open()
                            opened = True
                        p7 = bus.read_position(7)
                        p8 = bus.read_position(8)
                    finally:
                        if opened:
                            try:
                                bus.close()
                            except Exception:
                                pass
                    if p8 is not None:
                        note_head_pose(p7, p8, "live")
            except Exception:
                pass
            finally:
                lock.release()
    with _HEAD_POSE_LOCK:
        snap = dict(_HEAD_POSE_CACHE)
    if snap.get("tilt") is None:
        try:
            with open(HEAD_POSE_CACHE_PATH, "r", encoding="utf-8") as f:
                d = json.load(f)
            if d.get("tilt") is not None:
                snap = dict(d, source="cache_file")
        except Exception:
            pass
    snap["ok"] = snap.get("tilt") is not None
    if snap.get("t_unix"):
        snap["age_s"] = round(max(0.0, time.time() - float(snap["t_unix"])), 2)
    return snap



def depth_server_color_jpeg(timeout=1.5):
    """Colour JPEG from the root D415 depth server (127.0.0.1:8769), or None."""
    try:
        req = urllib.request.Request("http://127.0.0.1:8769/api/color/latest",
                                     headers={"Host": "127.0.0.1:8769"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            if r.status != 200 or not (r.headers.get("Content-Type") or "").startswith("image/jpeg"):
                return None
            age = float(r.headers.get("X-Age") or 0)
            data = r.read()
        if age > 2.0 or len(data) < 100:
            return None
        return data
    except Exception:
        return None


def get_head_cam_stream(controller):
    global _HEAD_CAM_STREAM
    if _HEAD_CAM_STREAM is None:
        _HEAD_CAM_STREAM = HeadCamStream(controller)
    return _HEAD_CAM_STREAM


def lidar_wheel_guard(speed9: int, speed10: int) -> dict:
    """Collision-stop decision for signed wheel speeds. Never raises; inactive without LiDAR."""
    mod = _load_et_lidar()
    if mod is None:
        return {"collision_stopped": False, "active": False, "obstacle_m": None}
    try:
        return mod.collision_stop_decision(int(speed9), int(speed10), max_age_sec=LIDAR_WATCH_MAX_AGE_SEC)
    except Exception as exc:
        return {"collision_stopped": False, "active": False, "obstacle_m": None, "error": repr(exc)}


def decode_wheel_raw(raw: int) -> int:
    raw = int(raw) & 0xFFFF
    mag = raw & 0x7FFF
    return -mag if raw & 0x8000 else mag


def encode_wheel_signed(v: int) -> int:
    v = max(-3000, min(3000, int(round(v))))
    return (abs(v) | 0x8000) if v < 0 else v


class ETRobotController:
    def __init__(
        self,
        sim: bool = False,
        camera_uid: str = "auto",
        camera_overrides: dict = None,
    ):
        self.sim = sim
        self.camera_overrides = dict(camera_overrides or {})
        if camera_uid and str(camera_uid).strip().lower() != "auto" and "head" not in self.camera_overrides:
            self.camera_overrides["head"] = str(camera_uid).strip()
        self._cam_lock = threading.Lock()
        self.camera_uids = {role: None for role in CAMERA_ROLES}
        self.camera_details = {}
        self.camera_uid = DEFAULT_CAMERA_UID
        self.refresh_cameras()
        self.left = FeetechBus(LEFT_PORT, "Linkes Board", sim=sim)
        self.right = FeetechBus(RIGHT_PORT, "Rechtes Board", sim=sim)
        self.right.wheel_guard = lidar_wheel_guard
        self._lidar_watch_stop = threading.Event()
        self._lidar_watch_thread = None
        self._busy = False
        self._serial_lock = threading.RLock()
        self._moved = {"left": set(), "right": set()}
        self._holding = False          # right gripper softly holding an object
        self._rps_holding = False      # right arm holding rock-paper-scissors pose
        self._rps_start = None         # pre-RPS right arm positions for clean return
        self._rps_timer = None         # 30s safety auto-park timer
        self._rps_timer_lock = threading.Lock()
        self._rps_timeout_sec = RPS_HOLD_TIMEOUT_SEC
        self._last_choice = None
        self._action_message = None

    def drive_wheels(self, speed9: int, speed10: int) -> dict:
        """Command signed wheel speeds (E.T. forward = 9 negative, 10 positive).

        Applies the LiDAR collision stop before writing. Starts a watchdog that zeroes
        the wheels if an obstacle enters the travel cone while driving.
        """
        speed9, speed10 = int(speed9), int(speed10)
        decision = lidar_wheel_guard(speed9, speed10)
        result = {"ok": True, "speed9": speed9, "speed10": speed10, "collision_stopped": False}
        if decision.get("collision_stopped"):
            speed9 = speed10 = 0
            result.update({
                "speed9": 0,
                "speed10": 0,
                "collision_stopped": True,
                "obstacle_m": decision.get("obstacle_m"),
                "motion": decision.get("motion"),
            })
        bus = self.right
        saved = bus.wheel_guard
        bus.wheel_guard = None  # already checked above
        try:
            bus.write_bytes(9, REG_GOAL_SPEED, struct.pack("<H", encode_wheel_signed(speed9)))
            bus.write_bytes(10, REG_GOAL_SPEED, struct.pack("<H", encode_wheel_signed(speed10)))
        finally:
            bus.wheel_guard = saved
        bus.wheel_cmd[9] = speed9
        bus.wheel_cmd[10] = speed10
        if speed9 or speed10:
            self._start_lidar_watch()
        else:
            self._lidar_watch_stop.set()
        return result

    def _start_lidar_watch(self):
        if _load_et_lidar() is None:
            return
        t = self._lidar_watch_thread
        if t is not None and t.is_alive() and not self._lidar_watch_stop.is_set():
            return
        self._lidar_watch_stop = threading.Event()
        stop_evt = self._lidar_watch_stop

        def watch():
            while not stop_evt.wait(0.05):
                bus = self.right
                s9, s10 = bus.wheel_cmd.get(9, 0), bus.wheel_cmd.get(10, 0)
                if not s9 and not s10:
                    return
                decision = lidar_wheel_guard(s9, s10)
                if decision.get("collision_stopped"):
                    with self._serial_lock:
                        saved = bus.wheel_guard
                        bus.wheel_guard = None
                        try:
                            bus.write_bytes(9, REG_GOAL_SPEED, struct.pack("<H", 0))
                            bus.write_bytes(10, REG_GOAL_SPEED, struct.pack("<H", 0))
                        finally:
                            bus.wheel_guard = saved
                        bus.wheel_cmd[9] = 0
                        bus.wheel_cmd[10] = 0
                        bus.last_collision = decision
                    print("[ET-Bridge] LiDAR collision stop while driving -> wheels 0, 0", flush=True)
                    return

        self._lidar_watch_thread = threading.Thread(target=watch, name="et-lidar-watch", daemon=True)
        self._lidar_watch_thread.start()

    def _bus(self, side: str) -> FeetechBus:
        return self.left if side == "left" else self.right

    def _close_all(self):
        self.left.close()
        self.right.close()

    def check_power(self, sides) -> dict:
        """Read-only voltage check on each board in sides. Raises PowerError if unsafe."""
        volts = {}
        problems = []
        for side in sides:
            bus = self._bus(side)
            ids = (1, 7) if side == "left" else (1, 9)
            v = None
            for sid in ids:
                v = bus.read_voltage(sid)
                if v is not None:
                    break
            volts[side] = v
            if v is None:
                problems.append(f"{bus.name}: kein Servo antwortet")
            elif v < MIN_VOLTAGE:
                problems.append(f"{bus.name}: nur {v:.1f} V")
        if problems:
            raise PowerError("Keine ausreichende Servo-Spannung (" + "; ".join(problems) + "). " + POWER_HINT)
        return volts

    def voltage_report(self) -> dict:
        """Read-only: open ports, read voltages, close. Never writes to servos."""
        report = {}
        try:
            for side in ("left", "right"):
                bus = self._bus(side)
                try:
                    bus.open()
                except PortError as e:
                    report[side] = {"port": bus.port, "error": str(e)}
                    continue
                ids = range(1, 9) if side == "left" else (1, 2, 3, 4, 5, 6, 9, 10)
                readings = {sid: bus.read_voltage(sid) for sid in ids}
                report[side] = {"port": bus.port, "baud_ioctl": bus.baud_ioctl, "volts": readings}
        finally:
            self._close_all()
        return report

    def _board_open(self, side: str) -> bool:
        bus = self._bus(side)
        return bus.sim or bus.fd is not None

    def _cancel_rps_watchdog(self):
        with self._rps_timer_lock:
            if self._rps_timer is not None:
                try:
                    self._rps_timer.cancel()
                except Exception:
                    pass
                self._rps_timer = None

    def _start_rps_watchdog(self, timeout_sec: float = None):
        timeout = self._rps_timeout_sec if timeout_sec is None else float(timeout_sec)
        self._cancel_rps_watchdog()
        t = threading.Timer(timeout, self._rps_auto_park)
        t.daemon = True
        with self._rps_timer_lock:
            self._rps_timer = t
        t.start()

    def _rps_auto_park(self):
        """Safety watchdog: if E.T. is still holding RPS pose after timeout, return right arm to start & torque off."""
        with self._rps_timer_lock:
            self._rps_timer = None
        if not self._rps_holding:
            return
        if self._busy:
            # Another command (e.g. execute_see) is active right now; retry shortly
            self._start_rps_watchdog(2.0)
            return
        with self._serial_lock:
            if not self._rps_holding or self._busy:
                return
            self._busy = True
            rps_start = dict(self._rps_start) if self._rps_start else {("right", sid): pos for sid, pos in ARM_REST.items()}
            self._rps_holding = False
            self._rps_start = None
            opened = False
            print("[ET-Bridge] RPS safety watchdog fired -> returning right arm to start & torque off", flush=True)
            try:
                if not self.sim:
                    self.right.open()
                opened = True
                self.right.stop_wheel(9)
                self.right.stop_wheel(10)
                try:
                    self.check_power(("right",))
                except PowerError as e:
                    print(f"[ET-Bridge] RPS auto-park power check failed: {e}", flush=True)
                    return
                for sid in range(1, 7):
                    self.right.set_torque_limit(sid, GRIP_FULL_LIMIT)
                self._return_to_start({k: v for k, v in rps_start.items() if k[0] == "right"})
            except Exception as e:
                print(f"[ET-Bridge] RPS auto-park error: {e!r}", flush=True)
            finally:
                try:
                    if opened:
                        self._safe_shutdown(keep_soft_grip=self._holding, keep_rps_hold=False, sides=("right",))
                    elif not self.sim:
                        self.right.close()
                finally:
                    self._busy = False

    def _safe_shutdown(self, keep_soft_grip: bool = False, keep_rps_hold: bool = False, sides=None):
        """Guaranteed wheel stop + torque off on all servos of opened boards.
        - While an object is softly held, ONLY the right gripper (ID 6) keeps torque on at soft limit.
        - While holding a Rock-Paper-Scissors pose, right arm (IDs 1..6) keeps gentle holding torque on.
        - When sides is specified (e.g. ('left',) during execute_see), untouched boards are left alone."""
        target_sides = set(sides) if sides is not None else {"left", "right"}
        try:
            if "right" in target_sides and self._board_open("right"):
                for wid in (9, 10):
                    self.right.stop_wheel(wid)
                for sid in range(1, 7):
                    if keep_rps_hold:
                        self.right.set_torque_limit(sid, RPS_HOLD_TORQUE_LIMIT)
                        self.right.set_torque(sid, True)
                        continue
                    if keep_soft_grip and sid == 6:
                        self.right.set_torque_limit(6, GRIP_SOFT_LIMIT)
                        self.right.set_torque(6, True)
                        continue
                    self.right.set_torque_limit(sid, GRIP_FULL_LIMIT)
                    self.right.set_torque(sid, False)
            if "left" in target_sides and self._board_open("left"):
                for sid in range(1, 9):
                    self.left.set_torque(sid, False)
        finally:
            if "left" in target_sides:
                self.left.close()
            if "right" in target_sides:
                self.right.close()

    def _enable(self, side: str, ids):
        bus = self._bus(side)
        for sid in ids:
            bus.prepare_position_servo(sid)
            self._moved[side].add(sid)

    def _move(self, side: str, sid: int, pos: int, speed: int):
        self._moved[side].add(sid)
        self._bus(side).move_to(sid, pos, speed)

    def _park_pose(self, speed: int = 350):
        for sid, pos in ARM_REST.items():
            self._enable("left", [sid])
            self._enable("right", [sid])
            self._move("left", sid, pos, speed)
            self._move("right", sid, pos, speed)
        for sid, pos in HEAD_REST.items():
            self._enable("left", [sid])
            self._move("left", sid, pos, speed)

    # ---- start position handling -------------------------------------------------
    def _read_start_positions(self, action: str):
        """Read the actual current position of every servo the gesture will touch.
        Returns {(side, sid): pos} or raises RuntimeError if a servo does not answer
        (then nothing is moved, so we never return to a guessed position)."""
        start = {}
        missing = []
        for side, ids in ACTION_SERVOS[action].items():
            bus = self._bus(side)
            for sid in ids:
                pos = bus.read_position(sid)
                if pos is None:
                    missing.append(f"{side}:{sid}")
                else:
                    start[(side, sid)] = int(pos)
        if missing:
            raise RuntimeError("Startposition nicht lesbar von " + ", ".join(missing) + " - nichts bewegt.")
        return start

    def _return_to_start(self, start: dict) -> bool:
        """Move every moved servo back to its exact start position and wait until it is there."""
        if not start:
            return True
        for (side, sid), pos in start.items():
            self._move(side, sid, pos, RETURN_SPEED)
        deadline = time.time() + RETURN_TIMEOUT
        while True:
            pending = []
            for (side, sid), pos in start.items():
                cur = self._bus(side).read_position(sid)
                if cur is None or abs(int(cur) - pos) > RETURN_TOLERANCE:
                    pending.append((side, sid, cur))
            if not pending:
                time.sleep(RETURN_SETTLE)
                print(f"[ET-Bridge] Returned to start: {start}", flush=True)
                return True
            if time.time() >= deadline:
                print(f"[ET-Bridge] Return-to-start timeout, still off: {pending}", flush=True)
                time.sleep(RETURN_SETTLE)
                return False
            time.sleep(RETURN_POLL)

    # ---- gesture building blocks (all relative to start_pos) ----------------------
    @staticmethod
    def _lift_target(start2: int) -> int:
        return clamp_pos(max(start2 + LIFT_ID2_DELTA, LIFT_ID2_MIN))

    @staticmethod
    def _head_up_target(start8: int) -> int:
        # LOWER ticks on ID 8 tilt E.T.'s head UP (verified on hardware via camera images)
        return clamp_pos(start8 - HEAD_EYE_UP_DELTA)

    def _arm_up(self, side: str, start: dict, speed: int = 480):
        ids = [2, 3]
        if (side, 4) in start:
            ids.append(4)
        if (side, 5) in start:
            ids.append(5)
        self._enable(side, ids)
        self._move(side, 2, self._lift_target(start[(side, 2)]), speed)
        self._move(side, 3, start[(side, 3)] + UNFOLD_ID3_DELTA, speed)

    def _wave_wrist(self, sides, start: dict, cycles: int = 4):
        for _ in range(cycles):
            for side in sides:
                s5 = start[(side, 5)]
                self._move(side, 5, s5 + WAVE_ID5_AMP, 600)
                if (side, 4) in start:
                    self._move(side, 4, start[(side, 4)] + WAVE_ID4_AMP, 560)
            time.sleep(0.28)
            for side in sides:
                s5 = start[(side, 5)]
                self._move(side, 5, s5 - WAVE_ID5_AMP, 600)
                if (side, 4) in start:
                    self._move(side, 4, start[(side, 4)] - WAVE_ID4_AMP, 560)
            time.sleep(0.28)
        for side in sides:  # centre wrist & pitch again before returning
            self._move(side, 5, start[(side, 5)], 450)
            if (side, 4) in start:
                self._move(side, 4, start[(side, 4)], 450)

    def _run_gesture(self, action: str, start: dict):
        if action in ("wave", "wave_left", "wave_both"):
            sides = {"wave": ("right",), "wave_left": ("left",), "wave_both": ("left", "right")}[action]
            for side in sides:
                self._arm_up(side, start, 480)
            time.sleep(0.95)
            self._wave_wrist(sides, start, 4)
            time.sleep(0.25)

        elif action in ("raise_right_arm", "raise_left_arm"):
            side = "right" if action == "raise_right_arm" else "left"
            self._arm_up(side, start, 340)
            time.sleep(1.2)
            time.sleep(1.5)  # hold

        elif action == "nod":
            s8 = start[("left", 8)]
            self._enable("left", [8])
            for _ in range(2):
                self._move("left", 8, s8 + 140, 450)   # + = down: nod down (gentle)
                time.sleep(0.30)
                self._move("left", 8, s8 - 120, 450)   # - = up: back up
                time.sleep(0.30)

        elif action == "shake_head":
            s7 = start[("left", 7)]
            self._enable("left", [7])
            for _ in range(2):
                self._move("left", 7, s7 + 260, 450)
                time.sleep(0.30)
                self._move("left", 7, s7 - 260, 450)
                time.sleep(0.30)

        elif action == "look_around":
            s7, s8 = start[("left", 7)], start[("left", 8)]
            t8 = self._head_up_target(s8)
            self._enable("left", [7, 8])
            self._move("left", 8, t8, 340)
            self._move("left", 7, s7 + 460, 340)
            time.sleep(0.85)
            self._move("left", 7, s7 - 460, 340)
            time.sleep(1.05)
            self._move("left", 7, s7, 340)
            time.sleep(0.55)

        elif action == "happy_dance":
            l2, l3, l4, l5 = start[("left", 2)], start[("left", 3)], start[("left", 4)], start[("left", 5)]
            r2, r3, r4, r5 = start[("right", 2)], start[("right", 3)], start[("right", 4)], start[("right", 5)]
            s7, s8 = start[("left", 7)], start[("left", 8)]
            t8_hi = clamp_pos(s8 - HEAD_DANCE_UP_DELTA)
            t8_mid = clamp_pos(s8 + HEAD_DANCE_DOWN_DELTA)
            self._enable("left", [2, 3, 4, 5, 7, 8])
            self._enable("right", [2, 3, 4, 5])
            # 5 lively rhythmic beats (~5.2s)
            for _ in range(5):
                # Beat A: Left arm high, right arm mid, head left & up
                self._move("left", 2, l2 + 650, 560)
                self._move("left", 3, l3 - 550, 560)
                self._move("left", 4, l4 + 260, 580)
                self._move("left", 5, l5 + 320, 620)
                self._move("right", 2, r2 + 300, 560)
                self._move("right", 3, r3 - 250, 560)
                self._move("right", 4, r4 - 220, 580)
                self._move("right", 5, r5 - 280, 620)
                self._move("left", 7, s7 + 240, 500)
                self._move("left", 8, t8_hi, 500)
                time.sleep(0.52)
                # Beat B: Right arm high, left arm mid, head right & bob
                self._move("left", 2, l2 + 300, 560)
                self._move("left", 3, l3 - 250, 560)
                self._move("left", 4, l4 - 220, 580)
                self._move("left", 5, l5 - 280, 620)
                self._move("right", 2, r2 + 650, 560)
                self._move("right", 3, r3 - 550, 560)
                self._move("right", 4, r4 + 260, 580)
                self._move("right", 5, r5 + 320, 620)
                self._move("left", 7, s7 - 240, 500)
                self._move("left", 8, t8_mid, 500)
                time.sleep(0.52)
            # Big celebration finale: both arms up + wrist wiggle (~1.3s)
            self._move("left", 2, l2 + 650, 560)
            self._move("left", 3, l3 - 550, 560)
            self._move("right", 2, r2 + 650, 560)
            self._move("right", 3, r3 - 550, 560)
            self._move("left", 7, s7, 480)
            self._move("left", 8, t8_hi, 480)
            time.sleep(0.45)
            for _ in range(2):
                self._move("left", 5, l5 + 300, 620)
                self._move("right", 5, r5 + 300, 620)
                time.sleep(0.22)
                self._move("left", 5, l5 - 300, 620)
                self._move("right", 5, r5 - 300, 620)
                time.sleep(0.22)

        elif action == "park":
            self._park_pose(320)
            time.sleep(1.1)


    # ---- Paket 1 & 2 helpers -------------------------------------------------------
    def _pause(self, seconds: float):
        time.sleep(0.01 if self.sim else seconds)

    @staticmethod
    def _head_pan(val: int) -> int:
        return max(HEAD_PAN_MIN, min(HEAD_PAN_MAX, int(val)))

    @staticmethod
    def _head_tilt(val: int) -> int:
        return max(HEAD_TILT_MIN, min(HEAD_TILT_MAX, int(val)))

    def _forward_targets(self, side: str, start: dict, extra_lift: int = 0):
        """Presentation pose relative to the current start (folded -> near the ready pose)."""
        return {
            2: clamp_pos(start[(side, 2)] + FWD_ID2_DELTA + extra_lift),
            3: clamp_pos(start[(side, 3)] + FWD_ID3_DELTA - extra_lift // 2),
            4: PRESENT_ID4,
            5: PRESENT_ID5,
        }

    def _extend_forward(self, side: str, start: dict, gripper: int, extra_lift: int = 0, speed: int = 320):
        ids = [sid for sid in (1, 2, 3, 4, 5, 6) if (side, sid) in start]
        self._enable(side, ids)
        tgt = self._forward_targets(side, start, extra_lift)
        if (side, 1) in start:
            self._move(side, 1, start[(side, 1)], speed)
        self._move(side, 6, gripper, 360)
        self._move(side, 2, tgt[2], speed)
        self._move(side, 3, tgt[3], speed)
        if (side, 4) in start:
            self._move(side, 4, tgt[4], 300)
        if (side, 5) in start:
            self._move(side, 5, tgt[5], 300)

    def _soft_close_gripper(self, side: str = "right") -> dict:
        """Close gripper ID 6 gently toward GRIP_CLOSED in small steps, stopping early on contact."""
        bus = self._bus(side)
        bus.set_torque_limit(6, GRIP_SOFT_LIMIT)
        cur = bus.read_position(6)
        pos = int(cur) if cur is not None else GRIP_OPEN
        contact = False
        reached = pos
        while pos > GRIP_CLOSED:
            pos = max(GRIP_CLOSED, pos - 45)
            self._move(side, 6, pos, 220)
            self._pause(0.12)
            reached = pos
            ma = bus.read_current_ma(6)
            if ma is not None and ma >= SOFT_CONTACT_MA:
                contact = True
                # ease back a hair so the object is held, not squeezed further
                back = clamp_pos(pos + 12)
                self._move(side, 6, back, 180)
                reached = back
                print(f"[ET-Bridge] Soft grip contact at {ma:.0f} mA, pos {pos}", flush=True)
                break
        bus.set_torque_limit(6, GRIP_SOFT_LIMIT)
        return {"contact": contact, "gripper_pos": reached}

    def _run_new_action(self, action: str, start: dict):
        if action == "hold_object":
            self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
            self._extend_forward("right", start, GRIP_OPEN)
            self._pause(2.5)  # Zeit, damit David/Lina etwas in die Hand legen koennen
            info = self._soft_close_gripper("right")
            self._pause(0.4)
            # Arm sanft zurueck in die Startpose; NUR der Greifer haelt weiter weich.
            for sid in (1, 2, 3, 4, 5):
                if ("right", sid) in start:
                    self._move("right", sid, start[("right", sid)], RETURN_SPEED)
            self._pause(1.2)
            self._holding = True
            if info["contact"]:
                self._action_message = "Ich halte es ganz vorsichtig fest. Sag 'lass los', wenn du es wiederhaben moechtest."
            else:
                self._action_message = "Ich habe die Hand geschlossen und halte sanft. Sag 'lass los' zum Loslassen."

        elif action == "release_object":
            self._enable("right", [sid for sid in (1, 2, 3, 4, 5, 6) if ("right", sid) in start])
            # Hand leicht nach vorn reichen, dann oeffnen
            tgt = self._forward_targets("right", start, extra_lift=-80)
            self._move("right", 2, tgt[2], 300)
            self._move("right", 3, tgt[3], 300)
            self._pause(0.9)
            self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
            self._move("right", 6, GRIP_OPEN, 300)
            self._pause(1.5)  # Zeit zum Herausnehmen
            self._move("right", 6, start.get(("right", 6), GRIP_REST), 280)
            self._pause(0.5)
            self._holding = False
            self._action_message = "Bitte schoen, ich habe losgelassen."

        elif action == "high_five":
            self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
            self._extend_forward("right", start, GRIP_OPEN, extra_lift=160, speed=340)
            self._pause(2.5)
            self._action_message = "High Five!"

        elif action == "fist_bump":
            self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
            self._extend_forward("right", start, GRIP_CLOSED, extra_lift=-40, speed=320)
            self._pause(2.5)
            self._action_message = "Fist Bump!"

        elif action == "rock_paper_scissors":
            self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
            self._extend_forward("right", start, start.get(("right", 6), GRIP_REST), extra_lift=40, speed=340)
            self._pause(0.8)
            base2 = self._forward_targets("right", start, 40)[2]
            base3 = self._forward_targets("right", start, 40)[3]
            for _ in range(3):  # rhythmisches Zaehlen: 1, 2, 3
                self._move("right", 2, clamp_pos(base2 + 140), 420)
                self._move("right", 3, clamp_pos(base3 - 120), 420)
                self._pause(0.32)
                self._move("right", 2, base2, 420)
                self._move("right", 3, base3, 420)
                self._pause(0.32)
            choice = random.choice(RPS_CHOICES)
            self._last_choice = choice
            if choice == "Stein":
                self._move("right", 5, PRESENT_ID5, 320)
                self._move("right", 6, GRIP_CLOSED, 340)
            elif choice == "Schere":
                self._move("right", 5, 1600, 320)
                self._move("right", 6, GRIP_HALF, 340)
            else:
                self._move("right", 5, PRESENT_ID5, 320)
                self._move("right", 6, GRIP_OPEN, 340)
            self._pause(0.6)
            # Hold the chosen RPS pose so Lina & David see it and E.T. can look with the camera first.
            # Gentle holding torque + 30s safety auto-park watchdog protect the servos.
            for sid in range(1, 7):
                self.right.set_torque_limit(sid, RPS_HOLD_TORQUE_LIMIT)
            self._rps_holding = True
            self._rps_start = {k: v for k, v in start.items() if k[0] == "right"}
            self._start_rps_watchdog()
            self._action_message = f"Schere, Stein, Papier: E.T. zeigt {choice} und haelt die Hand oben!"

        elif action == "shrug":
            for side in ("left", "right"):
                self._enable(side, [sid for sid in (1, 2, 3, 4, 5) if (side, sid) in start])
            self._enable("left", [7, 8])
            for side, outward in (("left", YAW_OUT_LEFT), ("right", YAW_OUT_RIGHT)):
                self._move(side, 2, clamp_pos(start[(side, 2)] + 240), 300)
                self._move(side, 3, clamp_pos(start[(side, 3)] - 160), 300)
                # wrists roll outward (mirrored like the base yaw)
                self._move(side, 5, clamp_pos(start[(side, 5)] + outward * 220), 300)
                self._move(side, 1, clamp_pos(start[(side, 1)] + outward * 120), 280)
            self._move("left", 7, self._head_pan(HEAD_PAN_CENTER + 140), 280)
            self._move("left", 8, self._head_tilt(HEAD_TILT_CENTER - 90), 280)
            self._pause(1.8)
            self._action_message = "Keine Ahnung!"

        elif action == "bow":
            for side in ("left", "right"):
                self._enable(side, [sid for sid in (1, 2, 3, 4, 5) if (side, sid) in start])
            self._enable("left", [7, 8])
            self._move("left", 8, self._head_tilt(2150), 280)  # Kopf sanft nach unten
            for side, outward in (("left", YAW_OUT_LEFT), ("right", YAW_OUT_RIGHT)):
                self._move(side, 1, clamp_pos(start[(side, 1)] + outward * 280), 280)
                self._move(side, 2, clamp_pos(start[(side, 2)] + 260), 280)
                self._move(side, 3, clamp_pos(start[(side, 3)] - 220), 280)
            self._pause(1.8)
            self._action_message = "Ich verbeuge mich."

        elif action == "clap":
            for side in ("left", "right"):
                self._enable(side, [sid for sid in (1, 2, 3, 4, 5) if (side, sid) in start])
            # Nach vorn und nach innen. Innen = entgegen der Aussenrichtung.
            inward = {"left": -YAW_OUT_LEFT, "right": -YAW_OUT_RIGHT}
            open_yaw = 180
            close_yaw = 340   # bleibt mit Sicherheitsabstand, damit die Greifer nicht hart zusammenstossen
            for side in ("left", "right"):
                self._move(side, 2, clamp_pos(start[(side, 2)] + 460), 320)
                self._move(side, 3, clamp_pos(start[(side, 3)] - 420), 320)
                self._move(side, 4, PRESENT_ID4, 300)
                self._move(side, 5, PRESENT_ID5, 300)
                self._move(side, 1, clamp_pos(start[(side, 1)] + inward[side] * open_yaw), 300)
            self._pause(1.0)
            for _ in range(3):
                for side in ("left", "right"):
                    self._move(side, 1, clamp_pos(start[(side, 1)] + inward[side] * close_yaw), 380)
                self._pause(0.38)
                for side in ("left", "right"):
                    self._move(side, 1, clamp_pos(start[(side, 1)] + inward[side] * open_yaw), 380)
                self._pause(0.38)
            self._action_message = "Klatsch, klatsch, klatsch!"

        elif action == "point_left":
            self._enable("left", [sid for sid in (1, 2, 3, 4, 5, 6, 7, 8) if ("left", sid) in start])
            self._move("left", 1, clamp_pos(start[("left", 1)] + YAW_OUT_LEFT * 520), 300)
            self._move("left", 2, clamp_pos(start[("left", 2)] + 680), 320)
            self._move("left", 3, clamp_pos(start[("left", 3)] - 620), 320)
            self._move("left", 4, PRESENT_ID4, 300)
            self._move("left", 5, PRESENT_ID5, 300)
            self._move("left", 6, GRIP_REST, 300)
            self._move("left", 7, self._head_pan(HEAD_PAN_CENTER - 420), 300)
            self._move("left", 8, self._head_tilt(HEAD_TILT_CENTER), 300)
            self._pause(2.5)
            self._action_message = "Ich zeige nach links."

        elif action == "point_right":
            self._enable("right", [sid for sid in (1, 2, 3, 4, 5, 6) if ("right", sid) in start])
            self._enable("left", [7, 8])
            self._move("right", 1, clamp_pos(start[("right", 1)] + YAW_OUT_RIGHT * 520), 300)
            self._move("right", 2, clamp_pos(start[("right", 2)] + 680), 320)
            self._move("right", 3, clamp_pos(start[("right", 3)] - 620), 320)
            self._move("right", 4, PRESENT_ID4, 300)
            self._move("right", 5, PRESENT_ID5, 300)
            self._move("right", 6, GRIP_REST, 300)
            self._move("left", 7, self._head_pan(HEAD_PAN_CENTER + 420), 300)
            self._move("left", 8, self._head_tilt(HEAD_TILT_CENTER), 300)
            self._pause(2.5)
            self._action_message = "Ich zeige nach rechts."

    # ---- head USB camera capture (zero-install macOS AVFoundation via Swift) -----
    def _ensure_cam_helper(self):
        src_path = "/tmp/et_cam_snap.swift"
        if os.path.isfile(CAM_SNAP_BIN) and os.access(CAM_SNAP_BIN, os.X_OK):
            try:
                with open(src_path, "r", encoding="utf-8") as f:
                    if f.read() == SWIFT_CAM_SOURCE:
                        return CAM_SNAP_BIN
            except OSError:
                pass
            # binary exists but was built from an older helper source -> rebuild
        try:
            with open(src_path, "w", encoding="utf-8") as f:
                f.write(SWIFT_CAM_SOURCE)
            res = subprocess.run(
                ["/usr/bin/swiftc", "-O", src_path, "-o", CAM_SNAP_BIN],
                capture_output=True, text=True, timeout=30,
            )
            if res.returncode == 0 and os.path.isfile(CAM_SNAP_BIN):
                print(f"[ET-Bridge] Compiled Swift camera helper at {CAM_SNAP_BIN}", flush=True)
                return CAM_SNAP_BIN
        except Exception as e:
            print(f"[ET-Bridge] swiftc unavailable ({e}), will use swift interpreter", flush=True)
        return None

    def refresh_cameras(self, profiler_output: str = None) -> dict:
        with self._cam_lock:
            if self.sim and profiler_output is None:
                self.camera_uids = {
                    "head": self.camera_overrides.get("head") or "sim-head",
                    "wrist_left": self.camera_overrides.get("wrist_left") or "sim-wrist_left",
                    "wrist_right": self.camera_overrides.get("wrist_right") or "sim-wrist_right",
                    "room": self.camera_overrides.get("room") or "sim-room",
                }
                self.camera_details = {
                    r: {"name": f"sim:{r}", "uid": u, "source": "sim"}
                    for r, u in self.camera_uids.items()
                }
            else:
                disc = discover_cameras(profiler_output=profiler_output, overrides=self.camera_overrides)
                self.camera_uids = disc["uids"]
                self.camera_details = disc["details"]
            self.camera_uid = self.camera_uids.get("head") or DEFAULT_CAMERA_UID
            return {"uids": dict(self.camera_uids), "details": dict(self.camera_details)}

    def get_camera_uid(self, camera: str = "head") -> str:
        role = {"left_wrist": "wrist_left", "right_wrist": "wrist_right"}.get(camera, camera)
        with self._cam_lock:
            uid = self.camera_uids.get(role)
        if not uid and not self.sim:
            self.refresh_cameras()
            with self._cam_lock:
                uid = self.camera_uids.get(role)
        return uid or ""

    def _cam_helper_env(self, role: str = "head") -> dict:
        env = dict(os.environ)
        if role != "head":
            env["ET_CAM_ROTATE_180"] = "0"
            env["ET_CAM_ENHANCE"] = "0"
            return env
        cfg = load_camera_config()
        env["ET_CAM_ROTATE_180"] = "1" if cfg.get("rotate_180", False) else "0"
        exp = cfg.get("exposure") or {}
        det = self.camera_details.get("head") or {}
        is_rs = (det.get("source") == "realsense_d415") or _is_realsense_cam(det)
        sw_enh = bool(exp.get("software_enhance", True)) and is_rs
        env["ET_CAM_ENHANCE"] = "1" if sw_enh else "0"
        env["ET_CAM_SHADOW"] = str(exp.get("shadow_amount", 0.72))
        env["ET_CAM_HIGHLIGHT"] = str(exp.get("highlight_amount", 0.78))
        env["ET_CAM_TARGET_LUMA"] = str(exp.get("target_mean_luma", 100.0))
        return env

    def apply_d415_uvc_if_needed(self, role: str = "head", force: bool = False) -> None:
        if self.sim or role != "head":
            return
        now = time.time()
        last = getattr(self, "_last_uvc_apply_t", 0.0)
        if not force and (now - last) < 60.0:
            return
        cfg = load_camera_config()
        exp = cfg.get("exposure") or {}
        if not exp.get("uvc_enabled", True):
            return
        det = self.camera_details.get("head") or {}
        if not ((det.get("source") == "realsense_d415") or _is_realsense_cam(det)):
            return
        if not (os.path.isfile(D415_UVC_BIN) and os.access(D415_UVC_BIN, os.X_OK)):
            return
        args = [
            D415_UVC_BIN,
            f"backlight={int(exp.get('backlight', 1))}",
            f"brightness={int(exp.get('brightness', 24))}",
            f"gamma={int(exp.get('gamma', 420))}",
            f"power_line={int(exp.get('power_line', 1))}",
            f"ae_priority={int(exp.get('ae_priority', 1))}",
        ]
        try:
            subprocess.run(args, capture_output=True, text=True, timeout=3)
            self._last_uvc_apply_t = now
        except Exception:
            pass

    def _run_cam_snap(self, uid: str, out_path: str, role: str = "head"):
        self.apply_d415_uvc_if_needed(role)
        env = self._cam_helper_env(role)
        helper = self._ensure_cam_helper()
        if helper:
            return subprocess.run(
                [helper, uid, out_path],
                capture_output=True, text=True, timeout=10, env=env,
            )
        src_path = "/tmp/et_cam_snap.swift"
        with open(src_path, "w", encoding="utf-8") as f:
            f.write(SWIFT_CAM_SOURCE)
        return subprocess.run(
            ["/usr/bin/swift", src_path, uid, out_path],
            capture_output=True, text=True, timeout=15, env=env,
        )

    def _capture_jpeg_base64(self, camera: str = "head") -> str:
        if self.sim:
            return SIM_DUMMY_JPEG_B64
        # D415 depth server (root) holds the camera; UVC colour then times out.
        # Use the colour image served by the depth server when it is available.
        _role0 = {"left_wrist": "wrist_left", "right_wrist": "wrist_right"}.get(camera, camera)
        if _role0 == "head":
            _jpg = depth_server_color_jpeg()
            if _jpg:
                return base64.b64encode(_jpg).decode("ascii")
        role = {"left_wrist": "wrist_left", "right_wrist": "wrist_right"}.get(camera, camera)
        uid = self.get_camera_uid(role)
        if not uid:
            raise RuntimeError(f"Kamera '{role}' nicht gefunden (keine UID erkannt).")
        fd, out_path = tempfile.mkstemp(prefix=f"et_see_{role}_", suffix=".jpg")
        os.close(fd)
        try:
            res = self._run_cam_snap(uid, out_path, role=role)
            if res.returncode != 0:
                err = (res.stderr or res.stdout or f"exit {res.returncode}").strip()
                # Auto-refresh camera discovery once if USB topology shifted!
                if "CAMERA_NOT_FOUND" in err:
                    self.refresh_cameras()
                    new_uid = self.get_camera_uid(role)
                    if new_uid and new_uid != uid:
                        uid = new_uid
                        res = self._run_cam_snap(uid, out_path, role=role)
                        err = (res.stderr or res.stdout or f"exit {res.returncode}").strip()
            if res.returncode != 0:
                err = (res.stderr or res.stdout or f"exit {res.returncode}").strip()
                if "CAMERA_AUTH_DENIED" in err:
                    raise RuntimeError("macOS Kamera-Berechtigung fehlt fuer diesen Prozess.")
                if "CAMERA_NOT_FOUND" in err:
                    raise RuntimeError(f"Kamera '{role}' (UID {uid}) nicht gefunden.")
                raise RuntimeError(f"Kamera-Aufnahme ({role}) fehlgeschlagen: {err[:160]}")
            with open(out_path, "rb") as f:
                raw = f.read()
            if len(raw) < 100:
                raise RuntimeError(f"Kamerabild ({role}) war leer.")
            return base64.b64encode(raw).decode("ascii")
        finally:
            try:
                os.unlink(out_path)
            except OSError:
                pass

    def execute_see(self, mode: str = "around") -> dict:
        """Lift E.T.'s head clearly up, take photos from several perspectives with the head
        USB camera, and cleanly return the head to its start pose before torque-off.
        mode "around" (default): Links, Mitte, Rechts, Oben, Unten (5 photos).
        mode "front": Mitte + Oben (2 photos). Never raises."""
        if self._busy:
            return {"status": "busy", "message": "E.T. bewegt sich gerade noch."}
        self._busy = True
        self._moved = {"left": set(), "right": set()}
        t0 = time.time()
        print(f"[ET-Bridge] Executing see mode={mode!r} (sim={self.sim}, cam={self.camera_uid})", flush=True)
        opened = False
        try:
            if self.sim:
                time.sleep(0.25)
                labels = ["Links", "Mitte", "Rechts", "Oben", "Unten"] if mode == "around" else ["Mitte", "Oben"]
                imgs = [{"label": lb, "data_url": "data:image/jpeg;base64," + SIM_DUMMY_JPEG_B64} for lb in labels]
                return {"status": "ok", "images": imgs, "image": imgs[0]["data_url"],
                        "image_base64": SIM_DUMMY_JPEG_B64, "mime": "image/jpeg", "sim": True}

            try:
                self._bus("left").open()
                opened = True
            except PortError as e:
                return {"status": "error_port", "message": str(e)}

            # Wheels must never drive
            if self.right.fd is not None:
                self.right.stop_wheel(9)
                self.right.stop_wheel(10)

            try:
                volts = self.check_power(("left",))
            except PowerError as e:
                return {"status": "error_power", "message": str(e)}

            try:
                start = self._read_start_positions("look_around")
            except RuntimeError as e:
                return {"status": "error_position", "message": str(e)}

            images = []
            errors = []
            s7, s8 = start[("left", 7)], start[("left", 8)]
            # Always anchor to calibrated straight-ahead head neutral (pan 2048, tilt 1850)
            # instead of drifting/drooping torque-off positions.
            c7 = 2048
            t8 = 1850
            t8_up = clamp_pos(t8 - 170)     # 1680: clearly up
            t8_down = clamp_pos(t8 + 200)   # 2050: slightly down toward table/room
            neutral = {("left", 7): c7, ("left", 8): t8}
            print(f"[ET-Bridge] see start: raw=({s7},{s8}) -> calibrated center=({c7},{t8}), up={t8_up}, down={t8_down}", flush=True)
            try:
                self._enable("left", [7, 8])
                self._move("left", 7, c7, 320)
                self._move("left", 8, t8, 320)
                if mode == "around":
                    views = [
                        ("Links", c7 - SEE_PAN_DELTA, t8),
                        ("Mitte", c7, t8),
                        ("Rechts", c7 + SEE_PAN_DELTA, t8),
                        ("Oben", c7, t8_up),
                        ("Unten", c7, t8_down),
                    ]
                else:
                    views = [("Mitte", c7, t8), ("Oben", c7, t8_up)]
                for label, p7, p8 in views:
                    self._move("left", 7, clamp_pos(p7), 320)
                    self._move("left", 8, clamp_pos(p8), 320)
                    time.sleep(0.8 if label == views[0][0] else 0.5)  # arrive + settle (no blur)
                    try:
                        b64 = self._capture_jpeg_base64()
                        images.append({"label": label, "data_url": "data:image/jpeg;base64," + b64})
                        print(f"[ET-Bridge] see photo '{label}' ok ({len(b64)} b64 chars, t={time.time() - t0:.1f}s)", flush=True)
                    except Exception as e:
                        errors.append(f"{label}: {e}")
                        print(f"[ET-Bridge] see photo '{label}' failed: {e}", flush=True)
            finally:
                try:
                    self._return_to_start(neutral)
                except Exception as e:
                    print(f"[ET-Bridge] Return-to-start error after see: {e!r}", flush=True)

            if not images:
                return {"status": "error", "message": "; ".join(errors) or "Kein Foto aufgenommen."}
            center = next((im for im in images if im["label"] == "Mitte"), images[0])
            res = {
                "status": "ok",
                "images": images,
                "image": center["data_url"],
                "image_base64": center["data_url"].split(",", 1)[1],
                "mime": "image/jpeg",
                "volts": volts,
                "tilt_start": s8,
                "tilt_up": t8,
            }
            if errors:
                res["partial_errors"] = errors
            print(f"[ET-Bridge] see done: {len(images)} photos in {time.time() - t0:.1f}s", flush=True)
            return res
        except Exception as e:
            print(f"[ET-Bridge] Error during see: {e!r}", flush=True)
            return {"status": "error", "message": str(e)}
        finally:
            try:
                if not self.sim and opened:
                    self._safe_shutdown(keep_soft_grip=self._holding, keep_rps_hold=self._rps_holding, sides=("left",))
                elif not self.sim:
                    self.left.close()
            finally:
                self._busy = False


    def execute_action(self, action: str) -> dict:
        """Returns {"status": ..., "message": ...}. Never raises."""
        if action not in ACTION_BOARDS:
            return {"status": f"unknown_action:{action}", "message": f"Unbekannte Geste: {action}"}
        if self._busy:
            return {"status": "busy", "message": "E.T. fuehrt gerade noch eine Geste aus."}
        self._busy = True
        self._moved = {"left": set(), "right": set()}
        self._cancel_rps_watchdog()
        was_rps_holding = self._rps_holding
        saved_rps_start = dict(self._rps_start) if self._rps_start else None
        if action != "rock_paper_scissors":
            self._rps_holding = False
            self._rps_start = None
        print(f"[ET-Bridge] Executing action={action!r} (sim={self.sim}, was_rps={was_rps_holding})", flush=True)
        opened = False
        try:
            sides = ACTION_BOARDS[action]
            open_sides = list(sides)
            if action in HEAD_ACTIONS and "left" not in open_sides:
                open_sides.append("left")
            if was_rps_holding and "right" not in open_sides:
                open_sides.append("right")
            try:
                if not self.sim:
                    for side in open_sides:
                        self._bus(side).open()
                opened = True
            except PortError as e:
                return {"status": "error_port", "message": str(e)}

            # Wheels must never drive during gestures
            if self._board_open("right") and ("right" in open_sides or self.right.fd is not None):
                self.right.stop_wheel(9)
                self.right.stop_wheel(10)

            try:
                volts = self.check_power(tuple(open_sides))
            except PowerError as e:
                print(f"[ET-Bridge] Power check failed: {e}", flush=True)
                return {"status": "error_power", "message": str(e)}
            print(f"[ET-Bridge] Voltage OK: {volts}", flush=True)

            self._last_choice = None
            self._action_message = None
            start = None
            if action != "park":
                try:
                    start = self._read_start_positions(action)
                except RuntimeError as e:
                    print(f"[ET-Bridge] {e}", flush=True)
                    return {"status": "error_position", "message": str(e)}
                print(f"[ET-Bridge] Start positions: {start}", flush=True)

            if action == "park":
                # Parken gibt ein gehaltenes Objekt frei und stellt die volle Greiferkraft wieder her.
                for side in ("left", "right"):
                    self._bus(side).set_torque_limit(6, GRIP_FULL_LIMIT)
                self._holding = False

            # If we were holding an RPS pose and now run another round or a follow-up action,
            # restore full torque limit on right arm and anchor return-to-start to the original pre-RPS pose.
            if was_rps_holding:
                for sid in range(1, 7):
                    self.right.set_torque_limit(sid, GRIP_FULL_LIMIT)
                if start is not None and saved_rps_start:
                    for k, v in saved_rps_start.items():
                        start[k] = v

            returned = None
            try:
                if action in (
                    "hold_object", "release_object", "high_five", "fist_bump",
                    "rock_paper_scissors", "shrug", "bow", "clap", "point_left", "point_right",
                ):
                    self._run_new_action(action, start or {})
                else:
                    self._run_gesture(action, start or {})
            finally:
                # Always go back to the exact start pose BEFORE finally: switches torque off.
                # - rock_paper_scissors holds its pose until the follow-up reaction / park / 30s watchdog.
                # - hold_object returns joints 1-5 itself and leaves gripper ID 6 softly closed.
                if action == "rock_paper_scissors" and self._rps_holding:
                    returned = False
                elif start:
                    try:
                        if action == "hold_object":
                            arm_start = {k: v for k, v in start.items() if k != ("right", 6)}
                            returned = self._return_to_start(arm_start)
                        else:
                            returned = self._return_to_start(start)
                    except Exception as e:
                        returned = False
                        print(f"[ET-Bridge] Return-to-start error: {e!r}", flush=True)
            if action == "release_object":
                self.right.set_torque_limit(6, GRIP_FULL_LIMIT)
                self._holding = False
            msg = self._action_message or f"{action} ausgefuehrt"
            if self.sim:
                msg = f"Simulation: {msg}"
            res = {"status": "ok", "message": msg, "volts": volts}
            if self.sim:
                res["sim"] = True
            if returned is not None:
                res["returned_to_start"] = returned
            if action == "rock_paper_scissors":
                res["choice"] = self._last_choice
                res["holding_rps"] = self._rps_holding
            if action == "hold_object":
                res["holding"] = True
            return res
        except Exception as e:  # never crash the server
            print(f"[ET-Bridge] Error during {action}: {e!r}", flush=True)
            return {"status": "error", "message": f"Fehler bei {action}: {e}"}
        finally:
            try:
                if opened:
                    self._safe_shutdown(keep_soft_grip=self._holding, keep_rps_hold=self._rps_holding)
                elif not self.sim:
                    self._close_all()
            finally:
                self._busy = False


WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


async def ws_send_text(writer: asyncio.StreamWriter, text: str):
    payload = text.encode("utf-8")
    n = len(payload)
    if n < 126:
        header = bytes([0x81, n])
    elif n < 65536:
        header = struct.pack("!BBH", 0x81, 126, n)
    else:
        header = struct.pack("!BBQ", 0x81, 127, n)
    writer.write(header + payload)
    await writer.drain()


async def ws_recv_frame(reader: asyncio.StreamReader):
    hdr = await reader.readexactly(2)
    opcode = hdr[0] & 0x0F
    masked = (hdr[1] & 0x80) != 0
    length = hdr[1] & 0x7F
    if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]
    mask = await reader.readexactly(4) if masked else b""
    data = bytearray(await reader.readexactly(length))
    if masked:
        for i in range(length):
            data[i] ^= mask[i % 4]
    return opcode, bytes(data)


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter, controller: ETRobotController):
    peer = writer.get_extra_info("peername")
    try:
        req = await reader.readuntil(b"\r\n\r\n")
        headers = {}
        for line in req.decode("utf-8", errors="ignore").split("\r\n")[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        ws_key = headers.get("sec-websocket-key")
        if not ws_key:
            writer.write(b"HTTP/1.1 400 Bad Request\r\n\r\n")
            await writer.drain()
            return

        accept = base64.b64encode(hashlib.sha1((ws_key + WS_GUID).encode()).digest()).decode()
        resp = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        )
        writer.write(resp.encode())
        await writer.drain()
        print(f"[ET-Bridge] Client connected: {peer}", flush=True)
        await ws_send_text(writer, json.dumps({"type": "hello", "sim": controller.sim, "actions": sorted(ACTION_BOARDS)}))

        while True:
            opcode, payload = await ws_recv_frame(reader)
            if opcode == 0x8:
                break
            if opcode == 0x9:
                writer.write(bytes([0x8A, len(payload)]) + payload)
                await writer.drain()
                continue
            if opcode == 0x1:
                try:
                    msg = json.loads(payload.decode("utf-8"))
                except Exception:
                    continue
                if msg.get("type") == "action" and msg.get("action"):
                    action = str(msg["action"])
                    try:
                        result = await asyncio.to_thread(controller.execute_action, action)
                    except Exception as e:
                        result = {"status": "error", "message": str(e)}
                    ack = {"type": "ack", "action": action}
                    ack.update(result)
                    print(f"[ET-Bridge] ack: {ack}", flush=True)
                    await ws_send_text(writer, json.dumps(ack, ensure_ascii=False))
                elif msg.get("type") == "see":
                    req_id = str(msg.get("request_id") or "")
                    mode = "front" if msg.get("mode") == "front" else "around"
                    try:
                        result = await asyncio.to_thread(controller.execute_see, mode)
                    except Exception as e:
                        result = {"status": "error", "message": str(e)}
                    frame = {"type": "vision_frame", "request_id": req_id}
                    n_imgs = len(result.get("images") or [])
                    frame.update(result)
                    b64_len = len(frame.get("image_base64", ""))
                    print(f"[ET-Bridge] vision_frame req={req_id} status={frame.get('status')} images={n_imgs} b64_chars={b64_len}", flush=True)
                    await ws_send_text(writer, json.dumps(frame, ensure_ascii=False))
    except (asyncio.IncompleteReadError, ConnectionResetError, BrokenPipeError):
        pass
    except Exception as e:
        print(f"[ET-Bridge] Client error {peer}: {e!r}", flush=True)
    finally:
        print(f"[ET-Bridge] Client disconnected: {peer}", flush=True)
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass



# ---------------------------------------------------------------------------
# E.T. MCP v1 Bridge Adapter (System 0/1 integration with real serial buses)
# ---------------------------------------------------------------------------

def _build_mcp_client(controller: ETRobotController, mcp_url: str, token: str):
    """Build BridgeHardwareAdapter + BridgeMcpExecutor + EtMcpBridgeClient using et_mcp_client.py."""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    if script_dir not in sys.path:
        sys.path.insert(0, script_dir)
    import et_mcp_client  # pure-stdlib sibling module

    class BridgeHardwareAdapter(et_mcp_client.HardwareAdapter):
        def __init__(self, ctrl: ETRobotController):
            self.ctrl = ctrl
            self.mode = "sim" if ctrl.sim else "hardware"
            self.tick_sleep = 0.0 if ctrl.sim else et_mcp_client.TICK_INTERVAL_SEC

        def _ensure_open(self, side: str):
            bus = self.ctrl._bus(side)
            if not self.ctrl.sim and bus.fd is None:
                bus.open()
            return bus

        def close_all(self):
            if not self.ctrl.sim:
                self.ctrl._close_all()

        def read_voltage(self, side: str) -> float:
            bus = self._ensure_open(side)
            ids = (1, 7) if side == "left" else (1, 9)
            for sid in ids:
                v = bus.read_voltage(sid)
                if v is not None:
                    return float(v)
            raise RuntimeError(f"{bus.name}: kein Servo antwortet. {POWER_HINT}")

        def read_arm_positions(self, arm: str):
            bus = self._ensure_open(arm)
            out = {}
            for sid in range(1, 7):
                p = bus.read_position(sid)
                if p is None:
                    raise RuntimeError(f"{bus.name} Servo {sid}: keine Position lesbar.")
                out[sid] = int(p)
            return out

        def read_head_positions(self):
            bus = self._ensure_open("left")
            out = {}
            for sid in (7, 8):
                p = bus.read_position(sid)
                if p is None:
                    raise RuntimeError(f"Linkes Board Kopf-Servo {sid}: keine Position lesbar.")
                out[sid] = int(p)
            note_head_pose(out.get(7), out.get(8), "bridge_read")
            return out


        def write_arm_positions(self, arm: str, targets):
            bus = self._ensure_open(arm)
            for sid, pos in targets.items():
                bus.move_to(int(sid), int(pos), speed=450)

        def write_head_positions(self, targets):
            bus = self._ensure_open("left")
            for sid, pos in targets.items():
                bus.move_to(int(sid), int(pos), speed=380)
            try:
                t = {int(k): int(v) for k, v in targets.items()}
                if 8 in t:
                    with _HEAD_POSE_LOCK:
                        pan = t.get(7, _HEAD_POSE_CACHE.get("pan"))
                    note_head_pose(pan, t[8], "bridge_write")
            except Exception:
                pass

        def set_torque_enable(self, side: str, servo_ids, enabled: bool) -> None:
            bus = self._ensure_open(side)
            for sid in servo_ids:
                if enabled:
                    bus.prepare_position_servo(int(sid))
                else:
                    bus.set_torque(int(sid), False)

        def set_torque_limit(self, arm: str, servo_id: int, limit: int) -> None:
            bus = self._ensure_open(arm)
            bus.set_torque_limit(int(servo_id), int(limit))

        def read_current_units(self, arm: str, servo_id: int) -> int:
            bus = self._ensure_open(arm)
            ma = bus.read_current_ma(int(servo_id))
            if ma is None:
                return 0
            return int(round(ma / CURRENT_UNIT_MA))

        def zero_wheels(self) -> None:
            if self.ctrl._board_open("right"):
                self.ctrl.right.stop_wheel(9)
                self.ctrl.right.stop_wheel(10)

        def read_wheel_voltages(self):
            bus = self._ensure_open("right")
            return {wid: bus.read_voltage(wid) for wid in (9, 10)}

        def prepare_wheels(self):
            bus = self._ensure_open("right")
            for wid in (9, 10):
                bus.write_bytes(wid, REG_GOAL_SPEED, struct.pack("<H", 0))
                bus.write_bytes(wid, 33, bytes([1]))   # wheel mode
                bus.write_bytes(wid, 41, bytes([20]))  # gentle acceleration
                bus.set_torque(wid, True)

        def set_wheel_speeds(self, speed9, speed10):
            bus = self._ensure_open("right")
            bus.write_bytes(9, REG_GOAL_SPEED, struct.pack("<H", encode_wheel_signed(int(speed9))))
            bus.write_bytes(10, REG_GOAL_SPEED, struct.pack("<H", encode_wheel_signed(int(speed10))))

        def stop_wheels_torque_off(self):
            bus = self._ensure_open("right")
            for wid in (9, 10):
                bus.stop_wheel(wid)  # reg 46 = 0, then reg 40 = 0

        def _vision_locate_url(self) -> str:
            base = mcp_url.strip()
            if base.startswith("wss://"):
                base = "https://" + base[6:]
            elif base.startswith("ws://"):
                base = "http://" + base[5:]
            # Strip /ws/bridge suffix if present
            if "/ws/" in base:
                base = base.split("/ws/", 1)[0]
            return base.rstrip("/") + "/api/vision-locate"

        def list_cameras(self):
            if not self.ctrl.sim:
                self.ctrl.refresh_cameras()
            return {
                "uids": dict(self.ctrl.camera_uids),
                "details": dict(self.ctrl.camera_details),
            }

        def snap(self, camera: str):
            role = et_mcp_client.normalize_camera_name(camera)
            if self.ctrl.sim:
                b64 = SIM_DUMMY_JPEG_B64
                uid = self.ctrl.camera_uids.get(role) or f"sim-{role}"
                name = f"sim:{role}"
            else:
                b64 = self.ctrl._capture_jpeg_base64(role)
                uid = self.ctrl.get_camera_uid(role)
                name = (self.ctrl.camera_details.get(role) or {}).get("name", role)
            return {
                "camera": role,
                "camera_uid": uid,
                "camera_name": name,
                "mime": "image/jpeg",
                "image_base64": b64,
                "bytes": len(base64.b64decode(b64)),
            }

        def locate_object(self, image_b64: str, target: str, camera: str):
            if self.ctrl.sim:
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
            url = self._vision_locate_url()
            payload = json.dumps({
                "image_base64": image_b64,
                "target": target,
                "camera": camera,
            }).encode("utf-8")
            req = urllib.request.Request(
                url,
                data=payload,
                method="POST",
                headers={
                    "Content-Type": "application/json",
                    "Authorization": f"Bearer {token}",
                    "User-Agent": "et-bridge/1.1",
                },
            )
            try:
                with urllib.request.urlopen(req, timeout=25) as resp:
                    body = json.loads(resp.read().decode("utf-8"))
            except urllib.error.HTTPError as he:
                err_txt = he.read().decode("utf-8", errors="replace")[:200]
                raise RuntimeError(f"Vision locate HTTP {he.code}: {err_txt}")
            except Exception as exc:
                raise RuntimeError(f"Vision locate request failed: {exc}")
            if not body.get("ok"):
                raise RuntimeError(f"Vision locate error: {body.get('error') or body}")
            return body

    class BridgeMcpExecutor(et_mcp_client.EtMcpExecutor):
        def __init__(self, adapter: BridgeHardwareAdapter, ctrl: ETRobotController):
            super().__init__(adapter=adapter)
            self.ctrl = ctrl

        def _watchdog_guard(self):
            """Serialize MCP auto-park with face-app gestures; retry if the robot is busy."""
            import contextlib

            @contextlib.contextmanager
            def guard():
                if self.ctrl._busy:
                    yield False
                    return
                with self.ctrl._serial_lock:
                    if self.ctrl._busy:
                        yield False
                        return
                    self.ctrl._busy = True
                    try:
                        yield True
                    finally:
                        try:
                            self.adapter.zero_wheels()
                        except Exception:
                            pass
                        try:
                            self.adapter.close_all()
                        finally:
                            self.ctrl._busy = False
            return guard()

        def _tool_run_action(self, args):
            action = args.get("action")
            if action not in ACTION_BOARDS:
                raise et_mcp_client.SafetyViolation(
                    f"Refused action={action!r}: must be one of {sorted(ACTION_BOARDS.keys())}."
                )
            res = self.ctrl.execute_action(action)
            if res.get("status") != "ok":
                raise RuntimeError(res.get("message") or f"Action {action} failed: {res.get('status')}")
            return {"ok": True, "action": action, **res}

        def execute_tool(self, name: str, args=None):
            args = args if isinstance(args, dict) else {}
            if name == "et_stop":
                self.ctrl._cancel_rps_watchdog()
                self.ctrl._rps_holding = False
                self.ctrl._rps_start = None
                return super().execute_tool(name, args)

            if name == "et_run_action":
                # Route directly through ETRobotController (manages its own busy lock, ports & safe shutdown)
                with self._motion_lock:
                    self.abort_event.clear()
                    t0 = time.monotonic()
                    try:
                        res = self._tool_run_action(args)
                        self._audit(name, args, True, None, (time.monotonic() - t0) * 1000.0)
                        return {"ok": True, "result": res}
                    except Exception as exc:
                        self._audit(name, args, False, str(exc), (time.monotonic() - t0) * 1000.0)
                        return {"ok": False, "error": str(exc)}

            if name == "et_status":
                with self.ctrl._serial_lock:
                    if self.ctrl._busy:
                        return {"ok": False, "error": "E.T. fuehrt gerade noch eine Bewegung aus."}
                    try:
                        return attach_lidar_status(super().execute_tool(name, args))
                    finally:
                        self.adapter.close_all()

            if name in ("et_snap", "et_locate_object", "et_calibration_status", "et_calibrate_point"):
                return super().execute_tool(name, args)

            # Motion tools (et_look, et_move_arm, et_set_gripper, et_run_sequence, et_park)
            with self.ctrl._serial_lock:
                if self.ctrl._busy:
                    return {"ok": False, "error": "E.T. fuehrt gerade noch eine Bewegung aus."}
                self.ctrl._cancel_rps_watchdog()
                self.ctrl._rps_holding = False
                self.ctrl._rps_start = None
                self.ctrl._busy = True
                try:
                    return super().execute_tool(name, args)
                finally:
                    try:
                        self.adapter.zero_wheels()
                    except Exception:
                        pass
                    self.adapter.close_all()
                    self.ctrl._busy = False

    adapter = BridgeHardwareAdapter(controller)
    executor = BridgeMcpExecutor(adapter, controller)
    client = et_mcp_client.EtMcpBridgeClient(ws_url=mcp_url, bridge_token=token, executor=executor)
    return adapter, executor, client


def _load_mcp_token(token_file: str) -> str:
    env_tok = os.environ.get("BRIDGE_AUTH_TOKEN")
    if env_tok and env_tok.strip():
        return env_tok.strip()
    if token_file and os.path.isfile(token_file):
        with open(token_file, "r", encoding="utf-8") as fh:
            return fh.read().strip()
    return ""


async def main():
    parser = argparse.ArgumentParser(description="E.T. (XLeRobot) WebSocket Bridge")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--sim", action="store_true", help="Run in simulation mode without serial hardware")
    parser.add_argument("--check-voltage", action="store_true", help="Read-only: print ports and servo voltages, never moves a servo")
    parser.add_argument("--camera-uid", default="auto", help="Override head camera UID (default: auto-discover)")
    parser.add_argument("--wrist-left-uid", default="auto", help="Override left wrist camera UID (default: auto-discover)")
    parser.add_argument("--wrist-right-uid", default="auto", help="Override right wrist camera UID (default: auto-discover)")
    parser.add_argument("--room-camera-uid", default="auto", help="Override room camera UID (default: auto-discover)")
    parser.add_argument("--mcp-url", default=DEFAULT_MCP_URL, help="Cloudflare Worker WebSocket URL for E.T. MCP v1")
    parser.add_argument("--mcp-token-file", default=DEFAULT_MCP_TOKEN_FILE, help="Path to file containing BRIDGE_AUTH_TOKEN")
    parser.add_argument("--no-mcp", action="store_true", help="Disable outbound E.T. MCP v1 bridge client")
    args = parser.parse_args()

    if args.check_voltage:
        print(json.dumps(ETRobotController(sim=False).voltage_report(), indent=2, ensure_ascii=False))
        return

    cam_overrides = {
        "head": args.camera_uid,
        "wrist_left": args.wrist_left_uid,
        "wrist_right": args.wrist_right_uid,
        "room": args.room_camera_uid,
    }
    controller = ETRobotController(sim=args.sim, camera_overrides=cam_overrides)
    print(f"[ET-Bridge] Discovered cameras: {json.dumps(controller.camera_uids)}", flush=True)
    if not args.sim:
        t_cam = time.time()
        helper = controller._ensure_cam_helper()
        if helper:
            print(f"[ET-Bridge] Camera helper ready: {helper} ({CAM_HELPER_VERSION}, {time.time() - t_cam:.1f}s)", flush=True)
        else:
            print("[ET-Bridge] Camera helper NOT precompiled - will fall back to swift interpreter", flush=True)
    server = await asyncio.start_server(
        lambda r, w: handle_client(r, w, controller),
        args.host,
        args.port,
    )
    mcp_client = None
    if not args.no_mcp and args.mcp_url:
        token = _load_mcp_token(args.mcp_token_file)
        if token:
            try:
                _, _, mcp_client = _build_mcp_client(controller, args.mcp_url, token)
                mcp_thread = threading.Thread(target=mcp_client.run_forever, name="et-mcp-client", daemon=True)
                mcp_thread.start()
                print(f"[ET-Bridge] E.T. MCP v1 client started -> {args.mcp_url}", flush=True)
            except Exception as e:
                print(f"[ET-Bridge] Failed to start E.T. MCP v1 client: {e!r}", flush=True)
        else:
            print(f"[ET-Bridge] E.T. MCP v1 skipped (no token at {args.mcp_token_file})", flush=True)

    lidar_http = None
    if not args.sim:
        try:
            lidar_mod = _load_et_lidar()
            if lidar_mod is not None:
                lidar_mod.get_shared_reader()
            _CAM_STREAM_CONTROLLER[:] = [controller]
            try:
                import et_floor_guard as _fg_mod
                _fg_mod.set_head_pose_provider(lambda: get_head_pose(controller))
                get_head_pose(controller)
            except Exception as _e:
                print(f"[ET-Bridge] head pose provider unavailable: {_e!r}", flush=True)
            lidar_http = start_lidar_http(controller=controller)
            print(f"[ET-Bridge] LiDAR API on http://{LIDAR_HTTP_HOST}:{LIDAR_HTTP_PORT}/api/lidar", flush=True)
        except Exception as e:
            print(f"[ET-Bridge] LiDAR API unavailable: {e!r}", flush=True)

    mode = "SIMULATION" if args.sim else "HARDWARE"
    print(f"[ET-Bridge] Listening on ws://{args.host}:{args.port} ({mode})", flush=True)
    try:
        async with server:
            await server.serve_forever()
    finally:
        if lidar_http is not None:
            lidar_http.shutdown()
            lidar_http.server_close()
        if not args.sim and _ET_LIDAR is not None:
            lidar_reader = getattr(_ET_LIDAR, "_SHARED", None)
            if lidar_reader is not None:
                lidar_reader.stop()
        try:
            if _HEAD_CAM_STREAM is not None:
                _HEAD_CAM_STREAM.stop(force=True)
        except Exception:
            pass
        controller._cancel_rps_watchdog()
        if mcp_client is not None:
            mcp_client.stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[ET-Bridge] Stopped.", flush=True)
