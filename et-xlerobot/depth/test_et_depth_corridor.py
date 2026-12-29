#!/usr/bin/env python3
"""Synthetic depth tests for the 3D corridor and short-term obstacle memory. No hardware."""
import base64, json, math, os, struct, sys, unittest, zlib
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.expanduser("~"))
import et_depth_corridor as dc
import et_floor_guard as fg
import et_realsense as er
import et_nav as nav

W, H = 80, 60
CFG = {
    "mount": {"tilt_zero_ticks": 1850, "mount_pitch_offset_deg": 0.0, "tilt_axis_height_m": 0.79,
              "camera_above_tilt_axis_m": 0.058, "camera_forward_of_tilt_axis_m": 0.02,
              "drive_pose": {"pan": 2048, "tilt": 2140}},
    "depth": {"enabled": True, "server_url": "http://127.0.0.1:8769"},
}
ST = dc.settings(CFG)
FRONT = ST["front_offset_m"]


def frame(shoe=None, seq=1, pan=2048, tilt=2140, gripper=False, extra_pitch=0.0):
    """shoe = (distance from front edge, lateral y left, height)."""
    mount = CFG["mount"]
    down = (tilt - 1850) / dc.TICKS_PER_DEG
    nominal = math.radians(down)
    a = math.radians(down + extra_pitch)
    ca, sa = math.cos(a), math.sin(a)
    cam_h = 0.79 + 0.058 * math.cos(nominal) - 0.02 * math.sin(nominal)
    shift = 0.02 * math.cos(nominal) + 0.058 * math.sin(nominal)
    yaw = math.radians(-(pan - 2048) / dc.TICKS_PER_DEG)
    cp, sp = math.cos(yaw), math.sin(yaw)
    fx = fy = 634.0
    out = bytearray()
    for y in range(H):
        for x in range(W):
            xc = ((x + .5) * 8 - 320) / fx
            yc = ((y + .5) * 8 - 240) / fy
            xh = ca - yc * sa
            yh = -xc
            zh = -(sa + yc * ca)
            rx, ry = cp * xh - sp * yh, sp * xh + cp * yh
            ox, oy = cp * shift, sp * shift
            t = (cam_h / -zh) if zh < -1e-6 else None
            if shoe is not None:
                d, lateral, height = shoe
                lo_box = (FRONT + d, lateral - .05, 0.0)
                hi_box = (FRONT + d + .12, lateral + .05, height)
                t0, t1 = 0.0, float("inf")
                for o, direction, lo, hi in zip((ox, oy, cam_h), (rx, ry, zh), lo_box, hi_box):
                    if abs(direction) < 1e-12:
                        if o < lo or o > hi:
                            t0, t1 = 1.0, 0.0
                            break
                    else:
                        p, q = (lo - o) / direction, (hi - o) / direction
                        if p > q:
                            p, q = q, p
                        t0, t1 = max(t0, p), min(t1, q)
                if t0 <= t1 and (t is None or t0 < t):
                    t = t0
            z = t if t is not None else 0.0
            if gripper and y >= 44 and (x < 8 or x > 71):
                z = .32
            out += struct.pack("<H", int(round(z * 1000)) if .15 < z < 6 else 0)
    return {"ok": True, "seq": seq, "t_unix": float(seq), "age_s": 0.0,
            "src_width": 640, "src_height": 480, "width": W, "height": H,
            "depth_scale_m": .001, "intrinsics_src": {"fx": fx, "fy": fy, "ppx": 320, "ppy": 240},
            "head": {"pan": pan, "tilt": tilt},
            "data": base64.b64encode(zlib.compress(bytes(out))).decode("ascii")}


class Clock:
    def __init__(self):
        self.t = 0.0
    def __call__(self):
        return self.t


class Corridor(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        with mock.patch.object(fg, "load_live_config", return_value=dict(fg.LIVE_DEFAULTS)):
            self.live = fg.LiveFloorGuard(config=dict(fg.LIVE_DEFAULTS), source=mock.Mock(), clock=self.clock)
        self.live._fg_mod = fg
        self.live._decide_rgb = lambda *a, **k: {"action": "none", "speed_scale": 1.0, "signal": "floor_clear"}
        self.seq = 0
        self.current = frame()
        self.patches = [
            mock.patch.object(er, "load_camera_config", return_value=CFG),
            mock.patch.object(er, "_get_json", side_effect=lambda *a, **k: self.current),
        ]
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in reversed(self.patches):
            p.stop()

    def show(self, shoe=None, advance=0.0, **kw):
        self.seq += 1
        self.clock.t += advance
        self.current = frame(shoe, seq=self.seq, **kw)

    def tick(self):
        return nav.camera_guard_apply(self.live, -600, 600, "forward", False, None, 1, [])

    def test_floor_and_grippers_clear(self):
        self.show(gripper=True)
        self.assertEqual(self.tick(), (-600, 600, None))
        a = dc.analyze(self.current, CFG)
        self.assertGreater(a["self_masked_points"], 0)

    def test_offcenter_shoe_25cm_slows_and_stops(self):
        for lateral in (-.25, .25):
            self.live._depth_memory = None
            self.show((.65, lateral, .10))
            a, b, stop = self.tick()
            self.assertIsNone(stop)
            self.assertEqual((a, b), (-300, 300))
            self.live._depth_memory = None
            # Look farther down so the nearby shoe is directly visible.
            self.show((.32, lateral, .10), tilt=2280)
            self.tick()
            a, b, stop = self.tick()
            self.assertIsNotNone(stop)
            self.assertEqual((a, b), (0, 0))

    def test_shoe_50cm_lateral_is_clear(self):
        for lateral in (-.50, .50):
            self.live._depth_memory = None
            self.show((.35, lateral, .10))
            self.assertEqual(self.tick(), (-600, 600, None))
            self.assertEqual(self.tick(), (-600, 600, None))

    def test_memory_stops_when_shoe_enters_blind_zone(self):
        self.show((.90, -.25, .10))
        a, b, stop = self.tick()
        self.assertIsNone(stop)
        distance = .90
        stopped = False
        empty = frame(None)
        last_cmd = (a, b)
        for _ in range(250):
            dt = .05
            speed = (-last_cmd[0] + last_cmd[1]) / 2.0
            distance -= abs(speed) / 600.0 * ST["mps_at_600"] * dt
            self.seq += 1
            self.clock.t += dt
            self.current = dict(empty, seq=self.seq, t_unix=float(self.seq))
            a, b, stop = self.tick()
            last_cmd = (a, b)
            if stop:
                stopped = True
                break
        self.assertTrue(stopped, self.live.stats.get("depth_last"))
        self.assertAlmostEqual(distance, .40, delta=.04)
        self.assertTrue(self.live.stats["depth_last"]["remembered"])

    def test_memory_does_not_advance_without_motion(self):
        self.show((.80, 0.0, .10))
        self.tick()
        self.live.set_applied_motion(0, 0)
        for _ in range(3):
            self.show(None, advance=.1)
            nav.camera_guard_apply(self.live, 0, 0, "forward", False, None, 1, [])
        self.assertAlmostEqual(self.live._depth_memory.traveled_m, 0.0, places=5)

    def test_head_pan_is_converted_to_robot_frame(self):
        pan_left = int(round(2048 - 20 * dc.TICKS_PER_DEG))
        # Camera looks 20 deg left; a shoe 0.5 m left of the robot stays outside the corridor.
        self.show((.65, .50, .10), pan=pan_left)
        a = dc.analyze(self.current, CFG)
        self.assertAlmostEqual(a["pan_deg"], 20.0, delta=.1)
        m = dc.Memory()
        m.update(a)
        self.assertEqual(m.decide(a["settings"])["action"], "none")
        self.show((.65, .10, .10), pan=pan_left)
        a = dc.analyze(self.current, CFG)
        m = dc.Memory()
        m.update(a)
        d = m.decide(a["settings"])
        self.assertEqual(d["action"], "slow", d)
        self.assertAlmostEqual(d["lateral_m"], .10, delta=.12)

    def test_fitted_floor_with_mount_pitch_offset(self):
        self.show(extra_pitch=16.0)
        a = dc.analyze(self.current, CFG)
        self.assertAlmostEqual(a["pitch_correction_deg"], 16.0, delta=1.0)
        m = dc.Memory(); m.update(a)
        self.assertEqual(m.decide(a["settings"])["action"], "none")
        self.show((.70, -.25, .06), extra_pitch=16.0)
        a = dc.analyze(self.current, CFG)
        m = dc.Memory(); m.update(a)
        d = m.decide(a["settings"])
        self.assertEqual(d["action"], "slow", d)

    def test_depth_dropout_keeps_memory(self):
        self.show((.50, 0.0, .10))
        self.tick()
        self.current = None
        stopped = False
        for _ in range(12):
            self.clock.t += .2
            a, b, stop = self.tick()
            if stop:
                stopped = True
                break
        self.assertTrue(stopped)


if __name__ == "__main__":
    unittest.main(verbosity=2)
