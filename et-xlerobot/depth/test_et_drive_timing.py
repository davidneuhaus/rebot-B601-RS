#!/usr/bin/env python3
"""Regression tests for drive timing, depth-server colour startup, self-mask and slow speed.
Fully mocked: does not open serial ports or move the robot."""
import base64, contextlib, io, math, os, struct, sys, threading, time, unittest, zlib
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.expanduser("~"))
import et_mcp_client as mc
import et_floor_guard as fg
import et_realsense as er
import et_depth_server as ds
from test_et_depth import synth, MOUNT, INTR, W, H


class Clock:
    def __init__(self):
        self.t = 100.0
    def monotonic(self):
        return self.t
    def sleep(self, s):
        self.t += max(0.0, s)
    def time(self):
        return self.t


class DriveTiming(unittest.TestCase):
    def run_drive(self, startup=6.0, direction="forward", decisions=None):
        clock = Clock()
        events = []

        class Adapter:
            def read_wheel_voltages(self): return {9: 12.0, 10: 12.0}
            def prepare_wheels(self): clock.sleep(0.1)
            def set_wheel_speeds(self, a, b): events.append((clock.t, a, b))
            def zero_wheels(self): pass
            def stop_wheels_torque_off(self): pass

        class Cam:
            def start(self): return True
            def stop(self): pass
            def summary(self): return {}

        class Nav:
            _fg_mod = fg
            def start_live_floor_guard(self):
                clock.sleep(startup)
                return Cam()
            def camera_guard_apply(self, live, s9, s10, d, near, goal, tick, trace):
                if decisions:
                    dec = decisions[min(tick - 1, len(decisions) - 1)]
                    a, b = fg.apply_camera_decision_to_wheels(s9, s10, dec)
                    return a, b, None
                return s9, s10, None

        ex = object.__new__(mc.EtMcpExecutor)
        ex.adapter = Adapter()
        ex.abort_event = threading.Event()
        ex._load_et_nav = lambda: Nav()
        ex._lidar_travel_check = lambda d, stop: {"state": "clear", "min_m": 2.0, "stop_m": stop}
        with mock.patch.object(mc, "time", clock), contextlib.redirect_stdout(io.StringIO()):
            res = ex._tool_drive({"direction": direction, "speed": 800, "duration_s": 8,
                                  "stop_distance_m": 0.5})
        return res, events

    def test_slow_camera_start_does_not_shorten_drive(self):
        res, ev = self.run_drive(startup=6.0)
        self.assertEqual(res["stopped_by"], "duration")
        self.assertEqual(ev[0][1:], (-800, 800))
        self.assertEqual(ev[-1][1:], (0, 0))
        moving = ev[-1][0] - ev[0][0]
        self.assertGreaterEqual(moving, 8.0)
        self.assertLess(moving, 8.2)
        self.assertAlmostEqual(res["elapsed_s"], moving, delta=0.01)
        self.assertAlmostEqual(res["setup_s"], 6.1, delta=0.01)
        self.assertTrue(all(a != 0 or b != 0 for _, a, b in ev[:-1]))

    def test_backward(self):
        res, ev = self.run_drive(startup=0.0, direction="backward")
        self.assertEqual(ev[0][1:], (800, -800))
        self.assertGreaterEqual(ev[-1][0] - ev[0][0], 8.0)

    def test_slow_keeps_half_speed_then_restores(self):
        slow = {"action": "slow", "speed_scale": 0.05, "steer_deg": 0.0}
        clear = {"action": "none", "speed_scale": 1.0}
        res, ev = self.run_drive(startup=0.0, decisions=[slow, clear])
        self.assertIn((-400, 400), [(a, b) for _, a, b in ev])
        idx = next(i for i, e in enumerate(ev) if e[1:] == (-400, 400))
        self.assertEqual(ev[idx + 1][1:], (-800, 800))

    def test_slow_floor_and_stop_behavior(self):
        for sc in (0.0, 0.1, -1.0, float("nan"), 0.5):
            a, b = fg.apply_camera_decision_to_wheels(
                -800, 800, {"action": "slow", "speed_scale": sc})
            self.assertEqual((a, b), (-400, 400))
        self.assertEqual(fg.apply_camera_decision_to_wheels(
            -800, 800, {"action": "stop"}), (-800, 800))  # stop is handled by et_nav


class ColourStartup(unittest.TestCase):
    def test_depth_colour_starts_without_uvc(self):
        src = fg.StreamFrameSource()
        frame = {"data": b"x" * 200, "seq": 1, "age_s": 0.0, "source": "depth_server_color"}
        with mock.patch.object(src, "_read_depth_server_color", return_value=frame), \
             mock.patch.object(fg, "_http_json", side_effect=AssertionError("UVC stream must not be used")):
            self.assertTrue(src.start())
            self.assertEqual(src.mode, "depth_server_color")
            self.assertEqual(src.read_new()["source"], "depth_server_color")
            src.stop()

    def test_no_depth_server_uses_uvc(self):
        src = fg.StreamFrameSource()
        with mock.patch.object(src, "_read_depth_server_color", return_value=None), \
             mock.patch.object(fg, "_http_json", return_value={"ok": True, "running": True}) as http:
            self.assertTrue(src.start())
            self.assertEqual(src.mode, "stream")
            self.assertIn("/api/camstream/start", http.call_args[0][0])

    def test_depth_server_loss_falls_back(self):
        src = fg.StreamFrameSource()
        src.mode = "depth_server_color"
        src.started = True
        src._ds_last_ok = time.monotonic() - 2.0
        with mock.patch.object(src, "_read_depth_server_color", return_value=None), \
             mock.patch.object(src, "_read_snapshot", return_value={"data": b"fallback"}) as snap, \
             mock.patch.object(fg.os.path, "exists", return_value=True), \
             mock.patch.object(fg.os, "access", return_value=True):
            self.assertEqual(src.read_new(), {"data": b"fallback"})
            self.assertEqual(src.mode, "snapshot")


class SelfMask(unittest.TestCase):
    def setUp(self):
        self.old = (ds.WORKER.intr, ds.WORKER.scale)
        ds.WORKER.intr = INTR
        ds.WORKER.scale = 0.001

    def tearDown(self):
        ds.WORKER.intr, ds.WORKER.scale = self.old

    def frame(self, obstacle=None):
        snap = synth(obstacle=obstacle)
        buf = bytearray(snap["data"])
        for v in range(int(H * 0.72), H):
            for u in list(range(0, int(W * 0.24))) + list(range(int(W * 0.81), W)):
                struct.pack_into("<H", buf, 2 * (v * W + u), 300)
        snap["data"] = bytes(buf)
        return snap

    def latest(self, snap):
        gw, gh, data = ds._grid(snap)
        return {"ok": True, "seq": 1, "age_s": 0.0, "width": gw, "height": gh,
                "src_width": W, "src_height": H, "depth_scale_m": 0.001,
                "intrinsics_src": INTR, "head": {"tilt": 2140},
                "geometry": ds.head_geometry(MOUNT, 2140),
                "data": base64.b64encode(zlib.compress(data)).decode()}

    def test_grippers_masked_on_server_and_client(self):
        snap = self.frame()
        srv = ds.compute_obstacles(snap, {"tilt": 2140}, MOUNT)
        cli = er.obstacles_from_masked_grid(self.latest(snap), {"mount": MOUNT})
        self.assertGreater(cli["self_masked_points"], 0)
        for r in (srv, cli):
            near = [s["nearest_m"] for s in r["sectors"] if s["nearest_m"] is not None]
            self.assertFalse(any(d < 0.5 for d in near), r["sectors"])

    def test_real_front_obstacle_still_stops(self):
        snap = self.frame(obstacle=(0.40, 0.0, 0.30, 0.70))
        srv = ds.compute_obstacles(snap, {"tilt": 2140}, MOUNT)
        cli = er.obstacles_from_masked_grid(self.latest(snap), {"mount": MOUNT})
        for r in (srv, cli):
            self.assertEqual(er.depth_decision(r)["action"], "stop", r["sectors"])

    def test_farther_object_in_lower_corner_not_masked(self):
        self.assertFalse(ds.is_self_body(5, H - 5, W, H, 0.8))
        self.assertFalse(ds.is_self_body(W // 2, H - 5, W, H, 0.3))
        self.assertTrue(ds.is_self_body(W - 5, H - 5, W, H, 0.3))


if __name__ == "__main__":
    unittest.main(verbosity=2)
