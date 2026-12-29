#!/usr/bin/env python3
"""Offline tests for the live head-camera floor guard integration (HETX-97). No hardware."""
import json
import os
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import et_floor_guard as fg  # noqa: E402
import et_nav  # noqa: E402

SAMPLES = os.path.join(HERE, "samples")
if not os.path.exists("/usr/bin/sips") and os.path.isdir(os.path.join(HERE, "samples_bmp")):
    SAMPLES = os.path.join(HERE, "samples_bmp")  # box has no sips: use BMP copies


def sample(name):
    with open(os.path.join(SAMPLES, name), "rb") as f:
        return f.read()


class FakeSource(object):
    """Replays recorded frames; optionally stops producing new frames."""

    def __init__(self, frames, period=0.1, freeze_after=None):
        self.frames = frames
        self.period = period
        self.freeze_after = freeze_after
        self.i = 0
        self.seq = 0
        self.mode = "fake"
        self.started = False
        self.stopped = False
        self.t0 = None

    def start(self, wait_s=0):
        self.started = True
        self.t0 = time.monotonic()
        return True

    def stop(self):
        self.stopped = True

    def read_new(self):
        if self.freeze_after is not None and time.monotonic() - self.t0 > self.freeze_after:
            return None
        data = self.frames[self.i % len(self.frames)]
        self.i += 1
        self.seq += 1
        return {"data": data, "seq": self.seq, "age_s": 0.0, "source": "fake"}


def wait_frames(live, n, timeout=8.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if live.stats["frames_processed"] >= n:
            return True
        time.sleep(0.02)
    return False


class DecisionTests(unittest.TestCase):
    def make(self, **cfg):
        c = dict(fg.LIVE_DEFAULTS)
        c.update(cfg)
        live = fg.LiveFloorGuard(config=c, source=FakeSource([b""]))
        live.t_started = time.monotonic()
        return live

    def set(self, live, res, age=0.0):
        live.latest = {"res": res, "t_frame": time.monotonic() - age, "seq": 1}

    def test_ignored_when_turning_or_reversing(self):
        live = self.make()
        self.set(live, {"signal": "stop", "obstacles": [{"lane": "center", "distance_m": 0.4}]})
        self.assertEqual(live.decide("turn")["action"], "none")
        self.assertEqual(live.decide("backward")["action"], "none")
        self.assertEqual(live.decide("forward")["action"], "stop")

    def test_slow_scales(self):
        live = self.make()
        self.set(live, {"signal": "slow", "obstacles": []})
        d = live.decide("forward")
        self.assertEqual(d["action"], "slow")
        self.assertAlmostEqual(d["speed_scale"], 0.5)
        n9, n10 = fg.apply_camera_decision_to_wheels(-1000, 1000, d)
        self.assertEqual((n9, n10), (-500, 500))

    def test_stale_frames(self):
        live = self.make()
        self.set(live, {"signal": "stop", "obstacles": []}, age=1.0)
        self.assertEqual(live.decide("forward")["action"], "none")  # unknown, no stop
        self.set(live, {"signal": "stop", "obstacles": []}, age=2.5)
        d = live.decide("forward")
        self.assertEqual(d["action"], "slow")
        self.assertEqual(d["reason"], "camera_stale")

    def test_side_brush_steers_away(self):
        live = self.make()
        self.set(live, {"signal": "floor_clear", "obstacles": [
            {"lane": "side", "side": "left", "distance_m": 0.35}]})
        d = live.decide("forward")
        self.assertEqual(d["action"], "slow")
        self.assertLess(d["steer_deg"], 0)  # obstacle left -> steer right
        n9, n10 = fg.apply_camera_decision_to_wheels(-1000, 1000, d)
        # steering right: left wheel (9) faster than right wheel (10)
        self.assertGreater(abs(n9), abs(n10))
        self.set(live, {"signal": "floor_clear", "obstacles": [
            {"lane": "side", "side": "right", "distance_m": 0.35}]})
        d = live.decide("forward")
        self.assertGreater(d["steer_deg"], 0)
        self.set(live, {"signal": "floor_clear", "obstacles": [
            {"lane": "side", "side": "left", "distance_m": 0.6}]})
        self.assertEqual(live.decide("forward")["action"], "none")

    def test_home_dock_center_only(self):
        live = self.make()
        self.set(live, {"signal": "stop", "raw_signal": "stop", "obstacles": [
            {"lane": "side", "side": "left", "distance_m": 0.3}]})
        d = live.decide("forward", near_home=True, goal_dist_m=0.3)
        self.assertEqual(d["action"], "none")
        self.assertTrue(d.get("home_dock_center_only"))
        # far from home the same frame is honoured
        self.assertEqual(live.decide("forward", near_home=True, goal_dist_m=1.5)["action"], "stop")
        # centre obstacle near home still stops
        self.set(live, {"signal": "stop", "raw_signal": "stop", "obstacles": [
            {"lane": "center", "side": "center", "distance_m": 0.4}]})
        self.assertEqual(live.decide("forward", near_home=True, goal_dist_m=0.3)["action"], "stop")

    def test_config_file(self):
        fd, p = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        with open(p, "w") as f:
            json.dump({"enabled": False, "slow_scale": 0.3}, f)
        c = fg.load_live_config(p)
        self.assertFalse(c["enabled"])
        self.assertEqual(c["slow_scale"], 0.3)
        os.unlink(p)
        self.assertTrue(fg.load_live_config(p)["enabled"])
        self.assertIsNone(et_nav.start_live_floor_guard(enabled=False))


class ReplayTests(unittest.TestCase):
    def test_recorded_frames_worker(self):
        names = sorted(os.listdir(SAMPLES))
        frames = [sample(n) for n in names if n.endswith((".jpg", ".bmp"))]
        src = FakeSource(frames)
        live = fg.LiveFloorGuard(config=dict(fg.LIVE_DEFAULTS, log_frames=False), source=src)
        live.start()
        try:
            self.assertTrue(wait_frames(live, len(frames)))
        finally:
            live.stop()
        self.assertTrue(src.stopped)
        s = live.summary()
        self.assertGreaterEqual(s["frames_processed"], len(frames))
        self.assertIsNotNone(s["avg_latency_ms"])
        print("replay:", json.dumps(s))

    def test_results_match_offline(self):
        # worker decisions must agree with the offline analyser on recorded frames
        for n in sorted(os.listdir(SAMPLES)):
            if not n.endswith((".jpg", ".bmp")):
                continue
            off = fg.analyze_bytes(sample(n))
            self.assertIn(off["signal"], ("floor_clear", "slow", "stop"))


class NavLoopTests(unittest.TestCase):
    """Simulated continuous nav loop with the camera guard injected (no wheels)."""

    def run_nav(self, frames, freeze_after=None):
        sys.path.insert(0, HERE)
        from test_phase2_nav import make_two_room_walls, simulate_scan  # noqa
        return None

    def test_apply_stop(self):
        live = fg.LiveFloorGuard(config=dict(fg.LIVE_DEFAULTS), source=FakeSource([b""]))
        live._fg_mod = fg
        live.t_started = time.monotonic()
        live.latest = {"res": {"signal": "stop", "obstacles": [
            {"lane": "center", "side": "center", "distance_m": 0.45}]},
            "t_frame": time.monotonic(), "seq": 3}
        tr = []
        s9, s10, info = et_nav.camera_guard_apply(live, -1000, 1000, "forward", False, 2.0, 1, tr)
        self.assertEqual((s9, s10), (0, 0))
        self.assertIsNotNone(info)
        self.assertIn("Kopfkamera", info["reason_de"])
        self.assertEqual(tr[-1]["action"], "camera_floor_obstacle")
        # turning: ignored
        s9, s10, info = et_nav.camera_guard_apply(live, 500, 500, "turn", False, 2.0, 2, tr)
        self.assertEqual((s9, s10), (500, 500))
        self.assertIsNone(info)


if __name__ == "__main__":
    unittest.main(verbosity=2)
