#!/usr/bin/env python3
"""Replay of the 09:35 go-home oscillation and forward-recovery tests. Simulation only."""
import contextlib
import json
import math
import os
import sys
import unittest
from unittest import mock
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))
import et_nav as nav
import test_et_sweep_escape as helper
import test_et_goto_loop as loops


with open(os.path.join(HERE, "recorded_gohome_0935.json"), encoding="utf-8") as fh:
    REC = json.load(fh)

polar = helper.polar


def blocked_right_scene():
    # Recorded front-right obstacle, extended toward the right-hand wall.
    pts = [(0.62, -0.29)]
    pts += [(0.66 - i * 0.03, -0.26 - i * 0.08) for i in range(9)]
    # Armchair on the far left; a wide gap remains between it and the obstacle.
    pts += [(0.35 + i * 0.10, 1.05) for i in range(8)]
    return pts


class ForwardRecovery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        loops.FullGoToLoop.setUpClass()
        cls.loop = loops.FullGoToLoop("test_straight_drive_with_camera_slowing")

    def setUp(self):
        self.cfg = mock.patch.object(nav, "_sweep_lidar_config", return_value={
            "mount_height_m": 0.38, "masked_sectors_deg": []})
        self.cfg.start()
        self.addCleanup(self.cfg.stop)

    def drive(self, stuck=None, speed=1.0, scan_obstacles=None, patches=(), **kw):
        Original = helper.Sim
        holder = {}
        scans = []

        def factory(*args, **kwargs):
            sim = Original(*args, **kwargs)
            holder["sim"] = sim
            original_sleep = sim.sleep

            def sleep(dt):
                a, b = sim.cmd
                frozen = stuck is not None and stuck(sim, a, b)
                if frozen:
                    sim.t += dt
                elif speed != 1.0:
                    original_sleep(dt * speed)
                    sim.t += dt * (1.0 - speed)
                else:
                    original_sleep(dt)
            sim.sleep = sleep
            return sim

        real = nav.go_to_waypoint_continuous

        def controller(**args):
            if scan_obstacles is not None:
                def scan(first_side=1):
                    sim = holder["sim"]
                    scans.append({"first_side": first_side, "cmd": sim.cmd})
                    return {"ok": True, "centered": True,
                            "views": [{"pan_deg": 35}, {"pan_deg": -35}],
                            "obstacles": list(scan_obstacles)}
                args["head_scan_fn"] = scan
            return real(**args)

        with contextlib.ExitStack() as st:
            st.enter_context(mock.patch.object(helper, "Sim", side_effect=factory))
            st.enter_context(mock.patch.object(nav, "go_to_waypoint_continuous", side_effect=controller))
            for p in patches:
                st.enter_context(p)
            res, sim = self.loop.drive(**kw)
        return res, sim, scans

    def assert_no_reverse_curves(self, sim):
        for a, b in sim.history:
            if a > 0 and b < 0:
                self.assertEqual(a, -b, "reverse command must be straight")

    def test_recorded_trace_replayed_through_alternative_selector(self):
        events = [e for e in REC["trace"] if e.get("action") == "side_sweep_alternative"]
        self.assertTrue(any(e["kind"] == "reverse_diagonal" for e in events))
        self.assertEqual(REC["replans_count"], 0)
        for e in events:
            h = tuple(e["hit_xy_robot"])
            angle = e["blocked_turn_deg"]
            wall = [h] + [(h[0] - i * 0.03, h[1] - i * 0.08) for i in range(1, 8)]
            delta = nav.CONTINUOUS_STEER_KP * angle
            a = nav._clamp_wheel_speed(-700 + delta)
            b = nav._clamp_wheel_speed(700 + delta)
            with self.subTest(tick=e["tick"]):
                alt = nav.choose_sweep_alternative(polar(wall), [h], a, b, angle, "cruise")
                self.assertIsNotNone(alt)
                self.assertEqual(alt["guard_dir"], "forward", alt)
                self.assertLess(alt["s9"], 0)
                self.assertGreater(alt["s10"], 0)
                self.assertIsNone(nav.footprint_sweep_hit(
                    wall, alt["s9"], alt["s10"], turn_deg=alt["turn_deg"]))
                gaps = nav.observe_forward_gaps(polar(wall), [h], target_deg=angle)
                self.assertTrue(gaps)
                self.assertGreater(gaps[0]["angle_deg"], 0, gaps)

    def test_recorded_scene_full_loop_goes_left_forward(self):
        res, sim, scans = self.drive(
            world=blocked_right_scene(), start=(2.0, 0.0, 0.0),
            goal=(4.0, -0.15, 0.0), scan_obstacles=[], timeout=60)
        self.assert_no_reverse_curves(sim)
        self.assertTrue(res["arrived"], self.loop.brief(res))
        self.assertFalse(any(a > 0 and b < 0 for a, b in sim.history), self.loop.brief(res))

    def test_reverse_oscillation_scans_and_replans(self):
        # Force the controller to repeatedly reverse, as in the recorded run.
        calls = {"n": 0}
        real_alt = nav.choose_sweep_alternative

        def forced(scan, depth, s9, s10, turn_deg, mode, **kw):
            if calls["n"] < 2:
                calls["n"] += 1
                return {"kind": "reverse_straight", "s9": 400, "s10": -400,
                        "guard_dir": "backward", "turn_deg": 0.0}
            return real_alt(scan, depth, s9, s10, turn_deg, mode, **kw)

        real_hit = nav.footprint_sweep_hit
        state = {"n": 0}

        def hit(points, s9, s10, **kw):
            # Trigger two blocked checks separated by one normal forward step.
            if state["n"] in (0, 2) and s9 * s10 < 0 and -s9 + s10 > 0:
                state["n"] += 1
                return (0.62, -0.29)
            if state["n"] == 1 and s9 * s10 < 0 and -s9 + s10 > 0:
                state["n"] += 1
            return real_hit(points, s9, s10, **kw)

        res, sim, scans = self.drive(
            world=[(1.25, -1.05)], start=(2.0, 0.0, 0.0),
            goal=(4.0, 0.6, 0.0), scan_obstacles=[[0.62, -0.32]], timeout=60,
            patches=[mock.patch.object(nav, "choose_sweep_alternative", side_effect=forced),
                     mock.patch.object(nav, "footprint_sweep_hit", side_effect=hit)])
        trace = res.get("trace") or []
        recoveries = [e for e in trace if e.get("action") == "forward_recovery"]
        self.assertTrue(any(e["reason"] == "oscillation" for e in recoveries), self.loop.brief(res))
        rec = next(e for e in recoveries if e["reason"] == "oscillation")
        self.assertEqual(rec["blocked_side"], "right", rec)
        self.assertTrue(rec["replanned"], rec)
        self.assertTrue(scans)
        self.assertTrue(all(sc["cmd"] == (0, 0) for sc in scans))
        self.assertGreaterEqual(res["replans_count"], 1)
        self.assert_no_reverse_curves(sim)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_reverse_requires_rear_lidar_and_remembered_clearance(self):
        self.assertTrue(nav.safe_reverse_check(polar([]), [], 0.15)["clear"])
        self.assertFalse(nav.safe_reverse_check(None, [], 0.15)["clear"])
        front_only = [[float(a), 2.0] for a in range(-60, 61, 10)]
        self.assertEqual(nav.safe_reverse_check(front_only, [])["reason"], "rear_lidar_unobserved")
        self.assertFalse(nav.safe_reverse_check(polar([(-0.45, 0.0)]), [], 0.15)["clear"])
        self.assertFalse(nav.safe_reverse_check(polar([]), [(-0.45, 0.10)], 0.15)["clear"])
        self.assertFalse(nav.safe_reverse_check(
            polar([]), [], 0.15, guard=lambda d: {"state": "lost"})["clear"])
        alt = nav.choose_sweep_alternative(
            polar([]), [(0.0, -0.30)], 1050, 1050, 90, "align_yaw",
            reverse_only=True, partial_exhausted=True)
        self.assertIsNotNone(alt)
        self.assertEqual(alt["kind"], "reverse_straight")
        self.assertEqual((alt["s9"], alt["s10"]), (400, -400))

    def test_target_behind_rotates_and_drives_forward(self):
        res, sim, _ = self.drive(start=(3.2, 0.0, 0.0), goal=(2.8, 0.0, 180.0))
        self.assertTrue(res["arrived"], self.loop.brief(res))
        self.assertTrue(any(a * b > 0 for a, b in sim.history))
        self.assertFalse(any(a > 0 and b < 0 for a, b in sim.history), sim.history)

    def test_stall_stops_and_tries_forward_alternative(self):
        state = {"stalled_at": None, "first": None}

        def stuck(sim, a, b):
            if state["first"] is None and a < 0 < b:
                state["first"] = (a, b)
            if state["first"] is None:
                return False
            if state["stalled_at"] is None:
                state["stalled_at"] = sim.t
            # The original straight/curved command is stuck; another steering works only later.
            return sim.t - state["stalled_at"] < 3.2

        res, sim, _ = self.drive(
            stuck=stuck, start=(2.0, 0.0, 0.0), goal=(3.5, 0.0, 0.0), timeout=60)
        actions = [e.get("action") for e in res.get("trace") or []]
        self.assertIn("stall_recovery_start", actions, self.loop.brief(res))
        recovery = [e for e in res["trace"]
                    if e.get("action") == "maneuver_recovery" and e.get("reason") == "stalled"]
        self.assertTrue(recovery, self.loop.brief(res))
        self.assertEqual(recovery[0]["result"], "ok", recovery)
        self.assertEqual(recovery[0]["selected"]["reverse_m"], 0.0)
        self.assertIn((-600, 600), sim.history)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_permanent_stall_ends_stopped_after_bounded_attempts(self):
        res, sim, _ = self.drive(
            stuck=lambda sim, a, b: True,
            start=(2.0, 0.0, 0.0), goal=(3.5, 0.0, 0.0), timeout=60)
        self.assertEqual(res["stopped_by"], "stalled", self.loop.brief(res))
        attempts = [e for e in res["trace"] if e.get("action") == "maneuver_recovery"]
        self.assertTrue(1 <= len(attempts) <= 9, self.loop.brief(res))
        self.assertFalse(any(e.get("result") == "ok" for e in attempts), self.loop.brief(res))
        self.assertLess(res["elapsed_s"], 60.0)
        self.assertEqual(sim.cmd, (0, 0))
        self.assertTrue(sim.torque_off)

    def test_widest_gap_is_preferred(self):
        # Narrow opening on the right, wide opening on the left.
        pts = []
        for lo, hi in ((-2.5, -0.85), (-0.20, 0.35), (1.75, 2.5)):
            y = lo
            while y <= hi + 1e-6:
                pts.append((0.90, round(y, 3)))
                y += 0.04
        gaps = nav.observe_forward_gaps(polar(pts), [], target_deg=0)
        self.assertTrue(gaps)
        self.assertGreater(gaps[0]["angle_deg"], 20, gaps)
        for g in gaps[1:]:
            self.assertGreaterEqual(gaps[0]["width_m"], g["width_m"], gaps)
        for g in gaps:
            self.assertGreaterEqual(g["width_m"], 2 * (nav.SWEEP_HALF_WIDTH_M + nav.SWEEP_MARGIN_M))

    def test_progressing_drive_can_exceed_120_seconds(self):
        # Slow but above the stall threshold.
        res, sim, _ = self.drive(
            speed=0.30, start=(2.0, 0.0, 0.0), goal=(6.0, 0.0, 0.0), timeout=120)
        self.assertGreater(res["elapsed_s"], 120.0, self.loop.brief(res))
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_timeout_limits(self):
        self.assertEqual(nav.navigation_timeout_limit(40, 5, 45, 0, 44), 40)
        self.assertGreater(nav.navigation_timeout_limit(120, 6, 0, 0, 0), 120)
        self.assertLessEqual(nav.navigation_timeout_limit(120, 100, 0, 0, 0), 600)
        self.assertEqual(nav.navigation_timeout_limit(120, 1, 140, 0, 135), 165)
        self.assertEqual(nav.navigation_timeout_limit(120, 1, 160, 0, 100), 120)
        self.assertLessEqual(nav.navigation_timeout_limit(120, 1, 590, 0, 590), 600)


class HeadScan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = loops.load_client()

    def scan(self, fail_center=False):
        c = self.client
        cls = type(self).client
        owner = next(v for v in vars(c).values()
                     if isinstance(v, type) and "_scan_head_for_gaps" in v.__dict__)
        import threading
        import time

        class Fake:
            pass

        f = Fake()
        f.abort_event = threading.Event()
        head = dict(c.DRIVE_HEAD_POSE)
        moves = []
        wheels = []
        seq = [0]

        def move(targets, speed, hold_after=True):
            self.assertEqual(wheels[-1], (0, 0))
            moves.append(dict(targets))
            if not (fail_center and targets[7] == c.DRIVE_HEAD_POSE[7]):
                head.update(targets)
            return dict(head)

        f.adapter = SimpleNamespace(
            set_wheel_speeds=lambda a, b: wheels.append((a, b)),
            read_head_positions=lambda: dict(head))
        f._check_voltage = mock.Mock()
        f._move_head_interpolated = move
        f._interruptible_pause = lambda seconds: None

        def fetch(cfg):
            seq[0] += 1
            return {"seq": seq[0], "t_unix": time.time(),
                    "head": {"pan": head[7], "tilt": head[8]}}, None

        def analyze(frame, cfg):
            pan = frame["head"]["pan"]
            side = 0.0 if abs(pan-2048) < 80 else (0.6 if pan < 2048 else -0.6)
            return {"ok": True, "valid_fraction": 1.0,
                    "obstacles": [(0.8+seq[0]*0.0, side, 0.1)]}

        rs = SimpleNamespace(load_camera_config=lambda: {})
        dc = SimpleNamespace(fetch=fetch, analyze=analyze)
        with mock.patch.dict(sys.modules, {"et_realsense": rs, "et_depth_corridor": dc}), \
             mock.patch.object(c, "_cache_head_pose"):
            if fail_center:
                clock = iter([i * 0.7 for i in range(1000)])
                real_time = time.time
                with mock.patch.object(c.time, "monotonic", side_effect=lambda: next(clock)):
                    result = owner._scan_head_for_gaps(f, first_side=1)
            else:
                result = owner._scan_head_for_gaps(f, first_side=1)
        f._check_voltage.assert_called_once_with(["left"])
        return result, moves, wheels

    def test_scans_both_sides_with_stopped_wheels_and_recenters(self):
        result, moves, wheels = self.scan()
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["centered"])
        self.assertLess(moves[0][7], 2048)
        self.assertGreater(moves[1][7], 2048)
        self.assertEqual(moves[-1], self.client.DRIVE_HEAD_POSE)
        self.assertTrue(all(w == (0, 0) for w in wheels))
        self.assertTrue(any(y > 0 for _, y in result["obstacles"]))
        self.assertTrue(any(y < 0 for _, y in result["obstacles"]))

    def test_reports_failure_to_recenter(self):
        result, _, wheels = self.scan(fail_center=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["centered"])
        self.assertTrue(all(w == (0, 0) for w in wheels))


if __name__ == "__main__":
    unittest.main()
