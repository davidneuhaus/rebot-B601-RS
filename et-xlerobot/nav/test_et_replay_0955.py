#!/usr/bin/env python3
"""Replay of the 09:55 blocked drive and the 09:58 slow-mode stall. Simulation only."""
import contextlib
import json
import math
import os
import sys
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))
import et_nav as nav
import test_et_sweep_escape as helper
import test_et_goto_loop as loops

with open(os.path.join(HERE, "recorded_gohome_0955.json"), encoding="utf-8") as fh:
    REC = json.load(fh)
polar = helper.polar


class Replay0955(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        loops.FullGoToLoop.setUpClass()
        cls.loop = loops.FullGoToLoop("test_straight_drive_with_camera_slowing")

    def setUp(self):
        self.cfg = mock.patch.object(nav, "_sweep_lidar_config", return_value={
            "mount_height_m": 0.38, "masked_sectors_deg": []})
        self.cfg.start()
        self.addCleanup(self.cfg.stop)

    def drive(self, world=(), depth=(), goal=(4.0, 0.8, 20.0), terminal=False,
              stuck=None, slow=False, abort_during=False, camera_stop=False, **kw):
        Original = helper.Sim
        holder = {}
        scans = []
        state = {"armed": True, "aborted": False}

        def factory(*args, **kwargs):
            sim = Original(*args, **kwargs)
            holder["sim"] = sim
            original = sim.sleep

            def sleep(dt):
                a, b = sim.cmd
                if abort_during and scans and a != 0:
                    state["aborted"] = True
                if stuck is not None and stuck(sim, a, b):
                    sim.t += dt
                else:
                    original(dt)
                for x, y in sim.local(sim.world + sim.depth_world):
                    if nav._sweep_clearance(x, y) <= 0.0:
                        holder["collision"] = (x, y)
            sim.sleep = sleep
            return sim

        real_controller = nav.go_to_waypoint_continuous

        def controller(**args):
            def scan(first_side=1):
                sim = holder["sim"]
                scans.append({"cmd": sim.cmd, "first_side": first_side})
                if terminal:
                    state["armed"] = False
                return {"ok": True, "centered": True,
                        "views": [{"pan_deg": 35}, {"pan_deg": -35}, {"pan_deg": 0}],
                        "obstacles": [list(q) for q in sim.depth()]}
            args["head_scan_fn"] = scan
            old_abort = args.get("abort_check")
            if abort_during:
                args["abort_check"] = lambda: state["aborted"] or bool(old_abort and old_abort())
            if slow or camera_stop:
                cam = args["floor_guard"]
                real_decide = cam.decide

                def decide(*a, **k):
                    if camera_stop and not scans:
                        return {"action": "stop", "nearest_m": 0.2, "obstacles": [
                            {"kind": "depth_obstacle", "confirmed": True,
                             "distance_m": 0.55, "lateral_m": 0.0, "lane": "center"}]}
                    if slow:
                        return {"action": "slow", "speed_scale": 0.35,
                                "reason": "camera_blind_spot_tilt_needed", "steer_deg": 0.0}
                    return real_decide(*a, **k)
                cam.decide = decide
                if slow:
                    import et_floor_guard
                    cam._fg_mod = et_floor_guard
            return real_controller(**args)

        patches = [
            mock.patch.object(helper, "Sim", side_effect=factory),
            mock.patch.object(nav, "go_to_waypoint_continuous", side_effect=controller),
        ]
        if terminal:
            real_hit = nav.footprint_sweep_hit
            end = next(e for e in REC["0955"]["trace"] if e.get("action") == "side_sweep_obstacle")

            def hit(points, s9, s10, **k):
                if state["armed"] and (s9 or s10):
                    return tuple(end["hit_xy_robot"])
                return real_hit(points, s9, s10, **k)

            def abort_plan(*a, **k):
                return {"action": "abort", "hit_xy_robot": list(end["hit_xy_robot"]),
                        "reason_de": end["reason_de"], "forward": end["forward"],
                        "backward": end["backward"]}

            # The first head scan had already happened in the recorded run.
            # Force the normal controller directly into its terminal obstacle stop.
            real_gap = nav.observe_forward_gaps
            state["armed"] = True
            patches += [
                mock.patch.object(nav, "footprint_sweep_hit", side_effect=hit),
                mock.patch.object(nav, "plan_sweep_escape", side_effect=abort_plan),
                mock.patch.object(nav, "choose_sweep_alternative", return_value=None),
                mock.patch.object(nav, "observe_forward_gaps", return_value=[]),
            ]
        with contextlib.ExitStack() as st:
            for p in patches:
                st.enter_context(p)
            res, sim = self.loop.drive(world=world, depth=depth, start=(2.0, 0.0, 0.0),
                                       goal=goal, timeout=60, **kw)
        self.assertNotIn("collision", holder, self.loop.brief(res))
        for a, b in sim.history:
            if a > 0 > b:
                self.assertEqual(a, -b)
        self.assertEqual(sim.cmd, (0, 0))
        self.assertTrue(sim.torque_off)
        return res, sim, scans

    def recorded_world(self):
        with mock.patch.object(nav, "_sweep_lidar_config", return_value={
                "mount_height_m": 0.38,
                "masked_sectors_deg": [[-116.5, -92.5], [117.5, 142.0]]}):
            pts = nav._clean_nav_points(REC["lidar"], (), resolution=0.08, radius=1.5)
        # Keep the area through which the simulated route leaves the recorded scene.
        return [p for p in pts if not (p[0] > 0.9 or (p[1] > 0.75))]

    def assert_recovered(self, res, scans):
        events = [e for e in res.get("trace") or [] if e.get("action") == "maneuver_recovery"]
        self.assertTrue(scans, self.loop.brief(res))
        self.assertTrue(all(sc["cmd"] == (0, 0) for sc in scans))
        self.assertTrue(events, self.loop.brief(res))
        self.assertGreaterEqual(res["replans_count"], 1, self.loop.brief(res))
        return events

    def test_recorded_terminal_0955_scans_replans_and_leaves(self):
        self.assertEqual(REC["0955"]["stopped_by"], "side_sweep_obstacle")
        self.assertEqual(REC["0955"]["replans_count"], 0)
        res, sim, scans = self.drive(world=self.recorded_world(), terminal=True)
        events = self.assert_recovered(res, scans)
        self.assertEqual(events[0]["reason"], "no_forward_arc")
        self.assertEqual(events[0]["result"], "ok", events)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_terminal_stop_after_previous_recovery(self):
        # Exhaust the earlier recovery path: a later terminal block must still recover.
        # Force terminal handling by making the first controller obstacle the
        # recorded one after the normal forward commands fail.
        calls = {"n": 0}
        real_hit = nav.footprint_sweep_hit

        def hit(points, s9, s10, **k):
            calls["n"] += 1
            if calls["n"] == 1:
                return (0.464, 0.014)
            return real_hit(points, s9, s10, **k)

        with mock.patch.object(nav, "footprint_sweep_hit", side_effect=hit), \
             mock.patch.object(nav, "plan_sweep_escape", return_value={
                 "action": "abort", "hit_xy_robot": [0.464, 0.014],
                 "reason_de": "blocked",
                 "backward": {"clear": True, "distance_m": None}}), \
             mock.patch.object(nav, "choose_sweep_alternative", return_value=None), \
             mock.patch.object(nav, "observe_forward_gaps", return_value=[]):
            res, sim, scans = self.drive(world=self.recorded_world(), terminal=False)

        # Independently verify the recorded 12 cm point is treated conservatively.
        candidates = nav.recovery_candidates(
            self.recorded_world() + [(0.464, 0.014)], target_deg=30.0,
            reverse_options=(0.0, 0.15, 0.30))
        self.assertTrue(candidates)
        for c in candidates[:3]:
            shifted = [(x + c["reverse_m"], y) for x, y in
                       self.recorded_world() + [(0.464, 0.014)]]
            self.assertIsNone(nav.recovery_move_hit(shifted, angle=c["turn_deg"]))
        self.assert_recovered(res, scans)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_close_front_shoe_chooses_open_side_or_reverses(self):
        shoe = [(0.43, y) for y in (-0.20, -0.10, 0.0, 0.10, 0.20)]
        # Right shoe and objects on the right; left and rear remain open.
        right = [(0.36, -0.34), (0.25, -0.36), (0.10, -0.38)]
        pts = shoe + right
        candidates = nav.recovery_candidates(pts, target_deg=0.0,
                                             reverse_options=(0.0, 0.15, 0.30))
        self.assertTrue(candidates)
        best = candidates[0]
        self.assertGreater(best["reverse_m"], 0.0)
        self.assertGreater(best["turn_deg"], 0.0, candidates[:5])
        res, sim, scans = self.drive(depth=pts, goal=(3.5, 1.0, 30.0), terminal=True)
        events = self.assert_recovered(res, scans)
        self.assertTrue(any(e.get("result") == "ok" for e in events), self.loop.brief(res))
        # The forced block occurs once the controller starts steering.
        self.assertEqual(events[0]["selected"]["reverse_m"], 0.15)
        self.assertGreater(events[0]["selected"]["turn_deg"], 0.0)
        self.assertIn((480, -480), sim.history)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_0958_slow_mode_keeps_forward_direction_and_speed(self):
        stall = next(e for e in REC["0958"]["trace"] if e.get("action") == "stalled")
        self.assertEqual(stall["wheel_speeds"], [-269, 221])
        self.assertEqual(nav.enforce_drive_speed(0, 0), (0, 0))
        self.assertEqual(nav.enforce_drive_speed(480, -480), (480, -480))
        self.assertEqual(nav.enforce_drive_speed(1050, 1050), (1050, 1050))
        for e in REC["0958"]["trace"]:
            w = e.get("wheel_speeds")
            if w and w[0] < 0 < w[1]:
                a, b = nav.enforce_drive_speed(*w)
                self.assertLessEqual(a, -400)
                self.assertGreaterEqual(b, 400)

        def friction(sim, a, b):
            return a < 0 < b and min(-a, b) < 350

        with mock.patch.object(nav, "camera_guard_apply", side_effect=self.slow_camera(nav.camera_guard_apply)):
            res, sim, _ = self.drive(stuck=friction, goal=(3.4, 0.0, 0.0))
        forward = [(a, b) for a, b in sim.history if a < 0 < b]
        self.assertTrue(forward)
        self.assertTrue(all(min(-a, b) >= 400 for a, b in forward), forward)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    @staticmethod
    def slow_camera(real):
        def apply(live, s9, s10, direction, *args, **kwargs):
            a, b, stop = real(live, s9, s10, direction, *args, **kwargs)
            if direction == "forward" and stop is None:
                a, b = int(round(a * 0.35)), int(round(b * 0.35))
            return a, b, stop
        return apply

    def test_stall_retries_with_stronger_forward_drive(self):
        def stuck(sim, a, b):
            return sim.t < 3.5 and a < 0 < b
        res, sim, scans = self.drive(stuck=stuck, goal=(3.5, 0.0, 0.0))
        events = self.assert_recovered(res, scans)
        self.assertEqual(events[0]["reason"], "stalled")
        self.assertEqual(events[0]["selected"]["turn_deg"], 0.0)
        self.assertIn((-600, 600), sim.history)
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_camera_stop_recovers_by_scanning(self):
        original = nav.plan_path_astar
        count = {"n": 0}

        def plan(*args, **kwargs):
            if kwargs.get("hard_clearance_m") is None:
                count["n"] += 1
                if count["n"] > 1:
                    return {"ok": False, "error": "no path"}
            return original(*args, **kwargs)

        with mock.patch.object(nav, "plan_path_astar", side_effect=plan):
            res, sim, scans = self.drive(camera_stop=True, goal=(3.5, 0.0, 0.0))
        events = self.assert_recovered(res, scans)
        self.assertEqual(events[0]["reason"], "camera_floor_obstacle")
        self.assertTrue(any(e.get("result") == "ok" for e in events), self.loop.brief(res))
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_lidar_stop_recovers(self):
        calls = {"n": 0}
        client_cls = self.loop.client.EtMcpExecutor
        original_execute = client_cls.execute_tool

        def execute(ex, *a, **k):
            original_guard = ex._lidar_travel_check
            def guard(direction, *args):
                calls["n"] += 1
                if direction == "forward" and calls["n"] <= 3:
                    return {"state": "blocked", "min_m": 0.25}
                return original_guard(direction, *args)
            ex._lidar_travel_check = guard
            return original_execute(ex, *a, **k)

        with mock.patch.object(client_cls, "execute_tool", execute):
            res, sim, scans = self.drive(goal=(3.5, 0.8, 20.0))
        self.assertTrue(res["arrived"], self.loop.brief(res))

    def test_enclosed_robot_scans_and_stops_safely(self):
        ring = []
        for deg in range(-180, 180, 10):
            a = math.radians(deg)
            x = math.copysign(min(abs(math.cos(a)) * 0.50, 0.40), math.cos(a))
            y = math.copysign(min(abs(math.sin(a)) * 0.40, 0.29), math.sin(a))
            ring.append((x, y))
        self.assertEqual(nav.recovery_candidates(
            ring, target_deg=0.0, reverse_options=(0.0, 0.15, 0.30)), [])
        res, sim, scans = self.drive(depth=ring, goal=(2.0, 1.5, 90.0), terminal=True)
        self.assertFalse(res["arrived"], self.loop.brief(res))
        self.assertTrue(scans, self.loop.brief(res))

    def test_abort_during_recovery_stops(self):
        res, sim, scans = self.drive(world=self.recorded_world(), terminal=True,
                                     abort_during=True)
        self.assertEqual(res["stopped_by"], "et_stop", self.loop.brief(res))

    def test_rear_message_distinguishes_free_reverse_from_turn(self):
        msg = nav.side_sweep_reason_de(
            (0.464, 0.014),
            {"backward": {"clear": True, "distance_m": None}})
        self.assertNotIn("60 cm", msg)
        self.assertIn("30 cm", msg)
        self.assertIn("Rückwärts wäre noch Platz", msg)


if __name__ == "__main__":
    unittest.main()
