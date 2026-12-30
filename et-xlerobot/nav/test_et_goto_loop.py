#!/usr/bin/env python3
"""Full et_go_to dispatcher -> continuous drive loop tests. Entirely simulated."""
import contextlib
import importlib.util
import math
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))
import et_nav as nav
import test_et_sweep_escape as helper


def load_client():
    # The flat deployed/mirror layout and the repository layout differ.
    for p in (os.path.join(HERE, "..", "mcp", "et_mcp_client.py") if os.path.basename(HERE) == "nav" else "",
              os.path.join(HERE, "et_mcp_client.py"),
              os.path.expanduser("~/et_mcp_client.py")):
        if os.path.isfile(p):
            spec = importlib.util.spec_from_file_location("et_goto_test_client", p)
            mod = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = mod
            spec.loader.exec_module(mod)
            return mod
    raise ImportError("et_mcp_client.py not found")


class FullGoToLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = load_client()

    def drive(self, world=(), depth=(), start=(2.0, 0.0, 0.0), goal=None,
              camera="clear", remove_depth_after=None,
              alternative=None, timeout=40.0, rear_guard=None):
        sim = helper.Sim([], [], start=start)
        c, s = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))

        def worldify(pts):
            return [(start[0] + c*x - s*y, start[1] + s*x + c*y) for x, y in pts]

        sim.world = worldify(world)
        depth_world = worldify(depth)
        if goal is None:
            goal = (start[0], start[1] + 1.5, 90.0)

        class Mem:
            def robot_points(mem):
                if remove_depth_after is not None:
                    moved = math.hypot(sim.x-start[0], sim.y-start[1])
                    if moved >= remove_depth_after:
                        return []
                return [(x, y, 2, 0.08) for x, y in sim.local(depth_world)]
            sweep_points = robot_points

        class Cam:
            _fg_mod = object()
            guard = SimpleNamespace()
            _depth_memory = Mem()
            calls = 0
            triggered = 0
            def decide(cam, *args, **kwargs):
                cam.calls += 1
                if camera == "slow":
                    return {"action": "slow", "speed_scale": 0.5, "reason": "unknown depth"}
                if camera == "confirmed":
                    cam.triggered += 1
                    return {"action": "stop", "nearest_m": 0.18, "obstacles": [
                        {"kind": "depth_obstacle", "confirmed": True, "remembered": True,
                         "distance_m": 0.55, "lateral_m": 0.0, "lane": "center"}]}
                if camera == "storm_then_confirmed":
                    cam.triggered += 1
                    n = cam.triggered
                    if n == 11 or (n <= 10 and (n % 2 == 1 or n >= 9)):
                        confirmed = n == 11
                        return {"action": "stop", "nearest_m": 0.18, "obstacles": [
                            {"kind": "depth_obstacle", "confirmed": confirmed,
                             "distance_m": 0.74, "lateral_m": 0.5, "lane": "center"}]}
                return {"action": "none"}
            def summary(cam):
                return {}

        cam = Cam()
        fm = nav.FloorMap()
        for i in range(50):
            fm.grid[fm.world_to_cell(-3.0, -1.0+i*0.05)] = 10.0

        target = "home" if goal == "home" else "vor_kueche"
        if goal == "home":
            goal = (0.0, 0.0, 0.0)
        graph = {"waypoints": {
            "home": {"pose": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}, "points": [[0, 1]]},
            "vor_kueche": {"pose": {"x_m": goal[0], "y_m": goal[1], "yaw_deg": goal[2]},
                           "points": [[0, 1]]},
        }}

        def loc(wp_name, prior_pose=None):
            return {"ok": True, "robot_x_m": sim.x, "robot_y_m": sim.y,
                    "robot_yaw_deg": sim.yaw, "confidence": 0.99, "high_confidence": True}

        adapter = SimpleNamespace(
            mode="sim", set_wheel_speeds=sim.set, zero_wheels=lambda: sim.set(0, 0),
            stop_wheels_torque_off=sim.stop,
            set_torque_enable=lambda *args: sim.stop(),
            read_wheel_voltages=lambda: {9: 12.0, 10: 12.0},
            prepare_wheels=mock.Mock(),
        )
        real_controller = nav.go_to_waypoint_continuous
        captured = {}

        with contextlib.ExitStack() as st:
            td = st.enter_context(tempfile.TemporaryDirectory())
            st.enter_context(mock.patch.dict(os.environ, {
                "HOME": td, "ET_LAST_POSE_PATH": os.path.join(td, "pose.json")}))
            st.enter_context(mock.patch.object(nav, "load_map_graph", return_value=graph))
            st.enter_context(mock.patch.object(nav.FloorMap, "load", return_value=fm))
            st.enter_context(mock.patch.object(nav, "save_last_pose", return_value=None))
            st.enter_context(mock.patch.object(nav, "_sweep_lidar_config", return_value={
                "mount_height_m": 0.38, "masked_sectors_deg": []}))
            st.enter_context(mock.patch.object(
                nav.urllib.request, "urlopen", side_effect=AssertionError("network access in simulation")))
            if alternative is not None:
                st.enter_context(mock.patch.object(nav, "choose_sweep_alternative", side_effect=alternative))

            def controller(**kw):
                kw.update(map_graph_path=os.path.join(td, "map.json"),
                          localize_fn=loc, sleep_fn=sim.sleep, clock_fn=sim.clock,
                          corridor_scan_fn=sim.scan, floor_guard=cam,
                          wall_timeout_s=timeout)
                if camera in ("confirmed", "storm", "storm_then_confirmed"):
                    kw["enable_replanning"] = camera == "storm_then_confirmed"
                captured["res"] = real_controller(**kw)
                return captured["res"]

            st.enter_context(mock.patch.object(nav, "go_to_waypoint_continuous", side_effect=controller))
            ex = self.client.EtMcpExecutor(
                adapter, audit_log_path=os.path.join(td, "audit.jsonl"), allow_wheels=True)
            ex._set_drive_head_pose = lambda: {"ok": True}
            ex._load_et_nav = lambda: nav

            def guard(direction, *args):
                if direction == "backward" and rear_guard == "blocked":
                    return {"state": "blocked", "min_m": 0.2}
                return {"state": "clear", "min_m": 2.0}
            ex._lidar_travel_check = guard
            out = ex.execute_tool("et_go_home" if target == "home" else "et_go_to",
                                  {"waypoint": target})

        self.assertTrue(out.get("ok"), out)
        res = out["result"]
        self.assertTrue(sim.torque_off, res)
        self.assertEqual(sim.cmd, (0, 0))
        adapter.prepare_wheels.assert_called_once()
        return res, sim

    def actions(self, res):
        return [e.get("action") for e in res.get("trace", [])]

    def brief(self, res):
        return {k: res.get(k) for k in ("stopped_by", "arrived", "reason_de", "final_pose",
                                        "side_sweep_escapes")} | {"trace": res.get("trace")}

    def test_straight_drive_with_camera_slowing(self):
        res, sim = self.drive(start=(2, 0, 0), goal=(3.5, 0, 0), camera="slow")
        self.assertTrue(res["arrived"], self.brief(res))

    def test_confirmed_cup_stops_without_internal_error(self):
        res, sim = self.drive(start=(2, 0, 0), goal=(3.5, 0, 0), camera="confirmed")
        self.assertEqual(res["stopped_by"], "camera_floor_obstacle", self.brief(res))
        self.assertFalse(res["arrived"])
        self.assertNotIn("depth_lidar_fallback", self.actions(res))
        self.assertFalse(any(c != (0, 0) for c in sim.history))

    def test_storm_fallback_never_overrides_confirmed_stop(self):
        real_plan = nav.plan_path_astar
        plans = [0]
        def plan(fm, start, goal, **kw):
            result = real_plan(fm, start, goal, **kw)
            plans[0] += 1
            if plans[0] > 1 and result.get("ok"):
                detour = 0.25 if plans[0] % 2 == 0 else -0.25
                result = dict(result)
                result["waypoints"] = [
                    {"x_m": start[0], "y_m": start[1]},
                    {"x_m": (start[0]+goal[0])/2.0, "y_m": detour},
                    {"x_m": goal[0], "y_m": goal[1]},
                ]
                for w in result["waypoints"]:
                    w.update(narrow_passage=False, min_clearance_m=1.0)
            return result
        with mock.patch.object(nav, "plan_path_astar", side_effect=plan):
            res, sim = self.drive(start=(2, 0, 0), goal=(3.5, 0, 0),
                                  camera="storm_then_confirmed")
        self.assertIn("depth_lidar_fallback", self.actions(res), self.brief(res))
        self.assertEqual(res["stopped_by"], "camera_floor_obstacle", self.brief(res))

    def test_home_departure_escape_and_arrival(self):
        res, sim = self.drive(world=helper.HOME, start=(0, 0, 0), camera="slow")
        self.assertTrue(res["arrived"], self.brief(res))
        self.assertTrue(res.get("side_sweep_escapes"), self.brief(res))

    def test_blocked_turn_recovers_with_straight_escape(self):
        res, sim = self.drive(depth=[(-0.10, 0.37)], camera="slow", start=(2, 0, 0))
        kinds = [e.get("kind") for e in res.get("trace", [])
                 if e.get("action") == "side_sweep_alternative"]
        self.assertTrue(kinds or res.get("side_sweep_escapes"), self.brief(res))
        self.assertTrue(res["arrived"], self.brief(res))

    def test_trapped_robot_stops_safely(self):
        ring = [(0.27 * math.cos(math.radians(a)) * 1.25,
                 0.26 * math.sin(math.radians(a))) for a in range(0, 360, 15)]
        ring += [(0.0, -0.25), (0.36, 0.0), (-0.34, 0.0), (0.0, 0.25)]
        res, sim = self.drive(depth=ring)
        self.assertEqual(res["stopped_by"], "side_sweep_obstacle", self.brief(res))
        self.assertFalse(any(c != (0, 0) for c in sim.history))

    def test_return_home_docking(self):
        res, sim = self.drive(start=(0.03, 0.0, 12.0), goal="home",
                              depth=[(0.0, 0.3), (-0.1, -0.3), (-0.3, 0.3)])
        self.assertTrue(res["arrived"], self.brief(res))
        self.assertIn("home_skip_alignment",
                      [e.get("kind") for e in res.get("trace", [])], self.brief(res))
        self.assertLess(abs(sim.yaw), 16.0)

    def test_lateral_offset_tracks_planned_route(self):
        with mock.patch.object(nav, "path_tracking_bearing", wraps=nav.path_tracking_bearing) as tracking:
            res, sim = self.drive(start=(2, 0, 0), goal=(4.0, 0.0, 0.0))
        self.assertTrue(res["arrived"], self.brief(res))
        self.assertTrue(tracking.called)


    def test_alternative_maneuvers_through_full_loop(self):
        cases = [
            (dict(depth=[(0.40, 0.33)], goal=(4.0, 1.2, 15.0)), "gentle_arc"),
            (dict(depth=[(-0.25, 0.32), (0.55, 0.0)], goal=(2.0, 1.5, 90.0)), "partial_turn"),
        ]
        for kw, expected in cases:
            with self.subTest(expected=expected):
                res, sim = self.drive(**kw, timeout=40.0)
                kinds = [e.get("kind") for e in res.get("trace", [])
                         if e.get("action") == "side_sweep_alternative"]
                self.assertIn(expected, kinds, self.brief(res))

    def test_front_obstacle_allows_only_short_straight_reverse(self):
        res, sim = self.drive(depth=[(0.0, 0.36), (0.55, 0.0)],
                              goal=(4.0, 1.2, 15.0), timeout=40.0)
        reverses = [(a, b) for a, b in sim.history if a > 0 > b]
        self.assertTrue(reverses, self.brief(res))
        for a, b in reverses:
            self.assertEqual(a, -b)
        self.assertNotIn("reverse_diagonal",
                         [e.get("kind") for e in res.get("trace", [])])
        self.assertTrue(any(e.get("action") == "forward_recovery"
                            for e in res.get("trace", [])), self.brief(res))
        if not res.get("arrived"):
            self.assertEqual(sim.cmd, (0, 0))
            self.assertTrue(sim.torque_off)

    def test_gentle_arc_then_arrives(self):
        res, sim = self.drive(depth=[(0.40, 0.33)], goal=(4.0, 1.2, 15.0))
        self.assertTrue(res["arrived"], self.brief(res))

if __name__ == "__main__":
    unittest.main()
