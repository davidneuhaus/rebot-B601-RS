#!/usr/bin/env python3
"""Offline tests for rotation clearance and straight escape. No hardware access."""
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


def polar(points):
    out = [[float(a), 2.4, 100] for a in range(-180, 180, 15)]
    for x, y in points:
        out.append([math.degrees(math.atan2(y, x)), math.hypot(x, y), 100])
    return out


WALL_X = nav.SWEEP_REAR_M - 0.15
HOME = [(WALL_X, i * 0.05) for i in range(-12, 13)] + [(-0.25, 0.39), (-0.20, 0.40)]


class Sim:
    def __init__(self, world, depth=(), start=(2.0, 0.0, 0.0)):
        self.x, self.y, self.yaw = start
        self.t = 0.0
        self.cmd = (0, 0)
        self.world = list(world)
        self.depth_world = list(depth)
        self.history = []
        self.torque_off = False

    def clock(self):
        return self.t

    def set(self, a, b):
        self.cmd = (a, b)
        self.history.append((a, b))

    def stop(self):
        self.cmd = (0, 0)
        self.torque_off = True

    def sleep(self, dt):
        self.t += dt
        a, b = self.cmd
        ds = (-a + b) / 2.0 / 600.0 * nav.LINEAR_M_PER_SEC_AT_600 * dt
        da = (a + b) / 2.0 / 1050.0 * nav.TURN_DEG_PER_SEC_AT_1050 * dt
        th = math.radians(self.yaw)
        # Integrate along the current heading.
        self.x += ds * math.cos(th)
        self.y += ds * math.sin(th)
        self.yaw = nav.normalize_deg(self.yaw + da)

    def local(self, pts):
        c, s = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        out = []
        for x, y in pts:
            dx, dy = x - self.x, y - self.y
            out.append((c * dx + s * dy, -s * dx + c * dy))
        return out

    def scan(self):
        return polar(self.local(self.world))

    def depth(self):
        return self.local(self.depth_world)


class SweepEscapeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = mock.patch.object(nav, "_sweep_lidar_config", return_value={
            "mount_height_m": 0.38,
            "masked_sectors_deg": [[-116.5, -92.5], [117.5, 142.0]],
        })
        self.cfg.start()
        self.addCleanup(self.cfg.stop)

    def test_docked_home_plans_forward_then_turn(self):
        p = nav.plan_sweep_escape(polar(HOME), [], 1050, 1050, turn_deg=90, home_departure=True)
        self.assertIsNotNone(p["hit_xy_robot"])
        self.assertEqual(p["action"], "forward", p)
        self.assertEqual(p["sequence"], ["forward", "turn"])
        self.assertGreaterEqual(p["distance_m"], 0.15)
        self.assertLessEqual(p["distance_m"], 0.60)

    def test_shoe_beside_wheel_still_blocks_turn(self):
        for shoe in ((0.0, 0.36), (0.0, -0.36), (-0.10, 0.38), (0.05, -0.34)):
            for sign in (-1, 1):
                with self.subTest(shoe=shoe, sign=sign):
                    hit = nav.footprint_sweep_hit([shoe], 1050 * sign, 1050 * sign, turn_deg=90 * sign)
                    self.assertIsNotNone(hit)

    def test_shoe_in_front_blocks_forward_escape(self):
        p = nav.plan_sweep_escape(polar([]), [(0.0, 0.36), (0.45, 0.0)], -1050, -1050, turn_deg=-90)
        self.assertFalse(p["forward"]["clear"])
        self.assertEqual(p["action"], "backward", p)

    def test_reverse_when_front_blocked(self):
        # Front is blocked and a nearby side obstacle prevents turning.
        scan = polar([(0.55, 0.0)])
        p = nav.plan_sweep_escape(scan, [(0.0, 0.36)], 1050, 1050, turn_deg=90)
        self.assertEqual(p["action"], "backward", p)
        self.assertLessEqual(p["distance_m"], nav.SHORT_REVERSE_MAX_M)

        # A longer reverse is not planned just to complete a rotation.
        p = nav.plan_sweep_escape(scan, [(-0.10, 0.37)], 1050, 1050, turn_deg=90)
        self.assertIsNone(p["backward"].get("distance_m"), p)

    def test_trapped_reports_side_and_distance(self):
        depth = [(0.0, 0.35), (0.55, 0.0), (-0.48, 0.0)]
        p = nav.plan_sweep_escape(polar([]), depth, 1050, 1050, turn_deg=90)
        self.assertEqual(p["action"], "abort", p)
        self.assertIn("links", p["reason_de"])
        self.assertIn("12 cm", p["reason_de"])
        self.assertIn("angehalten", p["reason_de"])

    def test_missing_lidar_does_not_allow_escape(self):
        p = nav.plan_sweep_escape(None, [(0, 0.35)], 1050, 1050, turn_deg=90)
        self.assertEqual(p["action"], "abort")

    def test_lidar_annulus_and_masks(self):
        self.assertAlmostEqual(nav.SWEEP_CORNER_RADIUS_M, math.hypot(0.34, 0.234))
        scan = [
            [180.0, 0.577, 100],   # recorded rear wall point outside rounded sweep
            [-89.0, 0.25, 100],    # right-side self reflection
            [130.0, 0.40, 100],    # configured masked sector
            [170.0, 0.10, 100],    # inside robot
            [90.0, 0.36, 100],     # real obstacle beside wheel
        ]
        pts = nav.lidar_points_robot(scan, arcs=False)
        self.assertEqual(len(pts), 1, pts)
        self.assertAlmostEqual(pts[0][1], 0.36)
        masked_only = scan[:4]
        self.assertIsNone(nav.footprint_sweep_hit([], 1050, 1050, turn_deg=90,
                                                  lidar_points=nav.lidar_points_robot(masked_only)))
        # LiDAR masks must not hide low depth obstacles.
        self.assertIsNotNone(nav.footprint_sweep_hit([(-0.25, 0.30)], 1050, 1050, turn_deg=90))

    def test_live_camera_depth_memory_is_read(self):
        mem = SimpleNamespace(robot_points=lambda: [(0.0, 0.36, 2, 0.08)])
        live = SimpleNamespace(_depth_memory=mem, guard=SimpleNamespace())
        self.assertEqual(nav.depth_points_from_live(live), [(0.0, 0.36)])
        old = SimpleNamespace(guard=SimpleNamespace(_depth_memory=mem))
        self.assertEqual(nav.depth_points_from_live(old), [(0.0, 0.36)])

    def floor_map(self):
        fm = nav.FloorMap()
        # Populate a distant wall so the map is considered valid.
        for i in range(50):
            fm.grid[fm.world_to_cell(-3.0, -1.0 + i * 0.05)] = 10.0
        return fm

    def run_controller(self, world, depth=(), start=(2.0, 0.0, 0.0), abort_at=None):
        sim = Sim([], [], start=start)
        c, s = math.cos(math.radians(start[2])), math.sin(math.radians(start[2]))
        def worldify(pts):
            return [(start[0] + c*x - s*y, start[1] + s*x + c*y) for x, y in pts]
        sim.world = worldify(world)
        sim.depth_world = worldify(depth)
        # Goal is to the left of the initial heading.
        gx, gy = start[0], start[1] + 1.5
        graph = {"waypoints": {
            "home": {"pose": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}, "points": [[0, 1]]},
            "target": {"pose": {"x_m": gx, "y_m": gy, "yaw_deg": 90.0}, "points": [[0, 1]]},
        }}
        mem = SimpleNamespace(robot_points=lambda: [(x, y, 2, 0.08) for x, y in sim.depth()])

        class Cam:
            _fg_mod = object()
            guard = SimpleNamespace()
            _depth_memory = mem
            def decide(self, *args, **kwargs):
                return {"action": "none"}
            def summary(self):
                return {}

        def loc(wp_name, prior_pose=None):
            return {"ok": True, "robot_x_m": sim.x, "robot_y_m": sim.y,
                    "robot_yaw_deg": sim.yaw, "confidence": 0.99, "high_confidence": True}

        with tempfile.TemporaryDirectory() as td, \
             mock.patch.object(nav, "load_map_graph", return_value=graph), \
             mock.patch.object(nav.FloorMap, "load", return_value=self.floor_map()), \
             mock.patch.object(nav, "save_last_pose", return_value=None), \
             mock.patch.dict(os.environ, {"HOME": td}):
            res = nav.go_to_waypoint_continuous(
                set_wheels_fn=sim.set, stop_wheels_fn=sim.stop,
                waypoint="target", wall_timeout_s=40.0,
                map_graph_path=os.path.join(td, "map.json"),
                localize_fn=loc, sleep_fn=sim.sleep, clock_fn=sim.clock,
                corridor_scan_fn=sim.scan, floor_guard=Cam(),
                abort_check=(lambda: sim.t >= abort_at) if abort_at is not None else None,
            )
        return res, sim

    def test_controller_home_drives_forward_then_turns(self):
        res, sim = self.run_controller(HOME, start=(0.0, 0.0, 0.0))
        moves = [c for c in sim.history if c != (0, 0)]
        self.assertTrue(moves, res)
        self.assertLess(moves[0][0], 0)
        self.assertEqual(-moves[0][0], moves[0][1])
        self.assertTrue(any(a*b > 0 for a, b in moves), res)
        self.assertTrue(res.get("side_sweep_escapes"), res)
        self.assertEqual(res["side_sweep_escapes"][0]["status"], "clear", res)
        self.assertTrue(res["arrived"], {k: res.get(k) for k in ("stopped_by", "reason_de", "final_pose")})
        self.assertTrue(sim.torque_off)

    def test_controller_reverse_escape(self):
        res, sim = self.run_controller([(0.55, 0.0)], depth=[(-0.10, 0.37)])
        moves = [c for c in sim.history if c != (0, 0)]
        self.assertTrue(moves, res)
        actions = [e.get("action") for e in res.get("trace", [])]
        self.assertIn("forward_recovery", actions)
        reverses = [(a, b) for a, b in moves if a > 0 > b]
        # A clear forward gap is preferred over reversing.
        recovery = [e for e in res.get("trace", []) if e.get("action") == "forward_recovery"]
        self.assertTrue(recovery[0]["replanned"] or reverses, res)
        self.assertTrue(res["arrived"], {k: res.get(k) for k in ("stopped_by", "reason_de")})
        for a, b in reverses:
            self.assertEqual(a, -b)
        for e in res.get("side_sweep_escapes", []):
            if e.get("direction") == "backward":
                self.assertLessEqual(e.get("moved_m", 0.0), nav.SHORT_REVERSE_MAX_M + 0.02)
        self.assertEqual(sim.cmd, (0, 0))

    def test_controller_trapped_stops_with_reason(self):
        # Surround the base so no rotation, curve or translation is safe.
        ring = [(0.27 * math.cos(math.radians(a)) * 1.25,
                 0.26 * math.sin(math.radians(a))) for a in range(0, 360, 15)]
        ring += [(0.0, -0.25), (0.36, 0.0), (-0.34, 0.0), (0.0, 0.25)]
        res, sim = self.run_controller([], depth=ring)
        self.assertEqual(res["stopped_by"], "side_sweep_obstacle", res)
        self.assertIn("Hindernis", res["reason_de"])
        self.assertIn("cm", res["reason_de"])
        self.assertFalse(any(c != (0, 0) for c in sim.history))
        self.assertTrue(sim.torque_off)

    def test_controller_abort_during_escape(self):
        res, sim = self.run_controller(HOME, start=(0, 0, 0), abort_at=0.5)
        self.assertEqual(res["stopped_by"], "et_stop", res)
        self.assertEqual(sim.cmd, (0, 0))
        self.assertTrue(sim.torque_off)


if __name__ == "__main__":
    unittest.main(verbosity=2)
