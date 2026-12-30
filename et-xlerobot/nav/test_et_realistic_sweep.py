#!/usr/bin/env python3
"""Regression tests for the 2026-12-30 09:06 wall stop and home docking. No hardware."""
import json
import math
import os
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))
import et_nav as nav
import et_depth_corridor as dc


def polar(points):
    out = [[float(a), 2.4, 100] for a in range(-180, 180, 15)]
    for x, y in points:
        out.append([math.degrees(math.atan2(y, x)), math.hypot(x, y), 100])
    return out


# Parallel wall on the left, as recorded at 09:06.
WALL = [(-0.199, 0.388)] + [
    (round(-0.9 + i * 0.05, 3), round(0.388 + (i * 0.05 + 0.701) * 0.06, 3))
    for i in range(0, 37) if abs((-0.9 + i * 0.05) + 0.199) > 0.01
]


class RealisticSweep(unittest.TestCase):
    def setUp(self):
        self.cfg = mock.patch.object(nav, "_sweep_lidar_config", return_value={
            "masked_sectors_deg": [[-116.5, -92.5], [117.5, 142.0]],
        })
        self.cfg.start()
        self.addCleanup(self.cfg.stop)

    def test_recorded_0906_right_arc_is_allowed(self):
        path = os.path.join(HERE, "et_nav_trace.jsonl")
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as f:
                runs = [json.loads(line) for line in f if line.strip()]
            recorded = [
                e for r in runs for e in r.get("trace", [])
                if e.get("action") == "side_sweep_obstacle"
                and e.get("hit_xy_robot") == [-0.199, 0.388]
            ]
        else:
            recorded = []
        hit = tuple(recorded[-1]["hit_xy_robot"]) if recorded else (-0.199, 0.388)
        wheels = recorded[-1]["wheel_speeds"] if recorded else [-1020, 380]
        self.assertIsNone(nav.footprint_sweep_hit([hit], wheels[0], wheels[1], turn_deg=-13.3))
        scan = polar(WALL)
        self.assertIsNone(nav.footprint_sweep_hit(
            [], -1020, 380, turn_deg=-13.3, lidar_points=nav.lidar_points_robot(scan)))
        plan = nav.plan_sweep_escape(scan, [], -1020, 380, turn_deg=-13.3)
        self.assertEqual(plan["action"], "turn", plan)

    def test_footprint_matches_cart_and_reports_real_distance(self):
        self.assertAlmostEqual(2 * nav.SWEEP_HALF_WIDTH_M, 0.468, places=3)
        self.assertAlmostEqual(nav._sweep_clearance(-0.199, 0.388), 0.154, places=3)
        self.assertIn("15 cm", nav.side_sweep_reason_de((-0.199, 0.388)))

    def test_small_turn_checks_only_requested_angle_and_direction(self):
        # Front-left diagonal point is reached by a large left turn, not by 5 degrees.
        p = [(0.20, 0.36)]
        self.assertIsNone(nav.footprint_sweep_hit(p, 700, 700, turn_deg=5, exact_angle=True))
        self.assertIsNotNone(nav.footprint_sweep_hit(p, 700, 700, turn_deg=60, exact_angle=True))
        self.assertIsNone(nav.footprint_sweep_hit(p, -700, -700, turn_deg=-30, exact_angle=True))

    def test_confirmed_obstacle_in_swept_area_still_blocks(self):
        for sign in (-1, 1):
            shoe = [(0.0, sign * 0.34)]
            # Turning left swings the rear-left... a 90 degree turn sweeps both sides' corners.
            self.assertIsNotNone(nav.footprint_sweep_hit(
                shoe, 1050 * sign, 1050 * sign, turn_deg=90 * sign))
            self.assertIsNotNone(nav.footprint_sweep_hit(
                shoe, -1050 * sign, -1050 * sign, turn_deg=-90 * sign))
        self.assertIsNotNone(nav.footprint_sweep_hit([(0.20, 0.0)], -700, 500, turn_deg=-10))

    def test_thin_tripod_leg_only_blocks_inside_swept_area(self):
        outside = [(0.25, -0.50)]
        inside = [(0.25, -0.32)]
        self.assertIsNone(nav.footprint_sweep_hit(outside, -1050, -1050, turn_deg=-90))
        self.assertIsNotNone(nav.footprint_sweep_hit(inside, -1050, -1050, turn_deg=-90))

    def test_blocked_arc_uses_gentler_forward_motion(self):
        depth = [(0.40, 0.33)]
        # Strong left curve hits this point; a gentler motion can pass it.
        hit = nav.footprint_sweep_hit(depth, -300, 1000, turn_deg=30)
        self.assertIsNotNone(hit)
        alt = nav.choose_sweep_alternative(polar([]), depth, -300, 1000, 30, "cruise")
        self.assertIsNotNone(alt)
        self.assertEqual(alt["guard_dir"], "forward")
        self.assertLess(alt["s9"], 0)
        self.assertGreater(alt["s10"], 0)

    def test_spin_uses_forward_arc_or_partial_turn(self):
        depth = [(-0.05, 0.36)]
        self.assertIsNotNone(nav.footprint_sweep_hit(depth, 1050, 1050, turn_deg=90))
        alt = nav.choose_sweep_alternative(polar([]), depth, 1050, 1050, 60, "spin_to_bearing")
        self.assertIsNotNone(alt)
        self.assertIn(alt["kind"], ("forward_arc", "partial_turn"))

    def test_opposite_direction_turn_is_checked_fully(self):
        # Near the outer corner radius, one rotational direction can be blocked
        # while the other direction reaches the same heading safely.
        pts = [(0.33706, 0.28283)]
        angle = 100.0
        self.assertIsNotNone(nav.footprint_sweep_hit(pts, 1050, 1050, turn_deg=angle))
        alt = nav.choose_sweep_alternative(
            polar([]), pts, 1050, 1050, angle, "align_yaw",
            reverse_only=True, partial_exhausted=True, allow_reverse=False)
        self.assertIsNotNone(alt)
        found = (pts, angle, alt)
        self.assertIsNotNone(found)
        pts, angle, alt = found
        self.assertLess(alt["turn_deg"] * angle, 0)
        self.assertAlmostEqual(abs(alt["turn_deg"]) + abs(angle), 360.0, places=1)
        self.assertIsNone(nav.footprint_sweep_hit(
            pts, alt["s9"], alt["s10"], turn_deg=alt["turn_deg"], exact_angle=True))

    def test_reverse_diagonal_fallback(self):
        alt = nav.choose_sweep_alternative(
            polar([]), [(0.0, -0.30)], 1050, 1050, 90, "align_yaw",
            reverse_only=True, partial_exhausted=True)
        self.assertIsNotNone(alt)
        self.assertEqual(alt["guard_dir"], "backward")
        self.assertGreater(alt["s9"], 0)
        self.assertLess(alt["s10"], 0)

    def test_alternatives_require_lidar_and_respect_camera(self):
        self.assertIsNone(nav.choose_sweep_alternative(None, [], -1020, 380, -13, "cruise"))
        alt = nav.choose_sweep_alternative(
            polar([]), [(0.40, 0.33)], -300, 1000, 30, "cruise",
            camera_blocked=True)
        self.assertTrue(alt is None or alt["guard_dir"] != "forward")
        alt = nav.choose_sweep_alternative(
            polar([]), [(0.48, 0.0)], -300, 1000, 30, "cruise")
        self.assertTrue(alt is None or alt["guard_dir"] != "forward")

    def test_recorded_home_dock_finishes_straight(self):
        # 00:31 go_home: 9.6 cm short, rear wall points at these coordinates.
        scan = polar([(-0.526, -0.171), (-0.487, -0.323)])
        self.assertTrue(nav.sweep_straight_check(scan, [], "backward", 0.096)["clear"])
        home = {"dist": 0.0962, "yaw_err": -5.7, "bearing": 167.76,
                "pos_tol": 0.06, "yaw_tol": 6.0}
        alt = nav.choose_sweep_alternative(scan, [], 220, -595, -12.24, "dock_backward", home=home)
        self.assertEqual(alt["kind"], "home_reverse_straight", alt)
        self.assertEqual(alt["s9"], -alt["s10"])

        # Rear wall too close to reverse: accept only because already near home
        # and facing the saved direction.
        close = polar([(-0.35, 0.0)])
        alt = nav.choose_sweep_alternative(close, [], 220, -595, -12.24, "dock_backward", home=home)
        self.assertTrue(alt["arrived"], alt)

        final = dict(home, dist=0.05, yaw_err=12.0)
        alt = nav.choose_sweep_alternative(close, [], 400, 400, 12.0, "align_yaw", home=final)
        self.assertEqual(alt["kind"], "home_skip_alignment")

        wrong = dict(home, dist=0.05, yaw_err=60.0)
        alt = nav.choose_sweep_alternative(close, [], 400, 400, 60.0, "align_yaw", home=wrong)
        self.assertFalse(alt and alt.get("arrived"), alt)

    def test_tracking_corrects_drift_toward_wall(self):
        a, b = (0.0, 0.0), (2.0, 0.0)
        rx, ry, yaw = 0.8, 0.18, 0.0
        bearing = nav.normalize_deg(math.degrees(math.atan2(b[1] - ry, b[0] - rx)) - yaw)
        corrected, cross = nav.path_tracking_bearing(rx, ry, yaw, a, b, bearing)
        self.assertGreater(cross, 0.10)
        self.assertLess(corrected, bearing)


class SweepMemory(unittest.TestCase):
    def make(self):
        clock = SimpleNamespace(t=0.0)
        mem = dc.Memory(clock=lambda: clock.t)
        return clock, mem

    def add(self, mem, x, y, hits):
        wx, wy = mem._world(x, y)
        mem.cells[(x, y)] = {"x": wx, "y": wy, "z": 0.1, "t": mem.clock(),
                             "frame": (1, 1), "rx": 0.0, "ry": 0.0, "hits": hits}

    def test_stale_cells_expire_for_sweep(self):
        clock, mem = self.make()
        self.add(mem, -0.1, 0.35, 3)
        self.add(mem, 0.1, -0.35, 1)
        self.add(mem, 0.50, 0.0, 3)
        live = SimpleNamespace(_depth_memory=mem)
        self.assertEqual(len(nav.depth_points_from_live(live)), 3)
        clock.t = 2.0
        self.assertNotIn((0.1, -0.35), nav.depth_points_from_live(live))
        clock.t = 6.0
        pts = nav.depth_points_from_live(live)
        self.assertNotIn((-0.1, 0.35), pts)
        # Confirmed cup in the blind zone directly ahead remains protected.
        self.assertIn((0.50, 0.0), pts)
        # Forward stopping memory itself is unchanged.
        self.assertEqual(len(mem.cells), 3)
        clock.t = 31.0
        self.assertEqual(nav.depth_points_from_live(live), [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
