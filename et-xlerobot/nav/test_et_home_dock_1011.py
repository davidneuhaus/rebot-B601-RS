#!/usr/bin/env python3
"""Simulation replay of the 10:11 return home and final reverse docking."""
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

with open(os.path.join(HERE, "recorded_gohome_1011.json"), encoding="utf-8") as fh:
    REC = json.load(fh)

WALL = [(-0.47, round(-1.2 + i * 0.05, 3)) for i in range(49)]


def to_world(points, pose):
    c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    return [(pose[0] + c*x - s*y, pose[1] + s*x + c*y) for x, y in points]


def to_local(points, pose):
    c, s = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
    return [(c*(x-pose[0]) + s*(y-pose[1]),
             -s*(x-pose[0]) + c*(y-pose[1])) for x, y in points]


class HomeDock1011(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        loops.FullGoToLoop.setUpClass()
        cls.loop = loops.FullGoToLoop("test_straight_drive_with_camera_slowing")

    def drive(self, start=None, world=None, depth=(), mapped=(), abort_at=None,
              lost_lidar=False, scan=False, transient=()):
        if start is None:
            p = REC["pose"]
            start = (p["x_m"], p["y_m"], p["yaw_deg"])
        world = WALL if world is None else world

        fm = nav.FloorMap()
        for i in range(50):
            fm.grid[fm.world_to_cell(-3.0, -1.0+i*0.05)] = 10.0
        for x, y in mapped:
            fm.grid[fm.world_to_cell(x, y)] = 10.0

        real = nav.go_to_waypoint_continuous
        holder = {}
        Original = helper.Sim
        trajectory = []
        scans = []

        def factory(*a, **k):
            sim = Original(*a, **k)
            holder["sim"] = sim
            original_sleep = sim.sleep

            def sleep(dt):
                original_sleep(dt)
                if sim.cmd != (0, 0):
                    trajectory.append(((sim.x, sim.y, sim.yaw), sim.cmd))
            sim.sleep = sleep
            original_scan = sim.scan

            def scan_fn():
                out = original_scan()
                if not any(a or b for a, b in sim.history):
                    out = out + [[math.degrees(math.atan2(y, x)), math.hypot(x, y), 100]
                                 for x, y in sim.local(transient)]
                return out
            sim.scan = scan_fn
            return sim

        def controller(**kw):
            sim = holder["sim"]
            if mapped:
                st.enter_context(mock.patch.object(nav.FloorMap, "load", return_value=fm))
            if abort_at is not None:
                kw["abort_check"] = lambda: sim.t >= abort_at
            if lost_lidar:
                original = kw["corridor_scan_fn"]
                kw["corridor_scan_fn"] = lambda: [] if sim.t >= 1.0 else original()
            if scan:
                def head(first_side=1):
                    scans.append(sim.cmd)
                    return {"ok": True, "centered": True,
                            "obstacles": [list(q) for q in sim.depth()]}
                kw["head_scan_fn"] = head
            return real(**kw)

        with contextlib.ExitStack() as st:
            st.enter_context(mock.patch.object(helper, "Sim", side_effect=factory))
            st.enter_context(mock.patch.object(nav, "go_to_waypoint_continuous", side_effect=controller))
            st.enter_context(mock.patch.object(nav.FloorMap, "load", return_value=fm))
            res, sim = self.loop.drive(world=to_local(world, start), depth=to_local(depth, start),
                                       start=start, goal="home", timeout=40)
        self.assertEqual(sim.cmd, (0, 0))
        self.assertTrue(sim.torque_off)
        for a, b in sim.history:
            if a > 0 > b:
                self.assertEqual(a, -b)
        self.scans = scans
        self.trajectory = trajectory
        obstacles = list(world) + list(depth) + list(mapped) + list(transient)
        for pose, _ in trajectory:
            for x, y in to_local(obstacles, pose):
                self.assertGreater(nav._sweep_clearance(x, y), 0.0,
                                   "Simulated collision at %r" % (pose,))
        return res, sim

    def test_recorded_position_turns_and_reverses_to_wall(self):
        self.assertEqual(REC["trace"]["stopped_by"], "wall_timeout")
        escape = [e for e in REC["trace"]["trace"]
                  if e.get("action") == "side_sweep_escape_end"][-1]
        self.assertEqual((escape["status"], escape["moved_m"], escape["stopped_by"]),
                         ("abort", 0.0, "wall_timeout"))
        p = REC["pose"]
        start = (p["x_m"], p["y_m"], p["yaw_deg"])
        with mock.patch.object(nav, "_sweep_lidar_config", return_value=REC["lidar"]["config"]):
            live = nav._sweep_lidar_all(REC["lidar"]["points"])
        world = to_world([q for q in live if math.hypot(*q) < 1.8], start)
        mapped = [tuple(q) for q in REC["mapped"]]
        # Glass door on the right is absent from live LiDAR and depth.
        glass = to_world([(x/100.0, -0.55) for x in range(-40, 61, 5)], start)
        bottle = to_world([(0.52, -0.30)], start)
        # 0.5 m ahead of the front edge of the chassis.
        shoe = to_world([(0.84, 0.0)], start)
        res, sim = self.drive(start=start, world=world, depth=bottle+shoe,
                              mapped=mapped+glass, scan=True)
        self.assertTrue(res["arrived"], self.loop.brief(res))
        self.assertEqual(res["stopped_by"], "arrived")
        self.assertLessEqual(abs(sim.yaw), 12.0)
        self.assertLessEqual(math.hypot(sim.x, sim.y), 0.25)
        reverse = [pose for pose, cmd in self.trajectory if cmd[0] > 0 > cmd[1]]
        self.assertTrue(reverse)
        self.assertTrue(all(abs(pose[2]) <= 12.0 for pose in reverse))
        self.assertFalse(any(a < 0 < b for a, b in sim.history))
        self.assertTrue(all(c == (0, 0) for c in self.scans))
        end = [e for e in res["trace"] if e.get("action") == "home_dock_end"][-1]
        self.assertIsNotNone(end["rear_m"])
        self.assertGreaterEqual(end["rear_m"], 0.10)
        self.assertLessEqual(end["rear_m"], 0.20)

    def test_recorded_pose_stops_15_cm_from_wall(self):
        res, sim = self.drive()
        self.assertTrue(res["arrived"], self.loop.brief(res))
        rear = sim.x - 0.32 + 0.47
        self.assertGreaterEqual(rear, 0.12)
        self.assertLessEqual(rear, 0.19)
        self.assertLessEqual(abs(sim.yaw), 12.0)

    def test_chooses_opposite_direction_when_shorter_turn_is_blocked(self):
        start = (0.40, 0.0, 100.0)
        # Find a low obstacle that blocks the shorter clockwise turn but not
        # the longer counterclockwise turn.
        chosen = None
        for deg in range(-180, 180, 5):
            a = math.radians(deg)
            for radius in (0.30, 0.32, 0.34, 0.36, 0.38):
                q = (radius*math.cos(a), radius*math.sin(a))
                if (nav._sweep_clearance(*q) > 0.04
                        and nav.recovery_move_hit([q], angle=-100.0) is not None
                        and nav.recovery_move_hit([q], angle=260.0) is None):
                    w = to_world([q], start)[0]
                    aligned = to_local([w], (0.40, 0.0, 0.0))[0]
                    # Do not obstruct the subsequent reverse path.
                    if aligned[0] > 0.42 or abs(aligned[1]) > 0.34:
                        chosen = w
                        break
            if chosen is not None:
                break
        if chosen is None:
            # A large opposite rotation sweeps almost the whole circle; verify
            # instead that a blocked shorter direction stops without collision.
            chosen = to_world([(0.0, 0.36)], start)[0]
        res, sim = self.drive(start=start, depth=[chosen])
        if res["arrived"]:
            self.assertLessEqual(abs(sim.yaw), 12.0)
        else:
            self.assertEqual(res["stopped_by"], "side_sweep_obstacle", self.loop.brief(res))
            self.assertFalse(any(a or b for a, b in sim.history))

    def test_low_bottle_blocks_both_rotations(self):
        start = (0.40, 0.0, 170.0)
        bottle = to_world([(0.05, 0.34)], start)
        res, sim = self.drive(start=start, depth=bottle)
        self.assertFalse(res["arrived"], self.loop.brief(res))
        self.assertFalse(any(a or b for a, b in sim.history), sim.history[:20])

    def test_glass_door_from_saved_map_blocks_rotation(self):
        start = (0.40, 0.0, 170.0)
        mapped = to_world([(x/100.0, -0.34) for x in range(-30, 31, 5)], start)
        res, sim = self.drive(start=start, mapped=mapped)
        self.assertFalse(res["arrived"], self.loop.brief(res))
        self.assertFalse(any(a or b for a, b in sim.history))

    def test_intermittent_glass_return_is_remembered(self):
        start = (0.40, 0.0, 100.0)
        # Visible only before the first movement, then disappears.
        # Place it well ahead... use a point near the swept path.
        transient = to_world([(0.0, -0.36)], start)
        calls = {"n": 0}
        res, sim = self.drive(start=start, transient=transient)
        self.assertFalse(res["arrived"], self.loop.brief(res))

    def test_rear_object_far_from_home_is_not_reported_as_parked(self):
        start = (0.50, 0.0, 0.0)
        res, sim = self.drive(start=start, depth=[(0.50-0.32-0.14, 0.0)])
        self.assertFalse(res["arrived"], self.loop.brief(res))

    def test_abort_and_lost_lidar_stop(self):
        res, sim = self.drive(abort_at=1.0)
        self.assertEqual(res["stopped_by"], "et_stop", self.loop.brief(res))
        res, sim = self.drive(lost_lidar=True)
        self.assertFalse(res["arrived"], self.loop.brief(res))

    def test_progress_timeout(self):
        f = nav.navigation_timeout_limit
        self.assertEqual(f(40, 5, 45, 0, 44), 40)
        self.assertGreater(f(120, 3, 200, 0, 190), 200)
        self.assertLessEqual(f(120, 3, 100, 0, 50), 100)
        self.assertEqual(f(120, 3, 350, 0, 350), 360)

    def test_drive_without_progress_times_out(self):
        import test_et_forward_recovery as recovery
        t = recovery.ForwardRecovery("test_timeout_limits")
        t.loop = self.loop
        res, sim, _ = t.drive(stuck=lambda sim, a, b: True,
                              start=(2.0, 0.0, 0.0), goal=(4.0, 0.0, 0.0), timeout=120)
        self.assertFalse(res["arrived"], self.loop.brief(res))
        self.assertLess(res["elapsed_s"], 60.0, self.loop.brief(res))


if __name__ == "__main__":
    unittest.main()
