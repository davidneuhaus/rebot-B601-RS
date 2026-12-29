#!/usr/bin/env python3
"""Spin-loop regression: depth memory must rotate with the robot, and depth obstacles
must be inserted at their lateral offset. No hardware."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))

import et_depth_corridor as dc
import et_nav as nav


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def shoe_ahead(seq=1):
    st = dc.settings({})
    st["stop_m"] = 0.20
    st["slow_m"] = 0.70
    front = st["front_offset_m"]
    return st, {
        "seq": seq,
        "t_unix": float(seq),
        "valid_fraction": 0.9,
        "obstacles": [(front + 0.28, 0.0, 0.08)],
        "blind_until_m": 0.35,
        "settings": st,
    }


def rotate(mem, clock, deg, track):
    mem.set_command(0, 0)
    if track:
        mem.set_command(1050, 1050)
    steps = max(1, int(round(abs(deg) / 19.0 / 0.2)))
    for _ in range(steps):
        clock.t += 0.2
        mem.advance()
    mem.set_command(0, 0)


class SpinMemory(unittest.TestCase):
    def test_untracked_rotation_keeps_shoe_in_front(self):
        clock = Clock()
        mem = dc.Memory(clock=clock)
        st, seen = shoe_ahead()
        mem.update(seen)
        rotate(mem, clock, 120.0, track=False)
        mem.update(dict(seen, seq=2, t_unix=2.0, obstacles=[]))
        dec = mem.decide(st)
        self.assertEqual(dec["action"], "slow")
        self.assertTrue(dec["remembered"])
        self.assertAlmostEqual(dec["lateral_m"], 0.0, places=2)

    def test_tracked_rotation_clears_corridor(self):
        clock = Clock()
        mem = dc.Memory(clock=clock)
        st, seen = shoe_ahead()
        mem.update(seen)
        rotate(mem, clock, 120.0, track=True)
        mem.update(dict(seen, seq=2, t_unix=2.0, obstacles=[]))
        dec = mem.decide(st)
        self.assertEqual(dec["action"], "none", dec)
        self.assertGreater(abs(mem.th), math.radians(90.0))

    def test_turning_back_toward_shoe_stops_again(self):
        clock = Clock()
        mem = dc.Memory(clock=clock)
        st, seen = shoe_ahead()
        mem.update(seen)
        rotate(mem, clock, 70.0, track=True)
        mem.update(dict(seen, seq=2, t_unix=2.0, obstacles=[]))
        mid = mem.decide(st)
        # Turn the other way back toward the remembered shoe.
        mem.set_command(-1050, -1050)
        steps = max(1, int(round(70.0 / 19.0 / 0.2)))
        for _ in range(steps):
            clock.t += 0.2
            mem.advance()
        mem.set_command(0, 0)
        mem.update(dict(seen, seq=3, t_unix=3.0, obstacles=[]))
        back = mem.decide(st)
        self.assertIn(back["action"], ("slow", "stop"), back)
        self.assertLess(abs(back.get("lateral_m") or 0.0), 0.20)
        self.assertNotEqual(mid.get("action"), "stop")


class DepthLayer(unittest.TestCase):
    def test_lateral_offset_is_kept(self):
        class Dummy:
            pass
        dyn = nav.DynamicObstacleLayer.__new__(nav.DynamicObstacleLayer)
        saved = []

        def add(wx, wy, radius_m, now, source, record=True):
            saved.append((wx, wy, source))

        dyn.add_obstacle_world = add
        # Robot at origin facing +x. Shoe 0.30 m ahead of the front edge, 0.25 m to the right.
        xy = dyn.add_depth_obstacle(0.0, 0.0, 0.0, 0.30, -0.25, 1.0)
        self.assertEqual(saved[0][2], "depth")
        self.assertAlmostEqual(xy[0], 0.321 + 0.30, places=2)
        self.assertAlmostEqual(xy[1], -0.25, places=2)

    def test_lateral_offset_rotates_with_heading(self):
        dyn = nav.DynamicObstacleLayer.__new__(nav.DynamicObstacleLayer)
        dyn.add_obstacle_world = lambda *a, **k: None
        xy = dyn.add_depth_obstacle(1.0, 2.0, 90.0, 0.30, -0.25, 1.0)
        # Facing +y: forward is +y, right is +x.
        self.assertAlmostEqual(xy[0], 1.0 + 0.25, places=2)
        self.assertAlmostEqual(xy[1], 2.0 + 0.321 + 0.30, places=2)


class TurnCapSource(unittest.TestCase):
    def test_nav_aborts_after_540_degrees_without_progress(self):
        src = open(os.path.join(HERE, "et_nav.py"), encoding="utf-8").read()
        self.assertIn('stopped_by = "turn_in_place_limit"', src)
        self.assertIn("spin_limit_deg = 540.0", src)
        self.assertIn("note_motion(odom_cmd[0], odom_cmd[1])", src)
        self.assertIn("add_depth_obstacle", src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
