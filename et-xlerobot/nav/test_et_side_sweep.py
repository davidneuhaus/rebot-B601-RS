#!/usr/bin/env python3
"""Side sweep, persistence, body-fixed ghosts, and smooth route. No hardware motion."""
import json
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


def obs(seq, points, st):
    return {
        "seq": seq, "t_unix": float(seq), "valid_fraction": 0.9,
        "obstacles": points, "blind_until_m": 0.36, "settings": st,
    }


class Persistence(unittest.TestCase):
    def test_single_frame_does_not_stop(self):
        st = dc.settings({})
        st["stop_m"] = 0.20
        front = st["front_offset_m"]
        mem = dc.Memory()
        mem.update(obs(1, [(front + 0.18, 0.05, 0.08)], st))
        d = mem.decide(st)
        self.assertNotEqual(d["action"], "stop", d)

    def test_second_frame_confirms_low_obstacle(self):
        st = dc.settings({})
        st["stop_m"] = 0.20
        front = st["front_offset_m"]
        mem = dc.Memory()
        pt = (front + 0.18, 0.05, 0.08)
        mem.update(obs(1, [pt], st))
        mem.update(obs(2, [pt], st))
        d = mem.decide(st)
        self.assertEqual(d["action"], "stop", d)
        self.assertTrue(d.get("confirmed"), d)


class BodyFixed(unittest.TestCase):
    def test_robot_fixed_point_is_dropped_after_turn(self):
        st = dc.settings({})
        st["stop_m"] = 0.20
        front = st["front_offset_m"]
        clock = Clock()
        mem = dc.Memory(clock=clock)
        cable = (front + 0.18, 0.02, 0.40)
        mem.update(obs(1, [cable], st))
        mem.set_command(1050, 1050)
        for i in range(12):
            clock.t += 0.2
            mem.advance()
            mem.update(obs(2 + i, [cable], st))
        self.assertTrue(mem.body_fixed, "cable fixed in robot frame should be classified")
        d = mem.decide(st)
        self.assertNotEqual(d["action"], "stop", d)


class Sweep(unittest.TestCase):
    def test_shoe_beside_wheel_blocks_turn(self):
        # Shoe beside the rear wheel, outside the forward camera corridor.
        shoe = [(-0.18, -0.36)]
        hit = nav.footprint_sweep_hit(shoe, -1050, -1050, turn_deg=-120.0)
        self.assertIsNotNone(hit, "turn must be blocked by shoe beside wheel")

    def test_clear_turn_is_allowed(self):
        hit = nav.footprint_sweep_hit([(1.6, 0.9)], 1050, 1050, turn_deg=80.0)
        self.assertIsNone(hit)

    def test_shoe_beside_wheel_blocks_arc(self):
        shoe = [(-0.10, 0.38)]
        hit = nav.footprint_sweep_hit(shoe, -300, 900, turn_deg=0.0)
        self.assertIsNotNone(hit, "arc must be blocked by shoe beside wheel")


class SmoothRoute(unittest.TestCase):
    def test_static_plan_is_direct_without_ghosts(self):
        path = os.path.expanduser("~/.et_floor_map.json")
        fm = nav.FloorMap.load(path) if hasattr(nav.FloorMap, "load") else None
        if fm is None:
            data = json.load(open(path))
            fm = nav.FloorMap(data) if not hasattr(nav, "load_floor_map") else nav.load_floor_map(path)
        plan = nav.plan_path_astar(fm, (0.68, 1.41), (3.30, 3.05))
        self.assertTrue(plan.get("ok"), plan)
        pts = plan.get("waypoints") or plan.get("path") or []
        length = plan.get("length_m") or plan.get("path_length_m")
        if length is None and pts:
            xy = []
            for p in pts:
                if isinstance(p, dict):
                    xy.append((p.get("x_m", p.get("x")), p.get("y_m", p.get("y"))))
                else:
                    xy.append((p[0], p[1]))
            length = sum(math.hypot(xy[i+1][0]-xy[i][0], xy[i+1][1]-xy[i][1]) for i in range(len(xy)-1))
        self.assertIsNotNone(length)
        self.assertLess(length, 4.2, plan)
        # Direct route goes north, not a long south detour.
        ys = []
        for p in pts:
            if isinstance(p, dict):
                ys.append(p.get("y_m", p.get("y")))
            else:
                ys.append(p[1])
        if ys:
            self.assertGreater(min(ys), 1.0, ys)


if __name__ == "__main__":
    unittest.main(verbosity=2)
