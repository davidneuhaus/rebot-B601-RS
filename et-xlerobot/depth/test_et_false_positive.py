#!/usr/bin/env python3
"""Regression for false depth stops: recorded frame and gripper ghosts. No hardware."""
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.append(os.path.expanduser("~"))
import et_depth_corridor as dc


class Clock:
    def __init__(self):
        self.t = 0.0
    def __call__(self):
        return self.t


def load_recorded():
    path = os.path.join(HERE, "recorded_depth_2232.json")
    with open(path, encoding="utf-8") as f:
        latest = json.load(f)
    cfg_path = os.path.expanduser("~/.et_camera.json")
    if not os.path.isfile(cfg_path):
        cfg_path = os.path.join(HERE, ".et_camera.json")
    with open(cfg_path, encoding="utf-8") as f:
        cfg = json.load(f)
    return latest, cfg


class RecordedFrame(unittest.TestCase):
    def test_grippers_are_not_corridor_obstacles(self):
        latest, cfg = load_recorded()
        a = dc.analyze(latest, cfg)
        front = a["settings"]["front_offset_m"]
        width = a["settings"]["corridor_half_width_m"]
        side_body = []
        cup = []
        for x, y, z in a["obstacles"]:
            fwd = x - front
            if fwd < 0.7 and abs(y) > 0.34 and z >= 0.15:
                side_body.append((round(fwd, 3), round(y, 3), round(z, 3)))
            if 0.35 <= fwd <= 0.60 and abs(y) < 0.25 and 0.03 < z < 0.12:
                cup.append((round(fwd, 3), round(y, 3), round(z, 3)))
        self.assertEqual(side_body, [], side_body)
        self.assertTrue(cup, "expected the pink cup in the recorded frame")
        self.assertTrue(a["floor_fitted"])
        self.assertLess(abs(a["pitch_correction_deg"] - 16.0), 2.0)

    def test_forward_then_turn_does_not_create_side_ghost_stop(self):
        latest, cfg = load_recorded()
        a = dc.analyze(latest, cfg)
        a = dict(a)
        clock = Clock()
        mem = dc.Memory(clock=clock)
        seq = 1
        a["seq"] = seq
        a["t_unix"] = float(seq)
        mem.update(a)
        mem.set_command(-800, 800)
        for _ in range(8):
            clock.t += 0.2
            mem.advance()
            seq += 1
            b = dict(a)
            b["seq"] = seq
            b["t_unix"] = float(seq)
            mem.update(b)
        mem.set_command(1050, 1050)
        ghosts = []
        for _ in range(20):
            clock.t += 0.2
            mem.advance()
            seq += 1
            b = dict(a)
            b["seq"] = seq
            b["t_unix"] = float(seq)
            mem.update(b)
            d = mem.decide(a["settings"])
            if d.get("remembered") and d.get("height_m", 0) >= 0.15 and abs(d.get("lateral_m") or 0) >= 0.30:
                ghosts.append(d)
        self.assertEqual(ghosts, [], ghosts)


class ShoeStillDetected(unittest.TestCase):
    def test_low_centered_obstacle_still_stops_when_close(self):
        st = dc.settings({})
        st["stop_m"] = 0.20
        front = st["front_offset_m"]
        mem = dc.Memory()
        mem.update({
            "seq": 1, "t_unix": 1.0, "valid_fraction": 0.9,
            "obstacles": [(front + 0.18, 0.05, 0.08)],
            "blind_until_m": 0.36, "settings": st,
        })
        d = mem.decide(st)
        self.assertEqual(d["action"], "stop", d)


if __name__ == "__main__":
    unittest.main(verbosity=2)
