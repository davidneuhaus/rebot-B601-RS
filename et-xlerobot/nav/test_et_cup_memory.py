#!/usr/bin/env python3
"""Regression: a small cup seen in >= 2 frames must stay remembered and stop. No hardware."""
import base64
import json
import math
import os
import sys
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import et_depth_corridor as dc
import et_floor_guard as fg
import et_nav as nav


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def cfg():
    path = os.path.join(HERE, "et_camera.json")
    if not os.path.isfile(path):
        path = os.path.expanduser("~/.et_camera.json")
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def approach(seen, speed=0.12, cup_world=1.80, steps=100):
    st = dc.settings(cfg())
    front = st["front_offset_m"]
    clock = Clock()
    mem = dc.Memory(clock=clock)
    cmd = int(round(speed / dc.DEFAULT_MPS_AT_600 * 600.0))
    mem.set_command(-cmd, cmd)
    dt = 0.2
    seq = 0
    first_stop = None
    dropped = False
    for i in range(steps):
        clock.t += dt
        mem.advance()
        seq += 1
        rx = cup_world - mem.x
        obs = []
        if seen(i) and rx > front - 0.05:
            # 7 cm tall, about 8 cm wide cup, centred in the corridor.
            obs = [(rx, 0.00, 0.07), (rx, 0.04, 0.07)]
        mem.update({
            "seq": seq, "t_unix": float(seq), "valid_fraction": 0.9,
            "obstacles": obs, "blind_until_m": 0.48, "settings": st,
        })
        if mem.body_fixed:
            dropped = True
        d = mem.decide(st)
        fwd = rx - front
        if d["action"] == "stop" and first_stop is None:
            first_stop = {"i": i, "fwd": fwd, "nearest": d.get("nearest_m"),
                          "hits": d.get("hits"), "remembered": d.get("remembered"),
                          "confirmed": d.get("confirmed")}
            break
    return first_stop, dropped, st


class CupMemory(unittest.TestCase):
    def test_cup_seen_every_frame_stops_at_stop_distance(self):
        stop, dropped, st = approach(lambda i: True)
        self.assertFalse(dropped)
        self.assertIsNotNone(stop)
        self.assertLessEqual(stop["nearest"], st["stop_m"] + 0.02)
        self.assertGreaterEqual(stop["nearest"], 0.10)
        self.assertTrue(stop["confirmed"])

    def test_cup_seen_every_other_frame_still_stops(self):
        stop, dropped, st = approach(lambda i: i % 2 == 0)
        self.assertFalse(dropped)
        self.assertIsNotNone(stop)
        self.assertLessEqual(stop["nearest"], st["stop_m"] + 0.02)

    def test_cup_seen_in_two_frames_then_lost_stops_in_blind_zone(self):
        stop, dropped, st = approach(lambda i: i in (0, 2))
        self.assertFalse(dropped)
        self.assertIsNotNone(stop, "confirmed cup was forgotten before the stop distance")
        self.assertLessEqual(stop["nearest"], st["stop_m"] + 0.02)
        self.assertTrue(stop["remembered"])
        self.assertLess(stop["fwd"], 0.48)

    def test_recorded_cup_run_never_logged_a_camera_stop(self):
        path = os.path.join(HERE, "et_nav_trace.jsonl")
        runs = [json.loads(line) for line in open(path, encoding="utf-8") if line.strip()]
        cup = [r for r in runs if r.get("stopped_by") == "et_stop" and r.get("waypoint") == "vor_kueche"]
        self.assertTrue(cup)
        trace = cup[-1]["trace"]
        actions = [e.get("action") for e in trace]
        self.assertGreaterEqual(actions.count("camera_slow"), 6)
        self.assertNotIn("camera_floor_obstacle", actions)
        self.assertNotIn("depth_lidar_fallback", actions)


class BodyFixedStillRejected(unittest.TestCase):
    def test_gripper_fixed_in_robot_frame_is_dropped(self):
        clock = Clock()
        mem = dc.Memory(clock=clock)
        st = dc.settings(cfg())
        mem.set_command(-600, 600)
        for i in range(16):
            clock.t += 0.2
            mem.advance()
            mem.update({"seq": i + 1, "t_unix": float(i + 1), "valid_fraction": 0.9,
                        "obstacles": [(0.55, 0.42, 0.22)], "blind_until_m": 0.48, "settings": st})
        self.assertTrue(mem.body_fixed)
        self.assertEqual(len(mem.cells), 0)


class StormFallback(unittest.TestCase):
    def test_confirmed_and_remembered_stops_are_not_overridden(self):
        confirmed = {"obstacles": [{"kind": "depth_obstacle", "confirmed": True, "remembered": False}]}
        remembered = {"obstacles": [{"kind": "depth_obstacle", "confirmed": True, "remembered": True}]}
        unconfirmed = {"obstacles": [{"kind": "depth_obstacle", "confirmed": False, "remembered": False}]}
        rgb = {"obstacles": [{"kind": "floor", "side": "center"}]}
        self.assertFalse(nav._storm_may_override(confirmed))
        self.assertFalse(nav._storm_may_override(remembered))
        self.assertTrue(nav._storm_may_override(unconfirmed))
        self.assertFalse(nav._storm_may_override(rgb))


class SlowAndHoles(unittest.TestCase):
    def test_depth_slow_can_go_below_half_speed(self):
        n9, n10 = fg.apply_camera_decision_to_wheels(
            -700, 700, {"action": "slow", "speed_scale": 0.35, "reason": "depth_obstacle_slow", "depth_slow": True})
        fwd = (-n9 + n10) / 2.0
        self.assertLess(fwd, 700 * 0.45)
        self.assertGreater(fwd, 700 * 0.25)

    def test_close_invalid_hole_in_corridor_is_unknown(self):
        latest = json.load(open(os.path.join(HERE, "recorded_depth_2232.json"), encoding="utf-8"))
        c = cfg()
        clean = dc.analyze(latest, c)
        self.assertFalse(clean.get("close_unknown"))
        raw = bytearray(zlib.decompress(base64.b64decode(latest["data"])))
        w, h = int(latest["width"]), int(latest["height"])
        for y in range(h - 8, h):
            for x in range(30, 50):
                i = 2 * (y * w + x)
                raw[i] = 0
                raw[i + 1] = 0
        holed = dict(latest)
        holed["data"] = base64.b64encode(zlib.compress(bytes(raw))).decode("ascii")
        a = dc.analyze(holed, c)
        self.assertTrue(a.get("close_unknown"), a.get("close_invalid_fraction"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
