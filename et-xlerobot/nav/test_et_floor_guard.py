#!/usr/bin/env python3
"""Unit tests for et_floor_guard.py (stdlib unittest, synthetic images)."""
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import et_floor_guard as fg

W, H = 512, 288


def synth(obstacles=(), floor=(150, 122, 100), speckled=False, shadow=False, seed=1):
    """Laminate-like floor with optional rectangular obstacles.

    obstacles: list of (x0, y0, x1, y1, colour) in pixels.
    """
    buf = bytearray(W * H * 3)
    s = seed
    for y in range(H):
        for x in range(W):
            s = (1103515245 * s + 12345) & 0x7fffffff
            n = (s >> 16) % 17 - 8
            grain = 10 if (x // 6) % 2 == 0 else -6
            r, g, b = floor
            r, g, b = r + n + grain, g + n + grain, b + n + grain
            if speckled and ((x * 7 + y * 13) % 11 == 0):
                r, g, b = r - 35, g - 35, b - 35
            if shadow and 0.45 * W < x < 0.62 * W and y < 0.7 * H:
                r, g, b = int(r * 0.55), int(g * 0.55), int(b * 0.55)
            # walls above the floor band
            if y < 0.40 * H:
                r, g, b = 215, 215, 210
            # robot body bottom strip
            if y > 0.90 * H:
                r, g, b = 8, 8, 8
            i = (y * W + x) * 3
            buf[i] = max(0, min(255, r))
            buf[i + 1] = max(0, min(255, g))
            buf[i + 2] = max(0, min(255, b))
    for (x0, y0, x1, y1, col) in obstacles:
        for y in range(y0, y1):
            for x in range(x0, x1):
                i = (y * W + x) * 3
                buf[i], buf[i + 1], buf[i + 2] = col
    return W, H, bytes(buf)


class FloorGuardTests(unittest.TestCase):
    def test_clear_floor(self):
        r = fg.analyze_rgb(*synth())
        self.assertEqual(r["signal"], "floor_clear", r)

    def test_clear_floor_with_shadow(self):
        r = fg.analyze_rgb(*synth(shadow=True))
        self.assertEqual(r["signal"], "floor_clear", r)

    def test_speckled_kitchen_floor_clear(self):
        r = fg.analyze_rgb(*synth(floor=(125, 125, 122), speckled=True))
        self.assertEqual(r["signal"], "floor_clear", r)

    def test_near_obstacle_stops(self):
        # dark shoe in the centre lane, touching floor around row 0.80
        r = fg.analyze_rgb(*synth([(230, 190, 285, 232, (25, 22, 20))]))
        self.assertEqual(r["signal"], "stop", r)
        self.assertTrue(r["obstacles"])
        bx = r["obstacles"][0]["bbox"]
        self.assertLess(bx[0], 0.56)
        self.assertGreater(bx[0] + bx[2], 0.44)

    def test_mid_obstacle_slows(self):
        # obstacle whose floor contact is around row 0.58 (~1.1 m)
        r = fg.analyze_rgb(*synth([(236, 140, 276, 168, (40, 60, 140))]))
        self.assertIn(r["signal"], ("slow", "stop"), r)
        self.assertNotEqual(r["signal"], "floor_clear")

    def test_threshold_strip_detected(self):
        # kitchen threshold: thin dark horizontal strip across the lane at row ~0.72
        r = fg.analyze_rgb(*synth([(150, 204, 365, 212, (60, 58, 55))]))
        self.assertIn(r["signal"], ("slow", "stop"), r)

    def test_far_obstacle_clear(self):
        # small object far away near the top of the band (row ~0.46)
        r = fg.analyze_rgb(*synth([(246, 128, 266, 134, (30, 30, 30))]))
        self.assertNotEqual(r["signal"], "stop", r)

    def test_bmp_roundtrip_and_path(self):
        w, h, rgb = synth([(230, 190, 285, 232, (25, 22, 20))])
        d = tempfile.mkdtemp()
        p = os.path.join(d, "t.bmp")
        fg.write_bmp(p, w, h, rgb)
        w2, h2, rgb2 = fg.load_image(p)
        self.assertEqual((w, h), (w2, h2))
        self.assertEqual(rgb, rgb2)
        r = fg.analyze_path(p)
        self.assertEqual(r["signal"], "stop")

    def test_png_roundtrip(self):
        w, h, rgb = synth()
        d = tempfile.mkdtemp()
        p = os.path.join(d, "t.png")
        fg.write_png(p, w, h, rgb)
        w2, h2, rgb2 = fg.load_image(p)
        self.assertEqual(rgb, rgb2)

    def test_debug_png_is_floor_crop(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "dbg.png")
        fg.analyze_rgb(*synth(), debug_path=p)
        w, h, rgb = fg.load_image(p)
        # cropped to the floor band: much shorter than a full frame
        self.assertLess(h / float(w), 0.45)
        self.assertGreater(os.path.getsize(p), 100)

    def test_hysteresis(self):
        g = fg.FloorGuard()
        clear = synth()
        blocked = synth([(230, 190, 285, 232, (25, 22, 20))])
        self.assertEqual(g.update_rgb(*clear)["signal"], "floor_clear")
        # single stop frame does not switch yet
        self.assertEqual(g.update_rgb(*blocked)["signal"], "floor_clear")
        self.assertEqual(g.update_rgb(*blocked)["signal"], "stop")
        # needs clear_frames to release
        self.assertEqual(g.update_rgb(*clear)["signal"], "stop")
        self.assertEqual(g.update_rgb(*clear)["signal"], "stop")
        self.assertEqual(g.update_rgb(*clear)["signal"], "floor_clear")

    def test_hook_bad_input_fails_safe(self):
        r = fg.floor_guard_hook(image=b"not an image")
        self.assertEqual(r["signal"], "slow")
        self.assertEqual(r["confidence"], 0.0)

    def test_hook_bytes(self):
        w, h, rgb = synth()
        d = tempfile.mkdtemp()
        p = os.path.join(d, "t.bmp")
        fg.write_bmp(p, w, h, rgb)
        with open(p, "rb") as f:
            data = f.read()
        r = fg.floor_guard_hook(image=data, guard=fg.FloorGuard())
        self.assertEqual(r["signal"], "floor_clear", r)

    def test_latency_under_150ms(self):
        img = synth([(230, 190, 285, 232, (25, 22, 20))])
        fg.analyze_rgb(*img)
        ts = []
        for _ in range(5):
            t0 = time.perf_counter()
            fg.analyze_rgb(*img)
            ts.append((time.perf_counter() - t0) * 1000)
        ts.sort()
        self.assertLess(ts[len(ts) // 2], 150.0, ts)

    def test_row_distance_monotonic(self):
        ds = [fg.row_to_distance(y / 100.0) for y in range(45, 90)]
        self.assertTrue(all(a >= b for a, b in zip(ds, ds[1:])))



    def test_dark_hallway_floor_left_side_no_stop(self):
        # Open hallway door on the left: dark tiles entering from the left corridor edge,
        # slightly intruding toward the center lane (~0.62 m), must NOT trigger STOP.
        r = fg.analyze_rgb(*synth([(0, 145, 228, 228, (45, 42, 40))]))
        self.assertNotEqual(r["signal"], "stop", r)
        self.assertEqual(r["signal"], "floor_clear", r)

    def test_dark_floor_right_edge_no_stop(self):
        # Different floor colour / mat entering from the right corridor edge
        r = fg.analyze_rgb(*synth([(290, 150, 512, 232, (55, 52, 50))]))
        self.assertNotEqual(r["signal"], "stop", r)

    def test_wide_person_spanning_center_still_stops(self):
        # Large obstacle touching left edge AND spanning across the center lane still stops
        r = fg.analyze_rgb(*synth([(60, 170, 320, 235, (25, 25, 30))]))
        self.assertEqual(r["signal"], "stop", r)


    def test_sun_stripe_not_stop(self):
        # Bright, unsaturated sunlight stripes on the laminate floor (right of centre,
        # ~0.6 m ahead) must NOT trigger a stop.
        sun = (250, 249, 246)
        r = fg.analyze_rgb(*synth([
            (270, 130, 350, 205, sun),
            (150, 150, 215, 175, sun),
            (300, 205, 380, 225, sun),
        ]))
        self.assertNotEqual(r["signal"], "stop", r)
        self.assertFalse([o for o in r["obstacles"] if o["lane"] == "center" and o["distance_m"] <= 0.75], r)

    def test_dark_object_center_still_stops_with_sun(self):
        # Dark object (shoe / leg) in the centre lane at ~0.5 m, with sun stripes around
        sun = (250, 249, 246)
        r = fg.analyze_rgb(*synth([
            (270, 130, 350, 170, sun),
            (225, 185, 290, 225, (30, 28, 26)),
        ]))
        self.assertEqual(r["signal"], "stop", r)

    def test_dark_object_center_still_stops(self):
        r = fg.analyze_rgb(*synth([(225, 185, 290, 225, (30, 28, 26))]))
        self.assertEqual(r["signal"], "stop", r)


if __name__ == "__main__":
    unittest.main(verbosity=2)
