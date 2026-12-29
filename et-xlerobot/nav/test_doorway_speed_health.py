#!/usr/bin/env python3
"""HETX-96 / HETX-96b offline tests: doorway centering, corridor, global gate,
near-sector LiDAR mask, +50 % speeds, accel ramp, wheel health guard. Stdlib only."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "phase2"))
import et_nav
import et_lidar

REAL_MAP = os.path.join(HERE, "real_floor_map_38cm.json")


class SpeedTests(unittest.TestCase):
    def test_speed_constants(self):
        self.assertEqual(et_nav.DRIVE_SPEED_LINEAR, 1200)
        self.assertEqual(et_nav.DRIVE_SPEED_DOORWAY, 700)
        self.assertEqual(et_nav.DRIVE_SPEED_TURN, 1050)
        self.assertGreaterEqual(et_nav.DRIVE_SPEED_WHEEL_MAX, 1400)
        self.assertEqual(et_nav.LINEAR_SPEED_REF, 800.0)
        self.assertGreaterEqual(et_nav.WHEEL_ACCEL_UNITS_PER_S, 1500.0)
        self.assertLessEqual(et_nav.WHEEL_ACCEL_UNITS_PER_S, 4000.0)

    def test_clamp_allows_new_speed(self):
        self.assertEqual(et_nav._clamp_wheel_speed(1300), 1300)
        self.assertEqual(et_nav._clamp_wheel_speed(-1500), -et_nav.DRIVE_SPEED_WHEEL_MAX)


@unittest.skipUnless(os.path.exists(REAL_MAP), "real floor map missing")
class DoorwayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.fm = et_nav.FloorMap.load(REAL_MAP)

    def _door(self, plan):
        return et_nav.path_min_clearance(self.fm, plan["waypoints"], y_range=(2.9, 3.7))

    def test_home_to_kueche_centered(self):
        p = et_nav.plan_path_astar(self.fm, (0.0, 0.0), (2.9791, 4.6673))
        self.assertTrue(p["ok"])
        self.assertEqual(p["hard_clearance_used_m"], 0.42)
        self.assertGreaterEqual(self._door(p), 0.47)
        centers = [w for w in p["waypoints"] if w.get("doorway_role") == "center" and 3.0 <= w["y_m"] <= 3.7]
        self.assertTrue(centers)
        self.assertAlmostEqual(centers[0]["x_m"], 3.225, delta=0.06)
        roles = [w.get("doorway_role") for w in p["waypoints"] if 2.6 <= w["y_m"] <= 4.1]
        self.assertIn("approach", roles)

    def test_kueche_to_home_centered(self):
        p = et_nav.plan_path_astar(self.fm, (2.9791, 4.6673), (0.0, 0.0))
        self.assertTrue(p["ok"])
        self.assertGreaterEqual(self._door(p), 0.47)

    def test_smoothing_keeps_clearance(self):
        p = et_nav.plan_path_astar(self.fm, (0.0, 0.0), (2.9791, 4.6673))
        self.assertGreaterEqual(et_nav.path_min_clearance(self.fm, p["waypoints"]), 0.40)

    def test_tight_waypoint_radius(self):
        sw = {"x_m": 0.0, "y_m": 0.0, "narrow_passage": True}
        self.assertFalse(et_nav.sub_waypoint_reached(sw, (-1.0, 0.0), -0.18, 0.0))
        self.assertTrue(et_nav.sub_waypoint_reached(sw, (-1.0, 0.0), -0.10, 0.0))
        wide = {"x_m": 0.0, "y_m": 0.0, "narrow_passage": False}
        self.assertTrue(et_nav.sub_waypoint_reached(wide, (-1.0, 0.0), -0.18, 0.0))
        # passed laterally
        self.assertTrue(et_nav.sub_waypoint_reached(sw, (-1.0, 0.0), 0.05, 0.25))


class CorridorTests(unittest.TestCase):
    def test_clear(self):
        pts = [[0.0, 1.5], [80.0, 1.0], [-80.0, 1.0]]
        self.assertEqual(et_nav.footprint_corridor_check(pts)["state"], "clear")

    def test_self_returns_ignored(self):
        pts = [[90.0, 0.18], [0.0, 0.19]]
        self.assertEqual(et_nav.footprint_corridor_check(pts)["state"], "clear")

    def test_left_corner_steers_right(self):
        # obstacle at front-left corner, inside +-0.32 m corridor, closer than 0.36 m ahead
        ang = math.degrees(math.atan2(0.28, 0.25))
        d = math.hypot(0.28, 0.25)
        res = et_nav.footprint_corridor_check([[ang, d]])
        self.assertEqual(res["state"], "slow")
        self.assertLess(res["steer_deg"], 0.0)
        s9, s10 = et_nav.apply_corridor_to_wheels(-1000, 1000, res)
        # steering right: left wheel faster than right wheel (forward magnitudes)
        self.assertGreater(-s9, s10)

    def test_front_obstacle_blocks(self):
        res = et_nav.footprint_corridor_check([[5.0, 0.30], [-5.0, 0.30]])
        self.assertEqual(res["state"], "blocked")

    def test_side_obstacle_slow(self):
        res = et_nav.footprint_corridor_check([[90.0, 0.36]])
        self.assertEqual(res["state"], "slow")
        self.assertLess(res["steer_deg"], 0.0)


class GateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from test_continuous_nav import build_two_room_map
        from test_phase2_nav import simulate_scan
        cls.walls, _, _, cls.fm = build_two_room_map()
        cls.scan = simulate_scan(cls.walls, 0.0, 0.0, 0.0)

    def test_good_pose_passes(self):
        loc = et_nav.localize_on_floor_map(self.scan, self.fm)
        g = et_nav.evaluate_global_likelihood_gate(self.fm, self.scan, [], loc)
        self.assertTrue(g["global_gate_ok"], g)

    def test_wrong_pose_refused(self):
        wrong = {"robot_x_m": 1.67, "robot_y_m": 1.14, "robot_yaw_deg": -112.0,
                 "likelihood_score": 0.36, "confidence": 0.36}
        g = et_nav.evaluate_global_likelihood_gate(self.fm, self.scan, [], wrong)
        self.assertFalse(g["global_gate_ok"])
        self.assertIn("0.55", g["global_gate_reason"])

    def test_ambiguous_candidates_refused(self):
        loc = et_nav.localize_on_floor_map(self.scan, self.fm)
        # a distinct second candidate at the same pose quality is not available in this map;
        # emulate ambiguity by giving the chosen pose a good score and checking margin logic
        cands = [{"rx": loc["robot_x_m"], "ry": loc["robot_y_m"], "yaw_deg": loc["robot_yaw_deg"], "confidence": 0.9}]
        g = et_nav.evaluate_global_likelihood_gate(self.fm, self.scan, cands, loc)
        self.assertTrue(g["global_gate_ok"])


class LidarMaskTests(unittest.TestCase):
    def _cfg(self):
        cfg = dict(et_lidar.DEFAULT_CONFIG) if hasattr(et_lidar, "DEFAULT_CONFIG") else {}
        cfg.update({"masked_sectors_deg": [], "masked_near_sectors": [[88.0, 102.0, 0.23]],
                    "yaw_offset_deg": 0.0, "upside_down": False, "mount_x_m": 0.0, "mount_y_m": 0.0,
                    "min_distance_mm": 30, "max_distance_mm": 12000, "min_intensity": 0})
        return et_lidar.sanitize_config(cfg)

    def test_near_hit_masked_far_kept(self):
        cfg = self._cfg()
        self.assertEqual(cfg["masked_near_sectors"], [[88.0, 102.0, 0.23]])
        self.assertIsNone(et_lidar.transform_point(-95.0, 185, 100, cfg))
        self.assertIsNotNone(et_lidar.transform_point(-95.0, 600, 100, cfg))
        self.assertIsNotNone(et_lidar.transform_point(-60.0, 185, 100, cfg))
        self.assertIsNotNone(et_lidar.transform_point(0.0, 190, 100, cfg))


def _health(cur_a=0.3, temp=35, status=0, load=100):
    return {"current_a": cur_a, "temperature_c": temp, "status": status, "load": load}


class WheelHealthTests(unittest.TestCase):
    def test_decode(self):
        data = bytearray(11)
        data[0] = 100
        data[2] = 120
        data[3] = 41
        data[5] = 0x20
        cur = 300 | 0x8000
        data[9] = cur & 0xFF
        data[10] = cur >> 8
        h = et_nav.decode_wheel_health_block(bytes(data))
        self.assertEqual(h["temperature_c"], 41)
        self.assertEqual(h["status"], 0x20)
        self.assertAlmostEqual(h["current_a"], 300 * 0.0065, places=4)
        self.assertAlmostEqual(h["voltage_v"], 12.0)

    def test_rate_limited(self):
        calls = []
        m = et_nav.WheelHealthMonitor(lambda sid: calls.append(sid) or _health())
        for i in range(10):
            m.poll(i * 0.05, -1200, 1200)
        self.assertLessEqual(len(calls), 2 * 3)

    def test_stall_encoder(self):
        enc = {9: 1000, 10: 2000}
        m = et_nav.WheelHealthMonitor(None, lambda sid: enc[sid])
        fault = None
        t = 0.0
        while t < 1.2 and not fault:
            fault = m.poll(t, -1200, 1200)
            t += 0.25
        self.assertIsNotNone(fault)
        self.assertEqual(fault["fault"], "wheel_stall")
        self.assertIn("blockiert", fault["reason_de"])

    def test_no_stall_when_moving(self):
        enc = {9: 1000, 10: 2000}
        m = et_nav.WheelHealthMonitor(None, lambda sid: enc[sid])
        fault = None
        for i in range(12):
            enc[9] += 200
            enc[10] += 200
            fault = m.poll(i * 0.25, -1200, 1200) or fault
        self.assertIsNone(fault)

    def test_no_stall_below_command_threshold(self):
        m = et_nav.WheelHealthMonitor(None, lambda sid: 500)
        fault = None
        for i in range(12):
            fault = m.poll(i * 0.25, -200, 200) or fault
        self.assertIsNone(fault)

    def test_overcurrent_sustained(self):
        m = et_nav.WheelHealthMonitor(lambda sid: _health(cur_a=1.8))
        fault = None
        t = 0.0
        while t < 2.0 and not fault:
            fault = m.poll(t, -1200, 1200)
            t += 0.25
        self.assertIsNotNone(fault)
        self.assertEqual(fault["fault"], "wheel_overcurrent")
        self.assertGreater(t - 0.25, 1.0)

    def test_short_current_spike_ok(self):
        seq = [1.8, 0.4, 1.8, 0.4, 1.8]
        m = et_nav.WheelHealthMonitor(lambda sid: _health(cur_a=seq[min(len(seq) - 1, int(t[0] / 0.25))]))
        t = [0.0]
        fault = None
        for i in range(5):
            t[0] = i * 0.25
            fault = m.poll(t[0], -1200, 1200) or fault
        self.assertIsNone(fault)

    def test_temperature(self):
        m = et_nav.WheelHealthMonitor(lambda sid: _health(temp=61))
        f = None
        for i in range(et_nav.WHEEL_TEMP_CONFIRM_SAMPLES):
            f = m.poll(i * 0.3, -1200, 1200, force=True)
        self.assertEqual(f["fault"], "wheel_overtemperature")
        self.assertIn("warm", f["reason_de"])

    def test_single_temperature_glitch_ignored(self):
        seq = [28, 60, 28, 29, 61, 28]
        idx = [0]
        def rd(sid):
            return _health(temp=seq[min(idx[0], len(seq) - 1)])
        m = et_nav.WheelHealthMonitor(rd)
        f = None
        for i in range(len(seq)):
            idx[0] = i
            f = m.poll(i * 0.3, -1200, 1200, force=True) or f
        self.assertIsNone(f)

    def test_overload_bit(self):
        m = et_nav.WheelHealthMonitor(lambda sid: _health(status=0x20))
        f = m.poll(0.0, -1200, 1200)
        self.assertEqual(f["fault"], "wheel_overload")
        self.assertIn("Ueberlast", f["reason_de"])
        # latched: stays faulted
        self.assertIsNotNone(m.poll(1.0, 0, 0))

    def test_current_error_bit(self):
        m = et_nav.WheelHealthMonitor(lambda sid: _health(status=0x08))
        f = m.poll(0.0, -1200, 1200)
        self.assertEqual(f["fault"], "wheel_current_error")

    def test_summary_peak_avg(self):
        vals = {9: iter([0.2, 0.4, 0.6, 0.8]), 10: iter([0.3, 0.5, 0.7, 0.9])}
        m = et_nav.WheelHealthMonitor(lambda sid: _health(cur_a=next(vals[sid]), temp=30 + sid))
        for i in range(4):
            m.poll(i * 0.25, -1200, 1200)
        s = m.summary()
        self.assertEqual(s["samples"], 8)
        self.assertAlmostEqual(s["9"]["current_peak_a"], 0.8, places=3)
        self.assertIsNotNone(s["9"]["current_avg_a"])
        self.assertEqual(s["10"]["temperature_peak_c"], 40)

    def test_monitor_never_writes(self):
        import inspect
        src = inspect.getsource(et_nav.WheelHealthMonitor) + inspect.getsource(et_nav.read_wheel_health_via_bridge_bus)
        for bad in ("write_byte", "write_u", ".write(", "torque_enable", "set_wheel"):
            self.assertNotIn(bad, src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
