#!/usr/bin/env python3
"""Unit tests for E.T. LD19 LiDAR Phase 1 (et_lidar, bridge hook, monitor API). Pure stdlib."""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from http.server import ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p in (HERE, os.path.join(HERE, "face", "bridge"), os.path.join(HERE, "quest")):
    if p not in sys.path:
        sys.path.insert(0, p)

import et_lidar  # noqa: E402


def pkt(start, end, dist=1000, inten=200, speed=3600, dists=None, intens=None):
    ds = dists if dists is not None else [dist] * 12
    ins = intens if intens is not None else [inten] * 12
    return et_lidar.build_packet(start, end, ds, ins, speed_dps=speed)


def full_scan_bytes(dist=1000, inten=200, overrides=None):
    """One revolution in 30 packets of 12 deg."""
    out = b""
    for k in range(30):
        s = k * 12.0
        e = (k + 1) * 12.0
        ds = [dist] * 12
        if overrides:
            for i in range(12):
                ang = s + (e - s) * i / 11.0
                for (lo, hi, d) in overrides:
                    if lo <= ang <= hi:
                        ds[i] = d
        out += pkt(s, e % 360.0 if e < 360 else 0.0, dists=ds, inten=inten)
    return out


class CrcAndParserTests(unittest.TestCase):
    def test_crc_table_matches_polynomial_0x4d(self):
        self.assertEqual(len(et_lidar.CRC_TABLE), 256)
        for i in range(256):
            c = i
            for _ in range(8):
                c = ((c << 1) ^ 0x4D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
            self.assertEqual(et_lidar.CRC_TABLE[i], c)
        self.assertEqual(et_lidar.CRC_TABLE[1], 0x4D)

    def test_known_packet_crc(self):
        p = pkt(0, 11)
        self.assertEqual(len(p), 47)
        self.assertEqual(p[0], 0x54)
        self.assertEqual(p[1], 0x2C)
        self.assertEqual(et_lidar.crc8(p[:-1]), p[-1])
        parsed = et_lidar.parse_packet(p)
        self.assertIsNotNone(parsed)
        self.assertEqual(parsed["speed_dps"], 3600)
        self.assertEqual(len(parsed["points"]), 12)
        self.assertEqual(parsed["points"][0], (0.0, 1000, 200))
        self.assertAlmostEqual(parsed["points"][-1][0], 11.0, places=2)

    def test_corrupt_crc_rejected(self):
        p = bytearray(pkt(10, 20))
        p[-1] ^= 0xFF
        self.assertIsNone(et_lidar.parse_packet(bytes(p)))
        p2 = bytearray(pkt(10, 20))
        p2[20] ^= 0x01
        self.assertIsNone(et_lidar.parse_packet(bytes(p2)))
        self.assertIsNone(et_lidar.parse_packet(pkt(0, 1)[:-1]))
        bad_header = bytes([0x55]) + pkt(0, 1)[1:]
        self.assertIsNone(et_lidar.parse_packet(bad_header))

    def test_wraparound_start_greater_than_end(self):
        parsed = et_lidar.parse_packet(pkt(355.0, 5.0))
        angles = [round(a, 2) for a, _, _ in parsed["points"]]
        self.assertEqual(angles[0], 355.0)
        self.assertEqual(angles[-1], 5.0)
        self.assertAlmostEqual(angles[1], 355.91, places=2)
        self.assertTrue(any(abs(a - 0.45) < 0.02 for a in angles))
        for a in angles:
            self.assertTrue(a >= 355.0 - 1e-6 or a <= 5.0 + 1e-6, a)
        # monotonic clockwise progression across the wrap
        prog = [a if a >= 180 else a + 360 for a in angles]
        self.assertEqual(prog, sorted(prog))

    def test_stream_parser_resyncs(self):
        stream = et_lidar.PacketStreamParser()
        good = pkt(0, 11)
        bad = bytearray(pkt(12, 23))
        bad[-1] ^= 0x55
        data = b"\x00\x13\x54\x01" + good[:20]
        self.assertEqual(stream.feed(data), [])
        out = stream.feed(good[20:] + bytes(bad) + b"\x99" + pkt(24, 35) + good[:5])
        self.assertEqual(len(out), 2)
        self.assertAlmostEqual(out[0]["start_angle_deg"], 0.0)
        self.assertAlmostEqual(out[1]["start_angle_deg"], 24.0)
        out2 = stream.feed(good[5:])
        self.assertEqual(len(out2), 1)
        self.assertGreaterEqual(stream.packets_bad, 1)


class TransformTests(unittest.TestCase):
    def setUp(self):
        self.cfg = dict(et_lidar.DEFAULT_CONFIG)

    def test_clockwise_to_ccw_inversion(self):
        # 90 deg CW on LD19 = robot RIGHT = -90 deg in base_link
        p = et_lidar.transform_point(90.0, 1000, 200, self.cfg)
        self.assertAlmostEqual(p[0], -90.0, places=2)
        self.assertAlmostEqual(p[1], 1.0, places=3)
        # 270 deg CW = robot LEFT = +90 deg
        p = et_lidar.transform_point(270.0, 2000, 200, self.cfg)
        self.assertAlmostEqual(p[0], 90.0, places=2)
        # forward stays forward, rear stays rear (-180)
        self.assertAlmostEqual(et_lidar.transform_point(0.0, 1000, 200, self.cfg)[0], 0.0, places=2)
        self.assertAlmostEqual(abs(et_lidar.transform_point(180.0, 1000, 200, self.cfg)[0]), 180.0, places=2)
        self.assertAlmostEqual(et_lidar.raw_to_base_angle_deg(45.0), -45.0)

    def test_yaw_offset_and_mount_offset(self):
        cfg = dict(self.cfg, yaw_offset_deg=90.0)
        # raw 90 CW -> -90, plus yaw 90 -> 0 (forward)
        self.assertAlmostEqual(et_lidar.transform_point(90.0, 1000, 200, cfg)[0], 0.0, places=2)
        cfg = dict(self.cfg, mount_x_m=0.2)
        p = et_lidar.transform_point(0.0, 1000, 200, cfg)
        self.assertAlmostEqual(p[1], 1.2, places=3)
        p = et_lidar.transform_point(180.0, 1000, 200, cfg)
        self.assertAlmostEqual(p[1], 0.8, places=3)

    def test_distance_and_intensity_filter(self):
        self.assertIsNone(et_lidar.transform_point(0, 29, 200, self.cfg))
        self.assertIsNone(et_lidar.transform_point(0, 0, 200, self.cfg))
        self.assertIsNone(et_lidar.transform_point(0, 12001, 200, self.cfg))
        self.assertIsNone(et_lidar.transform_point(0, 1000, 14, self.cfg))
        self.assertIsNotNone(et_lidar.transform_point(0, 30, 15, self.cfg))
        self.assertIsNotNone(et_lidar.transform_point(0, 12000, 255, self.cfg))

    def test_sector_mask(self):
        self.assertTrue(et_lidar.angle_in_sector(170, 135, -135))
        self.assertTrue(et_lidar.angle_in_sector(-170, 135, -135))
        self.assertFalse(et_lidar.angle_in_sector(0, 135, -135))
        cfg = dict(self.cfg, masked_sectors_deg=[[40, 50], [130, 140], [-140, -130], [-50, -40]])
        # raw 315 CW -> +45 CCW (front-left post) masked
        self.assertIsNone(et_lidar.transform_point(315.0, 300, 200, cfg))
        # raw 45 CW -> -45 CCW masked
        self.assertIsNone(et_lidar.transform_point(45.0, 300, 200, cfg))
        self.assertIsNotNone(et_lidar.transform_point(0.0, 300, 200, cfg))
        self.assertIsNotNone(et_lidar.transform_point(315.0, 300, 200, self.cfg))

    def test_clearances(self):
        pts = [[0, 1.0, 200], [10, 0.8, 200], [90, 2.0, 200], [-90, 0.5, 200], [180, 1.5, 200], [44, 3.0, 200]]
        c = et_lidar.compute_clearances(pts)
        self.assertEqual(c["front"], 0.8)
        self.assertEqual(c["left"], 2.0)
        self.assertEqual(c["right"], 0.5)
        self.assertEqual(c["back"], 1.5)
        c2 = et_lidar.compute_clearances([])
        self.assertIsNone(c2["front"])


class ConfigTests(unittest.TestCase):
    def test_config_roundtrip_and_validation(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "cfg.json")
            cfg = et_lidar.load_config(path)
            self.assertEqual(cfg["masked_sectors_deg"], [])
            self.assertEqual(cfg["stop_distance_m"], 0.30)
            r = et_lidar.Ld19Reader(config_path=path, autostart=False)
            new = r.update_config({"yaw_offset_deg": 12.5, "masked_sectors_deg": [[40, 50]], "stop_distance_m": 0.25})
            self.assertEqual(new["yaw_offset_deg"], 12.5)
            self.assertEqual(et_lidar.load_config(path)["masked_sectors_deg"], [[40.0, 50.0]])
            with self.assertRaises(ValueError):
                r.update_config({"stop_distance_m": 99})
            with self.assertRaises(ValueError):
                r.update_config({"masked_sectors_deg": [[1]]})

    def test_port_detection_excludes_waveshare(self):
        with tempfile.TemporaryDirectory() as d:
            for name in ("cu.usbserial-0001", "cu.usbmodem5B790144191", "cu.Bluetooth"):
                open(os.path.join(d, name), "w").close()
            ports = et_lidar.find_lidar_ports(os.path.join(d, "cu.usbserial-*"))
            self.assertEqual([os.path.basename(p) for p in ports], ["cu.usbserial-0001"])
            self.assertEqual(et_lidar.find_lidar_ports("/nonexistent/cu.usbserial-*"), [])


class ReaderTests(unittest.TestCase):
    def make_reader(self):
        self.tmp = tempfile.TemporaryDirectory()
        path = os.path.join(self.tmp.name, "cfg.json")
        return et_lidar.Ld19Reader(config_path=path, autostart=False, port_finder=lambda: [])

    def tearDown(self):
        if hasattr(self, "tmp"):
            self.tmp.cleanup()

    def test_disconnected_snapshot_and_clearance(self):
        r = self.make_reader()
        snap = r.get_snapshot()
        self.assertFalse(snap["connected"])
        for key in ("connected", "port", "rpm_hz", "point_count", "age_sec", "clearances_m",
                    "min_obstacle_m", "points", "config"):
            self.assertIn(key, snap)
        self.assertIn("Warte auf FHL-LD19", snap["message"])
        chk = r.check_travel_clearance("forward")
        self.assertTrue(chk["clear"])
        self.assertFalse(chk["active"])
        json.dumps(snap)

    def test_feed_scan_snapshot(self):
        r = self.make_reader()
        r._serial_open = True
        r._port = "/dev/cu.usbserial-test"
        n = r.feed_bytes(full_scan_bytes(dist=1500, overrides=[(0, 6, 250), (354, 360, 250)]))
        self.assertEqual(n, 30)
        snap = r.get_snapshot()
        self.assertTrue(snap["connected"])
        self.assertEqual(snap["rpm_hz"], 10.0)
        self.assertGreater(snap["point_count"], 300)
        self.assertAlmostEqual(snap["clearances_m"]["front"], 0.25, places=2)
        self.assertAlmostEqual(snap["clearances_m"]["left"], 1.5, places=2)
        self.assertAlmostEqual(snap["min_obstacle_m"], 0.25, places=2)
        fwd = r.check_travel_clearance("forward")
        self.assertTrue(fwd["active"])
        self.assertFalse(fwd["clear"])
        back = r.check_travel_clearance("backward")
        self.assertTrue(back["clear"])
        # stale scan -> inactive
        r._last_packet_t = time.monotonic() - 2.0
        stale = r.check_travel_clearance("forward")
        self.assertTrue(stale["clear"])
        self.assertFalse(stale["active"])
        self.assertFalse(r.get_snapshot()["connected"])

    def test_background_thread_reconnects_and_reads(self):
        r_fd, w_fd = os.pipe()
        tmp = tempfile.TemporaryDirectory()
        fake_port = os.path.join(tmp.name, "cu.usbserial-fake")
        open(fake_port, "w").close()
        state = {"opens": 0}

        def opener(port):
            state["opens"] += 1
            return os.dup(r_fd)

        reader = et_lidar.Ld19Reader(config_path=os.path.join(tmp.name, "c.json"), autostart=False,
                                     opener=opener, port_finder=lambda: [fake_port])
        reader.start()
        try:
            os.write(w_fd, full_scan_bytes(dist=2000))
            deadline = time.monotonic() + 1.5
            snap = reader.get_snapshot()
            while not snap["connected"] and time.monotonic() < deadline:
                time.sleep(0.02)
                snap = reader.get_snapshot()
            self.assertTrue(snap["connected"], snap)
            self.assertEqual(snap["port"], fake_port)
            self.assertAlmostEqual(snap["clearances_m"]["front"], 2.0, places=2)
        finally:
            reader.stop()
            os.close(r_fd)
            os.close(w_fd)
            tmp.cleanup()

    def test_thread_reports_disconnected_without_port(self):
        tmp = tempfile.TemporaryDirectory()
        reader = et_lidar.Ld19Reader(config_path=os.path.join(tmp.name, "c.json"), autostart=True,
                                     port_finder=lambda: [])
        try:
            time.sleep(0.1)
            snap = reader.get_snapshot()
            self.assertFalse(snap["connected"])
            self.assertIsNone(snap["port"])
        finally:
            reader.stop()
            tmp.cleanup()


class WheelDecisionTests(unittest.TestCase):
    def test_classification(self):
        self.assertEqual(et_lidar.classify_wheel_motion(-600, 600), "forward")
        self.assertEqual(et_lidar.classify_wheel_motion(600, -600), "backward")
        self.assertEqual(et_lidar.classify_wheel_motion(1050, 1050), "turn")
        self.assertEqual(et_lidar.classify_wheel_motion(-1050, -1050), "turn")
        self.assertEqual(et_lidar.classify_wheel_motion(0, 0), "stop")
        self.assertEqual(et_lidar.decode_sign_magnitude(0x8000 | 600), -600)
        self.assertEqual(et_lidar.decode_sign_magnitude(600), 600)


class BridgeHookTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import et_bridge
        cls.bridge = et_bridge

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.reader = et_lidar.Ld19Reader(config_path=os.path.join(self.tmp.name, "c.json"),
                                          autostart=False, port_finder=lambda: [])
        self.old = et_lidar._SHARED
        et_lidar._SHARED = self.reader
        self.bridge._ET_LIDAR = et_lidar
        self.bridge._ET_LIDAR_TRIED = True

    def tearDown(self):
        et_lidar._SHARED = self.old
        self.tmp.cleanup()

    def _ctrl(self):
        return self.bridge.ETRobotController(sim=True)

    def _wheel_raw(self, ctrl, wid):
        return ctrl.right.sim_wheel.get(wid)

    def test_noop_when_disconnected(self):
        ctrl = self._ctrl()
        res = ctrl.drive_wheels(-600, 600)
        self.assertFalse(res["collision_stopped"])
        self.assertEqual(self._wheel_raw(ctrl, 9), 0x8000 | 600)
        self.assertEqual(self._wheel_raw(ctrl, 10), 600)
        ctrl.drive_wheels(0, 0)

    def test_forward_blocked_by_front_obstacle(self):
        self.reader._serial_open = True
        self.reader.feed_bytes(full_scan_bytes(dist=1500, overrides=[(0, 5, 200), (355, 360, 200)]))
        ctrl = self._ctrl()
        res = ctrl.drive_wheels(-600, 600)
        self.assertTrue(res["collision_stopped"], res)
        self.assertAlmostEqual(res["obstacle_m"], 0.2, places=2)
        self.assertEqual(self._wheel_raw(ctrl, 9), 0)
        self.assertEqual(self._wheel_raw(ctrl, 10), 0)
        # backing away from a front obstacle is allowed
        res = ctrl.drive_wheels(600, -600)
        self.assertFalse(res["collision_stopped"], res)
        self.assertEqual(self._wheel_raw(ctrl, 10), 0x8000 | 600)
        # in-place turning allowed
        res = ctrl.drive_wheels(1050, 1050)
        self.assertFalse(res["collision_stopped"], res)
        ctrl.drive_wheels(0, 0)

    def test_reverse_blocked_by_rear_obstacle(self):
        self.reader._serial_open = True
        self.reader.feed_bytes(full_scan_bytes(dist=1500, overrides=[(175, 185, 220)]))
        ctrl = self._ctrl()
        res = ctrl.drive_wheels(600, -600)
        self.assertTrue(res["collision_stopped"], res)
        res = ctrl.drive_wheels(-600, 600)
        self.assertFalse(res["collision_stopped"], res)
        ctrl.drive_wheels(0, 0)

    def test_raw_wheel_write_hook_and_disabled_flag(self):
        import struct
        self.reader._serial_open = True
        self.reader.feed_bytes(full_scan_bytes(dist=1500, overrides=[(0, 5, 200), (355, 360, 200)]))
        ctrl = self._ctrl()
        ctrl.right.write_bytes(9, self.bridge.REG_GOAL_SPEED, struct.pack("<H", 0x8000 | 600))
        ctrl.right.write_bytes(10, self.bridge.REG_GOAL_SPEED, struct.pack("<H", 600))
        self.assertEqual(self._wheel_raw(ctrl, 10), 0)
        self.reader.update_config({"collision_stop_enabled": False}, persist=False)
        res = ctrl.drive_wheels(-600, 600)
        self.assertFalse(res["collision_stopped"], res)
        ctrl.drive_wheels(0, 0)

    def test_masked_post_does_not_trigger(self):
        self.reader._serial_open = True
        self.reader.update_config({"masked_sectors_deg": [[-10, 10]]}, persist=False)
        self.reader.feed_bytes(full_scan_bytes(dist=1500, overrides=[(0, 5, 200), (355, 360, 200)]))
        ctrl = self._ctrl()
        res = ctrl.drive_wheels(-600, 600)
        self.assertFalse(res["collision_stopped"], res)
        ctrl.drive_wheels(0, 0)

    def test_missing_module_has_no_effect(self):
        self.bridge._ET_LIDAR = None
        self.bridge._ET_LIDAR_TRIED = True
        try:
            ctrl = self._ctrl()
            res = ctrl.drive_wheels(-600, 600)
            self.assertFalse(res["collision_stopped"])
            self.assertEqual(self._wheel_raw(ctrl, 10), 600)
            out = self.bridge.attach_lidar_status({"ok": True, "result": {"wheels_locked": True}})
            self.assertFalse(out["lidar"]["connected"])
            self.assertFalse(out["result"]["lidar"]["available"])
        finally:
            self.bridge._ET_LIDAR = et_lidar

    def test_status_summary_fields(self):
        out = self.bridge.attach_lidar_status({"ok": True, "result": {"wheels_locked": True}})
        lid = out["result"]["lidar"]
        for key in ("connected", "port", "rpm_hz", "front_m", "collision_stop_enabled"):
            self.assertIn(key, lid)
        self.assertFalse(lid["connected"])
        self.assertTrue(lid["collision_stop_enabled"])


class MonitorApiTests(unittest.TestCase):
    def test_lidar_endpoints_and_ui(self):
        import et_vision_monitor as mon
        self.assertEqual(mon.HOST, "127.0.0.1")
        self.assertEqual(mon.PORT, 8766)
        self.assertIn("lidarCanvas", mon.INDEX_HTML)
        self.assertIn("Warte auf FHL-LD19 (/dev/cu.usbserial-*)", mon.INDEX_HTML)
        self.assertIn("/api/lidar", mon.INDEX_HTML)
        tmp = tempfile.TemporaryDirectory()
        old_home_cfg = et_lidar.CONFIG_PATH
        et_lidar._SHARED = et_lidar.Ld19Reader(config_path=os.path.join(tmp.name, "c.json"),
                                               autostart=False, port_finder=lambda: [])
        import et_bridge
        old_bridge_lidar = (et_bridge._ET_LIDAR, et_bridge._ET_LIDAR_TRIED)
        et_bridge._ET_LIDAR = et_lidar
        et_bridge._ET_LIDAR_TRIED = True
        bridge_http = et_bridge.start_lidar_http(0)
        old_url = mon.BRIDGE_LIDAR_URL
        mon.BRIDGE_LIDAR_URL = "http://127.0.0.1:%d" % bridge_http.server_address[1]
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), mon.Handler)
        port = httpd.server_address[1]
        th = threading.Thread(target=httpd.serve_forever, daemon=True)
        th.start()
        try:
            self.assertEqual(bridge_http.server_address[0], "127.0.0.1")
            with urllib.request.urlopen("http://127.0.0.1:%d/api/lidar" % port, timeout=3) as resp:
                data = json.loads(resp.read().decode())
            self.assertFalse(data["connected"])
            self.assertIn("clearances_m", data)
            req = urllib.request.Request(
                "http://127.0.0.1:%d/api/lidar/config" % port,
                data=json.dumps({"yaw_offset_deg": 5, "masked_sectors_deg": [[40, 50]], "stop_distance_m": 0.35}).encode(),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                out = json.loads(resp.read().decode())
            self.assertTrue(out["ok"])
            self.assertEqual(out["config"]["yaw_offset_deg"], 5)
            self.assertEqual(out["config"]["stop_distance_m"], 0.35)
            self.assertEqual(et_lidar.load_config(os.path.join(tmp.name, "c.json"))["masked_sectors_deg"], [[40.0, 50.0]])
            bridge_http.shutdown()
            bridge_http.server_close()
            offline = mon.lidar_snapshot()
            self.assertFalse(offline["connected"])
            self.assertEqual(offline["points"], [])
            self.assertIn("et_bridge.py", offline["message"])
            self.assertFalse(hasattr(mon, "_load_et_lidar"))
        finally:
            if bridge_http.socket.fileno() != -1:
                bridge_http.shutdown()
                bridge_http.server_close()
            mon.BRIDGE_LIDAR_URL = old_url
            et_bridge._ET_LIDAR, et_bridge._ET_LIDAR_TRIED = old_bridge_lidar
            httpd.shutdown()
            httpd.server_close()
            et_lidar.CONFIG_PATH = old_home_cfg
            et_lidar._SHARED = None
            tmp.cleanup()


if __name__ == "__main__":
    unittest.main()
