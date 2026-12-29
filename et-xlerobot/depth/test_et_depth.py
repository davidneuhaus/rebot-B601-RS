#!/usr/bin/env python3
"""Unit tests for the D415 depth server + client fusion, with mocked depth (no camera, no root)."""
import base64, json, math, os, struct, sys, threading, time, unittest, zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
sys.path.insert(0, os.path.expanduser("~"))
import et_depth_server as ds
import et_realsense as er
import et_floor_guard as fg

MOUNT = {"tilt_zero_ticks": 1850, "mount_pitch_offset_deg": 0.0, "tilt_axis_height_m": 0.79,
         "camera_above_tilt_axis_m": 0.058, "camera_forward_of_tilt_axis_m": 0.02,
         "drive_pose": {"tilt": 2140}}
W, H = 640, 480
INTR = {"fx": 385.0, "fy": 385.0, "ppx": 320.0, "ppy": 240.0}


def synth(tilt=2140, obstacle=None):
    """Depth image of a floor seen by a camera tilted down, optional box obstacle.
    obstacle = (dist_m, y_left_m, width_m, height_m)."""
    g = ds.head_geometry(MOUNT, tilt)
    a = math.radians(g["down_deg"])
    ca, sa = math.cos(a), math.sin(a)
    buf = bytearray(W * H * 2)
    for v in range(H):
        for u in range(W):
            ycn = (v - INTR["ppy"]) / INTR["fy"]
            xcn = (u - INTR["ppx"]) / INTR["fx"]
            denom = sa + ycn * ca
            z = None
            if denom > 1e-3:
                z = g["height_m"] / denom  # ray hits floor
            if obstacle is not None:
                d, yl, wdt, hgt = obstacle
                # obstacle plane at forward distance d: camera z for a point (x_fwd=d)
                # x_fwd = z*ca - yc*sa + shift ; yc = ycn*z
                zz = (d - g["forward_of_axis_m"]) / (ca - ycn * sa)
                if zz > 0:
                    y_left = -xcn * zz
                    z_floor = g["height_m"] - (zz * sa + ycn * zz * ca)
                    if abs(y_left - yl) <= wdt / 2 and 0.0 <= z_floor <= hgt and (z is None or zz < z):
                        z = zz
            if z is not None and 0.15 < z < 6.0:
                raw = int(z / 0.001)
                buf[2 * (v * W + u)] = raw & 0xFF
                buf[2 * (v * W + u) + 1] = raw >> 8
    return {"w": W, "h": H, "data": bytes(buf), "t": time.time(), "seq": 1}


class TestServerGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        ds.WORKER.intr = INTR
        ds.WORKER.scale = 0.001

    def test_floor_only_no_obstacle(self):
        snap = synth()
        r = ds.compute_obstacles(snap, {"tilt": 2140}, MOUNT)
        self.assertTrue(r["ok"])
        self.assertGreater(r["valid_fraction"], 0.5)
        self.assertIsNone(r["nearest_center_m"], r["sectors"])

    def test_box_at_half_metre(self):
        snap = synth(obstacle=(0.55, 0.0, 0.25, 0.30))
        r = ds.compute_obstacles(snap, {"tilt": 2140}, MOUNT)
        self.assertIsNotNone(r["nearest_center_m"])
        self.assertAlmostEqual(r["nearest_center_m"], 0.55, delta=0.08)

    def test_box_on_left(self):
        snap = synth(obstacle=(0.8, 0.30, 0.15, 0.30))
        r = ds.compute_obstacles(snap, {"tilt": 2140}, MOUNT)
        hit = [s for s in r["sectors"] if s["nearest_m"] is not None]
        self.assertTrue(hit)
        mid = (hit[0]["from_deg"] + hit[0]["to_deg"]) / 2
        self.assertGreater(mid, 5.0)

    def test_grid_roundtrip(self):
        snap = synth()
        gw, gh, data = ds._grid(snap)
        self.assertEqual(len(data), gw * gh * 2)
        latest = {"width": gw, "height": gh, "data": base64.b64encode(zlib.compress(data)).decode()}
        w2, h2, vals = er.decode_depth_grid(latest)
        self.assertEqual((w2, h2), (gw, gh))
        self.assertTrue(any(vals))


class TestDecision(unittest.TestCase):
    def obs(self, center=None, valid=0.8):
        secs = []
        for i in range(9):
            lo = -32 + i * 64 / 9
            secs.append({"from_deg": lo, "to_deg": lo + 64 / 9, "nearest_m": None})
        if center is not None:
            secs[4]["nearest_m"] = center
        return {"ok": True, "sectors": secs, "valid_fraction": valid}

    def test_stop_slow_clear(self):
        self.assertEqual(er.depth_decision(self.obs(0.45))["action"], "stop")
        self.assertEqual(er.depth_decision(self.obs(0.85))["action"], "slow")
        self.assertEqual(er.depth_decision(self.obs(1.8))["action"], "none")
        self.assertEqual(er.depth_decision(self.obs(None))["action"], "none")

    def test_low_coverage_ignored(self):
        self.assertEqual(er.depth_decision(self.obs(0.3, valid=0.05))["reason"], "depth_low_coverage")


class MockServer:
    def __init__(self, payload):
        self.payload = payload
        outer = self
        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass
            def do_GET(self):
                body = json.dumps(outer.payload).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def close(self):
        self.httpd.shutdown()


class FakeLive(fg.LiveFloorGuard):
    def __init__(self):
        self.cfg = dict(fg.LIVE_DEFAULTS)
        self.stats = {"decisions": {}}
        self.last_signal = None


class TestFusion(unittest.TestCase):
    def setUp(self):
        self.live = FakeLive()
        self.live._decide_rgb = lambda guard_dir, near_home=False, goal_dist_m=None: {
            "action": "none", "speed_scale": 1.0, "signal": "floor_clear"}
        self.srv = None
        self.orig = er.load_camera_config

    def tearDown(self):
        er.load_camera_config = self.orig
        if self.srv:
            self.srv.close()

    def use(self, payload, enabled=True):
        self.srv = MockServer(payload)
        port = self.srv.port
        er.load_camera_config = lambda path=None: {"depth": {"enabled": enabled,
                                                            "server_url": "http://127.0.0.1:%d" % port}}

    def payload(self, center):
        secs = []
        for i in range(9):
            lo = -32 + i * 64 / 9
            secs.append({"from_deg": lo, "to_deg": lo + 64 / 9, "nearest_m": None})
        secs[4]["nearest_m"] = center
        return {"ok": True, "age_s": 0.1, "sectors": secs, "valid_fraction": 0.8}

    def test_stop_needs_two_readings(self):
        self.use(self.payload(0.45))
        a = self.live.decide("forward")
        self.assertEqual(a["action"], "slow")
        b = self.live.decide("forward")
        self.assertEqual(b["action"], "stop")
        self.assertEqual(b["reason"], "depth_obstacle_stop")

    def test_slow(self):
        self.use(self.payload(0.9))
        a = self.live.decide("forward")
        self.assertEqual(a["action"], "slow")
        self.assertEqual(a["reason"], "depth_obstacle_slow")

    def test_dock_relaxes_stop_to_slow(self):
        self.use(self.payload(0.4))
        self.live.decide("forward", near_home=True, goal_dist_m=0.3)
        a = self.live.decide("forward", near_home=True, goal_dist_m=0.3)
        self.assertEqual(a["action"], "slow")

    def test_backward_ignored(self):
        self.use(self.payload(0.3))
        self.live.decide("backward")
        a = self.live.decide("backward")
        self.assertEqual(a["action"], "none")

    def test_server_down_falls_back(self):
        er.load_camera_config = lambda path=None: {"depth": {"enabled": True,
                                                            "server_url": "http://127.0.0.1:9"}}
        a = self.live.decide("forward")
        self.assertEqual(a["action"], "none")
        self.assertFalse(a["depth"]["available"])

    def test_disabled_unchanged(self):
        self.use(self.payload(0.3), enabled=False)
        a = self.live.decide("forward")
        self.assertEqual(a["action"], "none")
        self.assertNotIn("depth", a)

    def test_rgb_stop_not_relaxed(self):
        self.use(self.payload(None))
        self.live._decide_rgb = lambda guard_dir, near_home=False, goal_dist_m=None: {
            "action": "stop", "speed_scale": 1.0, "signal": "stop"}
        self.assertEqual(self.live.decide("forward")["action"], "stop")


if __name__ == "__main__":
    unittest.main(verbosity=2)
