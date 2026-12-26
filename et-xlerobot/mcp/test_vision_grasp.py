#!/usr/bin/env python3
"""Unit & --sim tests for E.T. Vision & Grasp v1."""

import json
import os
import shutil
import tempfile
import threading
import time
import unittest

import et_bridge
import et_mcp_client


SAMPLE_PROFILER_EN_BUILTIN = """Camera:

    USB2.0_CAM1:

      Model ID: UVC Camera VendorID_1443 ProductID_37424
      Unique ID: 0x113000005a39230

    USB2.0_CAM1:

      Model ID: UVC Camera VendorID_1443 ProductID_37424
      Unique ID: 0x111100005a39230

    MacBook Pro-Kamera:

      Model ID: AppleH13Cam
      Unique ID: 6C707041-05AC-0011-0002-000000000001

    USB2.0_CAM1:

      Model ID: UVC Camera VendorID_1443 ProductID_37424
      Unique ID: 0x111200005a39230
"""

SAMPLE_PROFILER_DE_EXTERNAL = """Kamera:

    USB2.0_CAM1:

      Modell-ID: UVC Camera VendorID_1443 ProductID_37424
      Eindeutige ID: 0x11100005a39230

    USB2.0_CAM1:

      Modell-ID: UVC Camera VendorID_1443 ProductID_37424
      Eindeutige ID: 0x11200005a39230

    USB2.0_CAM1:

      Modell-ID: UVC Camera VendorID_1443 ProductID_37424
      Eindeutige ID: 0x13000005a39230

    MacBook Pro-Kamera:

      Modell-ID: AppleH13Cam
      Eindeutige ID: 6C707041-05AC-0011-0002-000000000001

    HD Pro Webcam C920:

      Modell-ID: UVC Camera VendorID_1133 ProductID_2093
      Eindeutige ID: 0x14200000046d082d
"""


class TestCameraDiscovery(unittest.TestCase):
    def test_builtin_room_fallback_and_uid_sorting(self):
        res = et_bridge.discover_cameras(profiler_output=SAMPLE_PROFILER_EN_BUILTIN)
        self.assertEqual(res["uids"]["head"], "0x111100005a39230")
        self.assertEqual(res["uids"]["wrist_left"], "0x111200005a39230")
        self.assertEqual(res["uids"]["wrist_right"], "0x113000005a39230")
        self.assertEqual(res["uids"]["room"], "6C707041-05AC-0011-0002-000000000001")
        self.assertEqual(res["details"]["room"]["source"], "builtin_macbook")

    def test_prefers_external_usb_room_cam_and_german_labels(self):
        res = et_bridge.discover_cameras(profiler_output=SAMPLE_PROFILER_DE_EXTERNAL)
        self.assertEqual(res["uids"]["head"], "0x11100005a39230")
        self.assertEqual(res["uids"]["wrist_left"], "0x11200005a39230")
        self.assertEqual(res["uids"]["wrist_right"], "0x13000005a39230")
        self.assertEqual(res["uids"]["room"], "0x14200000046d082d")
        self.assertEqual(res["details"]["room"]["source"], "external_usb")

    def test_cli_overrides_win(self):
        res = et_bridge.discover_cameras(
            profiler_output=SAMPLE_PROFILER_EN_BUILTIN,
            overrides={"head": "0xcustom_head", "room": "0xcustom_room", "wrist_left": "auto"},
        )
        self.assertEqual(res["uids"]["head"], "0xcustom_head")
        self.assertEqual(res["uids"]["room"], "0xcustom_room")
        self.assertEqual(res["uids"]["wrist_left"], "0x111200005a39230")


class TestHomographyAndCalibration(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_cal_test_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_exact_projective_homography_4_and_5_points(self):
        # True projective mapping from normalized image (u, v) -> table (x, y)
        H_true = [
            [0.01, -0.12, 0.22],
            [-0.26, 0.02, 0.13],
            [0.05, 0.18, 1.0],
        ]
        src = [(0.15, 0.20), (0.85, 0.20), (0.80, 0.85), (0.20, 0.85), (0.50, 0.50)]
        dst = [et_mcp_client.apply_homography(H_true, u, v) for (u, v) in src]

        H_est = et_mcp_client.solve_homography(src[:4], dst[:4])
        for (u, v), (tx, ty) in zip(src, dst):
            px, py = et_mcp_client.apply_homography(H_est, u, v)
            self.assertAlmostEqual(px, tx, places=6)
            self.assertAlmostEqual(py, ty, places=6)

        # 5-point least squares
        H_ls = et_mcp_client.solve_homography(src, dst)
        px, py = et_mcp_client.apply_homography(H_ls, 0.37, 0.61)
        tx, ty = et_mcp_client.apply_homography(H_true, 0.37, 0.61)
        self.assertAlmostEqual(px, tx, places=6)
        self.assertAlmostEqual(py, ty, places=6)

    def test_calibration_fallback_persist_and_reset(self):
        cal = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        self.assertFalse(cal.calibrated)
        x0, y0, flag0 = cal.image_to_table(0.5, 0.5)
        self.assertFalse(flag0)
        self.assertAlmostEqual(x0, 0.155, places=3)
        self.assertAlmostEqual(y0, 0.0, places=3)

        pts = [
            (0.2, 0.2, 0.19, 0.08),
            (0.8, 0.2, 0.19, -0.08),
            (0.8, 0.8, 0.12, -0.08),
            (0.2, 0.8, 0.12, 0.08),
        ]
        for u, v, xm, ym in pts:
            cal.add_point(u, v, xm, ym)
        self.assertTrue(cal.calibrated)
        self.assertLess(cal.rms_error_mm, 0.1)

        # Reload from disk
        cal2 = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        self.assertTrue(cal2.calibrated)
        xc, yc, flagc = cal2.image_to_table(0.5, 0.5)
        self.assertTrue(flagc)
        self.assertAlmostEqual(xc, 0.155, places=3)
        self.assertAlmostEqual(yc, 0.0, places=3)

        cal2.reset()
        self.assertFalse(cal2.calibrated)


class TestVisionLocateAndGraspLoop(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_grasp_test_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        self.audit_path = os.path.join(self.tmpdir, "audit.jsonl")
        self.runs_dir = os.path.join(self.tmpdir, "runs")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _make_executor(self, locate_callback=None, tick_sleep=0.0):
        adapter = et_mcp_client.SimHardwareAdapter(
            tick_sleep=tick_sleep,
            locate_callback=locate_callback,
        )
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=self.audit_path,
            calibration_path=self.cal_path,
            grasp_runs_dir=self.runs_dir,
        )
        ex.hold_timeout_sec = 10.0
        return adapter, ex

    def test_locate_object_and_camera_aliases(self):
        _, ex = self._make_executor()
        r_head = ex.execute_tool("et_locate_object", {"target": "red pen", "camera": "head"})
        self.assertTrue(r_head["ok"])
        self.assertTrue(r_head["result"]["found"])
        self.assertIn("table_xy_m", r_head["result"])
        self.assertFalse(r_head["result"]["calibrated"])

        r_alias = ex.execute_tool("et_snap", {"camera": "left_wrist"})
        self.assertTrue(r_alias["ok"])
        self.assertEqual(r_alias["result"]["camera"], "wrist_left")

        r_room = ex.execute_tool("et_snap", {"camera": "room"})
        self.assertTrue(r_room["ok"])
        self.assertEqual(r_room["result"]["camera"], "room")

        r_bad = ex.execute_tool("et_snap", {"camera": "invalid_cam"})
        self.assertFalse(r_bad["ok"])

    def test_grasp_object_4step_wrist_visual_servoing_convergence(self):
        # Simulate object slightly off-center in wrist camera, converging over 3 steps
        wrist_calls = {"n": 0}
        wrist_seq = [
            (0.72, 0.28),  # step 1: err_x=+0.22, err_y=-0.22 -> move forward & right
            (0.60, 0.40),  # step 2: smaller error
            (0.53, 0.48),  # step 3: |err| < 0.08 -> centered!
        ]

        def mock_locate(img_b64, target, camera):
            if camera == "head":
                return {
                    "ok": True,
                    "found": True,
                    "label": target,
                    "cx": 0.35,  # y > 0 -> auto-selects left arm
                    "cy": 0.50,
                    "bbox": [0.30, 0.45, 0.40, 0.55],
                    "confidence": 0.94,
                    "note": "head found",
                    "model": "mock",
                }
            idx = min(wrist_calls["n"], len(wrist_seq) - 1)
            wrist_calls["n"] += 1
            cx, cy = wrist_seq[idx]
            return {
                "ok": True,
                "found": True,
                "label": target,
                "cx": cx,
                "cy": cy,
                "bbox": [cx - 0.05, cy - 0.05, cx + 0.05, cy + 0.05],
                "confidence": 0.95,
                "note": f"wrist step {idx + 1}",
                "model": "mock",
            }

        adapter, ex = self._make_executor(locate_callback=mock_locate)
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": "red marker",
                "arm": "auto",
                "z_table_m": -0.02,
                "max_servo_steps": 4,
                "verify_with_room_cam": True,
            })
            self.assertTrue(res["ok"], res)
            r = res["result"]
            self.assertTrue(r["ok"])
            self.assertEqual(r["arm"], "left")
            self.assertTrue(r["centered"])
            self.assertEqual(r["servo_steps"], 3)
            self.assertTrue(r["grasp_detected"])
            self.assertGreaterEqual(r["gripper_current_ma"], 120.0)
            self.assertTrue(r["room_cam_used"])
            self.assertTrue(r["holding_pose"])

            # Soft-grip torque limit (380) must have been applied to left gripper (ID 6)
            self.assertIn(("left", 6, et_mcp_client.SOFT_GRIP_TORQUE), adapter.torque_limit_history)
            self.assertEqual(adapter.torque_limits["left"][6], et_mcp_client.SOFT_GRIP_TORQUE)

            # Telemetry & snapshots saved to run_dir
            run_dir = r["run_dir"]
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "telemetry.json")))
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "head.jpg")))
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "wrist_step_1.jpg")))
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "room.jpg")))
        finally:
            ex._cancel_watchdog()

    def test_grasp_object_not_found_does_not_move_servos(self):
        def not_found(img_b64, target, camera):
            return {"ok": True, "found": False, "label": target, "cx": 0.5, "cy": 0.5, "bbox": [0, 0, 0, 0], "confidence": 0.0, "note": "not visible"}

        adapter, ex = self._make_executor(locate_callback=not_found)
        res = ex.execute_tool("et_grasp_object", {"target": "unicorn"})
        self.assertTrue(res["ok"])
        self.assertFalse(res["result"]["ok"])
        self.assertEqual(res["result"]["stage"], "head_locate")
        self.assertEqual(adapter.write_count, 0)

    def test_grasp_object_aborted_by_et_stop(self):
        entered_wrist = threading.Event()

        def slow_locate(img_b64, target, camera):
            if camera.startswith("wrist_"):
                entered_wrist.set()
                time.sleep(0.15)
            return {"ok": True, "found": True, "label": target, "cx": 0.75, "cy": 0.25, "bbox": [0.7, 0.2, 0.8, 0.3], "confidence": 0.9}

        adapter, ex = self._make_executor(locate_callback=slow_locate, tick_sleep=0.002)
        out = {}

        def runner():
            out["res"] = ex.execute_tool("et_grasp_object", {"target": "cup", "max_servo_steps": 4})

        t = threading.Thread(target=runner)
        t.start()
        self.assertTrue(entered_wrist.wait(timeout=3.0))
        stop_res = ex.execute_tool("et_stop", {})
        t.join(timeout=3.0)

        self.assertTrue(stop_res["ok"])
        self.assertFalse(out["res"]["ok"])
        self.assertGreaterEqual(adapter.zero_wheels_calls, 1)
        self.assertFalse(any(adapter.torque_enabled["left"].values()))
        self.assertFalse(any(adapter.torque_enabled["right"].values()))

    def test_bridge_sim_integration_4_cameras_and_grasp(self):
        ctrl = et_bridge.ETRobotController(sim=True)
        _, executor, _ = et_bridge._build_mcp_client(ctrl, et_bridge.DEFAULT_MCP_URL, "sim-token")
        executor.calibration = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        executor.grasp_runs_dir = self.runs_dir
        try:
            for cam in ("head", "wrist_left", "wrist_right", "room"):
                r = executor.execute_tool("et_snap", {"camera": cam})
                self.assertTrue(r["ok"], f"snap {cam} failed: {r}")
                self.assertEqual(r["result"]["camera"], cam)
                self.assertTrue(r["result"]["bytes"] > 10)

            cal_r = executor.execute_tool("et_calibration_status", {})
            self.assertTrue(cal_r["ok"])
            self.assertIn("cameras", cal_r["result"])

            grasp_r = executor.execute_tool("et_grasp_object", {"target": "bottle", "max_servo_steps": 2})
            self.assertTrue(grasp_r["ok"], grasp_r)
            self.assertTrue(grasp_r["result"]["ok"])
        finally:
            executor._cancel_watchdog()


if __name__ == "__main__":
    unittest.main()
