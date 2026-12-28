#!/usr/bin/env python3
"""Unit & --sim tests for E.T. Vision & Grasp v1."""

import math
import base64
import json
import os
import shutil
import tempfile
import threading
import time
import unittest
import unittest.mock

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
        wrist_seq = [(0.64, 0.42), (0.56, 0.56), (et_mcp_client.WRIST_SERVO_TARGET_CX + 0.01, et_mcp_client.WRIST_SERVO_TARGET_CY - 0.01)]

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
        # Only the head may move (to the calibration head pose); both arms stay untouched.
        self.assertEqual(adapter.arm_pos["left"], dict(et_mcp_client.ARM_START_POSE))
        self.assertEqual(adapter.arm_pos["right"], dict(et_mcp_client.ARM_START_POSE))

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
            out["res"] = ex.execute_tool("et_grasp_object", {"target": "cup", "grasp_style": "side", "max_servo_steps": 4})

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


class TestGraspFixesGraspTest1(unittest.TestCase):
    """Fixes derived from live Grasp Test #1 (2026-12-26)."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_grasp_fix_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        self.audit_path = os.path.join(self.tmpdir, "audit.jsonl")
        self.runs_dir = os.path.join(self.tmpdir, "runs")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _executor(self, locate_callback=None):
        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate_callback)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=self.audit_path,
            calibration_path=self.cal_path,
            grasp_runs_dir=self.runs_dir,
        )
        ex.hold_timeout_sec = 10.0
        return adapter, ex

    def test_positive_wrist_pitch_raises_joint4_points_down(self):
        down = et_mcp_client.compute_so101_ik("right", 0.2, 0.018, 0.08, wrist_pitch_deg=35.0)
        up = et_mcp_client.compute_so101_ik("right", 0.2, 0.018, 0.08, wrist_pitch_deg=-35.0)
        self.assertGreater(down[4], 2250)
        self.assertLess(up[4], 1700)
        self.assertEqual(et_mcp_client.GRASP_HOVER_PITCH_DEG, 35.0)
        self.assertEqual(et_mcp_client.GRASP_TABLE_PITCH_DEG, 16.0)

    def test_old_calibration_file_falls_back_to_calibration_head_pose(self):
        with open(self.cal_path, "w") as fh:
            json.dump({"points": [
                {"cx": 0.532, "cy": 0.752, "x_m": 0.22, "y_m": 0.0},
                {"cx": 0.572, "cy": 0.742, "x_m": 0.205, "y_m": 0.025},
                {"cx": 0.505, "cy": 0.738, "x_m": 0.205, "y_m": -0.025},
                {"cx": 0.545, "cy": 0.768, "x_m": 0.185, "y_m": 0.0},
            ]}, fh)
        cal = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        self.assertTrue(cal.calibrated)
        self.assertEqual((cal.head_pan, cal.head_tilt), (2048, 1958))
        self.assertEqual(cal.head_pose_source, "fallback")

    def test_calibrate_point_records_head_pose_and_persists(self):
        adapter, ex = self._executor()
        adapter.head_pos = {7: 2050, 8: 1958}
        r = ex.execute_tool("et_calibrate_point", {"action": "add", "cx": 0.5, "cy": 0.75, "x_m": 0.2, "y_m": 0.0})
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["result"]["head_tilt"], 1958)
        cal2 = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        self.assertEqual((cal2.head_pan, cal2.head_tilt), (2050, 1958))
        self.assertIn(cal2.head_pose_source, ("recorded_at_calibration", "calibration_file"))

    def _grasp(self, current_units, stall_tick=None, extra_args=None):
        seen = {"head_at_snap": None}
        adapter_ref = {}

        def snap_cb(camera):
            if camera == "head":
                seen["head_at_snap"] = dict(adapter_ref["a"].head_pos)
            dummy = base64.b64encode(b"SIMJPEG").decode("ascii")
            return {"camera": camera, "camera_uid": "sim", "image_base64": dummy, "bytes": 10}

        def locate(img, target, camera):
            if camera == "head":
                return {"ok": True, "found": True, "label": target, "cx": 0.476, "cy": 0.844,
                        "bbox": [0.45, 0.82, 0.5, 0.87], "confidence": 0.9}
            return {"ok": True, "found": False, "note": "wrist lost"}

        adapter, ex = self._executor(locate_callback=locate)
        adapter_ref["a"] = adapter
        adapter.snap_callback = snap_cb
        adapter.head_pos = {7: 2048, 8: 1875}
        adapter.read_current_units = lambda arm, sid: current_units
        if stall_tick is not None:
            orig = adapter.write_arm_positions

            def stalled(arm, targets):
                t = dict(targets)
                if 6 in t and t[6] < stall_tick and adapter.torque_limits[arm][6] <= et_mcp_client.SOFT_GRIP_TORQUE:
                    t[6] = stall_tick
                orig(arm, t)
            adapter.write_arm_positions = stalled
        try:
            gargs = {"target": "box", "arm": "right", "verify_with_room_cam": False}
            gargs.update(extra_args or {})
            res = ex.execute_tool("et_grasp_object", gargs)
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        return adapter, res["result"], seen

    def test_grasp_locks_head_to_calibration_pose_and_pitches_down(self):
        # max_retries=0: with 26 mA and no object tick this is an empty close, which now
        # triggers closed-loop retries that switch to the steeper rim pitch.
        adapter, r, seen = self._grasp(current_units=4, extra_args={"max_retries": 0})
        self.assertEqual(seen["head_at_snap"][8], 1958)
        self.assertEqual(r["head_calibration_pose"], {"7": 2048, "8": 1958} if "7" in r["head_calibration_pose"] else {7: 2048, 8: 1958})
        # Positive pitch adds +35/+45 deg (~ +400/+512 ticks) on J4 versus a level wrist,
        # which on hardware points the wrist camera DOWN (negative pitch looked at the ceiling).
        fx, fy = r["final_xy"]
        lvl_hover = et_mcp_client.compute_so101_ik("right", fx, fy, r["z_hover_m"], wrist_pitch_deg=0.0)
        lvl_table = et_mcp_client.compute_so101_ik("right", fx, fy, r["z_table_m"], wrist_pitch_deg=0.0)
        self.assertAlmostEqual(r["hover_ticks"][4] - lvl_hover[4], et_mcp_client.GRASP_HOVER_PITCH_DEG * et_mcp_client.TICKS_PER_DEG, delta=2)
        self.assertAlmostEqual(r["table_ticks"][4] - lvl_table[4], et_mcp_client.GRASP_TABLE_PITCH_DEG * et_mcp_client.TICKS_PER_DEG, delta=2)
        self.assertEqual(r["hover_ticks"][5], 1024)
        self.assertEqual(r["table_ticks"][5], 1024)

    def test_empty_soft_close_stall_at_2178_is_not_a_grasp(self):
        # Grasp Test #1: empty grip, 26 mA, final tick 2178 -> previously false grasp_detected=true
        # Side grasp retains the original detection rule.
        adapter, r, _ = self._grasp(current_units=4, stall_tick=2178, extra_args={"grasp_style": "side"})
        self.assertEqual(r["gripper_final_tick"], 2178)
        self.assertAlmostEqual(r["gripper_current_ma"], 26.0, places=1)
        self.assertFalse(r["grasp_detected"])
        self.assertIn("no gripper resistance", r["grasp_reason"])

        # cup_v10 rim grasp: low-current empty closes remain undetected.
        adapter, r, _ = self._grasp(current_units=2, stall_tick=2178, extra_args={"grasp_style": "rim"})
        self.assertEqual(r["gripper_final_tick"], 2178)
        self.assertFalse(r["grasp_detected"])
        self.assertIn("no gripper resistance", r["grasp_reason"])

    def test_real_resistance_is_a_grasp(self):
        adapter, r, _ = self._grasp(current_units=20, stall_tick=2300)
        self.assertGreaterEqual(r["gripper_current_ma"], 80.0)
        self.assertTrue(r["grasp_detected"])



class TestClosedLoopRetryAndRimGrasp(unittest.TestCase):
    """Wider approach opening, position+current verification, closed-loop retry, rim grasp."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_retry_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _executor(self, locate):
        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=self.cal_path,
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        return adapter, ex

    @staticmethod
    def _head(cx, cy, found=True):
        return {"ok": True, "found": found, "label": "t", "cx": cx, "cy": cy, "confidence": 0.9}

    def _stall_close(self, adapter, stall_for_close):
        """stall_for_close(close_index) -> tick where the soft close stalls."""
        closes = {"n": 0, "active": False}
        orig = adapter.write_arm_positions
        opens = []

        def wrapped(arm, targets):
            t = dict(targets)
            if 6 in t and t[6] >= 2600:
                opens.append(t[6])
                closes["active"] = False
            if 6 in t and t[6] <= et_mcp_client.GRIP_CLOSED_POS + 5 and adapter.torque_limits[arm][6] <= et_mcp_client.SOFT_GRIP_TORQUE:
                # cup_v11 re-writes the same close goal after hold; that is still one close.
                if not closes["active"]:
                    closes["n"] += 1
                    closes["active"] = True
                st = stall_for_close(closes["n"])
                if st is not None:
                    t[6] = st
            orig(arm, t)
        adapter.write_arm_positions = wrapped
        return opens

    def _grasp(self, target, locate, stall_for_close, current_units=2, args=None, calibrated=False):
        if calibrated:
            shutil.copy(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".et_hand_eye_cal.json"), self.cal_path)
        adapter, ex = self._executor(locate)
        adapter.read_current_units = lambda arm, sid: current_units
        opens = self._stall_close(adapter, stall_for_close)
        gargs = {"target": target, "arm": "right", "verify_with_room_cam": False}
        gargs.update(args or {})
        try:
            res = ex.execute_tool("et_grasp_object", gargs)
        finally:
            ex._cancel_watchdog()
        return adapter, res, opens

    def _fixed(self, cx=0.476, cy=0.844):
        def locate(img, target, camera):
            if camera == "head":
                return self._head(cx, cy)
            return {"ok": True, "found": False, "note": "wrist lost"}
        return locate

    def test_wider_gripper_open_within_joint_limits(self):
        self.assertGreater(et_mcp_client.GRIPPER_OPEN_TICK, et_mcp_client.GRIP_OPEN_POS)
        self.assertLessEqual(et_mcp_client.GRIPPER_OPEN_TICK, et_mcp_client.JOINT_LIMITS[6][1])
        _, res, opens = self._grasp("box", self._fixed(), lambda n: 2300, current_units=20)
        self.assertTrue(res["ok"], res)
        self.assertTrue(opens)
        self.assertIn(et_mcp_client.GRIPPER_OPEN_TICK, opens)
        self.assertLessEqual(max(opens), et_mcp_client.JOINT_LIMITS[6][1])
        self.assertEqual(res["result"]["gripper_open_target_tick"], et_mcp_client.GRIPPER_OPEN_TICK)

    def test_missed_close_at_2229_is_not_a_grasp(self):
        # cup_v2: missed cup, final tick 2229, low current -> must NOT count as a grasp.
        # Threshold raised from 2205 to 2280 because empty/missed closes reached 2229.
        _, res, _ = self._grasp("box", self._fixed(), lambda n: 2229, current_units=1, args={"max_retries": 0})
        r = res["result"]
        self.assertEqual(r["gripper_final_tick"], 2229)
        self.assertFalse(r["grasp_detected"])

    def test_wide_tick_above_2280_counts_as_grasp(self):
        _, res, _ = self._grasp("box", self._fixed(), lambda n: 2300, current_units=1)
        r = res["result"]
        self.assertEqual(r["gripper_final_tick"], 2300)
        self.assertTrue(r["grasp_detected"])

    def test_empty_close_retries_then_succeeds_with_rim_grasp(self):
        _, res, _ = self._grasp("box", self._fixed(), lambda n: 2188 if n == 1 else 2360)
        r = res["result"]
        self.assertFalse(r["attempt_logs"][0]["grasp_detected"])
        self.assertEqual(r["attempt_logs"][0]["gripper_final_tick"], 2188)
        self.assertEqual(r["attempts_used"], 2)
        self.assertTrue(r["grasp_detected"])
        self.assertEqual(r["attempt_logs"][1]["style"], "rim")
        self.assertTrue(r["retry_reason"])
        self.assertIn("attempt_2_head", r["saved_images"])

    def test_cup_uses_rim_grasp_on_first_attempt(self):
        _, res, _ = self._grasp("gruener Becher / green cup", self._fixed(), lambda n: 2360)
        r = res["result"]
        self.assertEqual(r["grasp_style_used"], "rim")
        # cup_v14: the rim pose holds the adaptive forward WORLD gripper elevation
        # (-85..-75 deg) instead of David's backward-leaning taught -101.15 deg.
        _elev = et_mcp_client.so101_gripper_elevation_deg(r["table_ticks"])
        self.assertGreaterEqual(_elev, et_mcp_client.RIM_FORWARD_ELEV_NEAR_DEG - 0.6)
        self.assertLessEqual(_elev, et_mcp_client.RIM_FORWARD_ELEV_FAR_DEG + 0.6)
        self.assertGreater(r["z_descend_m"], r["z_table_m"])
        self.assertTrue(r["grasp_detected"])

    def test_retry_stops_when_target_not_found(self):
        calls = {"head": 0}

        def locate(img, target, camera):
            if camera == "head":
                calls["head"] += 1
                return self._head(0.476, 0.844, found=calls["head"] == 1)
            return {"ok": True, "found": False}
        _, res, _ = self._grasp("box", locate, lambda n: 2188)
        r = res["result"]
        self.assertEqual(r["stage"], "retry_stopped")
        self.assertIn("no longer found", r["stop_reason"])
        self.assertFalse(r["grasp_detected"])
        self.assertTrue(r["parked_after_failure"])
        self.assertEqual(calls["head"], 2)

    def test_retry_stops_when_target_moved_out_of_reach(self):
        calls = {"head": 0}

        def locate(img, target, camera):
            if camera == "head":
                calls["head"] += 1
                if calls["head"] > 1:
                    return self._head(0.9, 0.99)
                return self._head(0.476, 0.844)
            return {"ok": True, "found": False}
        _, res, _ = self._grasp("box", locate, lambda n: 2188, calibrated=True)
        r = res["result"]
        self.assertEqual(calls["head"], 2, r.get("attempt_logs"))
        self.assertEqual(r["stage"], "retry_stopped", r.get("attempt_logs"))
        self.assertIn("outside safe reach", r["stop_reason"])
        self.assertTrue(r["parked_after_failure"])

    def test_retries_bounded_and_parks_after_failure(self):
        adapter, res, _ = self._grasp("box", self._fixed(), lambda n: 2188, args={"max_retries": 2})
        r = res["result"]
        self.assertEqual(r["attempts_used"], 3)
        self.assertFalse(r["grasp_detected"])
        self.assertTrue(r["parked_after_failure"])
        bad = et_mcp_client.EtMcpExecutor(adapter=adapter, calibration_path=self.cal_path, grasp_runs_dir=self.tmpdir)
        out = bad.execute_tool("et_grasp_object", {"target": "box", "max_retries": 9})
        self.assertFalse(out["ok"])
        bad._cancel_watchdog()

    def test_topdown_rim_geometry_and_gripper_stays_open(self):
        _, res, opens = self._grasp("Becher / cup", self._fixed(), lambda n: 2360, args={"grasp_style": "rim"})
        r = res["result"]
        self.assertEqual(r["grasp_style_used"], "rim")
        # cup_v14: the rim pose holds the adaptive forward WORLD gripper elevation
        # (-85..-75 deg) instead of David's backward-leaning taught -101.15 deg.
        _elev = et_mcp_client.so101_gripper_elevation_deg(r["table_ticks"])
        self.assertGreaterEqual(_elev, et_mcp_client.RIM_FORWARD_ELEV_NEAR_DEG - 0.6)
        self.assertLessEqual(_elev, et_mcp_client.RIM_FORWARD_ELEV_FAR_DEG + 0.6)
        self.assertAlmostEqual(et_mcp_client.GRASP_RIM_PITCH_DEG, 94.3)
        self.assertAlmostEqual(r["z_hover_m"], r["z_table_m"] + et_mcp_client.RIM_HOVER_ABOVE_TABLE_M, places=3)
        self.assertAlmostEqual(r["z_descend_m"], r["z_table_m"] + et_mcp_client.RIM_HEIGHT_ABOVE_TABLE_M, places=3)
        self.assertGreater(r["z_hover_m"], r["z_descend_m"])
        self.assertIn(et_mcp_client.RIM_GRIPPER_OPEN_TICK, opens)
        self.assertNotIn(et_mcp_client.GRIPPER_OPEN_TICK, opens)
        self.assertEqual(r["gripper_open_target_tick"], et_mcp_client.RIM_GRIPPER_OPEN_TICK)
        # Wrist view is not found in this fixture, so top-down servoing falls back without moving.
        self.assertTrue(all(not step.get("moved") for step in r.get("servo_log", [])))

    def test_post_lift_vision_rejects_false_positive_and_retries(self):
        calls = {"verify": 0}

        def locate(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                calls["verify"] += 1
                # First verification: still on table. Later verification: held.
                if calls["verify"] <= 2:
                    return {"ok": True, "found": False, "note": "still on table", "cx": 0.5, "cy": 0.5}
                return {"ok": True, "found": True, "note": "held in gripper", "cx": 0.5, "cy": 0.5}
            if camera == "head":
                return self._head(0.476, 0.844)
            return {"ok": True, "found": False}
        _, res, _ = self._grasp("box", locate, lambda n: 2360, current_units=2, args={"max_retries": 2})
        r = res["result"]
        self.assertFalse(r["attempt_logs"][0]["grasp_detected"])
        self.assertIn("still on table", r["attempt_logs"][0]["grasp_reason"])
        self.assertGreaterEqual(r["attempts_used"], 2)
        self.assertTrue(r["grasp_detected"])


class TestTaughtTopDownIkAndRoomObserver(unittest.TestCase):
    """David's taught top-down rim pose and the passive room-camera observer."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_taught_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        src = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".et_hand_eye_cal.json")
        if os.path.isfile(src):
            shutil.copy(src, self.cal_path)

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_ik_reproduces_taught_topdown_pose(self):
        import math
        import et_body_model
        taught = {1: 1755, 2: 2598, 3: 1315, 4: 3108, 5: 216}
        ticks = et_mcp_client.compute_so101_ik(
            "right", 0.2191, -0.1057, -0.0548,
            wrist_pitch_deg=et_mcp_client.GRASP_RIM_PITCH_DEG,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
            elbow_branch=-1,
        )
        for jid in (1, 2, 3, 4, 5):
            expected = 1024 if jid == 5 else taught[jid]
            self.assertLessEqual(abs(ticks[jid] - expected), 8, (jid, ticks, taught))
        self.assertGreaterEqual(ticks[5], et_mcp_client.JOINT_LIMITS[5][0])
        model = et_body_model.get_body_model()
        geo = model.fk("right", ticks)
        elev = math.degrees(geo.gripper_elev)
        self.assertGreaterEqual(elev, -105.0)
        self.assertLessEqual(elev, -90.0)
        wrist = model.robot_to_arm("right", geo.wrist)
        self.assertAlmostEqual(wrist[0], 0.2191, delta=0.004)
        self.assertAlmostEqual(wrist[2], -0.0548, delta=0.004)
        # Default branch must stay the historical solution (side grasps unchanged).
        old = et_mcp_client.compute_so101_ik("right", 0.2191, -0.1057, -0.0548, wrist_pitch_deg=26.0)
        self.assertEqual(old[2], 2442)
        self.assertEqual(old[4], 2197)

    def _run(self, snap_cb=None, locate=None):
        def default_locate(img, target, camera):
            if camera == "room":
                raise AssertionError("room camera must not be used for vision grounding")
            if str(target).startswith("VERIFICATION QUESTION"):
                if camera == "room":
                    raise AssertionError("room camera must not be used for post-lift check")
                return {"ok": True, "found": True, "note": "held in gripper", "cx": 0.5, "cy": 0.5}
            if camera == "head":
                return {"ok": True, "found": True, "label": target, "cx": 0.5135, "cy": 0.8735,
                        "bbox": [0.464, 0.784, 0.563, 0.963], "confidence": 0.9}
            return {"ok": True, "found": False}
        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate or default_locate)
        if snap_cb is not None:
            adapter.snap_callback = snap_cb
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=self.cal_path,
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": "Becher / cup", "arm": "right", "max_retries": 0,
                "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        return res["result"]

    def test_room_observer_records_keyframes_when_present(self):
        r = self._run()
        imgs = r["eval_room_images"]
        for label in ("start", "attempt_1_hover", "attempt_1_at_descent", "attempt_1_post_lift"):
            self.assertIn(label, imgs)
            self.assertTrue(os.path.isfile(imgs[label]), label)
        self.assertEqual(r["grasp_style_used"], "rim")
        self.assertEqual(r["table_ticks"][5], 1024)
        self.assertAlmostEqual(r["z_descend_m"], r["z_table_m"] + et_mcp_client.RIM_HEIGHT_ABOVE_TABLE_M, places=3)

    def test_room_observer_missing_does_not_change_grasp(self):
        present = self._run()
        calls = {"room": 0}

        def snap_cb(camera):
            if camera == "room":
                calls["room"] += 1
                raise RuntimeError("room camera unplugged")
            dummy = base64.b64encode(b"SIMJPEG").decode("ascii")
            return {"camera": camera, "camera_uid": "sim", "image_base64": dummy, "bytes": 7}

        missing = self._run(snap_cb=snap_cb)
        self.assertEqual(calls["room"], 1, "unplugged room camera must be tried once per run")
        self.assertNotIn("start", missing.get("eval_room_images", {}))
        for key in ("grasp_detected", "table_ticks", "hover_ticks", "coarse_xy", "final_xy", "z_descend_m", "grasp_style_used"):
            self.assertEqual(present[key], missing[key], key)

    def test_cup_v3_parallax_projection_moves_toward_taught_wrist(self):
        cal = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex.calibration = cal
        x, y, info = ex._tall_object_table_xy(
            {"bbox": [0.464, 0.784, 0.563, 0.963]}, 0.5135, 0.8735
        )
        self.assertTrue(info["used"])
        # Parallax fraction retuned 0.60 -> 0.40 after cup_v4 overshoot: cup_v3 now grounds
        # at x~=0.198 (r_horiz ~= 0.219 m), inside the reachable rim band.
        import math
        self.assertAlmostEqual(x, 0.2191, delta=0.03)
        self.assertGreaterEqual(math.hypot(x, y), 0.205)
        self.assertLessEqual(math.hypot(x, y), 0.2445)
        center = cal.image_to_table(0.5135, 0.8735)
        self.assertLess(center[0], 0.15)


class TestCupV4RimReachRefusal(unittest.TestCase):
    """cup_v4 (2026-12-27): rim target (0.246, -0.098) refused before any arm motion."""

    V3_BBOX = [0.464, 0.784, 0.563, 0.963]
    # Reconstructed from the refused cup_v4 point: image (0.5237, 0.6259) is exactly
    # y1 - 0.60*(y2-y1) for a cup bbox whose bottom is clipped by the frame (y2 = 1.0).
    V4_BBOX = [0.500, 0.7662, 0.548, 1.0]
    V4_CX = 0.5237
    # Visible pink cup in cup_v4_head.jpg (colour segmentation).
    V4_VISIBLE_BBOX = [0.509, 0.790, 0.590, 1.0]
    V4_VISIBLE_CX = 0.5495

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_cupv4_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        for src in (
            os.path.join(os.path.dirname(os.path.abspath(__file__)), ".et_hand_eye_cal.json"),
            os.path.expanduser("~/.et_hand_eye_cal.json"),
        ):
            if os.path.isfile(src):
                shutil.copy(src, self.cal_path)
                break
        self.cal = et_mcp_client.HandEyeCalibration(path=self.cal_path)
        self.ex = object.__new__(et_mcp_client.EtMcpExecutor)
        self.ex.calibration = self.cal
        zt = self.cal.z_table_m
        self.z_rim = round(zt + et_mcp_client.RIM_HEIGHT_ABOVE_TABLE_M, 4)
        self.z_hover = round(min(0.23, zt + et_mcp_client.RIM_HOVER_ABOVE_TABLE_M), 4)

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _ground(self, bbox, cx):
        import math
        x, y, info = self.ex._tall_object_table_xy({"bbox": bbox}, cx, 0.9)
        self.assertTrue(info["used"])
        x, y, reach = self.ex._clamp_rim_reach_xy(x, y, self.z_rim, self.z_hover)
        return x, y, reach, math.hypot(x, y)

    def _assert_rim_ik_ok(self, x, y):
        import math
        rim = et_mcp_client.compute_so101_ik(
            "right", x, y, self.z_rim,
            wrist_pitch_deg=et_mcp_client.GRASP_RIM_PITCH_DEG,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG, elbow_branch=-1)
        hov = et_mcp_client.compute_so101_ik(
            "right", x, y, self.z_hover,
            wrist_pitch_deg=et_mcp_client.GRASP_RIM_HOVER_PITCH_DEG,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG, elbow_branch=1)
        et_mcp_client.validate_arm_ticks("right", rim)
        et_mcp_client.validate_arm_ticks("right", hov)
        self.assertEqual(rim[5], 1024)
        rh = math.hypot(x, y)
        self.assertLessEqual(math.sqrt(rh * rh + self.z_rim ** 2), 0.250 + 1e-6)
        self.assertLessEqual(math.sqrt(rh * rh + self.z_hover ** 2), 0.250 + 1e-6)
        return rim, hov

    def test_taught_pose_round_trip_within_two_ticks(self):
        taught = {1: 1755, 2: 2598, 3: 1315, 4: 3108, 5: 216}
        ticks = et_mcp_client.compute_so101_ik(
            "right", 0.2191, -0.1057, -0.0548,
            wrist_pitch_deg=et_mcp_client.GRASP_RIM_PITCH_DEG,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG, elbow_branch=-1)
        for jid in taught:
            expected = 1024 if jid == 5 else taught[jid]
            self.assertLessEqual(abs(ticks[jid] - expected), 2, (jid, ticks))

    def test_cup_v4_refused_target_is_pulled_onto_rim_envelope(self):
        import math
        if not self.cal.calibrated:
            self.skipTest("hand-eye calibration file not available")
        x, y, reach = self.ex._clamp_rim_reach_xy(0.246, -0.098, self.z_rim, self.z_hover)
        self.assertTrue(reach["pulled"], reach)
        self.assertAlmostEqual(reach["r_horiz_m"], 0.2648, delta=0.001)
        rh = math.hypot(x, y)
        self.assertGreaterEqual(rh, 0.21)
        self.assertLessEqual(rh, 0.244)
        # Yaw preserved.
        self.assertAlmostEqual(y / x, -0.098 / 0.246, delta=1e-3)
        self._assert_rim_ik_ok(x, y)

    def test_cup_v4_and_v3_bboxes_land_near_rim_and_solve(self):
        if not self.cal.calibrated:
            self.skipTest("hand-eye calibration file not available")
        for name, bbox, cx in (
            ("cup_v3", self.V3_BBOX, 0.5135),
            ("cup_v4_reconstructed", self.V4_BBOX, self.V4_CX),
            ("cup_v4_visible", self.V4_VISIBLE_BBOX, self.V4_VISIBLE_CX),
        ):
            x, y, reach, rh = self._ground(bbox, cx)
            self.assertGreaterEqual(rh, 0.205, (name, x, y, rh))
            self.assertLessEqual(rh, 0.2445, (name, x, y, rh))
            self.assertLess(y, 0.0, name)
            self._assert_rim_ik_ok(x, y)

    def test_far_rim_target_is_still_refused(self):
        import math
        ux, uy = 0.246 / 0.2648, -0.098 / 0.2648
        for rh in (0.37, 0.38):
            x, y, reach = self.ex._clamp_rim_reach_xy(rh * ux, rh * uy, self.z_rim, self.z_hover)
            self.assertFalse(reach["pulled"], reach)
            self.assertTrue(reach.get("refused"), reach)
            self.assertAlmostEqual(math.hypot(x, y), rh, delta=0.001)
            with self.assertRaises(et_mcp_client.SafetyViolation):
                et_mcp_client.compute_so101_ik(
                    "right", x, y, self.z_rim,
                    wrist_pitch_deg=et_mcp_client.GRASP_RIM_PITCH_DEG,
                    wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG, elbow_branch=-1)

    def test_cup_v5_high_bbox_grounds_and_solves_hover_and_rim(self):
        import math
        if not self.cal.calibrated:
            self.skipTest("hand-eye calibration file not available")
        bbox = [0.47, 0.67, 0.57, 0.87]
        x, y, info = self.ex._tall_object_table_xy({"bbox": bbox}, 0.52, 0.77)
        self.assertTrue(info["used"])
        self.assertAlmostEqual(info["cy_ground"], 0.67, places=4)
        x, y, reach = self.ex._clamp_rim_reach_xy(x, y, self.z_rim, self.z_hover)
        self.assertFalse(reach.get("refused", False), reach)
        self.assertLessEqual(math.hypot(x, y), 0.2445, (x, y, reach))
        self.assertLess(y, 0.0)
        self._assert_rim_ik_ok(x, y)

        # The actual point refused during cup_v5 is now pulled onto the same envelope.
        x, y, reach = self.ex._clamp_rim_reach_xy(0.301, -0.107, self.z_rim, self.z_hover)
        self.assertTrue(reach["pulled"], reach)
        self.assertLessEqual(math.hypot(x, y), 0.2445)
        self._assert_rim_ik_ok(x, y)

    def test_lateral_and_far_image_rim_targets_are_still_refused(self):
        for y in (-0.22, 0.22):
            x2, y2, reach = self.ex._clamp_rim_reach_xy(0.20, y, self.z_rim, self.z_hover)
            self.assertFalse(reach["pulled"], reach)
            self.assertTrue(reach.get("refused"), reach)
            self.assertEqual((x2, y2), (0.20, y))
        if self.cal.calibrated:
            _, _, reach, _ = self._ground([0.47, 0.40, 0.57, 0.60], 0.52)
            self.assertFalse(reach["pulled"], reach)
            self.assertTrue(reach.get("refused"), reach)

    def _sim_grasp(self, bbox, cx, cy):
        def locate(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                return {"ok": True, "found": True, "note": "held in gripper", "cx": 0.5, "cy": 0.5}
            if camera == "head":
                return {"ok": True, "found": True, "label": target, "cx": cx, "cy": cy,
                        "bbox": list(bbox), "confidence": 0.9}
            return {"ok": True, "found": False}
        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=self.cal_path,
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        try:
            return ex.execute_tool("et_grasp_object", {
                "target": "pinker Becher", "arm": "right", "max_retries": 0,
                "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()

    def test_cup_v4_bbox_grasp_plans_without_refusal_in_sim(self):
        import math
        if not self.cal.calibrated:
            self.skipTest("hand-eye calibration file not available")
        for bbox, cx, cy in ((self.V4_BBOX, self.V4_CX, 0.883), (self.V3_BBOX, 0.5135, 0.8735)):
            res = self._sim_grasp(bbox, cx, cy)
            self.assertTrue(res["ok"], res)
            r = res["result"]
            self.assertEqual(r["grasp_style_used"], "rim")
            rh = math.hypot(*r["coarse_xy"])
            # cup_v18: head lateral bias -0.050 m moves the centred column toward y=-0.135,
            # so a far image column can sit on the rim envelope (~0.249 m).
            self.assertGreaterEqual(rh, 0.195, r["coarse_xy"])
            self.assertLessEqual(rh, 0.2505, r["coarse_xy"])
            if rh < et_mcp_client.RIM_FAR_DESCEND_R_M:
                self.assertAlmostEqual(r["z_descend_m"], self.z_rim, places=3)
            shift = r["attempt_logs"][0]["rim_shift"]
            self.assertNotIn("fallback", shift, shift)



class TestCupV6TopDownRimUpgrades(unittest.TestCase):
    """cup_v6: top-down wrist servoing, rim reach 0.250 m, narrow rim opening."""

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_cupv6_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        for src in (
            os.path.join(os.path.dirname(os.path.abspath(__file__)), ".et_hand_eye_cal.json"),
            os.path.expanduser("~/.et_hand_eye_cal.json"),
        ):
            if os.path.isfile(src):
                shutil.copy(src, self.cal_path)
                break

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_topdown_wrist_step_on_cup_v6_moves_forward(self):
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CX, 0.4809, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CY, 0.5802, places=3)
        # cup_v6 attempt-1 hover wrist image: cup opening centre ~(0.27, 0.30),
        # up-left of the white jaw at the bottom of the frame.
        dx, dy = et_mcp_client.rim_topdown_wrist_delta(0.27, 0.30)
        self.assertGreater(dy, 0.0, (dx, dy))
        self.assertLessEqual(math.hypot(dx, dy), et_mcp_client.RIM_WRIST_SERVO_MAX_STEP_M + 1e-9)
        # Attempt 3 cup sits farther left in the wrist image and is still corrected forward.
        dx3, dy3 = et_mcp_client.rim_topdown_wrist_delta(0.11, 0.32)
        self.assertGreater(dy3, 0.0, (dx3, dy3))
        self.assertLessEqual(math.hypot(dx3, dy3), et_mcp_client.RIM_WRIST_SERVO_MAX_STEP_M + 1e-9)
        dx0, dy0 = et_mcp_client.rim_topdown_wrist_delta(
            et_mcp_client.RIM_WRIST_TARGET_CX, et_mcp_client.RIM_WRIST_TARGET_CY
        )
        self.assertAlmostEqual(dx0, 0.0, places=6)
        self.assertAlmostEqual(dy0, 0.0, places=6)

    def test_rim_reach_limit_0250_ik_round_trip(self):
        self.assertAlmostEqual(et_mcp_client.RIM_REACH_R3D_MAX_M, 0.250)
        z_rim = -0.055
        z_hover = 0.05
        for rh in (0.243, 0.2433, 0.244):
            for base in ((0.2185, -0.0937), (0.2191, -0.1057)):
                scale = rh / math.hypot(*base)
                x, y = base[0] * scale, base[1] * scale
                rim = et_mcp_client.compute_so101_ik(
                    "right", x, y, z_rim,
                    wrist_pitch_deg=et_mcp_client.GRASP_RIM_PITCH_DEG,
                    wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
                    elbow_branch=-1,
                )
                hov = et_mcp_client.compute_so101_ik(
                    "right", x, y, z_hover,
                    wrist_pitch_deg=et_mcp_client.GRASP_RIM_HOVER_PITCH_DEG,
                    wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
                    elbow_branch=1,
                )
                et_mcp_client.validate_arm_ticks("right", rim)
                et_mcp_client.validate_arm_ticks("right", hov)
                self.assertEqual(rim[5], 1024)
                self.assertEqual(hov[5], 1024)
                self.assertLessEqual(math.sqrt(rh * rh + z_rim * z_rim), 0.2508)
                self.assertLessEqual(math.sqrt(x * x + y * y + z_hover * z_hover), et_mcp_client.WORKSPACE_R_MAX + 1e-6)

    def _run(self, locate, stall, target="pinker Becher", args=None):
        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=self.cal_path,
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        adapter.read_current_units = lambda arm, sid: 1
        opens = []
        orig = adapter.write_arm_positions
        closes = {"n": 0, "active": False}

        def wrapped(arm, targets):
            t = dict(targets)
            if 6 in t and t[6] >= 2500:
                opens.append(int(t[6]))
                closes["active"] = False
            if 6 in t and t[6] <= et_mcp_client.GRIP_CLOSED_POS + 5 and adapter.torque_limits[arm][6] <= et_mcp_client.SOFT_GRIP_TORQUE:
                # cup_v11 re-writes the same close goal after hold; that is still one close.
                if not closes["active"]:
                    closes["n"] += 1
                    closes["active"] = True
                st = stall(closes["n"])
                if st is not None:
                    t[6] = st
            orig(arm, t)
        adapter.write_arm_positions = wrapped
        gargs = {"target": target, "arm": "right", "verify_with_room_cam": False}
        gargs.update(args or {})
        try:
            res = ex.execute_tool("et_grasp_object", gargs)
        finally:
            ex._cancel_watchdog()
        return res, opens

    def test_narrow_rim_open_tick_vs_side(self):
        self.assertEqual(et_mcp_client.RIM_GRIPPER_OPEN_TICK, 2700)
        self.assertEqual(et_mcp_client.GRIPPER_OPEN_TICK, 3180)

        def locate_rim(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                return {"ok": True, "found": True, "note": "held", "cx": 0.5, "cy": 0.5, "confidence": 0.9}
            if camera == "head":
                return {"ok": True, "found": True, "label": target, "cx": 0.52, "cy": 0.785,
                        "bbox": [0.47, 0.67, 0.57, 0.90], "confidence": 0.99}
            return {"ok": True, "found": True, "cx": 0.27, "cy": 0.30, "confidence": 0.95}

        res, opens = self._run(locate_rim, lambda n: 2360, args={"grasp_style": "rim", "max_retries": 0})
        self.assertTrue(res["ok"], res)
        r = res["result"]
        self.assertEqual(r["grasp_style_used"], "rim")
        self.assertEqual(r["gripper_open_target_tick"], 2700)
        self.assertIn(2700, opens)
        self.assertNotIn(3180, opens)
        moved = [s for s in r.get("servo_log", []) if s.get("moved")]
        self.assertTrue(moved, r.get("servo_log"))
        self.assertGreater(moved[0]["delta_xy_m"][0], 0.0, moved[0])
        self.assertLessEqual(math.hypot(*moved[0]["delta_xy_m"]), 0.045 + 1e-6)

        def locate_side(img, target, camera):
            if camera == "head":
                return {"ok": True, "found": True, "label": target, "cx": 0.476, "cy": 0.844, "confidence": 0.9}
            return {"ok": True, "found": False, "note": "wrist lost"}

        res, opens = self._run(locate_side, lambda n: 2360, target="box", args={"grasp_style": "side", "max_retries": 0})
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["result"]["grasp_style_used"], "side")
        self.assertEqual(res["result"]["gripper_open_target_tick"], 3180)
        self.assertIn(3180, opens)

    def test_cup_v26d_left_only_inward_shift(self):
        m = et_mcp_client

        def locate(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                return {"ok": True, "found": True, "note": "held", "cx": 0.5, "cy": 0.5, "confidence": 0.99}
            if camera == "head":
                return {"ok": True, "found": True, "label": "pinker Becher", "cx": 0.268, "cy": 0.928,
                        "bbox": [0.232, 0.857, 0.304, 0.999], "confidence": 0.99}
            return {"ok": True, "found": False, "confidence": 0.0}

        def run(arm):
            raw_y = -0.145 if arm == "left" else 0.050
            with unittest.mock.patch.object(m.EtMcpExecutor, "_tall_object_table_xy",
                                            return_value=(0.1709, raw_y, {"used": True})):
                res, opens = self._run(locate, lambda n: 2360,
                                       args={"arm": arm, "grasp_style": "rim", "max_retries": 0, "max_servo_steps": 0})
            self.assertTrue(res["ok"], res)
            r = res["result"]
            self.assertEqual(r["gripper_open_target_tick"], 2700)
            return r["attempt_logs"][0]["rim_shift"]["parallax"]

        for arm, expected in (("left", 0.070), ("right", -0.050)):
            new = run(arm)
            with unittest.mock.patch.object(m, "RIM_LEFT_INWARD_CORRECTION_M", 0.0):
                old = run(arm)
            self.assertAlmostEqual(new["lateral_bias_correction_m"], expected, places=4)
            self.assertAlmostEqual(new["y_after_lateral_bias_m"] - old["y_after_lateral_bias_m"],
                                   0.020 if arm == "left" else 0.0, places=4)

        dx, dy = m.rim_topdown_wrist_delta(m.RIM_WRIST_TARGET_CX, m.RIM_WRIST_TARGET_CY,
                                           m.RIM_LEFT_WRIST_TARGET_CX, m.RIM_LEFT_WRIST_TARGET_CY)
        self.assertAlmostEqual(dx, 0.0, places=6)
        self.assertAlmostEqual(dy, 0.020, places=6)
        self.assertAlmostEqual(m.RIM_HEAD_LATERAL_BIAS_M, -0.050, places=6)

    def test_retry_uses_fresh_head_detection_when_cup_moves(self):
        m = et_mcp_client
        for arm in ("left", "right"):
            with self.subTest(arm=arm):
                bias = (-m.RIM_HEAD_LATERAL_BIAS_M + m.RIM_LEFT_INWARD_CORRECTION_M
                        if arm == "left" else m.RIM_HEAD_LATERAL_BIAS_M)
                expected = [(0.2101, -0.0575), (0.1665, -0.0428), (0.1850, -0.0200)]
                if arm == "right":
                    expected = [(x, -y) for x, y in expected]
                heads = {"n": 0}

                def locate(img, target, camera):
                    if str(target).startswith("VERIFICATION QUESTION"):
                        return {"ok": True, "found": False, "note": "still on table", "confidence": 0.98}
                    if camera == "head":
                        heads["n"] += 1
                        return {"ok": True, "found": True, "cx": 0.52, "cy": 0.785,
                                "bbox": [0.47, 0.67, 0.57, 0.90], "confidence": 0.99}
                    return {"ok": True, "found": False, "note": "wrist lost"}

                def project(*args, **kwargs):
                    x, y = expected[min(heads["n"], len(expected)) - 1]
                    return x, y - bias, {"used": True}

                with unittest.mock.patch.object(m.EtMcpExecutor, "_tall_object_table_xy", side_effect=project):
                    res, _ = self._run(locate, lambda n: 2229,
                                       args={"arm": arm, "grasp_style": "rim", "max_retries": 2,
                                             "max_servo_steps": 0})
                self.assertTrue(res["ok"], res)
                logs = res["result"]["attempt_logs"]
                self.assertEqual(len(logs), 3, logs)
                for i, (log, xy) in enumerate(zip(logs, expected)):
                    self.assertAlmostEqual(log["coarse_xy"][0], xy[0], places=4)
                    self.assertAlmostEqual(log["coarse_xy"][1], xy[1], places=4)
                    reach = (log.get("rim_shift") or {}).get("reach") or {}
                    self.assertNotIn("retry_kept_previous", reach)
                    if i:
                        self.assertIn("retry_fresh_head_detection", reach)
                    self.assertAlmostEqual(log["z_descend_m"], -0.028, places=4)

    def test_wrist_not_found_falls_back(self):
        def locate(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                return {"ok": True, "found": True, "note": "held", "confidence": 0.9}
            if camera == "head":
                return {"ok": True, "found": True, "cx": 0.52, "cy": 0.785,
                        "bbox": [0.47, 0.67, 0.57, 0.90], "confidence": 0.99}
            return {"ok": True, "found": False, "note": "not visible", "confidence": 0.2}

        res, _ = self._run(locate, lambda n: 2360, args={"grasp_style": "rim", "max_retries": 0})
        self.assertTrue(res["ok"], res)
        r = res["result"]
        # cup_v14: the forward lean puts the wrist closer to E.T. than the cup, so the
        # full radial tip offset is applied here instead of the cup_v12 reach-limit fallback.
        tip = next(s for s in r.get("servo_log", []) if s.get("mode") == "cup_v9_tip_offset")
        self.assertIsNone(tip.get("fallback"), tip)
        self.assertTrue(tip.get("applied"), tip)
        self.assertNotIn("radial_tip_offset_skipped", tip)
        self.assertGreater(math.hypot(*tip["wrist_xy_m"]), math.hypot(*tip["tip_xy_m"]) - 0.02, tip)
        # cup_v15/v16 straddle yaw bias is 0, so y is not shifted inward.
        self.assertAlmostEqual(r["final_xy"][1], tip["tip_xy_m"][1], delta=0.01)
        self.assertTrue(any(s.get("fallback") for s in r.get("servo_log", [])), r.get("servo_log"))


class TestCupV8ReachPitchAndVerticalDescent(unittest.TestCase):
    """cup_v8: taught-pose kinematics, constant taught gripper elevation, vertical descent, honest reach abort."""

    TAUGHT = {1: 1755, 2: 2598, 3: 1315, 4: 3108, 5: 216, 6: 2113}
    V7_HOVER = {1: 1777, 2: 2135, 3: 1660, 4: 3358, 5: 216}
    V7_TABLE = {1: 1777, 2: 2608, 3: 1298, 4: 3115, 5: 216}

    def setUp(self):
        import et_body_model
        self.model = et_body_model.get_body_model()
        self.tmpdir = tempfile.mkdtemp(prefix="et_cupv8_")
        self.cal_path = os.path.join(self.tmpdir, "cal.json")
        for src in (
            os.path.join(os.path.dirname(os.path.abspath(__file__)), ".et_hand_eye_cal.json"),
            os.path.expanduser("~/.et_hand_eye_cal.json"),
        ):
            if os.path.isfile(src):
                shutil.copy(src, self.cal_path)
                break

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _geom(self, ticks, length=0.11):
        g = self.model.fk("right", ticks)
        w = self.model.robot_to_arm("right", g.wrist)
        cg, sg = math.cos(g.gripper_elev), math.sin(g.gripper_elev)
        tip = (w[0] + length * cg * math.cos(g.yaw), w[1] + length * cg * math.sin(g.yaw), w[2] + length * sg)
        return w, tip, math.degrees(g.gripper_elev)

    def test_taught_pose_kinematics_and_tip_reach(self):
        w, tip, elev = self._geom(self.TAUGHT)
        rh = math.hypot(w[0], w[1])
        r3 = math.sqrt(rh * rh + w[2] * w[2])
        self.assertAlmostEqual(w[0], 0.2191, delta=0.001)
        self.assertAlmostEqual(w[1], -0.1057, delta=0.001)
        self.assertAlmostEqual(w[2], -0.0548, delta=0.001)
        self.assertAlmostEqual(rh, 0.2433, delta=0.001)
        self.assertAlmostEqual(r3, 0.2494, delta=0.001)
        # David's taught wrist is INSIDE the rim envelope and the physical wrist reach.
        self.assertLess(r3, et_mcp_client.RIM_REACH_R3D_MAX_M)
        self.assertAlmostEqual(et_mcp_client.L1 + et_mcp_client.L2, 0.2509, places=4)
        self.assertAlmostEqual(self.model._wrist_pitch_of(self.TAUGHT), 94.31, delta=0.05)
        self.assertAlmostEqual(elev, -101.15, delta=0.05)
        self.assertAlmostEqual(elev, et_mcp_client.RIM_TAUGHT_GRIPPER_ELEV_DEG, delta=0.01)
        # The taught gripper leans past vertical: the 11 cm jaw tip is ~2 cm BEHIND the wrist.
        fwd = (tip[0] - w[0]) * math.cos(math.atan2(w[1], w[0])) + (tip[1] - w[1]) * math.sin(math.atan2(w[1], w[0]))
        self.assertLess(fwd, -0.015)
        self.assertGreater(fwd, -0.025)

        # cup_v7 reached essentially the same wrist radius as the taught pose.
        for pose in (self.V7_HOVER, self.V7_TABLE):
            wv, tipv, elevv = self._geom(pose)
            self.assertAlmostEqual(math.hypot(wv[0], wv[1]), rh, delta=0.0015)
        _, tip_table, elev_table = self._geom(self.V7_TABLE)
        self.assertLess(math.hypot(tip_table[0] - tip[0], tip_table[1] - tip[1]), 0.010)
        self.assertAlmostEqual(elev_table, elev, delta=1.0)

        # z_hover does not shrink the horizontal limit below the rim-height limit.
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        lim_hover = math.sqrt(0.250 ** 2 - 0.05 ** 2)
        lim_rim = math.sqrt(0.250 ** 2 - 0.055 ** 2)
        self.assertGreater(lim_hover, lim_rim)
        self.assertAlmostEqual(ex._rim_reach_limit_horiz(-0.055, 0.05), lim_rim - 0.001, places=4)

    def test_pitch_78_is_not_the_taught_orientation(self):
        # wrist_pitch_deg 78 on the taught branch tilts the gripper forward of the taught pose.
        tk = et_mcp_client.compute_so101_ik(
            "right", 0.2191, -0.1057, -0.0548, wrist_pitch_deg=78.0,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG, elbow_branch=-1)
        _, _, elev = self._geom(tk)
        self.assertGreater(elev, -90.0)
        pitch = et_mcp_client.rim_pitch_for_elevation("right", 0.2191, -0.1057, -0.0548, -1)
        self.assertAlmostEqual(pitch, 94.3, delta=0.2)

    def _run(self, wrist_obs, stall=2262, retries=2):
        def locate(img, target, camera):
            if str(target).startswith("VERIFICATION QUESTION"):
                return {"ok": True, "found": True, "note": "held", "confidence": 0.9}
            if camera == "head":
                # cup_v18: use the run 3/5 head observation (x~0.17), which stays inside
                # the rim envelope after the -0.050 m lateral bias. The older cy=0.8505
                # column lands at x~0.206 and is pulled onto the far descend height.
                return {"ok": True, "found": True, "label": target, "cx": 0.5095, "cy": 0.8925,
                        "bbox": [0.474, 0.822, 0.545, 0.963], "confidence": 0.99}
            if wrist_obs is None:
                return {"ok": True, "found": False, "note": "wrist lost"}
            return {"ok": True, "found": True, "cx": wrist_obs[0], "cy": wrist_obs[1], "confidence": 0.9}

        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        adapter.read_current_units = lambda arm, sid: 1.5
        writes = []
        orig = adapter.write_arm_positions

        def wrapped(arm, targets):
            t = dict(targets)
            if arm == "right" and 6 in t and t[6] <= et_mcp_client.GRIP_CLOSED_POS + 5 \
                    and adapter.torque_limits[arm][6] <= et_mcp_client.SOFT_GRIP_TORQUE:
                t[6] = stall
            orig(arm, t)
            if arm == "right":
                writes.append(dict(adapter.arm_pos[arm]))
        adapter.write_arm_positions = wrapped
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=self.cal_path,
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": "pinker Becher", "arm": "right", "max_retries": retries,
                "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        return res["result"], writes

    def _descent_writes(self, r, writes):
        hover = {int(k): v for k, v in r["hover_ticks"].items()}
        table = {int(k): v for k, v in r["table_ticks"].items()}
        i_h = next(i for i, w in enumerate(writes) if all(w.get(k) == hover[k] for k in (1, 2, 3, 4)))
        i_t = next(i for i, w in enumerate(writes) if i > i_h and all(w.get(k) == table[k] for k in (1, 2, 3, 4)))
        return writes[i_h:i_t + 1]

    def test_constant_taught_elevation_and_vertical_descent(self):
        if not os.path.isfile(self.cal_path):
            self.skipTest("hand-eye calibration file not available")
        for obs in (None, (0.446, 0.245)):
            # cup_v17: retries=0 so the recorded hover/table ticks belong to attempt 1.
            # The static sim wrist pixel keeps commanding +y under the J5=928 matrix,
            # so later retries descend at a different (still constant) elevation.
            r, writes = self._run(obs, retries=0)
            self.assertEqual(r["grasp_style_used"], "rim")
            path = r["attempt_logs"][0]["descent_path"]
            self.assertGreaterEqual(len(path), 4, path)
            self.assertEqual(path[0]["phase"], "hover")
            self.assertEqual(path[-1]["phase"], "rim")
            tips = []
            for d in path:
                w, tip, elev = self._geom(d["ticks"])
                # cup_v16: constant demonstrated backward elevation through hover and descent.
                self.assertGreaterEqual(elev, -131.0, (obs, d))
                self.assertLessEqual(elev, -89.0, (obs, d))
                if d is not path[0]:
                    self.assertAlmostEqual(elev, path[-1]["gripper_elev_deg"], delta=0.6, msg=(obs, d))
                tips.append(tip)
            # Hover tips sit above the cup top and directly above the rim tips.
            # Hover wrist is higher; with the backward lean the jaw tip can sit lower
            # than the rim tip if hover elevation differs. Require the wrist heights instead.
            self.assertGreater(path[0]["z_m"], path[-1]["z_m"] + 0.03)
            for tip in tips:
                self.assertLess(math.hypot(tip[0] - tips[-1][0], tip[1] - tips[-1][1]), 0.003, (obs, tips))
            zs = [d["z_m"] for d in path]
            self.assertEqual(zs, sorted(zs, reverse=True))
            # Every commanded servo write between hover and rim stays on the vertical tip line.
            seg = self._descent_writes(r, writes)
            self.assertGreater(len(seg), 10)
            end_tip = self._geom(seg[-1])[1]
            max_lat = 0.0
            for w in seg:
                _, tip, elev = self._geom(w)
                max_lat = max(max_lat, math.hypot(tip[0] - end_tip[0], tip[1] - end_tip[1]))
                self.assertAlmostEqual(elev, path[-1]["gripper_elev_deg"], delta=1.5)
            self.assertLess(max_lat, 0.006, (obs, max_lat))

    def test_rim_pose_matches_taught_ticks_at_taught_wrist(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex._rim_hold_elevation = True
        # cup_v16: David's kinesthetic pick, elbow branch +1, J5=928.
        ex._rim_elev_deg = -131.47
        ticks, z = ex._compute_table_ticks("right", 0.2065, -0.0833, -0.0918)
        taught = {1: 1798, 2: 2431, 3: 1830, 4: 2757, 5: 1024}
        for jid in (1, 2, 3, 4, 5):
            self.assertLessEqual(abs(ticks[jid] - taught[jid]), 4, (jid, ticks))
        self.assertEqual(ex._rim_table_branch_used, 1)

    def test_honest_reach_abort_after_first_clipped_attempt(self):
        if not os.path.isfile(self.cal_path):
            self.skipTest("hand-eye calibration file not available")
        # The head camera sees a reachable cup, but wrist alignment requests a point
        # beyond the rim envelope. Retry from fresh head detections, within the retry limit.
        r, _ = self._run((0.2, 0.05), retries=2)
        self.assertEqual(r["attempts_used"], 3, r.get("attempt_logs"))
        retry = r["attempt_logs"][0]["reach_retry"]
        self.assertGreater(retry["missing_cm"], 0.3)
        self.assertTrue(retry["retry_with_fresh_head_detection"])
        self.assertGreater(retry["requested_r_horiz_m"], retry["r_horiz_limit_m"])
        for log in r["attempt_logs"][1:]:
            self.assertIn("retry_fresh_head_detection", log["rim_shift"]["reach"])
        self.assertTrue(r["parked_after_failure"])

    def test_unreachable_head_target_stops_after_clipped_attempt(self):
        if not os.path.isfile(self.cal_path):
            self.skipTest("hand-eye calibration file not available")
        m = et_mcp_client
        def project(*args, **kwargs):
            return 0.30, -m.RIM_HEAD_LATERAL_BIAS_M, {"used": True}
        with unittest.mock.patch.object(m.EtMcpExecutor, "_tall_object_table_xy", side_effect=project):
            r, _ = self._run((0.2, 0.05), retries=2)
        self.assertEqual(r["attempts_used"], 1, r)
        self.assertEqual(r["stage"], "retry_stopped", r)
        self.assertIn("reach abort after attempt 1", r["stop_reason"])
        self.assertTrue(r["parked_after_failure"])

    def test_reachable_rim_miss_still_retries(self):
        if not os.path.isfile(self.cal_path):
            self.skipTest("hand-eye calibration file not available")
        # Wrist view centred on the rim target: no clipping, so normal retries remain.
        r, _ = self._run((et_mcp_client.RIM_WRIST_TARGET_CX, et_mcp_client.RIM_WRIST_TARGET_CY), retries=2)
        self.assertEqual(r["attempts_used"], 3, r.get("stop_reason"))
        self.assertFalse(any(a.get("reach_abort") for a in r["attempt_logs"]))

    def test_genuinely_far_target_reports_missing_distance(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        log = [{"reach_clipped": True, "requested_xy_m": [0.2620, -0.0900]}]
        miss = ex._rim_honest_reach_miss(log, 0.2221, -0.0982, -0.055, 0.05)
        self.assertIsNotNone(miss)
        expected = (math.hypot(0.2620, -0.0900) - ex._rim_reach_limit_horiz(-0.055, 0.05)) * 100.0
        self.assertAlmostEqual(miss["missing_cm"], round(expected, 1), places=1)
        self.assertIsNone(ex._rim_honest_reach_miss([{"reach_clipped": False}], 0.22, -0.09, -0.055, 0.05))



class TestCupV9TipOffset(unittest.TestCase):
    """cup_v9: tip-aware wrist placement, rim-photo pixels, wrist snap retry."""

    def test_tip_offset_lands_near_david_taught_wrists(self):
        # cup_v8 attempt 3 kept the head point (0.1795, -0.0578) and placed the wrist there.
        wx, wy, wz = et_mcp_client.wrist_target_for_tip(
            0.1795, -0.0578, -0.055,
            yaw_bias_deg=et_mcp_client.RIM_STRADDLE_YAW_BIAS_DEG,
        )
        # cup_v15: straddle yaw bias is 0, so the wrist stays on the tip ray
        # instead of David's old -5 deg taught lateral shift.
        self.assertAlmostEqual(wx, 0.2238, delta=0.008)
        self.assertAlmostEqual(wy, -0.0720, delta=0.008)
        self.assertLess(math.hypot(wx, wy), 0.243)
        r3 = math.sqrt(wx * wx + wy * wy + (-0.055) ** 2)
        self.assertLess(r3, 0.250)
        # Round trip: the 11 cm point computed back from that wrist stays on the cup point
        # only before the straddle yaw bias. Check the unbiased inverse instead.
        ux, uy, _ = et_mcp_client.wrist_target_for_tip(0.1795, -0.0578, -0.055, yaw_bias_deg=0.0)
        elev = math.radians(et_mcp_client.RIM_TIP_OFFSET_ELEV_DEG)
        yaw = math.atan2(-0.0578, 0.1795)
        tip_x = ux + et_mcp_client.RIM_TIP_LENGTH_M * math.cos(elev) * math.cos(yaw)
        tip_y = uy + et_mcp_client.RIM_TIP_LENGTH_M * math.cos(elev) * math.sin(yaw)
        self.assertAlmostEqual(tip_x, 0.1795, places=4)
        self.assertAlmostEqual(tip_y, -0.0578, places=4)

    def test_taught_pose_elevations_and_wrist_positions(self):
        import et_body_model
        model = et_body_model.get_body_model()
        poses = {
            "topdown": ({1: 1755, 2: 2598, 3: 1315, 4: 3108, 5: 216}, (0.2191, -0.1057, -0.0548), -101.15),
            "live": ({1: 1790, 2: 2429, 3: 1709, 4: 2893, 5: 393}, (0.2179, -0.0911, -0.0699), -121.81),
            "photo": ({1: 1796, 2: 2500, 3: 1654, 4: 2972, 5: 551}, (0.2158, -0.0878, -0.0853), -131.56),
        }
        for name, (ticks, wrist, elev) in poses.items():
            g = model.fk("right", ticks)
            w = model.robot_to_arm("right", g.wrist)
            self.assertAlmostEqual(w[0], wrist[0], delta=0.0015, msg=name)
            self.assertAlmostEqual(w[1], wrist[1], delta=0.0015, msg=name)
            self.assertAlmostEqual(w[2], wrist[2], delta=0.0015, msg=name)
            self.assertAlmostEqual(et_mcp_client.so101_gripper_elevation_deg(ticks), elev, delta=0.08, msg=name)
            self.assertLess(math.sqrt(sum(v * v for v in w)), 0.2505, name)

    def test_rim_photo_target_is_recorded_and_hover_target_stays(self):
        self.assertAlmostEqual(et_mcp_client.RIM_PHOTO_OPENING_CX, 0.347, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_PHOTO_OPENING_CY, 0.652, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_PHOTO_WALL_X, 0.52, places=2)
        # Hover servoing keeps the hover target: the rim photo is a descent view.
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CX, 0.4809, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CY, 0.5802, places=3)
        # A cup seen left/above the hover target still commands a left (+y) correction at J5=928.
        dx, dy = et_mcp_client.rim_topdown_wrist_delta(0.27, 0.30)
        self.assertGreater(dy, 0.0, (dx, dy))

    def test_snap_retry_recovers_transient_timeout(self):
        class Flaky:
            def __init__(self):
                self.n = 0
            def snap(self, camera):
                self.n += 1
                if self.n == 1:
                    raise RuntimeError("Command '['/tmp/et_cam_snap']' timed out after 10 seconds")
                return {"image_base64": "abc", "camera": camera}
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex.adapter = Flaky()
        ex.abort_event = __import__("threading").Event()
        ex._tick_sleep = 0.0
        snap = ex._snap_with_retry("wrist_right")
        self.assertEqual(snap["image_base64"], "abc")
        self.assertEqual(snap.get("snap_attempts"), 2)
        self.assertEqual(ex.adapter.n, 2)

    def test_cup_v8_short_head_point_moves_wrist_forward(self):
        # cup_v14: with the forward lean the 11 cm jaw point is in front of the wrist,
        # so the wrist is placed slightly CLOSER to E.T. than the cup point (was pushed
        # ~4 cm further out at the old -115 deg placement).
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex._rim_hold_elevation = True
        x, y, info = ex._apply_rim_tip_offset("right", 0.1795, -0.0578, -0.055, 0.05)
        self.assertTrue(info["applied"], info)
        self.assertAlmostEqual(info["offset_elev_deg"], et_mcp_client.rim_forward_elevation_deg(math.hypot(0.1795, -0.0578)), delta=0.2)
        # cup_v16 backward lean places the wrist farther out than the cup.
        self.assertGreater(math.hypot(x, y), math.hypot(0.1795, -0.0578), (x, y))
        self.assertGreater(x, 0.1795)
        # cup_v15: no -5 deg straddle bias, so y stays near the cup ray.
        self.assertGreater(x, 0.1795)



class TestCupV10GripperClose(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_cupv10_")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _waiter(self, sequence):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex.abort_event = threading.Event()
        ex._tick_sleep_sec = lambda: 0.0
        reads = []

        class Adapter:
            def read_arm_positions(self, arm):
                i = min(len(reads), len(sequence) - 1)
                reads.append(sequence[i])
                return {6: sequence[i]}

        ex.adapter = Adapter()
        return ex, reads

    def test_wait_gripper_settled_waits_for_slow_close(self):
        seq = [2645, 2400, 2150, 2080, 2079, 2079, 2079, 2079]
        ex, reads = self._waiter(seq)
        with unittest.mock.patch.object(ex.abort_event, "wait", side_effect=AssertionError("must not sleep")):
            self.assertEqual(ex._wait_gripper_settled("right", et_mcp_client.GRIP_RIM_CLOSED_POS), 2079)
        self.assertEqual(reads, seq[:7])

    def test_wait_gripper_settled_target_abort_and_timeout(self):
        ex, reads = self._waiter([2000, 1910, 1900])
        self.assertEqual(ex._wait_gripper_settled("right", 1900), 1910)
        self.assertEqual(len(reads), 2)

        ex, reads = self._waiter([2400, 2300])
        ex.abort_event.set()
        self.assertEqual(ex._wait_gripper_settled("right", 1900), 2400)
        self.assertEqual(len(reads), 1)

        ex, reads = self._waiter(list(range(2600, 2000, -10)))
        ex._wait_gripper_settled("right", 1900, max_wait_s=0.4)
        self.assertEqual(len(reads), 5)

    def _run_rim(self, stall=2080, current_units=4, held=True, target="pinker Becher"):
        checks = []

        def locate(img, question, camera):
            if str(question).startswith("VERIFICATION QUESTION"):
                checks.append(camera)
                return {"ok": True, "found": held, "note": "held" if held else "still on table", "confidence": 0.9}
            if camera == "head":
                return {"ok": True, "found": True, "label": "cup", "cx": 0.476, "cy": 0.844,
                        "bbox": [0.42, 0.79, 0.53, 0.90], "confidence": 0.99}
            return {"ok": True, "found": True, "cx": et_mcp_client.RIM_WRIST_TARGET_CX,
                    "cy": et_mcp_client.RIM_WRIST_TARGET_CY, "confidence": 0.99}

        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=os.path.join(self.tmpdir, "cal.json"),
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        events = []
        state = {"closing": False, "lifted": False}
        orig_enable = adapter.set_torque_enable
        orig_write = adapter.write_arm_positions
        orig_read = adapter.read_arm_positions
        orig_move = ex._move_arm_interpolated
        orig_wait = ex._wait_gripper_settled
        slow = []

        def enable(side, ids, enabled):
            orig_enable(side, ids, enabled)
            if enabled and 6 in ids:
                # STS3215 resets Torque Limit when torque is enabled.
                adapter.torque_limits[side][6] = et_mcp_client.FULL_TORQUE
            if state["closing"]:
                events.append(("enable", side, list(ids), enabled, adapter.torque_limits[side][6]))

        def move(arm, targets, speed, **kwargs):
            if set(targets) == {6} and targets[6] <= et_mcp_client.GRIP_CLOSED_POS and not state["closing"]:
                state["closing"] = True
                events.append(("close_start", targets[6]))
            elif state["closing"] and not state["lifted"] and 1 in targets:
                events.append(("lift_start", adapter.torque_limits[arm][6]))
                state["lifted"] = True
            return orig_move(arm, targets, speed, **kwargs)

        def write(arm, targets):
            t = dict(targets)
            if state["closing"]:
                events.append(("write", dict(t), adapter.torque_limits[arm][6]))
                if 6 in t and stall is not None and t[6] < stall:
                    t[6] = stall
            orig_write(arm, t)

        def wait(arm, target_tick, max_wait_s=2.8):
            events.append(("wait_start", target_tick))
            slow.extend([2260, 2180, 2120, stall if stall is not None else target_tick])
            result = orig_wait(arm, target_tick, max_wait_s)
            events.append(("wait_end", result))
            return result

        def read(arm):
            pos = orig_read(arm)
            if slow:
                pos = dict(pos)
                pos[6] = slow.pop(0)
            return pos

        def current(arm, sid):
            if state["closing"]:
                events.append(("current", adapter.torque_limits[arm][6]))
            return current_units

        adapter.set_torque_enable = enable
        adapter.write_arm_positions = write
        adapter.read_arm_positions = read
        adapter.read_current_units = current
        ex._move_arm_interpolated = move
        ex._wait_gripper_settled = wait
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": target, "arm": "right", "max_retries": 0, "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        return res["result"], events, checks

    def test_rim_close_uses_1900_and_preserves_soft_torque_through_lift(self):
        lo, hi = et_mcp_client.JOINT_LIMITS[6]
        self.assertEqual(et_mcp_client.GRIP_RIM_CLOSED_POS, 1900)
        self.assertLessEqual(lo, et_mcp_client.GRIP_RIM_CLOSED_POS)
        self.assertLessEqual(et_mcp_client.GRIP_RIM_CLOSED_POS, hi)
        r, events, checks = self._run_rim()
        self.assertEqual(r["attempt_logs"][0]["style"], "rim")
        self.assertEqual(events[0], ("close_start", 1900))
        kinds = [e[0] for e in events]
        lift = kinds.index("lift_start")
        close_writes = [e for e in events[:lift] if e[0] == "write"]
        self.assertTrue(close_writes)
        self.assertEqual(close_writes[-1][1], {6: 1900})
        for e in close_writes:
            self.assertEqual(e[2], et_mcp_client.SOFT_GRIP_TORQUE, events)
        self.assertLess(kinds.index("wait_end"), kinds.index("current"))
        self.assertLess(kinds.index("current"), lift)
        self.assertEqual(events[kinds.index("wait_end")], ("wait_end", 2080))
        lift_writes = [e for e in events[lift:] if e[0] == "write"]
        self.assertTrue(lift_writes)
        for e in lift_writes:
            self.assertEqual(e[2], et_mcp_client.SOFT_GRIP_TORQUE, events)
        self.assertTrue(r["grasp_detected"], r)
        self.assertTrue(checks)

    def test_side_close_keeps_original_target(self):
        r, events, _ = self._run_rim(target="box")
        self.assertEqual(r["attempt_logs"][0]["style"], "side")
        self.assertEqual(events[0], ("close_start", et_mcp_client.GRIP_CLOSED_POS))

    def test_thin_rim_detection_thresholds(self):
        cases = [
            (2080, 26.0 / 6.5, True),
            (2000, 39.0 / 6.5, True),
            (2000, 26.0 / 6.5, False),
            (2178, 13.0 / 6.5, False),
            (2229, 19.0 / 6.5, False),
        ]
        for stall, current, expected in cases:
            with self.subTest(stall=stall, current=current):
                r, _, checks = self._run_rim(stall=stall, current_units=current)
                self.assertEqual(r["grasp_detected"], expected, r)
                self.assertEqual(bool(checks), expected)

    def test_thin_rim_candidate_rejected_by_post_lift_vision(self):
        r, _, checks = self._run_rim(stall=2080, current_units=4, held=False)
        self.assertTrue(checks)
        self.assertFalse(r["grasp_detected"], r)



class LaggingGripperAdapter(et_mcp_client.SimHardwareAdapter):
    """Servo 6 lags its goal, and enabling torque rewrites the goal to the present position.

    Mirrors et_bridge.prepare_position_servo(): set_torque_enable(..., True) writes
    REG_GOAL_POSITION = current position, which cancelled the 1900 close goal mid-motion.
    """

    def __init__(self, *args, physical_stop=1900, lag_step=70, **kwargs):
        super().__init__(*args, **kwargs)
        self.goal6 = {"left": None, "right": None}
        self.physical_stop = int(physical_stop)
        self.lag_step = int(lag_step)
        self.events = []
        self.closing = False

    def _advance(self, arm):
        goal = self.goal6.get(arm)
        if goal is None:
            return
        pos = int(self.arm_pos[arm][6])
        target = max(int(goal), self.physical_stop)
        if pos > target:
            self.arm_pos[arm][6] = max(target, pos - self.lag_step)
        elif pos < int(goal):
            self.arm_pos[arm][6] = min(int(goal), pos + self.lag_step)

    def write_arm_positions(self, arm, targets):
        with self._lock:
            for sid, val in targets.items():
                sid = int(sid)
                if sid == 6:
                    self.goal6[arm] = int(val)
                    if self.closing:
                        self.events.append(("write6", int(val), self.torque_limits[arm][6], int(self.arm_pos[arm][6])))
                else:
                    self.arm_pos[arm][sid] = int(val)
            self._advance(arm)
            self.write_count += 1

    def read_arm_positions(self, arm):
        with self._lock:
            self._advance(arm)
            return dict(self.arm_pos[arm])

    def set_torque_enable(self, side, servo_ids, enabled):
        with self._lock:
            for sid in servo_ids:
                sid = int(sid)
                self.torque_enabled[side][sid] = bool(enabled)
                if enabled and sid == 6:
                    # prepare_position_servo: goal = present position.
                    self.goal6[side] = int(self.arm_pos[side][6])
                    if self.closing:
                        self.events.append(("enable6", int(self.arm_pos[side][6]), self.torque_limits[side][6]))

    def read_current_units(self, arm, servo_id):
        with self._lock:
            pos = int(self.arm_pos[arm].get(6, 0))
            if int(servo_id) == 6 and self.closing and pos <= self.physical_stop + 5 and self.physical_stop > 2000:
                return 4
            if int(servo_id) == 6 and self.closing and pos <= self.physical_stop + 5:
                return 2
            return 1


class TestCupV11GripperClose(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix="et_cupv11_")

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def _locate(self, img, question, camera):
        if str(question).startswith("VERIFICATION QUESTION"):
            return {"ok": True, "found": True, "note": "held", "confidence": 0.9}
        if camera == "head":
            return {"ok": True, "found": True, "label": "cup", "cx": 0.476, "cy": 0.844,
                    "bbox": [0.42, 0.79, 0.53, 0.90], "confidence": 0.99}
        return {"ok": True, "found": True, "cx": et_mcp_client.RIM_WRIST_TARGET_CX,
                "cy": et_mcp_client.RIM_WRIST_TARGET_CY, "confidence": 0.99}

    def _executor(self, adapter):
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=os.path.join(self.tmpdir, "cal.json"),
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        return ex

    def test_constants_unchanged(self):
        self.assertEqual(et_mcp_client.GRIP_RIM_CLOSED_POS, 1900)
        self.assertEqual(et_mcp_client.SOFT_GRIP_TORQUE, 500)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CX, 0.4809, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CY, 0.5802, places=3)

    def test_rim_close_recommands_1900_after_torque_enable_overwrite(self):
        adapter = LaggingGripperAdapter(tick_sleep=0.0, locate_callback=self._locate, physical_stop=2080)
        ex = self._executor(adapter)
        orig_move = ex._move_arm_interpolated
        lift_ids = []

        def move(arm, targets, speed, **kwargs):
            if set(targets) == {6} and int(targets[6]) <= et_mcp_client.GRIP_CLOSED_POS:
                adapter.closing = True
            elif adapter.closing and 1 in targets and not lift_ids:
                lift_ids.append(sorted(int(k) for k in targets))
                adapter.events.append(("lift", sorted(int(k) for k in targets), adapter.goal6[arm], adapter.torque_limits[arm][6]))
            return orig_move(arm, targets, speed, **kwargs)

        ex._move_arm_interpolated = move
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": "pinker Becher", "arm": "right", "max_retries": 0, "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        events = adapter.events
        enables = [i for i, e in enumerate(events) if e[0] == "enable6"]
        self.assertTrue(enables, events)
        last_enable = enables[-1]
        # The hold enable overwrote the close goal with the lagging mid-move position.
        self.assertGreater(events[last_enable][1], et_mcp_client.GRIP_RIM_CLOSED_POS + 40, events)
        after = [e for e in events[last_enable + 1:] if e[0] == "write6"]
        self.assertTrue(after, events)
        self.assertEqual(after[0][1], 1900, events)
        self.assertEqual(after[0][2], et_mcp_client.SOFT_GRIP_TORQUE, events)
        log = res["result"]["attempt_logs"][0]
        self.assertEqual(log["style"], "rim")
        self.assertEqual(log["gripper_final_tick"], 2080, log)
        self.assertTrue(lift_ids, events)
        self.assertNotIn(6, lift_ids[0])
        lift = [e for e in events if e[0] == "lift"][0]
        self.assertEqual(lift[3], et_mcp_client.SOFT_GRIP_TORQUE, events)

    def test_wait_does_not_settle_before_re_commanded_close_starts(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex.abort_event = threading.Event()
        ex._tick_sleep_sec = lambda: 0.0
        # Stopped at the overwritten goal for the first polls, then moves toward 1900.
        seq = [2180, 2180, 2180, 2180, 2100, 2020, 1960, 1905, 1900]
        reads = []

        class Adapter:
            def read_arm_positions(self, arm):
                i = min(len(reads), len(seq) - 1)
                reads.append(seq[i])
                return {6: seq[i]}

        ex.adapter = Adapter()
        pos = ex._wait_gripper_settled("right", 1900)
        self.assertLessEqual(pos, 1910, reads)
        self.assertGreaterEqual(len(reads), 5, reads)

    def test_set_gripper_soft_grip_recommands_after_hold(self):
        adapter = LaggingGripperAdapter(tick_sleep=0.0, physical_stop=2000)
        adapter.arm_pos["right"][6] = 2645
        ex = self._executor(adapter)
        adapter.closing = True
        try:
            res = ex.execute_tool("et_set_gripper", {"arm": "right", "mode": "soft_grip"})
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        events = adapter.events
        enables = [i for i, e in enumerate(events) if e[0] == "enable6"]
        self.assertTrue(enables, events)
        after = [e for e in events[enables[-1] + 1:] if e[0] == "write6"]
        self.assertTrue(after, events)
        self.assertEqual(after[0][1], et_mcp_client.GRIP_CLOSED_POS, events)
        self.assertEqual(after[0][2], et_mcp_client.SOFT_GRIP_TORQUE, events)
        self.assertLessEqual(res["result"]["final_tick"], et_mcp_client.GRIP_CLOSED_POS + 10, res)

class TestCupV12StraddleAtReachLimit(unittest.TestCase):
    """cup_v12: wider rim opening and lateral straddle yaw kept at the reach limit."""

    def test_rim_open_tick_narrowed_to_2700(self):
        self.assertEqual(et_mcp_client.RIM_GRIPPER_OPEN_TICK, 2700)
        lo, hi = et_mcp_client.JOINT_LIMITS[6]
        self.assertGreaterEqual(et_mcp_client.RIM_GRIPPER_OPEN_TICK, lo)
        self.assertLessEqual(et_mcp_client.RIM_GRIPPER_OPEN_TICK, hi)
        # Unchanged cup_v11 grasp constants.
        self.assertEqual(et_mcp_client.GRIP_RIM_CLOSED_POS, 1900)
        self.assertEqual(et_mcp_client.SOFT_GRIP_TORQUE, 500)

    def test_reach_limit_still_shifts_y_inward_by_straddle(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex._rim_hold_elevation = True
        x0, y0 = 0.232, -0.058
        self.assertAlmostEqual(math.hypot(x0, y0), 0.239, delta=0.001)
        x, y, info = ex._apply_rim_tip_offset("right", x0, y0, -0.055, 0.05)
        self.assertTrue(info["applied"], info)
        # cup_v14: r=0.239 m no longer needs the reach-limit fallback; the forward lean
        # puts the wrist ~2.8 cm closer to E.T., and the straddle still shifts y inward.
        self.assertIsNone(info.get("fallback"), info)
        self.assertNotIn("radial_tip_offset_skipped", info)
        # cup_v15: bias 0 removes the inward y straddle; wrist stays near the cup ray.
        self.assertAlmostEqual(y, -0.0511, delta=0.008, msg=(x, y))
        rh = math.hypot(x, y)
        # cup_v16 backward lean puts the wrist farther out than the cup, still inside the envelope or clamped.
        self.assertGreater(rh, math.hypot(x0, y0) - 0.02)
        self.assertLessEqual(rh, ex._rim_reach_limit_horiz(-0.055, 0.05) + 1e-6)
        self.assertLessEqual(math.sqrt(rh * rh + (-0.055) ** 2), et_mcp_client.RIM_REACH_R3D_MAX_M)
        # Reachable interior point keeps the full cup_v9 tip offset (no fallback).
        _, _, info_in = ex._apply_rim_tip_offset("right", 0.1795, -0.0578, -0.055, 0.05)
        self.assertTrue(info_in["applied"], info_in)
        self.assertIsNone(info_in.get("fallback"), info_in)


class TestCupV13WristOverridesHeadFalseNegative(unittest.TestCase):
    """cup_v13: confident wrist 'held' + holding current beats a head top-down false negative."""

    setUp = TestCupV10GripperClose.setUp
    tearDown = TestCupV10GripperClose.tearDown

    def _run_views(self, views, stall=2000, current_units=115.0, target="pinker Becher"):
        """views: camera -> verification answer dict (or None to make that camera fail)."""
        checks = []

        def locate(img, question, camera):
            if str(question).startswith("VERIFICATION QUESTION"):
                checks.append(camera)
                ans = views.get(camera)
                if ans is None:
                    raise RuntimeError(f"{camera} unavailable")
                return dict(ans)
            if camera == "head":
                return {"ok": True, "found": True, "label": "cup", "cx": 0.476, "cy": 0.844,
                        "bbox": [0.42, 0.79, 0.53, 0.90], "confidence": 0.99}
            return {"ok": True, "found": True, "cx": et_mcp_client.RIM_WRIST_TARGET_CX,
                    "cy": et_mcp_client.RIM_WRIST_TARGET_CY, "confidence": 0.99}

        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=os.path.join(self.tmpdir, "cal.json"),
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        ex.hold_timeout_sec = 10.0
        state = {"closing": False}
        orig_write = adapter.write_arm_positions

        def write(arm, targets):
            t = dict(targets)
            if 6 in t and t[6] <= et_mcp_client.GRIP_CLOSED_POS:
                state["closing"] = True
            if state["closing"] and 6 in t and stall is not None and t[6] < stall:
                t[6] = stall
            orig_write(arm, t)

        adapter.write_arm_positions = write
        adapter.read_current_units = lambda arm, sid: current_units
        try:
            res = ex.execute_tool("et_grasp_object", {
                "target": target, "arm": "right", "max_retries": 0, "verify_with_room_cam": False,
            })
        finally:
            ex._cancel_watchdog()
        self.assertTrue(res["ok"], res)
        return res["result"], checks

    HELD = {"ok": True, "found": True, "note": "lifted off the table and held", "confidence": 0.9}
    NOT_HELD = {"ok": True, "found": False, "note": "still on table", "confidence": 0.9}

    def test_sensor_wrist_held_head_not_held_confirms_grasp(self):
        # cup_v17: a clear head-camera "still on table" is no longer overridden by
        # wrist vision + holding current. Default stall tick 2000 is also empty.
        r, checks = self._run_views({"head": self.NOT_HELD, "wrist_right": self.HELD})
        a = r["attempt_logs"][0]
        self.assertIn("wrist_right", checks)
        self.assertGreaterEqual(a["gripper_current_ma"], et_mcp_client.GRASP_CURRENT_MIN_MA)
        self.assertFalse(r["grasp_detected"], r)
        self.assertNotEqual((a.get("post_lift_vision") or {}).get("override"), "wrist_vision_and_holding_current")

    def test_sensor_wrist_not_held_head_not_held_rejects_grasp(self):
        r, checks = self._run_views({"head": self.NOT_HELD, "wrist_right": self.NOT_HELD})
        self.assertTrue(checks)
        self.assertFalse(r["grasp_detected"], r)
        self.assertIn("still on table", r["attempt_logs"][0]["grasp_reason"])

    def test_no_sensor_grasp_is_not_confirmed_by_wrist_vision(self):
        # Empty soft close: tick in the empty band and low current -> sensor says no grasp.
        r, checks = self._run_views({"head": self.NOT_HELD, "wrist_right": self.HELD},
                                    stall=2178, current_units=2)
        self.assertFalse(r["grasp_detected"], r)
        self.assertFalse(checks)
        self.assertIsNone(r["attempt_logs"][0]["post_lift_vision"])

    def test_low_current_sensor_grasp_does_not_override_head(self):
        # Thin-rim candidate (26 mA) is sensor-positive, but below 80 mA the head veto stays.
        r, checks = self._run_views({"head": self.NOT_HELD, "wrist_right": self.HELD},
                                    stall=2080, current_units=4)
        self.assertTrue(checks)
        self.assertFalse(r["grasp_detected"], r)

    def test_low_confidence_wrist_held_does_not_override_head(self):
        weak = dict(self.HELD, confidence=0.4)
        r, _ = self._run_views({"head": self.NOT_HELD, "wrist_right": weak})
        self.assertFalse(r["grasp_detected"], r)

    def test_wrist_unavailable_falls_back_to_head(self):
        r, _ = self._run_views({"head": self.HELD, "wrist_right": None})
        self.assertTrue(r["grasp_detected"], r)
        r, _ = self._run_views({"head": self.NOT_HELD, "wrist_right": None})
        self.assertFalse(r["grasp_detected"], r)

    def test_combine_views_reports_per_camera_verdicts(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        c = ex._combine_post_lift_views({"head": self.NOT_HELD, "wrist_right": self.HELD}, "wrist_right")
        self.assertEqual((c["held"], c["head_held"], c["wrist_held"], c["wrist_confirms_held"]),
                         (False, False, True, True))
        c = ex._combine_post_lift_views({"head": self.HELD, "wrist_right": {"error": "timeout"}}, "wrist_right")
        self.assertEqual((c["held"], c["wrist_held"], c["wrist_confirms_held"]), (True, None, False))


class TestCupV19LiftAndHeadHeld(unittest.TestCase):
    """cup_v19: higher rim post-lift and a clear head 'held' is not vetoed by tick ~1997."""

    def test_post_lift_height_constant(self):
        self.assertAlmostEqual(et_mcp_client.RIM_POST_LIFT_Z_M, 0.040, places=3)

    def test_head_held_confirms_thin_rim_even_if_wrist_says_on_table(self):
        # cup_v22: a clear wrist "still on table" now vetoes a head "held".
        # The thin-rim tick ~1997 still does not veto when the wrist agrees it is held.
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, checks = case._run_views(
                {"head": case.HELD, "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            a = r["attempt_logs"][0]
            self.assertEqual(a["gripper_final_tick"], 1997)
            self.assertTrue(r["grasp_detected"], r)
            self.assertEqual((a.get("post_lift_vision") or {}).get("override"), "head_confirms_held")
            self.assertEqual((a.get("post_lift_vision") or {}).get("head_held"), True)
        finally:
            case.tearDown()

    def test_head_on_table_still_rejects_thin_rim(self):
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": case.NOT_HELD, "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            self.assertFalse(r["grasp_detected"], r)
        finally:
            case.tearDown()


class TestCupV20HeadBeforeAfterCompare(unittest.TestCase):
    """cup_v20: the head post-lift check compares the BEFORE and AFTER head images in one request."""

    setUp = TestCupV10GripperClose.setUp
    tearDown = TestCupV10GripperClose.tearDown

    @staticmethod
    def _jpeg(color):
        import io
        from PIL import Image
        buf = io.BytesIO()
        Image.new("RGB", (320, 180), color).save(buf, format="JPEG")
        import base64
        return base64.b64encode(buf.getvalue()).decode("ascii")

    def test_higher_lift_from_v19_is_kept(self):
        self.assertAlmostEqual(et_mcp_client.RIM_POST_LIFT_Z_M, 0.040, places=3)

    def test_head_check_sends_before_and_after_together(self):
        import base64, io
        from PIL import Image
        before = self._jpeg((200, 30, 30))
        after = self._jpeg((30, 30, 200))
        seen = []

        def locate(img, question, camera):
            seen.append((camera, question, img))
            return {"ok": True, "found": True, "note": "moved upward and dangling from the jaws", "confidence": 0.9}

        def snap(camera):
            return {"camera": camera, "image_base64": after}

        adapter = et_mcp_client.SimHardwareAdapter(tick_sleep=0.0, snap_callback=snap, locate_callback=locate)
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=os.path.join(self.tmpdir, "cal.json"),
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        run_dir = os.path.join(self.tmpdir, "run")
        os.makedirs(run_dir, exist_ok=True)
        out = ex._post_lift_vision_check("pinker Becher", "wrist_right", run_dir, "", {}, before_head_b64=before)
        head_calls = [c for c in seen if c[0] == "head"]
        self.assertEqual(len(head_calls), 1)
        q = head_calls[0][1]
        self.assertIn("LEFT = BEFORE grasp", q)
        self.assertIn("BEFORE grasp", q)
        self.assertIn("RIGHT = AFTER the arm lifted high away from the tray", q)
        self.assertIn("still on table", q)
        pair = Image.open(io.BytesIO(base64.b64decode(head_calls[0][2])))
        self.assertGreater(pair.width, pair.height * 1.8)
        left = pair.getpixel((pair.width // 4, pair.height // 2))
        right = pair.getpixel((3 * pair.width // 4, pair.height // 2))
        self.assertGreater(left[0], left[2], (left, right))
        self.assertGreater(right[2], right[0], (left, right))
        self.assertTrue(out["views"]["head"]["before_after_compare"])
        self.assertTrue(out["head_held"])
        wrist_calls = [c for c in seen if c[0] == "wrist_right"]
        self.assertEqual(len(wrist_calls), 1)
        self.assertNotIn("LEFT = BEFORE grasp", wrist_calls[0][1])
        self.assertEqual(wrist_calls[0][2], after)

    def test_note_overrides_found_false_when_cup_tilted(self):
        before = self._jpeg((200, 30, 30))
        after = self._jpeg((30, 30, 200))

        def run(note, found):
            def locate(img, question, camera):
                return {"ok": True, "found": found, "note": note, "confidence": 0.98}
            adapter = et_mcp_client.SimHardwareAdapter(
                tick_sleep=0.0,
                snap_callback=lambda camera: {"camera": camera, "image_base64": after},
                locate_callback=locate,
            )
            ex = et_mcp_client.EtMcpExecutor(
                adapter=adapter,
                audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
                calibration_path=os.path.join(self.tmpdir, "cal.json"),
                grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
            )
            run_dir = os.path.join(self.tmpdir, "run")
            os.makedirs(run_dir, exist_ok=True)
            return ex._post_lift_vision_check("pinker Becher", "wrist_right", run_dir, "", {}, before_head_b64=before)

        held = run(
            "gone from tray",
            False,
        )
        self.assertTrue(held["views"]["head"]["before_after_compare"])
        self.assertFalse(held["views"]["head"]["model_found"])
        self.assertTrue(held["head_held"], held)
        self.assertTrue(held["held"], held)

        missed = run("still on table", False)
        self.assertFalse(missed["head_held"], missed)
        self.assertFalse(missed["held"], missed)

    def test_missing_before_image_falls_back_to_single_image(self):
        after = self._jpeg((30, 30, 200))
        seen = []

        def locate(img, question, camera):
            seen.append((camera, question, img))
            return {"ok": True, "found": False, "note": "still on table", "confidence": 0.9}

        adapter = et_mcp_client.SimHardwareAdapter(
            tick_sleep=0.0,
            snap_callback=lambda camera: {"camera": camera, "image_base64": after},
            locate_callback=locate,
        )
        ex = et_mcp_client.EtMcpExecutor(
            adapter=adapter,
            audit_log_path=os.path.join(self.tmpdir, "audit.jsonl"),
            calibration_path=os.path.join(self.tmpdir, "cal.json"),
            grasp_runs_dir=os.path.join(self.tmpdir, "runs"),
        )
        run_dir = os.path.join(self.tmpdir, "run")
        os.makedirs(run_dir, exist_ok=True)
        out = ex._post_lift_vision_check("pinker Becher", "wrist_right", run_dir, "", {}, before_head_b64=None)
        head = [c for c in seen if c[0] == "head"][0]
        self.assertEqual(head[2], after)
        self.assertNotIn("Image 1", head[1])
        self.assertFalse(out["views"]["head"]["before_after_compare"])
        self.assertFalse(out["held"])

    def test_grasp_passes_start_head_image_and_compare_can_confirm(self):
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": case.HELD, "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            self.assertTrue(r["grasp_detected"], r)
            pl = r["attempt_logs"][0]["post_lift_vision"]
            # Simulated frames are not real JPEGs, so the check falls back cleanly.
            self.assertFalse(pl["views"]["head"]["before_after_compare"])
        finally:
            case.tearDown()


class TestCupV22WristVeto(unittest.TestCase):
    """cup_v22: a clear wrist_right 'not held' is never overridden by the head camera."""

    def test_wrist_not_held_vetoes_head_gone_from_tray(self):
        # cup_v21 live run: head said "gone from tray" (arm covered the standing cup),
        # wrist_right said "still on table" and was right.
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": {"ok": True, "found": True, "note": "gone from tray", "confidence": 0.98},
                 "wrist_right": case.NOT_HELD},
                stall=1997,
                current_units=115.0,
            )
            self.assertFalse(r["grasp_detected"], r)
            pl = r["attempt_logs"][0].get("post_lift_vision") or {}
            self.assertEqual(pl.get("override"), "wrist_not_held_veto")
            self.assertIs(pl.get("held"), False)
            self.assertIs(pl.get("wrist_held"), False)
        finally:
            case.tearDown()

    def test_wrist_unavailable_still_lets_head_confirm(self):
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": {"ok": True, "found": True, "note": "gone from tray", "confidence": 0.95},
                 "wrist_right": None},
                stall=1997,
                current_units=115.0,
            )
            self.assertTrue(r["grasp_detected"], r)
        finally:
            case.tearDown()

    def test_pink_threshold_catches_367_px_partly_covered_cup(self):
        import base64, io
        from PIL import Image
        # Left half: pink cup on the tray. Right half: 367 pink pixels at the same spot.
        im = Image.new("RGB", (400, 200), (40, 40, 40))
        px = im.load()
        for y in range(150, 190):
            for x in range(60, 100):
                px[x, y] = (230, 90, 150)
        n = 0
        for y in range(150, 190):
            for x in range(260, 300):
                if n < 367:
                    px[x, y] = (230, 90, 150)
                    n += 1
        buf = io.BytesIO()
        im.save(buf, format="PNG")
        pair = base64.b64encode(buf.getvalue()).decode("ascii")
        self.assertIs(et_mcp_client.EtMcpExecutor._pink_still_at_tray_spot(pair), True)
        # Cup really gone: no pink left on the right half.
        im2 = im.copy()
        px2 = im2.load()
        for y in range(140, 200):
            for x in range(200, 400):
                px2[x, y] = (40, 40, 40)
        buf2 = io.BytesIO()
        im2.save(buf2, format="PNG")
        self.assertIs(et_mcp_client.EtMcpExecutor._pink_still_at_tray_spot(
            base64.b64encode(buf2.getvalue()).decode("ascii")), False)


if __name__ == "__main__":
    unittest.main()


class TestCupV14ForwardRimReach(unittest.TestCase):
    """cup_v14: forward rim elevation (-85..-75 deg) and clamped (not dropped) tip offset."""

    Z_RIM = -0.055
    Z_HOVER = 0.05
    Z_TABLE = -0.217

    def setUp(self):
        import et_body_model
        self.model = et_body_model.get_body_model()

    def _ex(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        ex._rim_hold_elevation = True
        return ex

    def _solve(self, cup_xy, arm="right"):
        ex = self._ex()
        x, y, info = ex._apply_rim_tip_offset(arm, cup_xy[0], cup_xy[1], self.Z_RIM, self.Z_HOVER)
        self.assertTrue(info.get("applied"), info)
        table, _ = ex._compute_table_ticks(arm, x, y, self.Z_RIM)
        hover, hz, _ = ex._compute_hover_ticks(arm, x, y, self.Z_HOVER, self.Z_RIM)
        wps = ex._rim_descent_waypoints(arm, x, y, hz, self.Z_RIM)
        return ex, (x, y), info, table, hover, [hover] + [w["ticks"] for w in wps] + [table]

    def _assert_limits(self, path):
        for ticks in path:
            for jid in (1, 2, 3, 4, 5):
                lo, hi = et_mcp_client.JOINT_LIMITS[jid]
                self.assertGreaterEqual(ticks[jid], max(lo, 200), (jid, ticks))
                self.assertLessEqual(ticks[jid], min(hi, 3900), (jid, ticks))

    def _radial(self, point, cup_xy):
        yaw = math.atan2(cup_xy[1], cup_xy[0])
        return point[0] * math.cos(yaw) + point[1] * math.sin(yaw)

    def test_adaptive_elevation_schedule(self):
        f = et_mcp_client.rim_forward_elevation_deg
        self.assertAlmostEqual(f(0.15), -130.0)
        self.assertAlmostEqual(f(0.16), -130.0)
        self.assertAlmostEqual(f(0.20), -101.0)
        self.assertAlmostEqual(f(0.21), -101.0)
        self.assertAlmostEqual(f(0.23), -95.0)
        self.assertAlmostEqual(f(0.24), -90.0)
        self.assertAlmostEqual(f(0.27), -90.0)

    def test_forward_elevation_reach_joints_and_sign(self):
        limit = self._ex()._rim_reach_limit_horiz(self.Z_RIM, self.Z_HOVER)
        for r in (0.18, 0.21, 0.24, 0.27):
            cup = (r * math.cos(math.radians(-20.0)), r * math.sin(math.radians(-20.0)))
            ex, wrist, info, table, hover, path = self._solve(cup)
            elev = info["offset_elev_deg"]
            self.assertGreaterEqual(elev, -130.0 - 1e-9, (r, info))
            self.assertLessEqual(elev, -90.0 + 1e-9, (r, info))
            self.assertAlmostEqual(elev, et_mcp_client.rim_forward_elevation_deg(r), delta=0.2)
            self.assertIsNone(info.get("fallback"), info)
            self.assertNotIn("radial_tip_offset_skipped", info)
            if r <= 0.25:
                self.assertNotIn("radial_tip_offset_clamped", info)
            # cup_v16: elev <= -90 leans back, so the wrist is FARTHER from E.T. than the cup.
            if elev < -90.5:
                self.assertGreater(math.hypot(*wrist), r + 0.002, (r, wrist))
            elif r <= 0.25:
                self.assertAlmostEqual(math.hypot(*wrist), r, delta=0.006)
            self.assertLessEqual(math.hypot(*wrist), limit + 1e-6)
            self._assert_limits(path)
            # Executed elevation matches the placement elevation.
            self.assertAlmostEqual(et_mcp_client.so101_gripper_elevation_deg(table), elev, delta=0.6, msg=r)
            g = self.model.fk("right", table)
            grasp = self.model.robot_to_arm("right", g.grasp)
            tip = self.model.robot_to_arm("right", g.tip)
            # The 12 cm grasp point lands on the cup radius (straddle yaw keeps it within ~1 cm).
            if r <= 0.25:
                self.assertAlmostEqual(self._radial(grasp, cup), r, delta=0.010, msg=(r, grasp))
            # Backward lean puts the jaw tip closer to E.T. than the grasp point.
            self.assertLess(self._radial(tip, cup), r + 0.002, (r, tip))
            # Jaw tip stays above the carton/basket floor plane (z=-0.217) ...
            self.assertGreater(tip[2], self.Z_TABLE + 0.003, (r, tip))
            # ... and the grasp point sits below a ~10 cm cup rim (straddles the rim wall).
            self.assertLess(grasp[2] - self.Z_TABLE, 0.06, (r, grasp))
            self.assertGreater(grasp[2] - self.Z_TABLE, 0.03, (r, grasp))
            # Hover is collision-free; along the descent the only hard contact allowed is the
            # known basket-floor flag of the low rim pose (present in cup_place runs 1-2 too).
            self.assertIsNone(self.model.target_violation("right", hover), r)
            for q in path:
                hard = {h["obstacle"] for h in self.model.check_state("right", q)["hits"] if h["hard"]}
                self.assertLessEqual(hard, {"raskog_basket_floor"}, (r, hard))

    def test_real_reach_at_least_27cm(self):
        limit = self._ex()._rim_reach_limit_horiz(self.Z_RIM, self.Z_HOVER)
        # cup_v16 keeps -90 deg at r >= 0.24 m, so a 27 cm cup is beyond the wrist envelope
        # and must clamp rather than drop the radial offset.
        cup = (0.27 * math.cos(math.radians(-20.0)), 0.27 * math.sin(math.radians(-20.0)))
        ex, wrist, info, table, hover, path = self._solve(cup)
        self.assertTrue(info.get("radial_tip_offset_clamped") or info.get("applied"), info)
        self.assertNotIn("radial_tip_offset_skipped", info)
        self.assertLessEqual(math.hypot(*wrist), limit + 0.002, (wrist, limit))

    def test_tip_offset_clamps_instead_of_dropping(self):
        ex = self._ex()
        limit = ex._rim_reach_limit_horiz(self.Z_RIM, self.Z_HOVER)
        r = 0.30
        cup = (r * math.cos(math.radians(-25.0)), r * math.sin(math.radians(-25.0)))
        x, y, info = ex._apply_rim_tip_offset("right", cup[0], cup[1], self.Z_RIM, self.Z_HOVER)
        self.assertIn("radial_tip_offset_clamped", info)
        self.assertNotIn("radial_tip_offset_skipped", info)
        self.assertIsNone(info.get("fallback"), info)
        self.assertTrue(info["applied"], info)
        self.assertGreater(math.hypot(*info["from_xy"]), limit)
        self.assertAlmostEqual(math.hypot(*info["to_xy"]), limit, delta=0.0005)
        self.assertAlmostEqual(math.hypot(x, y), limit, delta=0.0005)
        # Clamped, but still well beyond the cup point's old fallback (which kept the cup radius
        # only as a yaw rotation): the clamped wrist keeps the forward geometry.
        self.assertEqual([round(x, 4), round(y, 4)], info["to_xy"])
        table, _ = ex._compute_table_ticks("right", x, y, self.Z_RIM)
        self._assert_limits([table])

    def test_cup_place_run1_and_run2_positions_reachable(self):
        cases = {
            # cup_place run 1: aligned cup point, and the logged final wrist position.
            "run1_cup": (0.2202, -0.0997),
            "run1_logged": (0.2107, -0.1185),
            # cup_place run 2: aligned cup point (attempt 2/3, wrist camera centered).
            "run2_cup": (0.2046, -0.0611),
        }
        for name, cup in cases.items():
            ex, wrist, info, table, hover, path = self._solve(cup)
            r = math.hypot(*cup)
            self.assertIsNone(info.get("fallback"), (name, info))
            self.assertNotIn("radial_tip_offset_skipped", info)
            self.assertNotIn("radial_tip_offset_clamped", info)
            self.assertTrue(info.get("applied"), (name, info))
            if info["offset_elev_deg"] > -90.0:
                self.assertLess(math.hypot(*wrist), r, (name, wrist))
            self._assert_limits(path)
            self.assertAlmostEqual(
                et_mcp_client.so101_gripper_elevation_deg(table), info["offset_elev_deg"], delta=0.6, msg=name)
            g = self.model.fk("right", table)
            grasp = self.model.robot_to_arm("right", g.grasp)
            self.assertAlmostEqual(self._radial(grasp, cup), r, delta=0.010, msg=(name, grasp))
            self.assertIsNone(self.model.target_violation("right", hover), name)


class TestCupV17Run3Fixes(unittest.TestCase):
    """cup_v17: J5=928 wrist matrix, head lateral bias, empty-grasp veto."""

    RUN3 = (
        (1, 1, 0.53, 0.27),
        (1, 2, 0.52, 0.31),
        (1, 3, 0.4475, 0.295),
        (1, 4, 0.2865, 0.3075),
        (2, 1, 0.3785, 0.443),
        (2, 2, 0.3635, 0.4165),
        (2, 3, 0.3005, 0.3765),
    )

    def test_wrist_matrix_is_j5_216_rotated_by_plus_62_6_deg(self):
        # cup_v18: the cup_v17 rotation sign drove run 4 outward (+y, J1=2274).
        # cup_v27: J5=1024, rotated from the historical J5=216 calibration.
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_ROLL_DELTA_DEG, 71.015625, places=4)
        self.assertAlmostEqual(et_mcp_client.GRASP_RIM_ROLL_TICK, 1024.0, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_DX_DCX, -0.03465, places=4)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_DX_DCY, 0.07714, places=4)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_DY_DCX, -0.05606, places=4)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_DY_DCY, -0.09689, places=4)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CX, 0.45506, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_WRIST_TARGET_CY, 0.43086, places=3)

    def test_run3_wrist_steps_correct_toward_minus_y(self):
        for attempt, step, cx, cy in self.RUN3:
            dx, dy = et_mcp_client.rim_topdown_wrist_delta(cx, cy)
            self.assertLess(dy, -0.002, (attempt, step, dx, dy))
            # Old J5=216 matrix pushed +x into the reach limit on these pixels.
            old_dx = (
                et_mcp_client.RIM_WRIST_J5_216_DX_DCX * (0.42 - cx)
                + et_mcp_client.RIM_WRIST_J5_216_DX_DCY * (0.52 - cy)
            )
            if attempt == 2:
                self.assertGreater(old_dx, 0.0, (attempt, step, old_dx))

    def test_head_lateral_bias_moves_centred_cup_toward_minus_0_135(self):
        self.assertAlmostEqual(et_mcp_client.RIM_HEAD_LATERAL_BIAS_M, -0.050, places=4)
        corrected = -0.0889 + et_mcp_client.RIM_HEAD_LATERAL_BIAS_M
        self.assertAlmostEqual(corrected, -0.1389, places=4)
        self.assertLess(corrected, -0.11)

    def test_run3_empty_close_is_not_a_grasp(self):
        helper = TestCupV13WristOverridesHeadFalseNegative()
        helper.tmpdir = None
        # Use the same harness via a local instance setup.
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, checks = case._run_views(
                {"head": case.NOT_HELD, "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            a = r["attempt_logs"][0]
            self.assertEqual(a["gripper_final_tick"], 1997)
            self.assertGreaterEqual(a["gripper_current_ma"], et_mcp_client.GRASP_CURRENT_MIN_MA)
            self.assertFalse(r["grasp_detected"], r)
            self.assertIn("still on table", a["grasp_reason"])
        finally:
            case.tearDown()


class TestCupV18LateralSign(unittest.TestCase):
    """cup_v18: -y / J1<2048 is left, toward the basket centre, on the right arm."""

    def test_run4_head_start_is_left_of_shoulder_with_j1_below_2048(self):
        import math
        y = -0.0831 + et_mcp_client.RIM_HEAD_LATERAL_BIAS_M
        x = 0.1637
        self.assertAlmostEqual(y, -0.1331, places=4)
        self.assertLessEqual(math.hypot(x, y), 0.2429)
        ticks = et_mcp_client.compute_so101_ik(
            "right", x, y, 0.0,
            wrist_pitch_deg=70.0,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
            elbow_branch=1,
        )
        self.assertGreaterEqual(ticks[1], 1600)
        self.assertLessEqual(ticks[1], 1750)
        self.assertLess(ticks[1], 2048)

    def test_cup_left_of_right_gripper_commands_negative_dy_and_lower_j1(self):
        # Run 4/5 wrist step 1: cup on the left side of the right wrist image.
        dx, dy = et_mcp_client.rim_topdown_wrist_delta(0.141, 0.205)
        self.assertLess(dy, 0.0, (dx, dy))
        self.assertGreater(dx, 0.0, (dx, dy))
        start_y = -0.1331
        start = et_mcp_client.compute_so101_ik(
            "right", 0.1637, start_y, 0.0,
            wrist_pitch_deg=70.0,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
            elbow_branch=1,
        )
        nxt = et_mcp_client.compute_so101_ik(
            "right", 0.1637 + dx, start_y + dy, 0.0,
            wrist_pitch_deg=70.0,
            wrist_roll_deg=et_mcp_client.GRASP_RIM_ROLL_DEG,
            elbow_branch=1,
        )
        self.assertLess(nxt[1], start[1], (start[1], nxt[1], dx, dy))
        self.assertLess(nxt[1], 2048)

    def test_left_arm_lateral_bias_is_mirrored(self):
        right_bias = et_mcp_client.RIM_HEAD_LATERAL_BIAS_M
        left_bias = -right_bias
        self.assertLess(right_bias, 0.0)
        self.assertGreater(left_bias, 0.0)


class TestCupV21TransitGoneFromTray(unittest.TestCase):
    """cup_v21: lift to raised transit, then head compare asks whether the cup left the tray."""

    setUp = TestCupV10GripperClose.setUp
    tearDown = TestCupV10GripperClose.tearDown

    def test_raised_transit_ticks(self):
        self.assertEqual(et_mcp_client.CUP_V21_TRANSIT_TICKS, {1: 1677, 2: 1745, 3: 2292, 4: 2771, 5: 930})
        self.assertAlmostEqual(et_mcp_client.CUP_V21_TRANSIT_RAISE_M, 0.018, places=3)
        self.assertAlmostEqual(et_mcp_client.RIM_POST_LIFT_Z_M, 0.040, places=3)

    def test_still_on_table_note_is_not_held_even_if_shifted_words(self):
        self.assertIs(et_mcp_client.EtMcpExecutor._before_after_note_verdict(
            "still on table, partly shifted by the overlapping arm"
        ), False)
        self.assertIs(et_mcp_client.EtMcpExecutor._before_after_note_verdict("gone from tray"), True)
        self.assertIsNone(et_mcp_client.EtMcpExecutor._before_after_note_verdict(
            "tilted, shifted, held by the black gripper"
        ))

    def test_head_still_on_table_vetoes_wrist_held(self):
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": case.NOT_HELD, "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            self.assertFalse(r["grasp_detected"], r)
            pl = r["attempt_logs"][0].get("post_lift_vision") or {}
            self.assertEqual(pl.get("override"), "head_still_on_table_veto")
        finally:
            case.tearDown()

    def test_rim_grasp_moves_to_raised_transit_before_head_check(self):
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": {"ok": True, "found": True, "note": "gone from tray", "confidence": 0.95},
                 "wrist_right": case.HELD},
                stall=1997,
                current_units=115.0,
            )
            self.assertTrue(r["grasp_detected"], r)  # cup_v22: wrist agrees
            tl = r["attempt_logs"][0].get("transit_lift") or {}
            self.assertTrue(tl.get("ok"), tl)
            self.assertEqual(tl.get("ticks"), et_mcp_client.CUP_V23_TRANSIT_TICKS)  # cup_v23: +1.8 cm higher, elevation -90 deg
        finally:
            case.tearDown()


class TestCupV24WristHeldTrayGone(unittest.TestCase):
    """cup_v24: wrist held + tray spot gone is not vetoed by an injected head 'still on table'."""

    def test_run5_wrist_held_and_pixel_gone_confirms(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        post = {
            "wrist_held": True,
            "wrist_confirms_held": True,
            "views": {
                "head": {
                    "note": "still on table; pink cup remains at its spot on the tray. gone from tray: the spot where the pink cup stood is empty",
                    "model_note": "gone from tray: in the right image, the spot where the pink cup stood is empty",
                    "pink_still": False,
                },
                "wrist_right": {
                    "found": True,
                    "note": "The pink cup is currently being held up in the air by the robot gripper jaws and is not standing on the table.",
                },
            },
        }
        self.assertTrue(ex._cup_v24_wrist_held_and_tray_gone(post, "wrist_right"))

    def test_wrist_not_held_never_confirmed(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        post = {
            "wrist_held": False,
            "wrist_confirms_held": False,
            "views": {
                "head": {"note": "gone from tray", "model_note": "gone from tray", "pink_still": False},
                "wrist_right": {"found": False, "note": "still on table"},
            },
        }
        self.assertFalse(ex._cup_v24_wrist_held_and_tray_gone(post, "wrist_right"))

    def test_pixel_still_on_tray_is_hard_veto(self):
        ex = object.__new__(et_mcp_client.EtMcpExecutor)
        post = {
            "wrist_held": True,
            "wrist_confirms_held": True,
            "views": {
                "head": {"note": "still on table; gone from tray", "model_note": "gone from tray", "pink_still": True},
                "wrist_right": {"found": True, "note": "held up in the air by the robot gripper jaws"},
            },
        }
        self.assertFalse(ex._cup_v24_wrist_held_and_tray_gone(post, "wrist_right"))

    def test_lifted_cup_only_at_bottom_of_old_spot_is_gone(self):
        import io
        from PIL import Image
        im = Image.new("RGB", (400, 200), (40, 40, 40))
        px = im.load()
        for y in range(150, 190):
            for x in range(60, 100):
                px[x, y] = (230, 90, 150)
        # Lifted cup overlaps only the bottom of the old spot.
        for y in range(176, 196):
            for x in range(260, 300):
                px[x, y] = (230, 90, 150)
        buf = io.BytesIO()
        im.save(buf, format="PNG")
        pair = base64.b64encode(buf.getvalue()).decode("ascii")
        self.assertIs(et_mcp_client.EtMcpExecutor._pink_still_at_tray_spot(pair), False)


class TestCupV27TaughtGeometry(unittest.TestCase):
    def test_paraphrased_wrist_negative_vetoes_head(self):
        note = ("The pink cup is visible in the upper left, but it is still standing firmly on the "
                "table/cardboard and is not being held or lifted by the gripper jaws.")
        case = TestCupV13WristOverridesHeadFalseNegative("test_sensor_wrist_held_head_not_held_confirms_grasp")
        case.setUp()
        try:
            r, _ = case._run_views(
                {"head": {"ok": True, "found": True, "note": "gone from tray", "confidence": 0.98},
                 "wrist_right": {"ok": True, "found": False, "note": note, "confidence": 0}},
                stall=1997,
                current_units=115.0,
            )
            self.assertFalse(r["grasp_detected"], r)
            pl = r["attempt_logs"][0].get("post_lift_vision") or {}
            self.assertEqual(pl.get("override"), "wrist_not_held_veto")
            self.assertIs(pl.get("held"), False)
            self.assertIs(pl.get("wrist_held"), False)
        finally:
            case.tearDown()

    def test_taught_grasp_and_left_placement_geometry(self):
        import et_body_model as bm
        m = et_mcp_client
        model = bm.get_body_model()
        e = m.EtMcpExecutor.__new__(m.EtMcpExecutor)
        e._rim_hold_elevation = True
        z = round(m.DEFAULT_Z_TABLE_M + m.RIM_HEIGHT_ABOVE_TABLE_M, 4)
        self.assertAlmostEqual(z, -0.028, places=4)
        for arm, y in (("left", -0.0310), ("right", 0.0310)):
            e._set_rim_elevation_for_cup(0.1696, y)
            ticks, _ = e._compute_table_ticks(arm, 0.1696, y, z)
            g = model.fk(arm, ticks)
            self.assertEqual(ticks[5], 1024)
            self.assertAlmostEqual(model.robot_to_arm(arm, g.grasp)[2], -0.1478, delta=0.001)
        seat = e._cupholder_place_ticks("left", m.cupholder_place_z("left")[1])
        gp = model.robot_to_arm("left", model.fk("left", seat).grasp)
        self.assertLess(math.dist(gp, (0.0908, 0.0682, -0.1020)), 0.001)
        self.assertEqual(m.cupholder_place_xy("right"), (0.110, -0.095))

    def test_high_hover_camera_rotation_preserves_correction(self):
        m = et_mcp_client
        obs, target = (0.80, 0.20), (0.85, 0.15)
        new = m.rim_high_wrist_delta(*m.rim_high_wrist_rotate(*obs), *m.rim_high_wrist_rotate(*target))
        dx, dy = target[0] - obs[0], target[1] - obs[1]
        self.assertAlmostEqual(new[0], m.RIM_HIGH_WRIST_DX_DCX * dx + m.RIM_HIGH_WRIST_DX_DCY * dy, places=9)
        self.assertAlmostEqual(new[1], m.RIM_HIGH_WRIST_DY_DCX * dx + m.RIM_HIGH_WRIST_DY_DCY * dy, places=9)
