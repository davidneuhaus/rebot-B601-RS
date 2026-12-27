#!/usr/bin/env python3
"""Unit tests for E.T. MCP v1 System 0/1 Safety Sandbox & Executor."""

import json
import pathlib
import tempfile
import threading
import time
import unittest

import et_mcp_client as et


class TestEtMcpSafetyAndExecutor(unittest.TestCase):
    def setUp(self) -> None:
        self.tmpdir = tempfile.TemporaryDirectory()
        self.audit_path = str(pathlib.Path(self.tmpdir.name) / "audit.jsonl")
        self.adapter = et.SimHardwareAdapter(tick_sleep=0.0)
        self.executor = et.EtMcpExecutor(
            adapter=self.adapter,
            audit_log_path=self.audit_path,
        )

    def tearDown(self) -> None:
        self.tmpdir.cleanup()

    def test_status_reports_voltage_and_wheels_locked(self) -> None:
        out = self.executor.execute_tool("et_status", {})
        self.assertTrue(out["ok"])
        res = out["result"]
        self.assertEqual(res["mode"], "sim")
        self.assertTrue(res["wheels_locked"])
        self.assertTrue(res["voltage_ok"])
        self.assertEqual(res["servos_expected"], 16)

    def test_refuse_not_clip_move_arm(self) -> None:
        # 1. Reach too far (r = 0.35 > 0.235)
        r1 = self.executor.execute_tool("et_move_arm", {"arm": "left", "x": 0.35, "y": 0.0, "z": 0.0})
        self.assertFalse(r1["ok"])
        self.assertIn("0.2505", r1["error"])

        # 2. Reach too close (r = 0.04 < 0.08)
        r2 = self.executor.execute_tool("et_move_arm", {"arm": "right", "x": 0.04, "y": 0.0, "z": 0.0})
        self.assertFalse(r2["ok"])
        self.assertIn("0.08", r2["error"])

        # 3. z out of bounds
        r3 = self.executor.execute_tool("et_move_arm", {"arm": "left", "x": 0.15, "y": 0.0, "z": 0.30})
        self.assertFalse(r3["ok"])
        self.assertIn("0.24", r3["error"])

        # 4. yaw out of bounds (> 75 deg)
        r4 = self.executor.execute_tool("et_move_arm", {"arm": "left", "x": 0.01, "y": 0.16, "z": 0.02})
        self.assertFalse(r4["ok"])
        self.assertIn("75", r4["error"])

        # 5. invalid speed
        r5 = self.executor.execute_tool("et_move_arm", {"arm": "left", "x": 0.16, "y": 0.0, "z": 0.05, "speed": 1.5})
        self.assertFalse(r5["ok"])
        self.assertIn("speed", r5["error"])

        # Zero servo writes must have happened!
        self.assertEqual(self.adapter.write_count, 0)

    def test_valid_move_arm_holds_pose_with_gentle_torque(self) -> None:
        out = self.executor.execute_tool(
            "et_move_arm",
            {"arm": "left", "x": 0.16, "y": 0.02, "z": 0.05, "speed": 0.6},
        )
        self.assertTrue(out["ok"], msg=out)
        self.assertGreater(self.adapter.write_count, 0)
        # Pose is held after the move: torque stays ON with gentle holding limit (reg 48 = 650)
        for jid in range(1, 6):
            self.assertTrue(self.adapter.torque_enabled["left"][jid])
            self.assertEqual(self.adapter.torque_limits["left"][jid], et.HOLD_TORQUE_LIMIT)
        self.assertTrue(out["result"]["holding_pose"])
        self.executor.execute_tool("et_park", {})
        for jid in range(1, 6):
            self.assertFalse(self.adapter.torque_enabled["left"][jid])

    def test_refuse_not_clip_look(self) -> None:
        r1 = self.executor.execute_tool("et_look", {"pan_deg": 60})
        self.assertFalse(r1["ok"])
        self.assertIn("45", r1["error"])

        r2 = self.executor.execute_tool("et_look", {"tilt_deg": -40})
        self.assertFalse(r2["ok"])
        self.assertIn("-25", r2["error"])

        r3 = self.executor.execute_tool("et_look", {"preset": "backwards"})
        self.assertFalse(r3["ok"])

        r4 = self.executor.execute_tool("et_look", {"preset": "center", "pan_deg": 10})
        self.assertFalse(r4["ok"])

        self.assertEqual(self.adapter.write_count, 0)

        # Valid look succeeds
        ok = self.executor.execute_tool("et_look", {"preset": "left", "speed": 0.5})
        self.assertTrue(ok["ok"])
        self.assertEqual(self.adapter.head_pos[7], et.HEAD_PRESETS["left"][0])

    def test_sequence_too_long_rejected(self) -> None:
        steps = [{"tool": "pause", "args": {"seconds": 0.1}} for _ in range(9)]
        out = self.executor.execute_tool("et_run_sequence", {"steps": steps})
        self.assertFalse(out["ok"])
        self.assertIn("8", out["error"])
        self.assertEqual(self.adapter.write_count, 0)

    def test_sequence_all_or_nothing_preflight(self) -> None:
        """Step 0 and Step 1 are valid, Step 2 is out-of-range -> ZERO steps execute."""
        steps = [
            {"tool": "look", "args": {"preset": "left"}},
            {"tool": "move_arm", "args": {"arm": "right", "x": 0.16, "y": 0.0, "z": 0.04}},
            {"tool": "move_arm", "args": {"arm": "left", "x": 0.40, "y": 0.0, "z": 0.0}},  # INVALID!
        ]
        out = self.executor.execute_tool("et_run_sequence", {"steps": steps})
        self.assertFalse(out["ok"])
        self.assertIn("step 2", out["error"])
        # Confirm step 0 (look left) NEVER executed
        self.assertEqual(self.adapter.write_count, 0)
        self.assertEqual(self.adapter.head_pos, et.HEAD_NEUTRAL)
        self.assertEqual(self.adapter.arm_pos["right"], et.ARM_START_POSE)

    def test_voltage_check_blocks_motion(self) -> None:
        self.adapter.voltage["left"] = 9.8
        out = self.executor.execute_tool("et_look", {"preset": "left"})
        self.assertFalse(out["ok"])
        self.assertIn("SOLIX", out["error"])
        self.assertEqual(self.adapter.write_count, 0)

    def test_interruptible_mid_motion_stop(self) -> None:
        slow_adapter = et.SimHardwareAdapter(tick_sleep=0.02)
        slow_exec = et.EtMcpExecutor(adapter=slow_adapter, audit_log_path=self.audit_path)

        # Start a slow multi-step sequence in a background thread
        move_result = {}

        def _run() -> None:
            move_result["out"] = slow_exec.execute_tool(
                "et_run_sequence",
                {
                    "steps": [
                        {"tool": "move_arm", "args": {"arm": "left", "x": 0.18, "y": 0.0, "z": 0.08, "speed": 0.1}},
                        {"tool": "pause", "args": {"seconds": 3.0}},
                    ]
                },
            )

        t = threading.Thread(target=_run)
        t.start()
        time.sleep(0.08)  # let motion begin

        t_stop0 = time.monotonic()
        stop_out = slow_exec.execute_tool("et_stop", {})
        t.join(timeout=2.0)
        elapsed_stop = time.monotonic() - t_stop0

        self.assertTrue(stop_out["ok"])
        self.assertTrue(stop_out["result"]["stopped"])
        self.assertFalse(t.is_alive(), "Motion thread did not terminate promptly after et_stop")
        self.assertLess(elapsed_stop, 0.5, f"Stop took too long: {elapsed_stop:.3f}s")
        self.assertFalse(move_result["out"]["ok"])
        self.assertTrue(move_result["out"].get("result", {}).get("aborted"))
        self.assertGreaterEqual(slow_adapter.zero_wheels_calls, 1)
        # All torques must be off
        for side in ("left", "right"):
            for sid, en in slow_adapter.torque_enabled[side].items():
                self.assertFalse(en, f"{side} servo {sid} still had torque enabled!")

    def test_soft_grip_torque_limit_and_restore(self) -> None:
        sg = self.executor.execute_tool("et_set_gripper", {"arm": "right", "mode": "soft_grip"})
        self.assertTrue(sg["ok"])
        self.assertEqual(sg["result"]["torque_limit_reg48"], 500)
        self.assertEqual(self.adapter.torque_limits["right"][6], 500)
        self.assertGreater(sg["result"]["current_ma"], 0.0)

        op = self.executor.execute_tool("et_set_gripper", {"arm": "right", "mode": "open"})
        self.assertTrue(op["ok"])
        self.assertEqual(op["result"]["torque_limit_reg48"], 1000)
        self.assertEqual(self.adapter.torque_limits["right"][6], 1000)
        self.assertEqual(
            self.adapter.torque_limit_history[-2:],
            [("right", 6, 500), ("right", 6, 1000)],
        )

    def test_actions_park_snap_and_audit_log(self) -> None:
        for act in ("nod", "wave", "rock_paper_scissors", "hold_object", "release_object"):
            res = self.executor.execute_tool("et_run_action", {"action": act, "speed": 1.0})
            self.assertTrue(res["ok"], msg=f"Action {act} failed: {res}")

        pk = self.executor.execute_tool("et_park", {"speed": 0.8})
        self.assertTrue(pk["ok"])
        self.assertEqual(self.adapter.arm_pos["left"], et.ARM_START_POSE)
        self.assertEqual(self.adapter.head_pos, et.HEAD_NEUTRAL)

        sn = self.executor.execute_tool("et_snap", {"camera": "wrist_left"})
        self.assertTrue(sn["ok"])
        self.assertEqual(sn["result"]["camera"], "wrist_left")
        self.assertTrue(sn["result"]["simulated"])

        # Verify JSONL audit log
        lines = pathlib.Path(self.audit_path).read_text(encoding="utf-8").strip().splitlines()
        self.assertGreaterEqual(len(lines), 7)
        for line in lines:
            rec = json.loads(line)
            for field in ("ts_utc", "tool", "args", "ok", "duration_ms", "mode"):
                self.assertIn(field, rec)


if __name__ == "__main__":
    unittest.main(verbosity=2)
