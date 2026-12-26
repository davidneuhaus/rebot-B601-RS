#!/usr/bin/env python3
"""Sim tests for the MCP sign fixes (head pan, calibrated IK) and pose-hold watchdog.

Runs the real et_bridge.py BridgeHardwareAdapter/BridgeMcpExecutor against the
simulated Feetech buses (et_bridge --sim). No physical servo is touched.
"""

import math
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import et_mcp_client as et  # noqa: E402
import et_bridge  # noqa: E402


def make_bridge_executor():
    ctrl = et_bridge.ETRobotController(sim=True)
    adapter, executor, _client = et_bridge._build_mcp_client(ctrl, "wss://127.0.0.1:9/unused", "dummy")
    executor.audit_log_path = os.path.join(tempfile.mkdtemp(), "audit.jsonl")
    return ctrl, adapter, executor


class TestSignsAndIK(unittest.TestCase):
    def setUp(self):
        self.adapter = et.SimHardwareAdapter(tick_sleep=0.0)
        self.ex = et.EtMcpExecutor(self.adapter, audit_log_path=os.path.join(tempfile.mkdtemp(), "a.jsonl"))

    def test_head_pan_presets_and_degrees(self):
        self.assertEqual(et.HEAD_PRESETS["left"], (1528, 1850))
        self.assertEqual(et.HEAD_PRESETS["right"], (2568, 1850))
        self.assertEqual(et.HEAD_PRESETS["up"], (2048, 1680))
        self.assertEqual(et.HEAD_PRESETS["down"], (2048, 2050))
        self.assertLess(et.HEAD_PRESETS["left"][0], 2048)
        self.assertGreater(et.HEAD_PRESETS["right"][0], 2048)
        self.assertLess(et.HEAD_PRESETS["up"][1], 1850)
        self.assertGreater(et.HEAD_PRESETS["down"][1], 1850)
        for preset, sid, cmp in (("left", 7, "lt"), ("right", 7, "gt"), ("up", 8, "lt"), ("down", 8, "gt")):
            out = self.ex.execute_tool("et_look", {"preset": preset})
            self.assertTrue(out["ok"], out)
            v = self.adapter.head_pos[sid]
            self.assertTrue(v < 2048 if (cmp == "lt" and sid == 7) else True)
            if sid == 7:
                self.assertEqual(v, et.HEAD_PRESETS[preset][0])
            else:
                self.assertEqual(v, et.HEAD_PRESETS[preset][1])
        # pan_deg: + = left (lower ticks), - = right (higher ticks)
        self.assertLess(et.validate_head_target({"pan_deg": 20})[0][7], 2048)
        self.assertGreater(et.validate_head_target({"pan_deg": -20})[0][7], 2048)
        # tilt_deg: + = up (lower ticks)
        self.assertLess(et.validate_head_target({"tilt_deg": 15})[0][8], 1850)
        self.assertGreater(et.validate_head_target({"tilt_deg": -15})[0][8], 1850)

    def test_ik_matches_quest_calibrated_mapping(self):
        import importlib.util
        qpath = "/workspace/et-quest/et_quest_teleop.py"
        if not os.path.exists(qpath):
            self.skipTest("quest teleop not on this machine")
        spec = importlib.util.spec_from_file_location("q", qpath)
        q = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(q)
        T = 4096.0 / (2.0 * math.pi)
        for x, y, z in [(0.14, 0, 0.05), (0.12, 0.12, 0.12), (0.12, -0.12, 0.12), (0.08, 0.08, 0.18),
                        (0.12, 0.12, 0.08), (0.12, -0.12, 0.08), (0.1, 0, 0), (0.18, -0.05, 0.02)]:
            t1, t2 = q.SO101_IK.inverse_kinematics(math.hypot(x, y), z)
            exp = {
                1: round(2048 + q.ARM_SIGNS["left"]["yaw"] * math.atan2(y, x) * T),
                2: round(840 + q.ARM_SIGNS["left"]["j2"] * (t1 - q.SO101_THETA1_HOME) * T),
                3: round(3052 + q.ARM_SIGNS["left"]["j3"] * (t2 - q.SO101_THETA2_HOME) * T),
            }
            got = et.compute_so101_ik("left", x, y, z)
            for j in (1, 2, 3):
                self.assertLessEqual(abs(got[j] - exp[j]), 1, f"{(x, y, z)} J{j}: {got[j]} vs quest {exp[j]}")

    def test_ik_directions(self):
        low = et.compute_so101_ik("right", 0.14, 0, -0.02)
        mid = et.compute_so101_ik("right", 0.14, 0, 0.05)
        high = et.compute_so101_ik("right", 0.14, 0, 0.12)
        # Forward reach: larger x extends (J3 decreases = unfolds) from ready-ish range
        near = et.compute_so101_ik("left", 0.10, 0, 0.05)
        far = et.compute_so101_ik("left", 0.18, 0, 0.05)
        self.assertLess(far[3], near[3], "larger forward x must unfold J3 (decrease)")
        left = et.compute_so101_ik("left", 0.12, 0.12, 0.08)
        right = et.compute_so101_ik("right", 0.12, -0.12, 0.08)
        self.assertGreater(left[1], 2048)
        self.assertLess(right[1], 2048)
        for j in (2, 3, 4, 5):
            self.assertEqual(left[j], right[j])
        for t in (low, mid, high, left, right):
            for j, v in t.items():
                lo, hi = et.JOINT_LIMITS[j]
                self.assertTrue(lo <= v <= hi, f"J{j}={v} outside [{lo},{hi}]")
        # Raising the gripper: elbow unfolds (J3 decreases) as z increases
        self.assertLess(high[3], mid[3])
        self.assertLess(mid[3], low[3])


class TestPoseHold(unittest.TestCase):
    def setUp(self):
        self.ctrl, self.adapter, self.ex = make_bridge_executor()

    def torque(self, side, sid):
        bus = self.ctrl.left if side == "left" else self.ctrl.right
        return bool(bus.sim_torque.get(sid, 0))

    def limit(self, side, sid):
        bus = self.ctrl.left if side == "left" else self.ctrl.right
        return bus.sim_limit.get(sid, 1000)

    def sequence(self):
        return self.ex.execute_tool("et_run_sequence", {"steps": [
            {"tool": "move_arm", "args": {"arm": "left", "x": 0.12, "y": 0.12, "z": 0.08}},
            {"tool": "move_arm", "args": {"arm": "right", "x": 0.12, "y": -0.12, "z": 0.08}},
            {"tool": "look", "args": {"preset": "up"}},
        ]})

    def assert_all_off(self):
        for sid in range(1, 9):
            self.assertFalse(self.torque("left", sid), f"left {sid} torque still on")
        for sid in (1, 2, 3, 4, 5, 6):
            self.assertFalse(self.torque("right", sid), f"right {sid} torque still on")

    def test_sequence_holds_all_moved_servos(self):
        out = self.sequence()
        self.assertTrue(out["ok"], out)
        for sid in range(1, 6):
            self.assertTrue(self.torque("left", sid), f"left arm J{sid} dropped")
            self.assertTrue(self.torque("right", sid), f"right arm J{sid} dropped")
        for sid in (7, 8):
            self.assertTrue(self.torque("left", sid), f"head {sid} dropped")
        self.assertEqual(self.limit("left", 2), 650)
        self.assertEqual(self.limit("right", 2), 650)
        self.assertEqual(self.ctrl.left.sim_pos[8], 1680)
        self.assertIsNotNone(self.ex._watchdog_timer)
        # gripper must not drop arm torque, and keeps its soft limit
        g = self.ex.execute_tool("et_set_gripper", {"arm": "right", "mode": "soft_grip"})
        self.assertTrue(g["ok"], g)
        self.assertEqual(self.limit("right", 6), 380)
        for sid in range(1, 6):
            self.assertTrue(self.torque("right", sid))
            self.assertTrue(self.torque("left", sid))
        # park releases everything
        pk = self.ex.execute_tool("et_park", {})
        self.assertTrue(pk["ok"], pk)
        self.assert_all_off()
        self.assertIsNone(self.ex._watchdog_timer)

    def test_stop_releases(self):
        self.assertTrue(self.sequence()["ok"])
        st = self.ex.execute_tool("et_stop", {})
        self.assertTrue(st["ok"])
        self.assert_all_off()
        self.assertIsNone(self.ex._watchdog_timer)

    def test_watchdog_auto_parks(self):
        self.ex.hold_timeout_sec = 0.4
        self.assertTrue(self.sequence()["ok"])
        self.assertTrue(self.torque("left", 2))
        time.sleep(1.2)
        self.assert_all_off()
        self.assertFalse(self.ex._holding_pose)
        self.assertFalse(self.ctrl._busy)

    def test_refusal_keeps_hold(self):
        self.assertTrue(self.sequence()["ok"])
        bad = self.ex.execute_tool("et_move_arm", {"arm": "left", "x": 0.4, "y": 0, "z": 0})
        self.assertFalse(bad["ok"])
        self.assertTrue(self.torque("left", 2))
        self.assertIsNotNone(self.ex._watchdog_timer)
        self.ex.execute_tool("et_stop", {})


if __name__ == "__main__":
    unittest.main(verbosity=2)
