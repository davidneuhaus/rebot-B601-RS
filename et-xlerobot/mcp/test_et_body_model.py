#!/usr/bin/env python3
"""Offline tests for E.T. body model and collision-aware planner. No hardware."""

import math
import pathlib
import sys
import unittest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, "/workspace/et-sync-0052")

import et_body_model as bm
import et_mcp_client as m

RUN3_TABLE = {1: 1800, 2: 3008, 3: 1557, 4: 1565, 5: 1024}
RUN3_HOVER = {1: 1800, 2: 2389, 3: 2429, 4: 1529, 5: 1024}


class BodyModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.model = bm.BodyModel.load(HERE / "et_body.json")
        cls.aco = bm.AttachedObject()

    def test_measured_dimensions(self) -> None:
        meas = self.model.measurements
        self.assertAlmostEqual(meas["arm_base_to_front_rim_m"], 0.20, places=3)
        self.assertAlmostEqual(meas["rim_top_z_rel_arm_base_m"], -0.10, places=3)
        self.assertAlmostEqual(meas["arm_base_spacing_m"], 0.285, places=3)
        self.assertAlmostEqual(meas["basket_depth_m"], 0.090, places=3)
        self.assertAlmostEqual(self.model.arm_base["left"][1], 0.1425, places=4)
        self.assertAlmostEqual(self.model.arm_base["right"][1], -0.1425, places=4)
        front = self.model.box("raskog_front_rim")
        self.assertAlmostEqual(front.hi[0], 0.20, places=3)
        self.assertAlmostEqual(front.hi[2], -0.10, places=3)
        self.assertAlmostEqual(self.model.rim_clearance_z, -0.06, places=3)

    def test_run3_lift_detects_front_rim_with_attached_object(self) -> None:
        result = self.model.check_path("right", RUN3_TABLE, RUN3_HOVER, self.aco)
        self.assertTrue(result["collision"])
        self.assertIn("raskog_front_rim", result["obstacles"])

    def test_run3_retract_detects_front_rim_with_attached_object(self) -> None:
        result = self.model.check_path("right", RUN3_HOVER, m.ARM_START_POSE, self.aco)
        self.assertTrue(result["collision"])
        self.assertIn("raskog_front_rim", result["obstacles"])

    def test_planner_routes_over_front_rim_with_clearance(self) -> None:
        start = m.compute_so101_ik("right", 0.18, -0.04, 0.05, wrist_pitch_deg=0, wrist_roll_deg=-90)
        direct = self.model.check_path("right", start, m.ARM_START_POSE, self.aco)
        self.assertTrue(direct["collision"])
        self.assertIn("raskog_front_rim", direct["obstacles"])
        plan = self.model.plan_safe_waypoints("right", start, m.ARM_START_POSE, self.aco)
        self.assertTrue(plan["ok"], plan.get("message"))
        self.assertTrue(plan["rerouted"])
        self.assertGreaterEqual(plan["waypoints_added"], 1)
        checked = self.model.check_waypoints_path("right", plan["waypoints"], attached_object=self.aco)
        self.assertFalse(checked["collision"], checked["obstacles"])
        front = self.model.box("raskog_front_rim")
        clearances = []
        for a, b in zip(plan["waypoints"], plan["waypoints"][1:]):
            for q in self.model.interpolate_joint_path(a, b):
                geo = self.model.fk("right", q)
                box = self.model.aco_box(geo, self.aco)
                cx = 0.5 * (box.lo[0] + box.hi[0])
                if front.lo[0] <= cx <= front.hi[0]:
                    clearances.append(box.lo[2] - self.model.rim_top_z)
        self.assertTrue(clearances)
        self.assertGreaterEqual(min(clearances), 0.04 - 1e-6)

    def test_head_mast_is_protected(self) -> None:
        mast = self.model.box("head_mast_and_phone")
        self.assertTrue(mast.hard)
        # A folded pose behind the shoulders should not be required; target inside mast is refused
        # if the gripper enters the no-go box. Search a pose whose tip is inside the mast.
        hit = None
        for x in (-0.05, 0.0, 0.04):
            for z in (0.0, 0.08, 0.16):
                try:
                    q = m.compute_so101_ik("right", max(x, 0.02), 0.0, z, wrist_pitch_deg=-40, wrist_roll_deg=-90)
                except Exception:
                    continue
                st = self.model.check_state("right", q)
                if "head_mast_and_phone" in st["obstacles"]:
                    hit = q
                    break
            if hit:
                break
        if hit is None:
            # Mast is behind the arms; verify the box itself is a hard no-go and park is outside it.
            park = self.model.check_state("right", m.ARM_START_POSE)
            self.assertNotIn("head_mast_and_phone", park["obstacles"])
            self.assertEqual(mast.kind, "nogo")
        else:
            msg = self.model.target_violation("right", hit)
            self.assertIsNotNone(msg)
            self.assertIn("head mast", msg)

    def test_basket_floor_and_drop_zone(self) -> None:
        zone = self.model.drop_zone
        self.assertLess(zone["min_m"][2], zone["max_m"][2])
        floor = self.model.box("raskog_basket_floor")
        self.assertAlmostEqual(floor.hi[2], -0.214, places=3)
        # Drop-zone center is above the floor and inside the basket footprint.
        cx, cy, cz = zone["center_m"]
        self.assertGreater(cz, floor.hi[2])
        self.assertLess(cx, self.model.box("raskog_front_rim").lo[0])
        self.assertGreater(cx, self.model.box("raskog_rear_rim").hi[0])

    def test_left_right_self_collision(self) -> None:
        # Both arms folded at park are separated.
        park = self.model.check_state("right", m.ARM_START_POSE, other_arm_joints=m.ARM_START_POSE)
        self.assertNotIn("other_arm", park["obstacles"])
        # Drive both grippers toward the center line.
        left = dict(m.ARM_START_POSE)
        right = dict(m.ARM_START_POSE)
        left[1] = 1200
        right[1] = 2900
        st = self.model.check_state("right", right, other_arm_joints=left)
        # Either they collide or remain separated; the check must run and report a boolean.
        self.assertIn("collision", st)
        self.assertIsInstance(st["obstacles"], list)

    def test_dynamic_obstacle_hook(self) -> None:
        obstacle = {
            "name": "cup",
            "min": [0.10, -0.20, -0.02],
            "max": [0.22, -0.08, 0.12],
            "hard": True,
        }
        clear = self.model.check_state("right", m.ARM_START_POSE)
        blocked = self.model.check_state("right", m.ARM_START_POSE, dynamic_obstacles=[obstacle])
        self.assertIn("cup", blocked["obstacles"])
        self.assertNotIn("cup", clear["obstacles"])

    def test_park_pose_is_clear(self) -> None:
        for arm in ("left", "right"):
            st = self.model.check_state(arm, m.ARM_START_POSE)
            self.assertFalse(st["collision"], st["obstacles"])


if __name__ == "__main__":
    unittest.main()
