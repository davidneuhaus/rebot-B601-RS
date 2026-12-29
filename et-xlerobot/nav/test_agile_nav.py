#!/usr/bin/env python3
"""Comprehensive tests for agile E.T. navigation, dynamic replanning, home departure/docking,
doorway centering, and stale-pose recovery (pure stdlib unittest)."""
import json
import math
import os
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for extra in ("/workspace/doorway-fix/work", "/workspace/doorway-fix/work/phase2"):
    if os.path.isdir(extra) and extra not in sys.path:
        sys.path.insert(0, extra)

import et_nav
import et_floor_guard as fg
from test_continuous_nav import DiffDriveSim, build_two_room_map
from test_phase2_nav import simulate_scan

REAL_FM_PATH = os.path.join(HERE, "et_floor_map.json")


def _box_walls(cx, cy, half_w, half_h):
    """4 line segments forming a rectangular obstacle box."""
    x0, x1 = cx - half_w, cx + half_w
    y0, y1 = cy - half_h, cy + half_h
    return [
        (x0, y0, x1, y0),
        (x1, y0, x1, y1),
        (x1, y1, x0, y1),
        (x0, y1, x0, y0),
    ]


class AgileNavTests(unittest.TestCase):
    def test_1_dynamic_obstacle_layer_decay_and_ray_clear(self):
        fm = et_nav.FloorMap()
        fm.integrate_scan([[0.0, 2.5, 200], [90.0, 2.5, 200], [180.0, 2.5, 200], [270.0, 2.5, 200]], 0.0, 0.0, 0.0)
        layer = et_nav.DynamicObstacleLayer(fm, ttl_s=60.0)
        layer.add_obstacle_world(1.0, 0.0, 0.15, now=100.0, source="lidar")
        self.assertGreater(len(layer.cells), 0)
        # Still alive at t=150
        layer.prune(150.0)
        self.assertGreater(len(layer.cells), 0)
        # LiDAR ray shooting straight through (1.0, 0.0) to 2.2 m clears the obstacle
        layer.update_from_lidar([[0.0, 2.2, 200]], 0.0, 0.0, 0.0, now=151.0)
        # Center cell (20, 0) should be cleared
        self.assertNotIn(layer._w2g(1.0, 0.0), layer.cells)
        # Add again and verify TTL decay
        layer.add_obstacle_world(1.0, 0.5, 0.15, now=200.0, source="camera")
        layer.prune(261.0)
        self.assertEqual(len(layer.cells), 0)

    def test_2_lidar_obstacle_replan_and_arrive(self):
        """Inject a physical box directly on the straight path (1.8, 0.7) -> home (0,0);
        E.T. must detect it via LiDAR, replan around it, and arrive at home."""
        walls, mg_path, fm_path, fm = build_two_room_map()
        # Place a 0.36 m x 0.36 m obstacle box at (0.95, 0.35) right on the path
        obs_box = _box_walls(0.95, 0.35, 0.18, 0.18)
        live_walls = list(walls) + obs_box
        sim = DiffDriveSim(1.8, 0.7, 170.0, drift_bias=0.02)

        def loc(wp_name, prior_pose=None):
            scan = simulate_scan(live_walls, sim.x, sim.y, sim.yaw_deg)
            et_nav._LAST_LIVE_SCAN["points"] = scan
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )

        def corr_scan():
            return simulate_scan(live_walls, sim.x, sim.y, sim.yaw_deg)

        def lidar_guard(direction):
            scan = simulate_scan(live_walls, sim.x, sim.y, sim.yaw_deg)
            center = 0.0 if direction == "forward" else 180.0
            mins = [d for (a, d, *_) in scan if abs(((a - center + 180) % 360) - 180) <= 22.0 and d >= 0.18]
            m = min(mins) if mins else 9.0
            if m < 0.30:
                return {"state": "blocked", "min_m": round(m, 3), "stop_m": 0.30, "reason": "obstacle"}
            return {"state": "clear", "min_m": round(m, 3), "stop_m": 0.30}

        res = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim.set_wheels,
            stop_wheels_fn=sim.stop_wheels,
            prepare_wheels_fn=sim.prepare_wheels,
            lidar_guard_fn=lidar_guard,
            corridor_scan_fn=corr_scan,
            waypoint="home",
            pos_tol_m=0.08,
            yaw_tol_deg=8.0,
            wall_timeout_s=95.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc,
            sleep_fn=sim.sleep,
            clock_fn=sim.clock,
        )
        print(f"  [SIM LiDAR replan] arrived={res['arrived']} stopped_by={res['stopped_by']} replans={res['replans_count']} elapsed={res['elapsed_s']}s final=({sim.x:.2f},{sim.y:.2f})")
        self.assertTrue(res["arrived"], res)
        self.assertGreaterEqual(res["replans_count"], 1, "Expected at least 1 replan around injected box")

    def test_3_camera_obstacle_replan_and_arrive(self):
        """Inject a virtual floor obstacle visible only to the camera around (1.0, 0.35);
        E.T. must project it, replan around it, and arrive."""
        walls, mg_path, fm_path, fm = build_two_room_map()
        sim = DiffDriveSim(1.8, 0.7, 170.0, drift_bias=0.0)
        obs_x, obs_y = 1.0, 0.38

        class FakeCamLive:
            def __init__(self):
                self._fg_mod = fg
                self.guard = fg.FloorGuard()
            def decide(self, guard_dir="forward", near_home=False, goal_dist_m=None):
                if guard_dir != "forward":
                    return {"action": "none", "signal": "floor_clear"}
                dx, dy = obs_x - sim.x, obs_y - sim.y
                d = math.hypot(dx, dy)
                bearing = et_nav.normalize_deg(math.degrees(math.atan2(dy, dx)) - sim.yaw_deg)
                if d <= 0.70 and abs(bearing) <= 22.0:
                    return {
                        "action": "stop",
                        "signal": "stop",
                        "nearest_m": round(d, 2),
                        "reason": "camera_floor_obstacle",
                        "obstacles": [{"lane": "center", "side": "center", "distance_m": round(d, 2), "center_x": 0.5}],
                    }
                return {"action": "none", "signal": "floor_clear"}
            def summary(self):
                return {"enabled": True, "source": "sim_cam"}

        def loc(wp_name, prior_pose=None):
            scan = simulate_scan(walls, sim.x, sim.y, sim.yaw_deg)
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )

        res = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim.set_wheels,
            stop_wheels_fn=sim.stop_wheels,
            prepare_wheels_fn=sim.prepare_wheels,
            lidar_guard_fn=lambda d: {"state": "clear", "min_m": 1.5, "stop_m": 0.30},
            waypoint="home",
            pos_tol_m=0.08,
            yaw_tol_deg=8.0,
            wall_timeout_s=95.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc,
            sleep_fn=sim.sleep,
            clock_fn=sim.clock,
            floor_guard=FakeCamLive(),
        )
        print(f"  [SIM Camera replan] arrived={res['arrived']} replans={res['replans_count']} elapsed={res['elapsed_s']}s")
        self.assertTrue(res["arrived"], res)
        self.assertGreaterEqual(res["replans_count"], 1)
        self.assertEqual(res["replans"][0]["trigger"], "camera_floor_obstacle")

    def test_4_sealed_doorway_returns_german_no_path(self):
        """Completely seal the doorway between rooms -> replan fails with 'Kein Weg frei'."""
        walls, mg_path, fm_path, fm = build_two_room_map()
        # Add a solid wall blocking the doorway across x=2.5, y in [-0.7, 0.7]
        seal = [(2.5, -0.7, 2.5, 0.7), (2.4, -0.7, 2.4, 0.7)]
        live_walls = list(walls) + seal
        # Start in room 2 at (3.5, 0.0) heading toward home (0, 0)
        sim = DiffDriveSim(3.5, 0.0, 180.0, drift_bias=0.0)

        def loc(wp_name, prior_pose=None):
            scan = simulate_scan(live_walls, sim.x, sim.y, sim.yaw_deg)
            et_nav._LAST_LIVE_SCAN["points"] = scan
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )

        res = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim.set_wheels,
            stop_wheels_fn=sim.stop_wheels,
            prepare_wheels_fn=sim.prepare_wheels,
            lidar_guard_fn=lambda d: {"state": "clear", "min_m": 1.5, "stop_m": 0.30},
            corridor_scan_fn=lambda: simulate_scan(live_walls, sim.x, sim.y, sim.yaw_deg),
            waypoint="home",
            wall_timeout_s=40.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc,
            sleep_fn=sim.sleep,
            clock_fn=sim.clock,
        )
        print(f"  [SIM No-path] arrived={res['arrived']} no_path={res.get('no_path')} reason_de={res.get('reason_de')}")
        self.assertFalse(res["arrived"])
        self.assertIn("Kein Weg frei", str(res.get("reason_de") or ""))

    def test_5_home_docking_allows_glass_wall_to_15cm(self):
        """Approaching home with a glass wall at 0.28 m ahead must park cleanly;
        an obstacle at 0.11 m must STILL stop."""
        walls, mg_path, fm_path, fm = build_two_room_map()
        sim = DiffDriveSim(0.45, 0.0, 180.0, drift_bias=0.0)

        def loc(wp_name, prior_pose=None):
            scan = simulate_scan(walls, sim.x, sim.y, sim.yaw_deg)
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )

        # Simulated glass wall at 0.28 m straight ahead during docking
        def glass_wall_guard(direction):
            if direction == "forward":
                return {"state": "blocked", "min_m": 0.28, "stop_m": 0.30, "reason": "glass_wall"}
            return {"state": "clear", "min_m": 1.2, "stop_m": 0.30}

        # Synthetic corridor scan with a wall at x=0.28 m in front
        glass_scan = [[0.0, 0.28, 200], [5.0, 0.28, 200], [-5.0, 0.28, 200]]

        res = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim.set_wheels,
            stop_wheels_fn=sim.stop_wheels,
            prepare_wheels_fn=sim.prepare_wheels,
            lidar_guard_fn=glass_wall_guard,
            corridor_scan_fn=lambda: glass_scan,
            waypoint="home",
            pos_tol_m=0.07,
            yaw_tol_deg=8.0,
            wall_timeout_s=30.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc,
            sleep_fn=sim.sleep,
            clock_fn=sim.clock,
            enable_replanning=False,
        )
        print(f"  [SIM Home dock 28cm] arrived={res['arrived']} stopped_by={res['stopped_by']}")
        self.assertTrue(res["arrived"], res)

        # Too close (0.11 m < 0.15 m) must STILL stop!
        sim2 = DiffDriveSim(0.45, 0.0, 180.0, drift_bias=0.0)
        def loc2(wp_name, prior_pose=None):
            scan = simulate_scan(walls, sim2.x, sim2.y, sim2.yaw_deg)
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )
        res2 = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim2.set_wheels,
            stop_wheels_fn=sim2.stop_wheels,
            prepare_wheels_fn=sim2.prepare_wheels,
            lidar_guard_fn=lambda d: {"state": "blocked", "min_m": 0.11, "stop_m": 0.30, "reason": "too_close"},
            waypoint="home",
            wall_timeout_s=10.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc2,
            sleep_fn=sim2.sleep,
            clock_fn=sim2.clock,
            enable_replanning=False,
        )
        self.assertFalse(res2["arrived"])
        self.assertEqual(res2["stopped_by"], "lidar_collision_stop")

    def test_6_real_map_home_departure_and_kitchen_doorway_and_pngs(self):
        if not os.path.exists(REAL_FM_PATH):
            self.skipTest("Real 38cm floor map not present")
        fm = et_nav.FloorMap.load(REAL_FM_PATH)
        plan = et_nav.plan_path_astar(fm, (0.0, 0.0), (2.979, 4.667))
        self.assertTrue(plan["ok"], plan)
        self.assertIn("home_departure_xy", plan)
        dep = plan["home_departure_xy"]
        self.assertGreater(dep[0], 0.45, f"Expected straight-out +x departure, got {dep}")
        self.assertLess(abs(dep[1]), 0.25, f"Expected small y during straight departure, got {dep}")
        # Verify kitchen doorway shifted +0.10 m in x (around 3.325)
        k_doors = [d for d in (plan.get("doorway_centers") or []) if d["passage_center"][0] > 2.9]
        self.assertTrue(k_doors, plan.get("doorway_centers"))
        self.assertAlmostEqual(k_doors[0]["passage_center"][0], 3.325, delta=0.05)
        print(f"  [Real 38cm map] home_departure_xy={dep} kitchen_doorway={k_doors[0]['passage_center']} len={plan['total_length_m']}m min_clr={plan['min_clearance_m']}m")

        # Render verification PNG
        png_path = os.path.join(HERE, "verify_home_departure_and_doorway.png")
        et_nav.render_floor_map_png(
            fm,
            out_path=png_path,
            waypoints={"home": {"pose": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 0.0}},
                       "kueche": {"pose": {"x_m": 2.979, "y_m": 4.667, "yaw_deg": 73.5}}},
            path_waypoints=plan["waypoints"],
            robot_pose=(0.0, 0.0, 0.0),
        )
        self.assertTrue(os.path.exists(png_path) and os.path.getsize(png_path) > 1000)

    def test_7_doorway_lidar_centering(self):
        # Closer to left wall (0.35 m) than right wall (0.55 m) -> steer right (negative deg)
        pts_left_close = [[90.0, 0.35, 200], [-90.0, 0.55, 200]]
        c1 = et_nav.doorway_lidar_centering(pts_left_close)
        self.assertIsNotNone(c1)
        self.assertLess(c1["steer_deg"], -2.0)
        # Closer to right wall (0.35 m) than left wall (0.55 m) -> steer left (positive deg)
        pts_right_close = [[90.0, 0.55, 200], [-90.0, 0.35, 200]]
        c2 = et_nav.doorway_lidar_centering(pts_right_close)
        self.assertIsNotNone(c2)
        self.assertGreater(c2["steer_deg"], 2.0)

    def test_8_stale_pose_reset_override_and_home_snap(self):
        walls, mg_path, fm_path, fm = build_two_room_map()
        tmp_pose = os.path.join(tempfile.mkdtemp(), "last_pose.json")
        old_env = os.environ.get("ET_LAST_POSE_PATH")
        os.environ["ET_LAST_POSE_PATH"] = tmp_pose
        try:
            # (a) Deleting file clears in-memory copy
            et_nav.save_last_pose(1.5, 0.5, 45.0, 0.9)
            self.assertIsNotNone(et_nav.load_last_pose())
            os.remove(tmp_pose)
            self.assertIsNone(et_nav.load_last_pose())

            # (b) Stale saved pose in room 1 while robot was carried to room 2 (3.5, 0.3, 15 deg)
            et_nav.save_last_pose(0.2, 0.1, 0.0, 0.92)
            live_scan = simulate_scan(walls, 3.5, 0.3, 15.0)
            loc = et_nav.localize_against_waypoint(
                reference="home",
                map_graph_path=mg_path,
                floor_map_path=fm_path,
                live_pts_override=live_scan,
                second_scan_fn=lambda: simulate_scan(walls, 3.5, 0.3, 15.0),
                global_double_check=True,
            )
            print(f"  [Stale override] pose=({loc['robot_x_m']:.2f},{loc['robot_y_m']:.2f},{loc['robot_yaw_deg']:.1f}) overridden={loc.get('saved_pose_overridden')} conf={loc['confidence']:.2f}")
            self.assertLess(math.hypot(loc["robot_x_m"] - 3.5, loc["robot_y_m"] - 0.3), 0.25, loc)
            self.assertTrue(loc.get("saved_pose_overridden"), loc)

            # (c) Carried back onto home (0,0,0) while saved pose is still in room 2 -> snaps to home!
            et_nav.save_last_pose(3.5, 0.3, 15.0, 0.90)
            home_scan = simulate_scan(walls, 0.0, 0.0, 0.0)
            loc_h = et_nav.localize_against_waypoint(
                reference="home",
                map_graph_path=mg_path,
                floor_map_path=fm_path,
                live_pts_override=home_scan,
                second_scan_fn=lambda: simulate_scan(walls, 0.0, 0.0, 0.0),
                global_double_check=True,
            )
            print(f"  [Home direct snap] pose=({loc_h['robot_x_m']:.2f},{loc_h['robot_y_m']:.2f},{loc_h['robot_yaw_deg']:.1f}) snap={loc_h.get('home_direct_snap')}")
            self.assertLess(math.hypot(loc_h["robot_x_m"], loc_h["robot_y_m"]), 0.15, loc_h)
            self.assertTrue(loc_h.get("home_direct_snap") or loc_h.get("saved_pose_overridden"), loc_h)
        finally:
            if old_env is None:
                os.environ.pop("ET_LAST_POSE_PATH", None)
            else:
                os.environ["ET_LAST_POSE_PATH"] = old_env


    def test_9_repeated_same_obstacle_consumes_at_most_one_replan(self):
        """Re-detection of the same obstacle while the robot moves (creeping detection,
        as in the live runs: obstacle ~0.2 m right of E.T. moving along with it) must
        consume at most one counted replan."""
        fm = et_nav.FloorMap()
        layer = et_nav.DynamicObstacleLayer(fm)
        # live run 2 detections
        dets = [(1.525, 2.675), (1.675, 2.625), (1.675, 2.575), (1.775, 2.625), (1.825, 2.675)]
        ids = set()
        for d in dets:
            ids.add(id(layer.cluster_for(*d)))
        self.assertEqual(len(ids), 1, layer.clusters)
        # live run 1 detections
        layer2 = et_nav.DynamicObstacleLayer(fm)
        ids2 = set(id(layer2.cluster_for(*d)) for d in
                   [(0.375, 1.025), (0.425, 1.075), (0.475, 1.125), (0.475, 1.175), (0.525, 1.275)])
        self.assertEqual(len(ids2), 1, layer2.clusters)
        # a genuinely different obstacle far away is a new cluster
        layer.cluster_for(3.0, 3.0)
        self.assertEqual(len(layer.clusters), 2)

        # End-to-end: drive with a phantom self-hit on the right side (~0.19-0.22 m at -89 deg)
        walls, mg_path, fm_path, fm = build_two_room_map()
        sim = DiffDriveSim(1.8, 0.7, 170.0, drift_bias=0.0)

        def with_self_hit(scan):
            return list(scan) + [[-89.0, 0.215, 150], [-88.6, 0.218, 150]]

        def loc(wp_name, prior_pose=None):
            scan = simulate_scan(walls, sim.x, sim.y, sim.yaw_deg)
            et_nav._LAST_LIVE_SCAN["points"] = scan
            return et_nav.localize_on_floor_map(
                scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                fast_track=(prior_pose is not None),
            )

        res = et_nav.go_to_waypoint_continuous(
            set_wheels_fn=sim.set_wheels,
            stop_wheels_fn=sim.stop_wheels,
            prepare_wheels_fn=sim.prepare_wheels,
            lidar_guard_fn=lambda d: {"state": "clear", "min_m": 1.5, "stop_m": 0.30},
            corridor_scan_fn=lambda: with_self_hit(simulate_scan(walls, sim.x, sim.y, sim.yaw_deg)),
            waypoint="home",
            pos_tol_m=0.08,
            yaw_tol_deg=8.0,
            wall_timeout_s=95.0,
            map_graph_path=mg_path,
            floor_map_path=fm_path,
            localize_fn=loc,
            sleep_fn=sim.sleep,
            clock_fn=sim.clock,
        )
        print(f"  [SIM self-hit] arrived={res['arrived']} stopped_by={res['stopped_by']} replans={res['replans_count']} uncounted={len(res.get('replans_uncounted') or [])}")
        self.assertLessEqual(res["replans_count"], 1, res.get("replans"))
        corner = [t for t in res.get("trace", []) if t.get("action") == "corridor_steer"
                  and (t.get("corridor") or {}).get("reason") in ("corner_right", "corner_left")]
        self.assertEqual(corner, [], corner[:3])
        self.assertTrue(res["arrived"], res)

    def test_10_corridor_ignores_near_axle_self_hit_and_side_wall(self):
        # leaked self reflection on the right at ~-89 deg, 0.215 m -> x ~0.004
        res = et_nav.footprint_corridor_check([[-89.0, 0.215], [0.0, 1.5]])
        self.assertEqual(res["state"], "clear", res)
        # side wall alongside on the left, slightly behind the axle, plus right self hit
        pts = [[95.0, 0.318], [97.0, 0.318], [96.0, 0.318], [-89.0, 0.215]]
        res = et_nav.footprint_corridor_check(pts)
        self.assertNotEqual(res["state"], "blocked", res)
        self.assertNotIn(res.get("reason"), ("corner_right", "corner_left"), res)
        # real obstacle ahead still blocks
        res = et_nav.footprint_corridor_check([[5.0, 0.30], [-5.0, 0.30]])
        self.assertEqual(res["state"], "blocked")

    def test_11_near_wall_escape_decision(self):
        # wall on the left at 0.32 m, rear free -> reverse
        pts = [[a, 0.32] for a in range(60, 120, 3)] + [[0.0, 1.5], [180.0, 1.2]]
        d = et_nav.near_wall_escape_decision(pts)
        self.assertIsNotNone(d)
        self.assertEqual(d["close_side"], "left")
        self.assertEqual(d["action"], "reverse")
        # rear blocked -> rotate away (to the right, negative)
        pts = [[a, 0.32] for a in range(60, 120, 3)] + [[0.0, 1.5], [180.0, 0.25]]
        d = et_nav.near_wall_escape_decision(pts)
        self.assertEqual(d["action"], "rotate_away")
        self.assertLess(d["turn_deg"], 0.0)
        # free surroundings -> no escape
        pts = [[a, 1.2] for a in range(-180, 180, 5)]
        self.assertIsNone(et_nav.near_wall_escape_decision(pts))


    def test_12_doorway_centering_ignores_self_hits_and_configured_near_masks(self):
        from unittest import mock

        walls = [[90.0, 0.45], [-80.0, 0.45 / math.sin(math.radians(80.0))]]
        baseline = et_nav.doorway_lidar_centering(walls)
        self.assertIsNotNone(baseline)
        self.assertEqual(baseline["steer_deg"], 0.0)

        # Load the near masks from a config file, as on the robot.
        with tempfile.TemporaryDirectory() as tmp:
            cfg = os.path.join(tmp, ".et_lidar_config.json")
            with open(cfg, "w", encoding="utf-8") as fh:
                json.dump({"masked_near_sectors": [[94.0, 102.0, 0.23]]}, fh)
            with mock.patch("os.path.expanduser", return_value=cfg):
                configured = et_nav._load_masked_near_sectors()

        with mock.patch.dict(et_nav._MASKED_NEAR_CACHE, {"v": configured}):
            for ang, dist in [(-89.0, 0.233), (-89.0, 0.24), (-89.0, 0.246),
                              (-96.0, 0.28), (-86.0, 0.28), (271.0, 0.24), (98.0, 0.225)]:
                hits = [[ang, dist]]
                self.assertEqual(et_nav.doorway_lidar_centering(walls + hits), baseline)
                self.assertIsNone(et_nav.near_wall_escape_decision(hits))

            # Without an actual right-hand wall, do not use the reflection to steer.
            self.assertIsNone(et_nav.doorway_lidar_centering([[90.0, 0.45], [-89.0, 0.24]]))

            # Genuine close measurements outside the masked angle/distance bands remain.
            left = et_nav.doorway_lidar_centering(walls + [[110.0, 0.26]])
            self.assertLess(left["steer_deg"], 0.0)
            for ang, dist in [(-89.0, 0.30), (-80.0, 0.25)]:
                right = et_nav.doorway_lidar_centering(walls + [[ang, dist]])
                self.assertAlmostEqual(right["right_m"], abs(dist * math.sin(math.radians(ang))), places=3)
                self.assertGreater(right["steer_deg"], 0.0)


    def test_13_reverse_home_docking_relaxes_navigation_and_bridge_guards(self):
        from unittest import mock
        import et_bridge
        import et_lidar

        walls, mg_path, fm_path, fm = build_two_room_map()

        def run(close_at=None, target="home", stop_during=False):
            # Home is (0, 0, 0 deg); E.T. faces +x and reverses into home.
            sim = DiffDriveSim(0.425, 0.0, 0.0, drift_bias=0.0)

            def rear():
                if close_at is not None and sim.x <= 0.25:
                    return close_at
                # Rear wall is 0.23 m behind the parking position.
                return 0.23 + max(0.0, sim.x)

            class Reader:
                def check_travel_clearance(self, direction="forward", stop_distance_m=None, max_age_sec=1.0):
                    threshold = 0.35 if stop_distance_m is None else stop_distance_m
                    d = rear() if direction == "backward" else 1.5
                    return {"clear": d >= threshold, "min_dist_m": d, "active": True,
                            "stop_distance_m": threshold}

            reader = Reader()
            bridge_stops = []
            seen = []

            def loc(wp_name, prior_pose=None):
                scan = simulate_scan(walls, sim.x, sim.y, sim.yaw_deg)
                return et_nav.localize_on_floor_map(
                    scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose, fast_track=True)

            def nav_guard(direction):
                d = rear() if direction == "backward" else 1.5
                return {"state": "blocked" if d < 0.35 else "clear", "min_m": d, "stop_m": 0.35}

            real_decision = et_lidar.collision_stop_decision

            def decision(s9, s10, reader_arg=None, max_age_sec=1.0):
                return real_decision(s9, s10, reader=reader, max_age_sec=max_age_sec)

            def set_wheels(s9, s10):
                d = et_bridge.lidar_wheel_guard(s9, s10)
                if d.get("collision_stopped"):
                    bridge_stops.append((s9, s10, d))
                    sim.set_wheels(0, 0)
                else:
                    sim.set_wheels(s9, s10)
                if et_lidar.classify_wheel_motion(s9, s10) == "backward":
                    seen.append((s9, s10, et_lidar._HOME_DOCK_OVERRIDE))

            with mock.patch.object(et_bridge, "_ET_LIDAR", et_lidar), \
                 mock.patch.object(et_bridge, "_ET_LIDAR_TRIED", True), \
                 mock.patch.object(et_lidar, "collision_stop_decision", side_effect=decision):
                res = et_nav.go_to_waypoint_continuous(
                    set_wheels_fn=set_wheels,
                    stop_wheels_fn=sim.stop_wheels,
                    prepare_wheels_fn=sim.prepare_wheels,
                    lidar_guard_fn=nav_guard,
                    corridor_scan_fn=lambda: [[180.0, rear(), 200]],
                    waypoint=target,
                    pos_tol_m=0.07,
                    yaw_tol_deg=8.0,
                    wall_timeout_s=30.0,
                    map_graph_path=mg_path,
                    floor_map_path=fm_path,
                    localize_fn=loc,
                    sleep_fn=sim.sleep,
                    clock_fn=sim.clock,
                    enable_replanning=True,
                    abort_check=(lambda: sim.x < 0.3) if stop_during else None,
                )
            self.assertIsNone(et_lidar._HOME_DOCK_OVERRIDE)
            self.assertEqual((sim.s9, sim.s10), (0, 0))
            return res, sim, seen, bridge_stops

        et_lidar.set_home_dock_clearance(None)
        res, sim, seen, stops = run()
        self.assertTrue(res["arrived"], {k: res.get(k) for k in ("stopped_by", "lidar_stop", "final_pose")})
        self.assertEqual(stops, [])
        self.assertTrue(any(o is not None and o[0] == "backward" for _, _, o in seen), seen)
        for s9, s10, o in seen:
            if o is not None:
                self.assertLessEqual(max(abs(s9), abs(s10)), et_nav.HOME_DOCK_MAX_SPEED)
        self.assertLess(sim.x, 0.1)

        res2, _, _, _ = run(close_at=0.14)
        self.assertFalse(res2["arrived"])
        self.assertEqual(res2["stopped_by"], "lidar_collision_stop")

        res3, _, _, _ = run(stop_during=True)
        self.assertEqual(res3["stopped_by"], "et_stop")

        class FixedReader:
            def __init__(self, d):
                self.d = d
            def check_travel_clearance(self, direction="forward", stop_distance_m=None, max_age_sec=1.0):
                threshold = 0.35 if stop_distance_m is None else stop_distance_m
                return {"clear": self.d >= threshold, "min_dist_m": self.d, "active": True}

        try:
            def stopped(d, s9=500, s10=-500):
                return et_lidar.collision_stop_decision(s9, s10, reader=FixedReader(d))["collision_stopped"]

            self.assertTrue(stopped(0.34))  # normal driving retains 0.35 m
            et_lidar.set_home_dock_clearance("backward")
            self.assertFalse(stopped(0.34))
            self.assertFalse(stopped(0.15))
            self.assertTrue(stopped(0.14))
            self.assertTrue(stopped(0.34, -500, 500))  # opposite direction
            self.assertTrue(stopped(0.34, 1000, -1000))  # too fast
            with mock.patch.object(et_lidar.time, "monotonic", return_value=time.monotonic() + 3.0):
                self.assertTrue(stopped(0.34))  # expired permission
        finally:
            et_lidar.set_home_dock_clearance(None)
        self.assertTrue(stopped(0.34))


if __name__ == "__main__":
    unittest.main(verbosity=2)
