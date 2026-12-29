#!/usr/bin/env python3
"""Simulated continuous nav loop with the live camera floor guard fed recorded frames."""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import et_nav
import et_floor_guard as fg
from test_continuous_nav import DiffDriveSim, build_two_room_map
from test_floor_guard_live import FakeSource, SAMPLES, sample

walls, mg_path, fm_path, fm = build_two_room_map()


def run(frames, target="home", start=(1.8, 0.7, 170.0), freeze_after=None):
    sim = DiffDriveSim(start[0], start[1], start[2], drift_bias=0.05)

    def loc(wp_name, prior_pose=None):
        scan = simulate_scan_(sim)
        return et_nav.localize_on_floor_map(scan, fm, goal_pose=(0.0, 0.0, 0.0), prior_pose=prior_pose,
                                            fast_track=(prior_pose is not None))

    def simulate_scan_(s):
        from test_phase2_nav import simulate_scan
        return simulate_scan(walls, s.x, s.y, s.yaw_deg)

    src = FakeSource(frames, freeze_after=freeze_after)
    live = fg.LiveFloorGuard(config=dict(fg.LIVE_DEFAULTS, log_frames=False), source=src)
    live.start()
    time.sleep(0.6)  # let the worker see a few frames
    t0 = time.monotonic()
    res = et_nav.go_to_waypoint_continuous(
        set_wheels_fn=sim.set_wheels, stop_wheels_fn=sim.stop_wheels, prepare_wheels_fn=sim.prepare_wheels,
        lidar_guard_fn=lambda d: {"state": "clear", "min_m": 1.2, "stop_m": 0.30},
        waypoint=target, pos_tol_m=0.06, yaw_tol_deg=6.0, wall_timeout_s=55.0,
        map_graph_path=mg_path, floor_map_path=fm_path, localize_fn=loc,
        sleep_fn=sim.sleep, clock_fn=sim.clock, floor_guard=live)
    wall = time.monotonic() - t0
    live.stop()
    res["_wall_s"] = round(wall, 2)
    res["_final"] = (round(sim.x, 3), round(sim.y, 3), round(sim.yaw_deg, 1))
    res["_src_stopped"] = src.stopped
    res["_wheels_zero"] = sim.s9 == 0 and sim.s10 == 0
    return res, sim


def names():
    return sorted(n for n in os.listdir(SAMPLES) if n.endswith((".jpg", ".bmp")))


all_names = names()
clear = [sample(n) for n in all_names if n.startswith("home_day")]
stopf = [sample(n) for n in all_names if n.startswith("living_person_ahead")]
slowf = [sample(n) for n in all_names if n.startswith("living_evening_2059")]
print("frames", all_names)

r, sim = run(clear)
print("CLEAR :", r["stopped_by"], r["arrived"], r["_final"], r["camera_floor_guard"], "wall", r["_wall_s"])
assert r["arrived"], r["stopped_by"]
assert r["camera_floor_guard"]["frames_processed"] > 0

r, sim = run(stopf)
print("STOP  :", r["stopped_by"], r["_final"], r.get("reason_de"), r.get("camera_stop", {}).get("nearest_m"),
      r["camera_floor_guard"]["decision_counts"])
assert r["stopped_by"] == "camera_floor_obstacle", r["stopped_by"]
assert r["_wheels_zero"]
assert "camera_stop" in r and r.get("reason_de")

r, sim = run(slowf)
fwd = [abs(s9) for (_, s9, s10) in sim.wheel_history if s9 < 0 and s10 > 0]
print("SLOW  :", r["stopped_by"], r["_final"], "max fwd cmd", max(fwd) if fwd else None,
      r["camera_floor_guard"]["decision_counts"],
      [t for t in r["trace"] if t.get("action") == "camera_slow"][:2])
assert r["camera_floor_guard"]["decision_counts"].get("slow", 0) > 0

print("ALL LIVE FLOOR GUARD SIM TESTS PASSED")
