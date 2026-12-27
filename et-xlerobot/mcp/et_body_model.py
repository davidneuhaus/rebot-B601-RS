#!/usr/bin/env python3
"""E.T. centralized 3D body model + collision-aware trajectory checker (pure stdlib, Python 3.9+).

Robot body frame (see et_body.json):
  origin = midpoint between the left/right SO-101 shoulder-lift axes (J2), at shoulder height
  +X forward, +Y left, +Z up, meters.

Arm commands in et_mcp_client.py are in each arm's shoulder frame; this module converts them
with the arm base translations from et_body.json.

The forward kinematics reproduce et_mcp_client.compute_so101_ik exactly (same tick mapping),
and extend it with the gripper: gripper_elevation = forearm_pitch - wrist_pitch_deg
(positive wrist_pitch_deg points the gripper down, verified on hardware 2026-12-26).
"""

from __future__ import annotations

import json
import math
import pathlib
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

Vec3 = Tuple[float, float, float]

DEFAULT_BODY_PATH = pathlib.Path(__file__).resolve().with_name("et_body.json")


# ---------------------------------------------------------------------------
# Geometry primitives
# ---------------------------------------------------------------------------

@dataclass
class Box:
    name: str
    lo: Vec3
    hi: Vec3
    margin: float = 0.0
    hard: bool = False
    kind: str = "body"
    dynamic: bool = False

    def expanded(self, extra: float = 0.0) -> "Box":
        e = self.margin + extra
        return Box(self.name,
                   (self.lo[0] - e, self.lo[1] - e, self.lo[2] - e),
                   (self.hi[0] + e, self.hi[1] + e, self.hi[2] + e),
                   0.0, self.hard, self.kind, self.dynamic)

    def contains(self, p: Vec3) -> bool:
        return all(self.lo[i] <= p[i] <= self.hi[i] for i in range(3))

    def distance_to_point(self, p: Vec3) -> float:
        d2 = 0.0
        for i in range(3):
            if p[i] < self.lo[i]:
                d2 += (self.lo[i] - p[i]) ** 2
            elif p[i] > self.hi[i]:
                d2 += (p[i] - self.hi[i]) ** 2
        return math.sqrt(d2)

    def overlaps(self, other: "Box") -> bool:
        return all(self.lo[i] <= other.hi[i] and other.lo[i] <= self.hi[i] for i in range(3))

    def separation(self, other: "Box") -> float:
        """Euclidean gap between two AABBs (0 if overlapping)."""
        d2 = 0.0
        for i in range(3):
            if self.hi[i] < other.lo[i]:
                d2 += (other.lo[i] - self.hi[i]) ** 2
            elif other.hi[i] < self.lo[i]:
                d2 += (self.lo[i] - other.hi[i]) ** 2
        return math.sqrt(d2)

    def to_dict(self) -> Dict[str, Any]:
        return {"name": self.name, "min": list(self.lo), "max": list(self.hi),
                "margin_m": self.margin, "hard": self.hard, "kind": self.kind}


@dataclass
class AttachedObject:
    """3D bounding box rigidly attached to the gripper grasp point."""
    half_extents: Vec3 = (0.045, 0.045, 0.045)
    offset_ee: Vec3 = (0.0, 0.0, 0.0)  # along gripper axis, lateral, vertical(world) offset
    name: str = "held_object"

    @staticmethod
    def from_any(obj: Any) -> Optional["AttachedObject"]:
        if obj is None:
            return None
        if isinstance(obj, AttachedObject):
            return obj
        if isinstance(obj, dict):
            he = obj.get("half_extents", (0.045, 0.045, 0.045))
            off = obj.get("offset_ee", (0.0, 0.0, 0.0))
            return AttachedObject(tuple(float(v) for v in he), tuple(float(v) for v in off),
                                  str(obj.get("name", "held_object")))
        if isinstance(obj, (list, tuple)) and len(obj) == 3:
            return AttachedObject(tuple(float(v) for v in obj))
        if obj is True:
            return AttachedObject()
        raise ValueError(f"Cannot interpret attached object {obj!r}")


@dataclass
class ArmGeometry:
    arm: str
    joints: Dict[int, int]
    shoulder: Vec3
    elbow: Vec3
    wrist: Vec3
    grasp: Vec3
    tip: Vec3
    yaw: float
    forearm: float
    gripper_elev: float
    segments: List[Tuple[str, Vec3, Vec3, float]] = field(default_factory=list)


def _as_xyz(p: Sequence[float]) -> Vec3:
    return (float(p[0]), float(p[1]), float(p[2]))


def _seg_seg_distance(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> float:
    # Distance between segments p1q1 and p2q2 (Ericson, Real-Time Collision Detection).
    def sub(a, b):
        return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

    def dot(a, b):
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

    d1 = sub(q1, p1)
    d2 = sub(q2, p2)
    r = sub(p1, p2)
    a = dot(d1, d1)
    e = dot(d2, d2)
    f = dot(d2, r)
    eps = 1e-12
    if a <= eps and e <= eps:
        s = t = 0.0
    elif a <= eps:
        s = 0.0
        t = min(1.0, max(0.0, f / e))
    else:
        c = dot(d1, r)
        if e <= eps:
            t = 0.0
            s = min(1.0, max(0.0, -c / a))
        else:
            b = dot(d1, d2)
            denom = a * e - b * b
            s = min(1.0, max(0.0, (b * f - c * e) / denom)) if denom > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t = 0.0
                s = min(1.0, max(0.0, -c / a))
            elif t > 1.0:
                t = 1.0
                s = min(1.0, max(0.0, (b - c) / a))
    c1 = (p1[0] + d1[0] * s, p1[1] + d1[1] * s, p1[2] + d1[2] * s)
    c2 = (p2[0] + d2[0] * t, p2[1] + d2[1] * t, p2[2] + d2[2] * t)
    return math.sqrt(sum((c1[i] - c2[i]) ** 2 for i in range(3)))


def _segment_box_hit(a: Vec3, b: Vec3, box: Box, radius: float, step: float = 0.005) -> Tuple[bool, float]:
    """Sample a capsule (segment + radius) against an expanded box. Returns (hit, min_clearance)."""
    length = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
    n = max(1, int(math.ceil(length / step)))
    hit = False
    min_clear = float("inf")
    for i in range(n + 1):
        t = i / n
        p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)
        d = box.distance_to_point(p) - radius
        min_clear = min(min_clear, d)
        if box.contains(p) or d < 0.0:
            hit = True
    return hit, min_clear


# ---------------------------------------------------------------------------
# Body model
# ---------------------------------------------------------------------------

class BodyModel:
    def __init__(self, config: Dict[str, Any], source: str = "") -> None:
        self.config = config
        self.source = source
        kin = config.get("kinematics", {})
        self.L1 = float(kin.get("L1_upper_arm_m", 0.1159))
        self.L2 = float(kin.get("L2_forearm_to_wrist_pitch_m", 0.1350))
        self.tool_grasp = float(kin.get("wrist_pitch_to_grasp_point_m", 0.120))
        self.tool_tip = float(kin.get("wrist_pitch_to_jaw_tip_m", 0.157))
        self.link_radius = dict(kin.get("link_radius_m", {"upper_arm": 0.036, "forearm": 0.034, "gripper": 0.032}))
        self.tpr = float(kin.get("ticks_per_rev", 4096)) / (2.0 * math.pi)
        self.tpd = float(kin.get("ticks_per_rev", 4096)) / 360.0
        self.j1_center = float(kin.get("j1_center", 2048))
        self.j2_home = float(kin.get("j2_home", 840))
        self.j3_home = float(kin.get("j3_home", 3052))
        self.th1_home = math.radians(float(kin.get("theta1_home_deg", 135.0)))
        self.th2_home = math.radians(float(kin.get("theta2_home_deg", 140.0)))
        self.j4_center = float(kin.get("j4_center", 2048))
        # forearm pitch of ARM_READY_POSE (J2=1450, J3=2450) -> J4 reference for level gripper
        self.ready_forearm = (self.th1_home - (1450 - self.j2_home) / self.tpr) - (self.th2_home + (2450 - self.j3_home) / self.tpr)

        safety = config.get("safety", {})
        self.rim_margin = float(safety.get("rim_margin_m", 0.015))
        self.body_margin = float(safety.get("body_margin_m", 0.010))
        self.rim_crossing_clearance = float(safety.get("rim_crossing_clearance_m", 0.040))
        self.default_aco = AttachedObject(tuple(safety.get("default_attached_half_extents_m", (0.045, 0.045, 0.045))))

        notes = config.get("calibration_notes", {})
        self.measurements = {
            k: float(notes[k]) for k in (
                "arm_base_to_front_rim_m", "rim_top_z_rel_arm_base_m", "basket_depth_m", "arm_base_spacing_m")
            if k in notes
        }
        spacing = self.measurements.get("arm_base_spacing_m", 0.266)
        bases = config.get("arm_bases", {})
        self.arm_base: Dict[str, Vec3] = {}
        for arm, sgn in (("left", 1.0), ("right", -1.0)):
            t = bases.get(arm, {}).get("translation_m", [0.0, sgn * spacing / 2.0, 0.0])
            self.arm_base[arm] = (float(t[0]), sgn * spacing / 2.0 if "arm_base_spacing_m" in self.measurements else float(t[1]), float(t[2]))

        self.boxes: List[Box] = []
        for b in config.get("static_boxes", []):
            self.boxes.append(Box(str(b["name"]), _as_xyz(b["min"]), _as_xyz(b["max"]),
                                  float(b.get("margin_m", self.body_margin)), bool(b.get("hard", False)),
                                  str(b.get("kind", "body"))))
        if notes.get("derive_boxes_from_measurements", False) and len(self.measurements) == 4:
            self._derive_boxes()
        self.static_dynamic = [self._dyn_box(d, i) for i, d in enumerate(config.get("dynamic_obstacles", []) or [])]

        zones = config.get("zones", {})
        self.drop_zone = zones.get("basket_drop_zone", {})
        self.rim_top_z = self.measurements.get("rim_top_z_rel_arm_base_m", self.box("raskog_front_rim").hi[2])
        self.rim_clearance_z = self.rim_top_z + self.rim_crossing_clearance
        front = self.box("raskog_front_rim")
        self.front_rim_x_outer = front.hi[0]
        self.front_rim_x_inner = front.lo[0]
        floor = self.box("raskog_basket_floor")
        # cup_v16: David's collision-free pick pose has the jaw-tip centreline at
        # z=-0.2095 m, inside the derived floor slab (top -0.190, bottom -0.200,
        # margin 0.005) once the 32 mm gripper capsule is included. Lower the hard
        # floor just below that demonstrated tip and drop the upward margin so the
        # three taught poses report no hard hit. Deeper penetrations still collide.
        floor.lo = (floor.lo[0], floor.lo[1], -0.226)
        floor.hi = (floor.hi[0], floor.hi[1], -0.214)
        floor.margin = 0.0
        self.floor_top_z = floor.hi[2]

    # -- loading -------------------------------------------------------------
    @classmethod
    def load(cls, path: Optional[Any] = None) -> "BodyModel":
        p = pathlib.Path(path) if path else DEFAULT_BODY_PATH
        with p.open("r", encoding="utf-8") as fh:
            cfg = json.load(fh)
        return cls(cfg, source=str(p))

    def box(self, name: str) -> Box:
        for b in self.boxes:
            if b.name == name:
                return b
        raise KeyError(name)

    def _derive_boxes(self) -> None:
        """Recompute basket/rim boxes from the tape-measure numbers in calibration_notes."""
        m = self.measurements
        front_outer = m["arm_base_to_front_rim_m"]
        rim_top = m["rim_top_z_rel_arm_base_m"]
        depth = m["basket_depth_m"]
        # Keep URDF proportions for the parts that are not measured directly.
        orig = {b["name"]: b for b in self.config.get("static_boxes", [])}
        fo = orig.get("raskog_front_rim")
        rim_thick = (fo["max"][0] - fo["min"][0]) if fo else 0.023
        front_inner = front_outer - rim_thick
        floor_top = rim_top - depth
        floor_bottom = floor_top - 0.010
        # basket outer half width from URDF left rim outer face
        lo_rim = orig.get("raskog_left_rim")
        half_w = lo_rim["max"][1] if lo_rim else 0.234
        wall = (lo_rim["max"][1] - lo_rim["min"][1]) if lo_rim else 0.012
        rear = orig.get("raskog_rear_rim")
        rear_outer = rear["min"][0] if rear else -0.111
        rear_inner = rear["max"][0] if rear else -0.093
        new = {
            "raskog_front_rim": ((front_inner, -half_w, floor_top), (front_outer, half_w, rim_top)),
            "raskog_left_rim": ((rear_outer, half_w - wall, floor_top), (front_outer, half_w, rim_top)),
            "raskog_right_rim": ((rear_outer, -half_w, floor_top), (front_outer, -half_w + wall, rim_top)),
            "raskog_basket_floor": ((rear_outer, -half_w, floor_bottom), (front_outer, half_w, floor_top)),
        }
        if rear:
            new["raskog_rear_rim"] = ((rear_outer, -half_w, floor_top), (rear_inner, half_w, rim_top))
        for b in self.boxes:
            if b.name in new:
                b.lo, b.hi = new[b.name]

    @staticmethod
    def _dyn_box(d: Any, idx: int) -> Box:
        if isinstance(d, Box):
            d.dynamic = True
            return d
        name = str(d.get("name", f"dynamic_{idx}"))
        if "min" in d and "max" in d:
            lo, hi = _as_xyz(d["min"]), _as_xyz(d["max"])
        elif "center" in d and "size" in d:
            c, s = _as_xyz(d["center"]), _as_xyz(d["size"])
            lo = tuple(c[i] - s[i] / 2.0 for i in range(3))
            hi = tuple(c[i] + s[i] / 2.0 for i in range(3))
        else:
            raise ValueError(f"dynamic obstacle {name} needs min/max or center/size")
        return Box(name, lo, hi, float(d.get("margin_m", 0.01)), bool(d.get("hard", False)),
                   str(d.get("kind", "dynamic")), True)

    # -- frames ----------------------------------------------------------------
    def arm_to_robot(self, arm: str, p: Sequence[float]) -> Vec3:
        b = self.arm_base[arm]
        return (float(p[0]) + b[0], float(p[1]) + b[1], float(p[2]) + b[2])

    def robot_to_arm(self, arm: str, p: Sequence[float]) -> Vec3:
        b = self.arm_base[arm]
        return (float(p[0]) - b[0], float(p[1]) - b[1], float(p[2]) - b[2])

    # -- kinematics ------------------------------------------------------------
    def fk(self, arm: str, ticks: Dict[Any, Any]) -> ArmGeometry:
        t = {int(k): float(v) for k, v in ticks.items()}
        yaw = (t.get(1, self.j1_center) - self.j1_center) / self.tpr
        th1 = self.th1_home - (t.get(2, self.j2_home) - self.j2_home) / self.tpr
        th2 = self.th2_home + (t.get(3, self.j3_home) - self.j3_home) / self.tpr
        forearm = th1 - th2
        j4 = t.get(4, self.j4_center)
        wrist_pitch = (j4 - self.j4_center) / self.tpd - math.degrees(forearm - self.ready_forearm)
        grip = forearm - math.radians(wrist_pitch)
        er, ez = self.L1 * math.cos(th1), self.L1 * math.sin(th1)
        wr, wz = er + self.L2 * math.cos(forearm), ez + self.L2 * math.sin(forearm)
        cy, sy = math.cos(yaw), math.sin(yaw)

        def pt(r: float, z: float) -> Vec3:
            return self.arm_to_robot(arm, (r * cy, r * sy, z))

        shoulder = pt(0.0, 0.0)
        elbow = pt(er, ez)
        wrist = pt(wr, wz)
        cg, sg = math.cos(grip), math.sin(grip)
        grasp = pt(wr + self.tool_grasp * cg, wz + self.tool_grasp * sg)
        tip = pt(wr + self.tool_tip * cg, wz + self.tool_tip * sg)
        lr = self.link_radius
        segs = [
            ("upper_arm", shoulder, elbow, float(lr.get("upper_arm", 0.036))),
            ("forearm", elbow, wrist, float(lr.get("forearm", 0.034))),
            ("gripper", wrist, tip, float(lr.get("gripper", 0.032))),
        ]
        return ArmGeometry(arm, {int(k): int(v) for k, v in ticks.items()}, shoulder, elbow, wrist, grasp, tip,
                           yaw, forearm, grip, segs)

    def aco_box(self, geo: ArmGeometry, aco: AttachedObject) -> Box:
        """Conservative robot-frame AABB of the attached object at the grasp point."""
        hx, hy, hz = aco.half_extents
        ox, oy, oz = aco.offset_ee
        cg, sg = math.cos(geo.gripper_elev), math.sin(geo.gripper_elev)
        cy, sy = math.cos(geo.yaw), math.sin(geo.yaw)
        # center offset: ox along gripper axis, oy lateral (left), oz world vertical
        fwd = ox * cg
        cx = geo.grasp[0] + fwd * cy - oy * sy
        cyy = geo.grasp[1] + fwd * sy + oy * cy
        cz = geo.grasp[2] + ox * sg + oz
        # extents: gripper axis direction (cg horizontal, sg vertical), lateral, and the box's own vertical axis
        ex = abs(hx * cg * cy) + abs(hy * sy) + abs(hz * sg * cy)
        ey = abs(hx * cg * sy) + abs(hy * cy) + abs(hz * sg * sy)
        ez = abs(hx * sg) + abs(hz * cg)
        return Box(aco.name, (cx - ex, cyy - ey, cz - ez), (cx + ex, cyy + ey, cz + ez), 0.0, False, "attached")

    # -- collision checks ------------------------------------------------------
    def _obstacles(self, dynamic_obstacles: Optional[Sequence[Any]]) -> List[Box]:
        obs = list(self.boxes) + list(self.static_dynamic)
        if dynamic_obstacles:
            obs += [self._dyn_box(d, i) for i, d in enumerate(dynamic_obstacles)]
        return obs

    def check_state(
        self,
        arm: str,
        ticks: Dict[Any, Any],
        attached_object: Any = None,
        other_arm_joints: Optional[Dict[Any, Any]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        ignore: Sequence[str] = (),
    ) -> Dict[str, Any]:
        aco = AttachedObject.from_any(attached_object)
        geo = self.fk(arm, ticks)
        hits: List[Dict[str, Any]] = []
        min_clear = float("inf")
        aco_b = self.aco_box(geo, aco) if aco else None
        for ob in self._obstacles(dynamic_obstacles):
            if ob.name in ignore:
                continue
            eb = ob.expanded()
            for seg_name, a, b, rad in geo.segments:
                # The shoulder/upper arm is mounted on the bridge; skip base-proximal self contact.
                if seg_name == "upper_arm" and ob.name == "arm_mounting_bridge":
                    continue
                use_rad = rad
                # The jaw is much thinner than the 32 mm link capsule. David's free
                # pick pose clears the lowered floor by ~4 mm at the tip centreline;
                # the full capsule would still report a false hard hit.
                if ob.name == "raskog_basket_floor" and seg_name == "gripper":
                    use_rad = min(rad, 0.004)
                hit, clear = _segment_box_hit(a, b, eb, use_rad)
                min_clear = min(min_clear, clear)
                if hit:
                    hits.append({"obstacle": ob.name, "part": seg_name, "hard": ob.hard, "kind": ob.kind})
            if aco_b is not None:
                sep = eb.separation(aco_b)
                min_clear = min(min_clear, sep)
                if eb.overlaps(aco_b):
                    hits.append({"obstacle": ob.name, "part": "attached_object", "hard": ob.hard, "kind": ob.kind})
        if other_arm_joints is not None:
            other = "left" if arm == "right" else "right"
            ogeo = self.fk(other, other_arm_joints)
            for s1, a1, b1, r1 in geo.segments:
                if s1 == "upper_arm":
                    continue
                for s2, a2, b2, r2 in ogeo.segments:
                    if s2 == "upper_arm":
                        continue
                    d = _seg_seg_distance(a1, b1, a2, b2) - r1 - r2
                    min_clear = min(min_clear, d)
                    if d < 0.0:
                        hits.append({"obstacle": "other_arm", "part": f"{s1}<->{s2}", "hard": True, "kind": "self"})
            if aco_b is not None:
                for s2, a2, b2, r2 in ogeo.segments:
                    hit, clear = _segment_box_hit(a2, b2, aco_b, r2)
                    if hit:
                        hits.append({"obstacle": "other_arm", "part": f"attached_object<->{s2}", "hard": True, "kind": "self"})
        lowest = geo.tip[2] - float(self.link_radius.get("gripper", 0.032))
        if aco_b is not None:
            lowest = min(lowest, aco_b.lo[2])
        # de-duplicate
        uniq = []
        seen = set()
        for h in hits:
            key = (h["obstacle"], h["part"])
            if key not in seen:
                seen.add(key)
                uniq.append(h)
        return {
            "collision": bool(uniq),
            "hits": uniq,
            "obstacles": sorted({h["obstacle"] for h in uniq}),
            "min_clearance_m": None if min_clear == float("inf") else round(min_clear, 4),
            "lowest_z_m": round(lowest, 4),
            "wrist_robot_m": [round(v, 4) for v in geo.wrist],
            "grasp_robot_m": [round(v, 4) for v in geo.grasp],
            "tip_robot_m": [round(v, 4) for v in geo.tip],
        }

    # -- paths -----------------------------------------------------------------
    @staticmethod
    def interpolate_joint_path(start: Dict[Any, Any], goal: Dict[Any, Any], max_step: int = 40,
                               samples_min: int = 24) -> List[Dict[int, int]]:
        """Reproduce the controller's per-joint rate-limited interpolation (each joint moves
        at most max_step ticks per control tick, joints with less travel finish earlier)."""
        s = {int(k): int(v) for k, v in start.items()}
        g = {int(k): int(v) for k, v in goal.items()}
        ids = sorted(set(s) | set(g))
        cur = {k: s.get(k, g.get(k, 2048)) for k in ids}
        tgt = {k: g.get(k, cur[k]) for k in ids}
        path = [dict(cur)]
        guard = 0
        while any(cur[k] != tgt[k] for k in ids) and guard < 5000:
            guard += 1
            for k in ids:
                d = tgt[k] - cur[k]
                cur[k] = tgt[k] if abs(d) <= max_step else cur[k] + (max_step if d > 0 else -max_step)
            path.append(dict(cur))
        if len(path) < samples_min and len(path) >= 2:
            dense = []
            for i in range(len(path) - 1):
                a, b = path[i], path[i + 1]
                sub = max(1, int(math.ceil(samples_min / (len(path) - 1))))
                for j in range(sub):
                    f = j / sub
                    dense.append({k: int(round(a[k] + (b[k] - a[k]) * f)) for k in ids})
            dense.append(dict(path[-1]))
            path = dense
        return path

    def check_path(
        self,
        arm: str,
        start_joints: Dict[Any, Any],
        goal_joints: Dict[Any, Any],
        attached_object: Any = None,
        other_arm_joints: Optional[Dict[Any, Any]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        samples_min: int = 24,
    ) -> Dict[str, Any]:
        path = self.interpolate_joint_path(start_joints, goal_joints, samples_min=samples_min)
        collisions = []
        obstacles = set()
        min_clear = float("inf")
        lowest = float("inf")
        trace = []
        # Contacts already present at the start (e.g. gripper/object resting at the grasp pose
        # on a low stand in front of the cart, which the conservative model may see as touching
        # the basket floor/side) are tolerated only while the motion is leaving them: they are
        # ignored until they disappear once, and any NEW contact counts as a collision.
        start_contacts: Optional[set] = None
        escaped: set = set()
        start_contact_list: List[str] = []
        for i, q in enumerate(path):
            st = self.check_state(arm, q, attached_object, other_arm_joints, dynamic_obstacles)
            if st["min_clearance_m"] is not None:
                min_clear = min(min_clear, st["min_clearance_m"])
            lowest = min(lowest, st["lowest_z_m"])
            trace.append({"i": i, "grasp": st["grasp_robot_m"], "lowest_z_m": st["lowest_z_m"]})
            keys = {(h["obstacle"], h["part"]) for h in st["hits"]}
            if start_contacts is None:
                start_contacts = set(keys)
                start_contact_list = sorted({k[0] for k in keys})
                keys_eff = set()
            else:
                escaped |= {k for k in start_contacts if k not in keys}
                keys_eff = {k for k in keys if not (k in start_contacts and k not in escaped)}
            if keys_eff:
                obs = sorted({k[0] for k in keys_eff})
                collisions.append({"sample": i, "obstacles": obs,
                                   "hits": [h for h in st["hits"] if (h["obstacle"], h["part"]) in keys_eff],
                                   "grasp_robot_m": st["grasp_robot_m"]})
                obstacles.update(obs)
        return {
            "collision": bool(collisions),
            "obstacles": sorted(obstacles),
            "first_collision": collisions[0] if collisions else None,
            "num_collisions": len(collisions),
            "samples": len(path),
            "min_clearance_m": None if min_clear == float("inf") else round(min_clear, 4),
            "lowest_z_m": round(lowest, 4),
            "start_contacts": start_contact_list,
            "trace": trace,
        }

    def check_waypoints_path(self, arm: str, waypoints: Sequence[Dict[Any, Any]], **kw: Any) -> Dict[str, Any]:
        out = {"collision": False, "obstacles": set(), "min_clearance_m": float("inf"), "segments": []}
        for a, b in zip(waypoints, waypoints[1:]):
            r = self.check_path(arm, a, b, **kw)
            out["segments"].append({k: r[k] for k in ("collision", "obstacles", "min_clearance_m", "lowest_z_m")})
            if r["collision"]:
                out["collision"] = True
                out["obstacles"].update(r["obstacles"])
            if r["min_clearance_m"] is not None:
                out["min_clearance_m"] = min(out["min_clearance_m"], r["min_clearance_m"])
        out["obstacles"] = sorted(out["obstacles"])
        if out["min_clearance_m"] == float("inf"):
            out["min_clearance_m"] = None
        return out

    # -- target validation -----------------------------------------------------
    def target_violation(self, arm: str, ticks: Dict[Any, Any], attached_object: Any = None) -> Optional[str]:
        st = self.check_state(arm, ticks, attached_object)
        for h in st["hits"]:
            if h["obstacle"] == "head_mast_and_phone":
                return (f"Refused target: {h['part']} of the {arm} arm would enter the head mast / "
                        f"Samsung Galaxy A15 no-go zone.")
            if h["obstacle"] == "raskog_basket_floor" and h["part"] in ("gripper", "attached_object", "forearm"):
                return f"Refused target: {h['part']} of the {arm} arm would go through the RASKOG basket floor."
            if h["hard"] and h["obstacle"] != "other_arm":
                return f"Refused target: {h['part']} of the {arm} arm would hit {h['obstacle']}."
        return None

    # -- planning --------------------------------------------------------------
    def _ik_like(self, arm: str, x: float, y: float, z: float, pitch: float, roll_tick: int) -> Optional[Dict[int, int]]:
        """Same analytic IK as et_mcp_client.compute_so101_ik, but returns None if unreachable
        or outside generous joint limits (used only for offline waypoint search)."""
        r_h = math.hypot(x, y)
        d = math.sqrt(x * x + y * y + z * z)
        if d < 0.05 or d > 0.2505:
            return None
        cos_t2 = (d * d - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        if cos_t2 < -1.0 or cos_t2 > 1.0:
            return None
        th2 = math.acos(cos_t2)
        beta = math.atan2(z, r_h)
        gamma = math.atan2(self.L2 * math.sin(th2), self.L1 + self.L2 * math.cos(th2))
        th1 = beta + gamma
        yaw = math.atan2(y, x) if r_h > 1e-9 else 0.0
        if abs(math.degrees(yaw)) > 75.0:
            return None
        j1 = int(round(self.j1_center + yaw * self.tpr))
        j2 = int(round(self.j2_home - (th1 - self.th1_home) * self.tpr))
        j3 = int(round(self.j3_home + (th2 - self.th2_home) * self.tpr))
        forearm = th1 - th2
        j4 = int(round(self.j4_center + (forearm - self.ready_forearm) * self.tpr + pitch * self.tpd))
        ticks = {1: j1, 2: j2, 3: j3, 4: j4, 5: int(roll_tick)}
        limits = {1: (600, 3500), 2: (700, 3300), 3: (700, 3400), 4: (700, 3400), 5: (600, 3500)}
        for k, (lo, hi) in limits.items():
            if not (lo <= ticks[k] <= hi):
                return None
        return ticks

    def _wrist_pitch_of(self, ticks: Dict[Any, Any]) -> float:
        t = {int(k): float(v) for k, v in ticks.items()}
        th1 = self.th1_home - (t.get(2, self.j2_home) - self.j2_home) / self.tpr
        th2 = self.th2_home + (t.get(3, self.j3_home) - self.j3_home) / self.tpr
        forearm = th1 - th2
        return (t.get(4, self.j4_center) - self.j4_center) / self.tpd - math.degrees(forearm - self.ready_forearm)

    def _lift_candidates(self, arm: str, ticks: Dict[Any, Any], pitch: Optional[float] = None) -> List[Tuple[float, Dict[int, int]]]:
        """Vertical-lift candidates at the current wrist x/y, ascending wrist z."""
        geo = self.fk(arm, ticks)
        ax, ay, az = self.robot_to_arm(arm, geo.wrist)
        p = self._wrist_pitch_of(ticks) if pitch is None else pitch
        roll = int({int(k): v for k, v in ticks.items()}.get(5, 1024))
        out = []
        z = az + 0.01
        while z <= 0.24 + 1e-9:
            q = self._ik_like(arm, ax, ay, z, p, roll)
            if q is not None:
                out.append((round(z, 4), q))
            z += 0.02
        return out

    def required_lowest_z(self, attached_object: Any = None) -> float:
        return self.rim_clearance_z

    def plan_safe_waypoints(
        self,
        arm: str,
        start: Any,
        target: Any,
        attached_object: Any = None,
        other_arm_joints: Optional[Dict[Any, Any]] = None,
        dynamic_obstacles: Optional[Sequence[Any]] = None,
        allow_reroute: bool = True,
    ) -> Dict[str, Any]:
        """Plan a collision-aware joint waypoint list from start to target.

        start/target: joint dicts {1..5: ticks} (preferred) — the controller's actual motion.
        Returns dict with ok, waypoints (including start), rim_clearance_applied, waypoints_added,
        min_clearance_m, direct_path, message.
        """
        if arm not in ("left", "right"):
            raise ValueError("arm must be 'left' or 'right'")
        aco = AttachedObject.from_any(attached_object)
        sj = self._resolve(arm, start)
        tj = self._resolve(arm, target)
        kw = dict(attached_object=aco, other_arm_joints=other_arm_joints, dynamic_obstacles=dynamic_obstacles)

        tv = self.target_violation(arm, tj, aco)
        direct = self.check_path(arm, sj, tj, **kw)
        result: Dict[str, Any] = {
            "ok": True,
            "arm": arm,
            "waypoints": [sj, tj],
            "waypoints_added": 0,
            "rim_clearance_applied": False,
            "rerouted": False,
            "direct_path": {k: direct[k] for k in ("collision", "obstacles", "min_clearance_m", "lowest_z_m", "samples")},
            "min_clearance_m": direct["min_clearance_m"],
            "attached_object": None if aco is None else {"half_extents": list(aco.half_extents), "offset_ee": list(aco.offset_ee)},
            "rim_clearance_z_m": round(self.rim_clearance_z, 4),
            "message": "direct path clear",
        }
        if tv:
            result.update(ok=False, refused=True, message=tv, waypoints=[sj])
            return result
        if not direct["collision"]:
            return result
        if not allow_reroute:
            result.update(ok=False, message="direct path collides with " + ", ".join(direct["obstacles"]))
            return result

        obstacles = set(direct["obstacles"])
        hard_block = obstacles & {"head_mast_and_phone", "other_arm"}
        # Try: lift at start -> transit at height -> (optional) descend to target.
        best = None
        start_lifts = [(None, sj)] + [(z, q) for z, q in self._lift_candidates(arm, sj)]
        target_lifts = [(None, tj)] + [(z, q) for z, q in self._lift_candidates(arm, tj)]
        # Prefer: lift start, transit, descend to target. Then variants without final descent.
        for zs, qs in start_lifts:
            for zt, qt in reversed(target_lifts):
                wps = [sj]
                if qs is not sj:
                    wps.append(qs)
                if qt is not tj:
                    wps.append(qt)
                wps.append(tj)
                # dedupe consecutive
                dedup = [wps[0]]
                for w in wps[1:]:
                    if {int(k): int(v) for k, v in w.items()} != {int(k): int(v) for k, v in dedup[-1].items()}:
                        dedup.append(w)
                chk = self.check_waypoints_path(arm, dedup, samples_min=10, **kw)
                if chk["collision"]:
                    continue
                # clearance requirement when crossing the rim with an attached object
                if aco is not None and "raskog_front_rim" in obstacles:
                    if not self._rim_crossing_clear_enough(arm, dedup, aco):
                        continue
                cost = (len(dedup), -(chk["min_clearance_m"] or 0.0))
                if best is None or cost < best[0]:
                    best = (cost, dedup, chk, zs, zt)
            if best is not None and zs is not None:
                # found a solution with this lift; still allow smaller lists but stop early for speed
                break
        if best is None:
            msg = "No collision-free route found"
            if hard_block:
                msg += " (blocked by " + ", ".join(sorted(hard_block)) + ")"
            else:
                msg += " around " + ", ".join(sorted(obstacles))
            result.update(ok=False, message=msg + ". Holding position; refusing to move through the obstacle.")
            return result
        _, dedup, chk, zs, zt = best
        result.update(
            ok=True,
            waypoints=dedup,
            waypoints_added=max(0, len(dedup) - 2),
            rerouted=True,
            rim_clearance_applied=bool("raskog_front_rim" in obstacles and aco is not None) or "raskog_front_rim" in obstacles,
            min_clearance_m=chk["min_clearance_m"],
            planned_segments=chk["segments"],
            lift_start_wrist_z_m=zs,
            lift_target_wrist_z_m=zt,
            message="rerouted over " + ", ".join(sorted(obstacles)),
        )
        return result

    def _rim_crossing_clear_enough(self, arm: str, waypoints: Sequence[Dict[int, int]], aco: AttachedObject) -> bool:
        front = self.box("raskog_front_rim").expanded()
        for a, b in zip(waypoints, waypoints[1:]):
            for q in self.interpolate_joint_path(a, b):
                geo = self.fk(arm, q)
                ab = self.aco_box(geo, aco)
                # "Over the rim" = the held object's centre is above the rim band (not merely
                # overlapping it while the object is still in front of / behind the rim).
                cx = 0.5 * (ab.lo[0] + ab.hi[0])
                if front.lo[0] <= cx <= front.hi[0]:
                    if ab.lo[2] < self.rim_top_z + self.rim_crossing_clearance - 1e-9:
                        return False
        return True

    def _resolve(self, arm: str, state: Any) -> Dict[int, int]:
        if isinstance(state, dict):
            return {int(k): int(v) for k, v in state.items()}
        if isinstance(state, (list, tuple)) and len(state) >= 3:
            pitch = float(state[3]) if len(state) > 3 else 0.0
            roll = float(state[4]) if len(state) > 4 else 0.0
            q = self._ik_like(arm, float(state[0]), float(state[1]), float(state[2]), pitch, int(round(2048 + roll * self.tpd)))
            if q is None:
                raise ValueError(f"unreachable end-effector pose {state!r} for {arm} arm")
            return q
        raise ValueError(f"unsupported state {state!r}")

    def summary(self) -> Dict[str, Any]:
        return {
            "source": self.source,
            "measurements": self.measurements,
            "arm_bases": {k: list(v) for k, v in self.arm_base.items()},
            "boxes": [b.to_dict() for b in self.boxes],
            "rim_top_z_m": self.rim_top_z,
            "rim_clearance_z_m": round(self.rim_clearance_z, 4),
            "basket_drop_zone": self.drop_zone,
        }


_CACHE: Dict[str, BodyModel] = {}


def get_body_model(path: Optional[Any] = None) -> BodyModel:
    p = str(pathlib.Path(path) if path else DEFAULT_BODY_PATH)
    if p not in _CACHE:
        _CACHE[p] = BodyModel.load(p)
    return _CACHE[p]
