#!/usr/bin/env python3
"""Two-arm SO-101 logistics cell -- CONCEPT VIDEO (Phase 1: dual SO-101).

Motions are SCRIPTED joint trajectories (cubic keyframe interpolation), not a learned policy.
The scene is built with the Isaac Lab API (Articulation + Camera sensors) and every frame is driven
through ScriptedController.act(), whose output has the same layout as an Isaac Lab
JointPositionAction for both arms (5 joints + gripper per arm), so a trained policy can replace it
later without touching the scene.

Usage
  Render both videos (Isaac Sim 5.1 + Isaac Lab 2.3 python):
      ~/isaaclab_ws/venv/bin/python concept_cell.py
  Plan + validate only (no Isaac Sim; checks reach, EE speed, clearance, collisions, tag visibility):
      ~/isaaclab_ws/venv/bin/python concept_cell.py --plan-only
  Render only the first N frames (quick look):
      ~/isaaclab_ws/venv/bin/python concept_cell.py --max-frames 90

Frames: metres, Z up, X forward from the robots, Y to the robots' left.
All editable parameters live in CONFIG below.
"""

# ======================================================================================
# CONFIG -- every pose, position and timing in one place
# ======================================================================================
CONFIG = {
    "paths": {
        "urdf": "assets/so101/so101_new_calib.urdf",   # TheRobotStudio/SO-ARM100 Simulation/SO101
        "build_dir": "build",                         # patched URDF copy + converted USD cache
        "out_dir": "out",
        "video_top": "concept_cell.mp4",
        "video_grid": "concept_cell_grid.mp4",
        "plan_report": "plan_report.json",
    },
    "video": {
        "fps": 30,
        "top_res": (1280, 720),
        "wrist_res": (640, 480),
        "caption": "Concept video – Isaac Sim",
        "phase_tag": "Phase 1 · dual SO-101 · scripted joint trajectories (not a learned policy)",
        "font": "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "font_bold": "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "warmup_frames": 30,          # RTX settle frames before recording
        "crf_quality": 8,             # imageio quality (0-10)
    },
    "render": {
        "physics_dt": 1.0 / 60.0,
        "rendering_mode": "quality",  # isaaclab RenderCfg: performance | balanced | quality
        "dome_intensity": 380.0,
        "key_light_intensity": 1300.0,
        "arm_print_color": (0.93, 0.93, 0.95),   # override of the URDF's yellow printed parts
        "background_floor_z": -0.75,
    },
    # warehouse dressing (NVIDIA Isaac assets, see warehouse_env.py for all keys/defaults)
    "environment": {
        "enabled": True,
        "props_extra": [],
        # review 12-15: the default path kept the top-camera mast in the right foreground (5 of 11 sampled shots)
        "hero_path": [
            (0.0, (-3.6, 2.9, 2.1), (0.6, 0.0, -0.1)),
            (5.0, (-0.95, 0.95, 0.62), (0.42, 0.0, 0.05)),
            (14.0, (0.35, 1.15, 0.70), (0.40, 0.0, 0.05)),       # side-on, mast at the frame edge
            (24.0, (1.30, 0.20, 0.80), (0.30, 0.0, 0.08)),       # across the table: arms face the camera for scan/handover
            (34.0, (0.40, -1.15, 0.70), (0.40, 0.0, 0.05)),
            (42.0, (-0.9, -1.4, 0.95), (0.42, 0.0, 0.05)),
        ],
    },
    "video_hero": "concept_cell_cinematic.mp4",
    "scene": {
        "table": {"size": (1.2, 0.8, 0.04), "center_xy": (0.40, 0.0), "color": (0.60, 0.61, 0.63)},
        "arms": {
            "left":  {"base": (0.178, -0.125, 0.0)},
            "right": {"base": (0.178, +0.125, 0.0)},
        },
        "box": {"center": (0.45, -0.05, 0.0), "inner": (0.30, 0.12, 0.08), "wall": 0.005,
                "color": (0.97, 0.74, 0.05)},
        # size is (x, y, z): long side along Y so the pick face is within comfortable reach
        # perforated plate on four corner legs (the right gripper's rest pose slides under the plate)
        "stand": {"center": (0.42, 0.18, 0.0), "size": (0.12, 0.30, 0.10), "plate": 0.006, "leg": 0.014,
                  "hole_radius": 0.0045, "hole_pitch": 0.018, "color": (0.96, 0.96, 0.96)},
        "plush": {
            # capsule body lying along +X (head at +X), ears on the head, tag on the face (head end, +X)
            "radius": 0.025,
            "length": 0.17,           # tip-to-tip incl. caps; >= ~0.16 needed for the 0.08 m handover gap
            "ear_radius": 0.010, "ear_height": 0.026, "ear_back": 0.030, "ear_spread": 0.013,
            "color": (1.0, 0.80, 0.22), "ear_color": (0.96, 0.70, 0.15),
            "tag_size": 0.04, "tag_thickness": 0.002, "tag_color": (0.05, 0.72, 0.18),
            "eye_color": (0.08, 0.06, 0.05),
            "tail_overhang": 0.05,    # tail sticks out over the stand's near (-X) edge
            "y": 0.18,
        },
        "top_camera": {"height": 0.90, "behind_bases": 0.17, "pitch_down_deg": 60.0, "hfov_deg": 70.0,
                       "mast_style": "truss", "mast_color": (0.05, 0.05, 0.06)},
        "bench_kit": {"estop": (-0.10, -0.32), "ctrl": (-0.09, 0.25)},
        "box_label": ["BIN A-01", "ORDER #1024 · SKU-01"],
        "wrist_camera": {"hfov_deg": 90.0,      # review (12-15): 70 deg + near aim -> jaw filled 1/3 of the frame
                         # side mount beside the jaws (TCP frame: z along the fingers, x toward the fixed jaw),
                         # looking at a point just beyond the finger tips
                         "pos_tcp": (-0.010, 0.052, -0.078), "aim_tcp": (-0.020, 0.0, 0.16)},
    },
    # joint order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll (degrees)
    "poses_deg": {
        "rest": [0.0, -100.0, 95.0, 70.0, 0.0],
        "observe_right": [-3.0, -80.0, 24.4, 60.0, -4.7],
        "observe_left": [3.0, -80.0, 24.4, 70.0, 4.7],
    },
    # the given rest pose puts the gripper ~14 mm below the table top; if True, wrist_flex of the rest pose
    # is reduced just enough to clear the table by rest_clearance (logged in the plan report)
    "fix_rest_table_contact": True,
    "rest_clearance": 0.002,
    "gripper_rad": {"closed_empty": 0.0, "open": 1.0, "on_plush": 0.52},
    "grasp": {
        "g_offset_tcp": (-0.023, 0.0, -0.020),   # grasp centre between the jaws, TCP frame
        "right_inset": 0.020,       # right grasp centre from the tail tip (crosswise grasp)
        "pick_above_centre": 0.004,
        "pregrasp_clear": 0.07,
        "left_depth": 0.012,        # left grasp centre inside the head tip (end-on grasp)
    },
    "scan": {"lift": 0.10, "roll_sweep_deg": 150.0, "facing_cos": 0.86,
             "hsv_lo": (45, 110, 50), "hsv_hi": (88, 255, 255), "min_score": 0.45, "consecutive": 3},
    "handover": {"plush_centre": (0.31, 0.0, 0.26), "left_pitch_down_deg": 10.0,
                 "left_standoff": 0.06, "right_retreat": 0.06},
    "place": {"plush_centre_xy": (0.45, -0.05), "nose_down_deg": 30.0, "rim_clear": 0.02,
              "preplace_up": 0.06, "retreat_up": 0.08},
    "limits": {"ee_speed_max": 0.15, "speed_margin": 0.93, "min_clearance": 0.08, "joint_margin_deg": 0.5},
    # Timeline. Each step: min duration (s; stretched automatically if the EE speed limit needs it),
    # targets per arm (None = hold), gripper per arm (None = hold), events fired at the END of the step.
    "timeline": [
        {"name": "intro",        "act": "Intro",      "dur": 3.0, "R": "observe", "L": "observe"},
        {"name": "R_open",       "act": "Act 1 · Pick (right arm)", "dur": 0.8, "gR": "open"},
        {"name": "R_pregrasp",   "act": "Act 1 · Pick (right arm)", "dur": 2.5, "R": "pregrasp"},
        {"name": "R_descend",    "act": "Act 1 · Pick (right arm)", "dur": 2.0, "R": "grasp"},
        {"name": "R_close",      "act": "Act 1 · Pick (right arm)", "dur": 0.8, "gR": "on_plush", "events": ["attach_R"]},
        {"name": "R_lift",       "act": "Act 1 · Pick (right arm)", "dur": 2.0, "R": "lift"},
        {"name": "scan_present", "act": "Act 2 · Scan SKU tag",    "dur": 2.0, "R": "scan_present"},
        {"name": "scan_roll",    "act": "Act 2 · Scan SKU tag",    "dur": 4.5, "R": "scan"},
        {"name": "scan_hold",    "act": "Act 2 · Scan SKU tag",    "dur": 1.0},
        {"name": "to_handover",  "act": "Act 2.5 · Handover", "dur": 3.0, "R": "handover", "L": "pre_handover", "gL": "open"},
        {"name": "L_approach",   "act": "Act 2.5 · Handover", "dur": 2.0, "L": "handover"},
        {"name": "L_close",      "act": "Act 2.5 · Handover", "dur": 0.8, "gL": "on_plush", "events": ["attach_L"]},
        {"name": "R_release",    "act": "Act 2.5 · Handover", "dur": 0.8, "gR": "open", "events": ["handover_done"]},
        {"name": "R_retreat",    "act": "Act 2.5 · Handover", "dur": 1.5, "R": "retreat"},
        {"name": "R_clear",      "act": "Act 3 · Place (left arm)", "dur": 2.0, "R": "observe", "gR": "closed_empty"},
        {"name": "to_box",       "act": "Act 3 · Place (left arm)", "dur": 3.0, "L": "pre_place"},
        {"name": "L_descend",    "act": "Act 3 · Place (left arm)", "dur": 1.5, "L": "place"},
        {"name": "L_release",    "act": "Act 3 · Place (left arm)", "dur": 0.8, "gL": "open", "events": ["release"]},
        {"name": "halt",         "act": "Act 3 · Place (left arm)", "dur": 1.5},
        {"name": "L_retreat",    "act": "Act 3 · Place (left arm)", "dur": 1.5, "L": "post_place", "events": ["complete_at_start"]},
        {"name": "to_rest",      "act": "Return to rest", "dur": 3.5, "R": "rest", "L": "rest", "gL": "closed_empty"},
        {"name": "outro",        "act": "Return to rest", "dur": 1.5},
    ],
    "text": {
        "title": "Order #1024 – SKU-01",
        "title_sub": "Two-arm SO-101 logistics cell",
        "verified": "SKU-01 VERIFIED ✓",
        "not_verified": "SKU-01 NOT VERIFIED",
        "handover": "HANDOVER right → left ✓",
        "halt": "HALT – release detected",
        "complete": "ORDER COMPLETE",
        "controller": "Controller: scripted keyframes · policy slot = Isaac Lab JointPositionAction (2×6)",
    },
}

# ======================================================================================
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
JOINTS5 = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
GRIP_PARTS = ["wrist_link", "gripper_link", "moving_jaw_so101_v1_link"]


def P(rel):
    return rel if os.path.isabs(rel) else os.path.join(HERE, rel)


def tf(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def smoothstep(s):
    return s * s * (3.0 - 2.0 * s)


def interp_q(q0, q1, x, win=None):
    """Cubic (smoothstep) joint interpolation; win = {joint_name: (start, end)} fractions of the step
    let individual joints lead or lag (e.g. lift before extending the elbow)."""
    k = np.full(5, smoothstep(x))
    for name, (a, b) in (win or {}).items():
        k[JOINTS5.index(name)] = smoothstep(np.clip((x - a) / (b - a), 0.0, 1.0))
    return q0 + (q1 - q0) * k


# ======================================================================================
# Kinematics from the URDF (numpy)
# ======================================================================================
class SO101Kin:
    def __init__(self, urdf_path, joint_margin_deg=0.5):
        root = ET.parse(urdf_path).getroot()
        self.urdf_dir = os.path.dirname(urdf_path)
        self.joint_of = {}
        self.limits = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            T = tf(Rot.from_euler("xyz", [float(v) for v in o.get("rpy").split()]).as_matrix(),
                   [float(v) for v in o.get("xyz").split()])
            child = j.find("child").get("link")
            self.joint_of[child] = (j.get("name"), j.find("parent").get("link"), T, j.get("type"))
            lim = j.find("limit")
            if lim is not None and j.get("type") == "revolute":
                self.limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        order, seen = [], {"base_link"}

        def visit(link):
            if link in seen:
                return
            visit(self.joint_of[link][1])
            seen.add(link)
            order.append(link)
        for l in self.joint_of:
            visit(l)
        self.order = order
        m = math.radians(joint_margin_deg)
        self.lo = np.array([self.limits[n][0] + m for n in JOINTS5])
        self.hi = np.array([self.limits[n][1] - m for n in JOINTS5])
        self.visuals = {}
        for l in root.findall("link"):
            vis = []
            for v in l.findall("visual"):
                o = v.find("origin")
                T = tf(Rot.from_euler("xyz", [float(a) for a in o.get("rpy").split()]).as_matrix(),
                       [float(a) for a in o.get("xyz").split()])
                vis.append((os.path.join(self.urdf_dir, v.find("geometry/mesh").get("filename")), T))
            self.visuals[l.get("name")] = vis

    def clamp(self, q):
        return np.clip(q, self.lo, self.hi)

    def fk(self, q5, grip=0.0):
        q = dict(zip(JOINTS5, q5))
        q["gripper"] = grip
        out = {"base_link": np.eye(4)}
        for link in self.order:
            name, parent, T, typ = self.joint_of[link]
            M = out[parent] @ T
            if typ == "revolute":
                M = M @ tf(Rot.from_euler("z", q.get(name, 0.0)).as_matrix())
            out[link] = M
        return out


class Arm:
    def __init__(self, name, kin, base_xyz, g_offset):
        self.name, self.kin = name, kin
        self.Tb = tf(t=base_xyz)
        self.Tg = tf(t=g_offset)

    def links(self, q5, grip=0.0):
        return {k: self.Tb @ v for k, v in self.kin.fk(q5, grip).items()}

    def tcp(self, q5):
        return self.Tb @ self.kin.fk(q5)["gripper_frame_link"]

    def G(self, q5):
        return self.tcp(q5) @ self.Tg

    def ik(self, pos, aligns, seed, extra_seeds=(), w_rot=0.08):
        """Grasp-frame position + direction alignments [(v_in_G, v_world, weight)]."""
        pos = np.asarray(pos, float)

        def res(q):
            T = self.G(q)
            r = [T[:3, 3] - pos]
            for v_tool, v_world, w in aligns:
                r.append(w * w_rot * (T[:3, :3] @ v_tool - v_world))
            r.append(2e-4 * (q - seed))
            return np.concatenate(r)
        best = None
        for s in [seed, *extra_seeds]:
            s = np.clip(np.asarray(s, float), self.kin.lo + 1e-6, self.kin.hi - 1e-6)
            sol = least_squares(res, s, bounds=(self.kin.lo, self.kin.hi), xtol=1e-12, ftol=1e-12,
                                gtol=1e-12, max_nfev=800)
            if best is None or sol.cost < best.cost - 1e-9:
                best = sol
        T = self.G(best.x)
        perr = float(np.linalg.norm(T[:3, 3] - pos))
        aerr = [float(np.degrees(np.arccos(np.clip(np.dot(T[:3, :3] @ v, unit(w)), -1, 1))))
                for v, w, _ in aligns]
        return best.x, perr, aerr


# ======================================================================================
# Scene geometry helpers (shared by planner/validator and renderer)
# ======================================================================================
def derived_geometry(cfg):
    sc = cfg["scene"]
    pl = sc["plush"]
    st = sc["stand"]
    bx = sc["box"]
    L, r = pl["length"], pl["radius"]
    stand_x0 = st["center"][0] - st["size"][0] / 2
    plush_c = np.array([stand_x0 - pl["tail_overhang"] + L / 2, pl["y"], st["size"][2] + r])
    obst = []  # axis-aligned boxes (min, max) the robots/plush must not enter
    tb = sc["table"]
    obst.append(("table", np.array([tb["center_xy"][0] - tb["size"][0] / 2, tb["center_xy"][1] - tb["size"][1] / 2, -tb["size"][2]]),
                 np.array([tb["center_xy"][0] + tb["size"][0] / 2, tb["center_xy"][1] + tb["size"][1] / 2, 0.0])))
    sc_, ss = np.array(st["center"]), np.array(st["size"])
    obst.append(("stand_plate", sc_ - [ss[0] / 2, ss[1] / 2, -(ss[2] - st["plate"])], sc_ + [ss[0] / 2, ss[1] / 2, ss[2]]))
    for i, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        c = sc_ + [sx * (ss[0] / 2 - st["leg"] / 2), sy * (ss[1] / 2 - st["leg"] / 2), 0]
        obst.append((f"stand_leg{i}", c - [st["leg"] / 2, st["leg"] / 2, 0], c + [st["leg"] / 2, st["leg"] / 2, ss[2]]))
    bc, bi, w = np.array(bx["center"]), np.array(bx["inner"]), bx["wall"]
    ox, oy, h = bi[0] / 2 + w, bi[1] / 2 + w, bi[2] + w
    walls = {
        "box_floor": ([-ox, -oy, 0], [ox, oy, w]),
        "box_wall_-x": ([-ox, -oy, 0], [-bi[0] / 2, oy, h]),
        "box_wall_+x": ([bi[0] / 2, -oy, 0], [ox, oy, h]),
        "box_wall_-y": ([-ox, -oy, 0], [ox, -bi[1] / 2, h]),
        "box_wall_+y": ([-ox, bi[1] / 2, 0], [ox, oy, h]),
    }
    for k, (a, b) in walls.items():
        obst.append((k, bc + a, bc + b))
    tc = sc["top_camera"]
    cam_pos = np.array([sc["arms"]["left"]["base"][0] - tc["behind_bases"],
                        (sc["arms"]["left"]["base"][1] + sc["arms"]["right"]["base"][1]) / 2, tc["height"]])
    return {"plush_rest_c": plush_c, "obstacles": obst, "cam_pos": cam_pos, "box_rim_z": h,
            "box_floor_z": w}


def plush_points(cfg, n_ring=12, n_len=9):
    """Sample points on the plush body (plush frame: +X tail->head, origin at centre)."""
    pl = cfg["scene"]["plush"]
    L, r = pl["length"], pl["radius"]
    pts = []
    for x in np.linspace(-L / 2 + r, L / 2 - r, n_len):
        for a in np.linspace(0, 2 * np.pi, n_ring, endpoint=False):
            pts.append([x, r * np.cos(a), r * np.sin(a)])
    pts += [[-L / 2, 0, 0], [L / 2, 0, 0]]
    return np.array(pts)


def penetration(points, obstacles, skip=()):
    """Max penetration depth (m) of points into obstacle AABBs, with the obstacle name."""
    worst, who = 0.0, ""
    for name, lo, hi in obstacles:
        if name in skip:
            continue
        inside = np.all((points > lo) & (points < hi), axis=1)
        if inside.any():
            p = points[inside]
            d = np.minimum(p - lo, hi - p).min(axis=1).max()
            if d > worst:
                worst, who = float(d), name
    return worst, who


# ======================================================================================
# Planner: IK keyframes -> timed cubic trajectories -> per-frame state
# ======================================================================================
class Plan:
    pass


def build_plan(cfg, verbose=True):
    lim = cfg["limits"]
    kin = SO101Kin(P(cfg["paths"]["urdf"]), lim["joint_margin_deg"])
    g = cfg["grasp"]
    arms = {k: Arm(k, kin, cfg["scene"]["arms"][k]["base"], g["g_offset_tcp"]) for k in ("left", "right")}
    R, Lf = arms["right"], arms["left"]
    geo = derived_geometry(cfg)
    pl = cfg["scene"]["plush"]
    Lp, rp = pl["length"], pl["radius"]
    log = []

    def note(msg):
        log.append(msg)
        if verbose:
            print("  " + msg)

    deg = {k: kin.clamp(np.radians(v)) for k, v in cfg["poses_deg"].items()}
    for k, v in cfg["poses_deg"].items():
        if not np.allclose(np.radians(v), deg[k]):
            note(f"pose '{k}' clamped to joint limits (margin {lim['joint_margin_deg']} deg): "
                 f"{np.round(np.degrees(deg[k]), 1).tolist()}")
    rest = {"right": deg["rest"].copy(), "left": deg["rest"].copy()}
    if cfg.get("fix_rest_table_contact"):
        names = [l for l in kin.order if kin.visuals.get(l) and l != "base_link"]
        lp = mesh_points(kin, names, n_per_mesh=120)
        for side in ("right", "left"):
            arm = arms[side]

            def worst(q):
                pts = world_pts(arm, q, cfg["gripper_rad"]["closed_empty"], lp, names)
                lo_z = -(pts[:, 2].min() - cfg["rest_clearance"])
                return max(lo_z, penetration(pts, [o for o in geo["obstacles"] if o[0] != "table"])[0])
            obs = deg["observe_" + side]

            def path_worst(q):
                return worst(q)
            q0 = rest[side].copy()
            w0 = path_worst(q0)
            if w0 > 0:
                out = -1.0 if side == "right" else 1.0      # +pan swings toward -Y
                best = None
                for dp in np.arange(0.0, 12.01, 1.0):
                    for dw in np.arange(0.0, 30.01, 1.0):
                        cost = dp + dw
                        if best is not None and cost >= best[0]:
                            continue
                        q = q0 + np.radians([out * dp, 0, 0, -dw, 0])
                        if path_worst(q) <= 0:
                            best = (cost, q)
                if best is None:
                    note(f"rest pose ({side}): could not clear {w0 * 1000:.1f} mm contact")
                else:
                    rest[side] = best[1]
                    d = np.degrees(best[1] - q0)
                    note(f"rest pose ({side}): {w0 * 1000:.1f} mm contact with table/props -> "
                         f"shoulder_pan {d[0]:+.0f} deg, wrist_flex {d[3]:+.0f} deg (fix_rest_table_contact)")
    targets = {"right": {"rest": rest["right"], "observe": deg["observe_right"]},
               "left": {"rest": rest["left"], "observe": deg["observe_left"]}}
    seeds_common = [deg["rest"], np.radians([0, -40, 40, 60, 0]), np.radians([0, 0, 0, 60, 0]),
                    np.radians([20, -20, 30, 40, 90]), np.radians([-20, -20, 30, 40, -90])]

    # ---------- Act 1: right arm crosswise top-down grasp near the tail ----------
    Tp_rest = tf(t=geo["plush_rest_c"])
    u0 = np.array([1.0, 0, 0])
    grasp_pt = geo["plush_rest_c"] - u0 * (Lp / 2 - g["right_inset"]) + [0, 0, g["pick_above_centre"]]
    best = None
    for ysign in (+1, -1):
        q, pe, ae = R.ik(grasp_pt, [(np.array([0, 0, 1.0]), np.array([0, 0, -1.0]), 0.35),
                                    (np.array([1.0, 0, 0]), np.array([0, ysign, 0.0]), 0.35)],
                         targets["right"]["observe"], seeds_common)
        score = pe + 0.002 * sum(ae)
        if best is None or score < best[0]:
            best = (score, q, pe, ae)
    _, q_grasp, pe, ae = best
    note(f"R grasp IK: pos err {pe * 1000:.1f} mm, approach err {ae[0]:.1f} deg, finger-axis err {ae[1]:.1f} deg")
    targets["right"]["grasp"] = q_grasp
    TG = R.G(q_grasp)
    q_pre, pe, ae = R.ik(TG[:3, 3] + [0, 0, g["pregrasp_clear"]], [(np.eye(3)[i], TG[:3, i], 0.3) for i in (0, 2)], q_grasp)
    note(f"R pregrasp IK: pos err {pe * 1000:.1f} mm")
    targets["right"]["pregrasp"] = q_pre
    T_rel_R = np.linalg.inv(TG) @ Tp_rest           # plush in right grasp frame (fixed after attach)
    axis_in_GR = T_rel_R[:3, :3] @ u0                  # plush tail->head axis in right G frame

    # ---------- Act 2: scan pose (tag normal = plush axis -> top camera) ----------
    lift_pt = TG[:3, 3] + [0, 0, cfg["scan"]["lift"]]
    tag_guess = lift_pt + np.array([0, 0, 0.1])
    c_dir = unit(geo["cam_pos"] - tag_guess)
    for _ in range(3):
        q_scan, pe, ae = R.ik(lift_pt, [(axis_in_GR, c_dir, 1.0)], q_grasp, seeds_common)
        T_tag = R.G(q_scan) @ T_rel_R @ tf(t=[Lp / 2, 0, 0])
        c_dir = unit(geo["cam_pos"] - T_tag[:3, 3])
    note(f"R scan IK: pos err {pe * 1000:.1f} mm, tag-normal-to-camera err {ae[0]:.1f} deg, "
         f"roll* = {math.degrees(q_scan[4]):.1f} deg")
    sweep = math.radians(cfg["scan"]["roll_sweep_deg"])
    best = None
    for sgn in (+1, -1):
        r0 = q_scan[4] + sgn * sweep
        if not (kin.lo[4] <= r0 <= kin.hi[4]):
            continue
        worst = 0.0
        for s in np.linspace(0, 1, 25):
            q = q_scan.copy()
            q[4] = r0 + (q_scan[4] - r0) * s
            pts = (R.G(q) @ T_rel_R)[:3, :3] @ plush_points(cfg).T
            pts = pts.T + (R.G(q) @ T_rel_R)[:3, 3]
            worst = max(worst, penetration(pts, geo["obstacles"])[0])
        if best is None or worst < best[0]:
            best = (worst, r0)
    q_present = q_scan.copy()
    q_present[4] = best[1]
    q_lift, pe, _ = R.ik(lift_pt, [(np.eye(3)[i], TG[:3, i], 0.3) for i in (0, 2)], q_grasp)
    note(f"R lift IK (straight up {cfg['scan']['lift']:.2f} m): pos err {pe * 1000:.1f} mm")
    targets["right"]["lift"] = q_lift
    targets["right"]["scan_present"] = q_present
    targets["right"]["scan"] = q_scan
    note(f"scan sweep starts at roll {math.degrees(best[1]):.1f} deg "
         f"({'+' if best[1] > q_scan[4] else '-'}{cfg['scan']['roll_sweep_deg']:.0f} deg from facing)")

    # ---------- Act 2.5: handover geometry ----------
    ho = cfg["handover"]
    C = np.array(ho["plush_centre"], float)
    beta = math.radians(ho["left_pitch_down_deg"])
    lb = np.array(cfg["scene"]["arms"]["left"]["base"], float)
    u = np.array([-1.0, 0, 0])
    for _ in range(30):                       # plush axis must lie in the left arm's pan plane
        head_grip = C + u * (Lp / 2 - g["left_depth"])
        h = unit((head_grip - lb)[:2])
        aL = np.array([h[0] * math.cos(beta), h[1] * math.cos(beta), -math.sin(beta)])
        u = -aL
    head_grip = C + u * (Lp / 2 - g["left_depth"])
    right_grip = C - u * (Lp / 2 - g["right_inset"])
    q_hR, pe, ae = R.ik(right_grip, [(axis_in_GR, u, 1.0)], q_scan, seeds_common)
    note(f"R handover IK: pos err {pe * 1000:.1f} mm, plush-axis err {ae[0]:.1f} deg")
    targets["right"]["handover"] = q_hR
    T_plush_H = R.G(q_hR) @ T_rel_R
    u_act = T_plush_H[:3, :3] @ u0
    head_grip = T_plush_H[:3, 3] + u_act * (Lp / 2 - g["left_depth"])
    aL = -u_act
    xL = unit(np.cross(aL, [0, 0, 1.0]))      # fingers close horizontally across the head
    best = None
    for xs in (+1, -1):
        q, pe, ae = Lf.ik(head_grip, [(np.array([0, 0, 1.0]), aL, 1.0), (np.array([1.0, 0, 0]), xs * xL, 0.5)],
                          targets["left"]["observe"], seeds_common)
        sc_ = pe + 0.002 * ae[0] + 0.0002 * ae[1]
        if best is None or sc_ < best[0]:
            best = (sc_, q, pe, ae)
    _, q_hL, pe, ae = best
    note(f"L handover IK: pos err {pe * 1000:.1f} mm, approach err {ae[0]:.1f} deg, finger err {ae[1]:.1f} deg")
    targets["left"]["handover"] = q_hL
    TGL = Lf.G(q_hL)
    q_preL, pe, _ = Lf.ik(TGL[:3, 3] - TGL[:3, 2] * ho["left_standoff"],
                          [(np.eye(3)[i], TGL[:3, i], 0.3) for i in (0, 2)], q_hL)
    note(f"L pre-handover IK: pos err {pe * 1000:.1f} mm")
    targets["left"]["pre_handover"] = q_preL
    T_rel_L = np.linalg.inv(TGL) @ T_plush_H
    TGR = R.G(q_hR)
    q_retR, pe, _ = R.ik(TGR[:3, 3] - TGR[:3, 2] * ho["right_retreat"] + [0, 0.03, 0.03],
                         [(np.eye(3)[i], TGR[:3, i], 0.1) for i in (0, 2)], q_hR)
    note(f"R retreat IK: pos err {pe * 1000:.1f} mm")
    targets["right"]["retreat"] = q_retR

    # ---------- Act 3: place into the box (nose-down release above the rim) ----------
    pc = cfg["place"]
    gam = math.radians(pc["nose_down_deg"])
    z_c = geo["box_rim_z"] + pc["rim_clear"] + rp + (Lp / 2 - rp) * math.sin(gam)
    Cp = np.array([pc["plush_centre_xy"][0], pc["plush_centre_xy"][1], z_c])
    axis_in_GL = T_rel_L[:3, :3] @ u0
    u = np.array([-1.0, 0, 0])
    for _ in range(30):
        hg = Cp + u * (Lp / 2 - g["left_depth"])
        h = unit((hg - lb)[:2])
        u = -np.array([h[0] * math.cos(gam), h[1] * math.cos(gam), -math.sin(gam)])
    hg = Cp + u * (Lp / 2 - g["left_depth"])
    # left G position is fixed relative to the plush: solve on the plush axis directly
    q_place, pe, ae = Lf.ik(hg, [(axis_in_GL, u, 1.0)], q_hL, seeds_common)
    note(f"L place IK: pos err {pe * 1000:.1f} mm, plush-axis err {ae[0]:.1f} deg")
    targets["left"]["place"] = q_place
    TGP = Lf.G(q_place)
    q_pp, pe, _ = Lf.ik(TGP[:3, 3] + [0, 0, pc["preplace_up"]], [(np.eye(3)[i], TGP[:3, i], 1.0) for i in (0, 2)], q_place)
    note(f"L pre-place IK: pos err {pe * 1000:.1f} mm")
    targets["left"]["pre_place"] = q_pp
    q_post, pe, _ = Lf.ik(TGP[:3, 3] + [0, 0, pc["retreat_up"]], [(np.eye(3)[i], TGP[:3, i], 1.0) for i in (0, 2)], q_place)
    targets["left"]["post_place"] = q_post

    # plush resting pose in the box after release
    T_release = TGP @ T_rel_L
    u_rel = T_release[:3, :3] @ u0
    yaw = math.atan2(u_rel[1], u_rel[0])
    bi = cfg["scene"]["box"]["inner"]
    # largest yaw (about the box axis) that still fits the inner width
    max_dev = math.asin(np.clip((bi[1] - 2 * rp - 0.006) / (Lp - 2 * rp), -1, 1))
    yaw_box = 0.0 if abs(math.cos(yaw)) >= 0 else 0.0
    base_yaw = 0.0 if math.cos(yaw) >= 0 else math.pi
    dev = (yaw - base_yaw + math.pi) % (2 * math.pi) - math.pi
    dev = float(np.clip(dev, -max_dev, max_dev))
    roll_keep = Rot.from_matrix(T_release[:3, :3]).as_euler("ZYX")[2]
    R_rest_box = Rot.from_euler("ZYX", [base_yaw + dev, 0.0, roll_keep]).as_matrix()
    bc = np.array(cfg["scene"]["box"]["center"], float)
    T_box_rest = tf(R_rest_box, [bc[0], bc[1], geo["box_floor_z"] + rp + 0.001])
    _ = yaw_box

    # ---------- timeline ----------
    fps = cfg["video"]["fps"]
    vmax = lim["ee_speed_max"] * lim["speed_margin"]
    grip_val = cfg["gripper_rad"]
    cur = {"right": targets["right"]["rest"].copy(), "left": targets["left"]["rest"].copy()}
    curg = {"right": grip_val["closed_empty"], "left": grip_val["closed_empty"]}
    segs, t = [], 0.0
    for step in cfg["timeline"]:
        seg = {"name": step["name"], "act": step["act"], "t0": t, "events": step.get("events", [])}
        need = step["dur"]
        for arm, key, gkey in (("right", "R", "gR"), ("left", "L", "gL")):
            q0, q1 = cur[arm], (targets[arm][step[key]] if step.get(key) else cur[arm])
            g0, g1 = curg[arm], (grip_val[step[gkey]] if step.get(gkey) else curg[arm])
            win = step.get("win", {}).get(key)
            seg[arm] = (q0.copy(), q1.copy(), g0, g1, win)
            if not np.allclose(q0, q1):
                ss = np.linspace(0, 1, 121)
                pts = np.array([arms[arm].tcp(interp_q(q0, q1, s, win))[:3, 3] for s in ss])
                v1 = np.linalg.norm(np.diff(pts, axis=0), axis=1).max() * (len(ss) - 1)  # m per unit-time
                need = max(need, v1 / vmax)
            cur[arm], curg[arm] = q1, g1
        dur = math.ceil(need * fps) / fps
        if dur > step["dur"] + 1e-6:
            note(f"step '{step['name']}' stretched {step['dur']:.2f}s -> {dur:.2f}s for the EE speed limit")
        seg["dur"] = dur
        t += dur
        seg["t1"] = t
        segs.append(seg)
    T_total = t
    n_frames = int(round(T_total * fps))
    ev_t = {}
    for s in segs:
        for e in s["events"]:
            ev_t[e] = s["t0"] if e.endswith("_at_start") else s["t1"]

    def state_at(tt):
        for s in segs:
            if tt <= s["t1"] + 1e-9 or s is segs[-1]:
                x = 0.0 if s["dur"] == 0 else np.clip((tt - s["t0"]) / s["dur"], 0, 1)
                k = smoothstep(x)
                out = {"seg": s}
                for arm in ("right", "left"):
                    q0, q1, g0, g1, win = s[arm]
                    out[arm] = (interp_q(q0, q1, x, win), g0 + (g1 - g0) * k)
                return out
        raise RuntimeError

    # drop/settle animation after release
    t_rel = ev_t["release"]
    drop_h = T_release[2, 3] - T_box_rest[2, 3]
    t_fall = math.sqrt(2 * max(drop_h, 1e-3) / 9.81)
    t_settle = 0.35
    slerp = Slerp([0, 1], Rot.from_matrix([T_release[:3, :3], T_box_rest[:3, :3]]))

    def plush_pose(tt, st):
        if tt < ev_t["attach_R"]:
            return Tp_rest
        if tt < ev_t["attach_L"]:
            return R.G(st["right"][0]) @ T_rel_R
        if tt < t_rel:
            return Lf.G(st["left"][0]) @ T_rel_L
        dt = tt - t_rel
        if dt < t_fall + t_settle:   # free fall while tipping over; the tail keeps the body above the floor
            s = min(1.0, dt / (t_fall + t_settle))
            Rm = slerp(smoothstep(s)).as_matrix()
            pos = T_release[:3, 3] + (T_box_rest[:3, 3] - T_release[:3, 3]) * min(1.0, (dt / t_fall) ** 2)
            tilt = abs((Rm @ u0)[2])
            pos[2] = max(pos[2], T_box_rest[2, 3] + (Lp / 2 - rp) * tilt)
            return tf(Rm, pos)
        return T_box_rest

    frames = []
    for i in range(n_frames + 1):
        tt = i / fps
        st = state_at(tt)
        frames.append({"t": tt, "qR": st["right"][0], "gR": st["right"][1], "qL": st["left"][0],
                       "gL": st["left"][1], "seg": st["seg"]["name"], "act": st["seg"]["act"],
                       "plush": plush_pose(tt, st)})

    plan = Plan()
    plan.cfg, plan.kin, plan.arms, plan.geo = cfg, kin, arms, geo
    plan.targets, plan.segs, plan.frames, plan.ev_t = targets, segs, frames, ev_t
    plan.T_total, plan.log = T_total, log
    plan.scan_seg = [s for s in segs if s["name"] == "scan_roll"][0]
    return plan


# ======================================================================================
# Validator: EE speed, gripper/wrist clearance, collisions, tag visibility
# ======================================================================================
def mesh_points(kin, links, n_per_mesh=350, seed=0):
    import trimesh
    rng = np.random.default_rng(seed)
    out = {}
    for link in links:
        pts = []
        for f, T in kin.visuals.get(link, []):
            m = trimesh.load(f, force="mesh")
            sp, _ = trimesh.sample.sample_surface(m, n_per_mesh, seed=int(rng.integers(1 << 30)))
            v = m.vertices[rng.choice(len(m.vertices), min(len(m.vertices), n_per_mesh // 2), replace=False)]
            p = np.vstack([sp, v])
            pts.append((T @ np.c_[p, np.ones(len(p))].T).T[:, :3])
        if pts:
            out[link] = np.vstack(pts)
    return out


def world_pts(arm, q, grip, link_pts, names):
    L = arm.links(q, grip)
    return np.vstack([(L[n][:3, :3] @ link_pts[n].T).T + L[n][:3, 3] for n in names if n in link_pts])


def validate(plan, verbose=True):
    cfg, kin, arms, geo = plan.cfg, plan.kin, plan.arms, plan.geo
    lim = cfg["limits"]
    fps = cfg["video"]["fps"]
    all_links = [l for l in kin.order if l in kin.visuals and kin.visuals[l]]
    moving = [l for l in all_links if l not in ("base_link",)]
    lp = mesh_points(kin, all_links)
    ppts = plush_points(cfg)
    tcpR = np.array([arms["right"].tcp(f["qR"])[:3, 3] for f in plan.frames])
    tcpL = np.array([arms["left"].tcp(f["qL"])[:3, 3] for f in plan.frames])
    vR = np.r_[0, np.linalg.norm(np.diff(tcpR, axis=0), axis=1) * fps]
    vL = np.r_[0, np.linalg.norm(np.diff(tcpL, axis=0), axis=1) * fps]
    rep = {"duration_s": plan.T_total, "frames": len(plan.frames),
           "ee_speed_max_right": float(vR.max()), "ee_speed_max_left": float(vL.max())}
    clear_min, clear_at = 1e9, None
    body_min, body_at = 1e9, None
    pen = {}
    vis = []
    seg_names = [f["seg"] for f in plan.frames]
    per_frame = []
    rel_t = plan.ev_t["release"]
    for i, f in enumerate(plan.frames):
        gpR = world_pts(arms["right"], f["qR"], f["gR"], lp, GRIP_PARTS)
        gpL = world_pts(arms["left"], f["qL"], f["gL"], lp, GRIP_PARTS)
        d = cKDTree(gpR).query(gpL)[0].min()
        if d < clear_min:
            clear_min, clear_at = float(d), (round(f["t"], 2), f["seg"])
        bR = world_pts(arms["right"], f["qR"], f["gR"], lp, moving)
        bL = world_pts(arms["left"], f["qL"], f["gL"], lp, moving)
        db = cKDTree(bR).query(bL)[0].min()
        if db < body_min:
            body_min, body_at = float(db), (round(f["t"], 2), f["seg"])
        for who, pts in (("right", bR), ("left", bL)):
            p, o = penetration(pts, geo["obstacles"])
            key = f"{who}:{f['seg']}"
            if p > pen.get(key, (0, ""))[0]:
                pen[key] = (p, o)
        T = f["plush"]
        wp = (T[:3, :3] @ ppts.T).T + T[:3, 3]
        settle = f["t"] >= rel_t
        p, o = penetration(wp - [0, 0, 0.0005] if not settle else wp + [0, 0, 0.0005], geo["obstacles"],
                           skip=("stand_plate",) if f["t"] < plan.ev_t["attach_R"] + 0.6 else ())
        if p > 0.002:
            key = f"plush:{f['seg']}"
            if p > pen.get(key, (0, ""))[0]:
                pen[key] = (p, o)
        # tag facing the top camera
        tag = T @ tf(t=[cfg["scene"]["plush"]["length"] / 2 + 0.002, 0, 0])
        n = T[:3, :3] @ np.array([1.0, 0, 0])
        cdir = unit(geo["cam_pos"] - tag[:3, 3])
        facing = float(np.dot(n, cdir))
        # occlusion: robot points within 1.5 cm of the tag->camera ray
        occl = False
        if facing > 0.5:
            seg = geo["cam_pos"] - tag[:3, 3]
            Lseg = np.linalg.norm(seg)
            for pts in (bR, bL):
                rel = pts - tag[:3, 3]
                s = np.clip(rel @ seg / Lseg ** 2, 0, 1)
                dist = np.linalg.norm(rel - np.outer(s, seg), axis=1)
                if np.any((dist < 0.015) & (s > 0.06)):
                    occl = True
        vis.append((facing, occl))
        per_frame.append({"vR": float(vR[i]), "vL": float(vL[i]), "clear": float(d), "facing": facing,
                          "occluded": occl})
    rep["gripper_wrist_clearance_min"] = clear_min
    rep["gripper_wrist_clearance_at"] = clear_at
    ho = [k for k, f in enumerate(plan.frames) if f["seg"] in ("to_handover", "L_approach", "L_close", "R_release", "R_retreat")]
    rep["handover_clearance_min"] = float(min(per_frame[k]["clear"] for k in ho))
    rep["arm_body_clearance_min"] = body_min
    rep["arm_body_clearance_at"] = body_at
    rep["penetrations_mm"] = {k: [round(v[0] * 1000, 1), v[1]] for k, v in sorted(pen.items()) if v[0] > 0.001}
    s0, s1 = plan.scan_seg["t0"], plan.scan_seg["t1"]
    scan_idx = [k for k, f in enumerate(plan.frames) if s0 <= f["t"] <= s1 + 1.2]
    fc = cfg["scan"]["facing_cos"]
    det = [k for k in scan_idx if vis[k][0] >= fc and not vis[k][1]]
    rep["scan_best_facing_deg"] = float(np.degrees(np.arccos(max(vis[k][0] for k in scan_idx))))
    rep["scan_geometric_detect_t"] = round(plan.frames[det[0]]["t"], 2) if det else None
    rep["scan_tag_occluded_at_best"] = bool(vis[max(scan_idx, key=lambda k: vis[k][0])][1])
    lift_h = arms["right"].G(plan.targets["right"]["lift"])[2, 3] - arms["right"].G(plan.targets["right"]["grasp"])[2, 3]
    rep["lift_height_m"] = float(lift_h)
    rep["events_s"] = {k: round(v, 2) for k, v in plan.ev_t.items()}
    rep["steps"] = [{"name": s["name"], "t0": round(s["t0"], 2), "dur": round(s["dur"], 2)} for s in plan.segs]
    rep["notes"] = plan.log
    ok = (max(rep["ee_speed_max_right"], rep["ee_speed_max_left"]) < lim["ee_speed_max"]
          and rep["handover_clearance_min"] >= lim["min_clearance"])
    rep["pass_speed_and_handover_clearance"] = bool(ok)
    plan.per_frame = per_frame
    if verbose:
        print(f"  duration {plan.T_total:.1f}s, frames {len(plan.frames)}")
        print(f"  EE speed max: right {rep['ee_speed_max_right']:.3f} m/s, left {rep['ee_speed_max_left']:.3f} m/s "
              f"(limit {lim['ee_speed_max']})")
        print(f"  gripper/wrist clearance: min over video {clear_min:.3f} m at {clear_at}; "
              f"handover min {rep['handover_clearance_min']:.3f} m (need >= {lim['min_clearance']})")
        print(f"  whole-arm clearance min {body_min:.3f} m at {body_at}")
        print(f"  scan: best tag facing {rep['scan_best_facing_deg']:.1f} deg off camera axis, "
              f"geometric detect at t={rep['scan_geometric_detect_t']}, occluded={rep['scan_tag_occluded_at_best']}")
        print(f"  lift height {lift_h:.3f} m")
        print(f"  penetrations (mm): {rep['penetrations_mm'] or 'none'}")
    return rep


# ======================================================================================
# Controller (policy slot)
# ======================================================================================
class ScriptedController:
    """Replays the planned trajectory. act() returns the 12-D joint-position action
    [right 5 joints, right gripper, left 5 joints, left gripper] -- the same layout an Isaac Lab
    JointPositionActionCfg over both arms would produce, so a trained policy can be dropped in here."""

    def __init__(self, plan):
        self.frames = plan.frames

    def act(self, frame_idx, obs=None):
        f = self.frames[frame_idx]
        return np.r_[f["qR"], f["gR"], f["qL"], f["gL"]]


# ======================================================================================
# Overlays / video composition (PIL)
# ======================================================================================
KO_FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
KO_FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
TEXT_KO = {   # on-screen strings -> Korean (unknown strings pass through unchanged)
    "Concept video – Isaac Sim": "컨셉 영상 – Isaac Sim",
    "Phase 1 · dual SO-ARM101 + dual reBot Arm B601 · scripted joint trajectories (not a learned policy)":
        "Phase 1 · SO-ARM101 양팔 + reBot Arm B601 양팔 · 스크립트 관절 궤적 (학습 정책 아님)",
    "Phase 1 · dual SO-101 · scripted joint trajectories (not a learned policy)": "Phase 1 · SO-101 양팔 · 스크립트 관절 궤적 (학습 정책 아님)",
    "Phase 2 · XLeRobot-style mobile dual SO-ARM101 · scripted base path + joint trajectories (not a learned policy)":
        "Phase 2 · XLeRobot 스타일 모바일 SO-ARM101 양팔 · 스크립트 베이스 경로 + 관절 궤적 (학습 정책 아님)",
    "Order #1024 – SKU-01 (two cells)": "주문 #1024 – SKU-01 (셀 2개)",
    "Order #1024 – SKU-01": "주문 #1024 – SKU-01",
    "Two-arm SO-101 logistics cell": "SO-101 양팔 물류 셀",
    "Order #1025 – SKU-01 (mobile)": "주문 #1025 – SKU-01 (모바일)",
    "Phase 2 · mobile dual SO-ARM101 on a cart": "Phase 2 · 카트 위 모바일 SO-ARM101 양팔",
    "SKU-01 VERIFIED ✓": "SKU-01 확인 완료 ✓", "SKU-01 NOT VERIFIED": "SKU-01 확인 실패",
    "HANDOVER right → left ✓": "핸드오버 오른팔 → 왼팔 ✓", "HALT – release detected": "정지 – 놓기 감지", "ORDER COMPLETE": "주문 완료",
    "Controller: scripted keyframes · policy slot = Isaac Lab JointPositionAction (2×6)":
        "컨트롤러: 스크립트 키프레임 · 정책 슬롯 = Isaac Lab JointPositionAction (2×6)",
    "Controller: scripted base path + keyframes · policy slot = Isaac Lab base velocity + 2×6 joint actions":
        "컨트롤러: 스크립트 베이스 경로 + 키프레임 · 정책 슬롯 = Isaac Lab 베이스 속도 + 2×6 관절 액션",
    "Intro": "인트로", "Act 1 · Pick (right arm)": "1막 · 피킹 (오른팔)", "Act 2 · Scan SKU tag": "2막 · SKU 태그 스캔",
    "Act 2.5 · Handover": "2.5막 · 핸드오버", "Act 3 · Place (left arm)": "3막 · 적재 (왼팔)", "Return to rest": "대기 자세로 복귀",
    "Phase 2 · Drive to pick station": "Phase 2 · 피킹 스테이션으로 이동", "Phase 2 · Docked at station A": "Phase 2 · A 스테이션 도킹",
    "Phase 2 · Drive to next station": "Phase 2 · 다음 스테이션으로 이동",
    "Rest → observe": "대기 → 관찰", "Pick (right arm)": "피킹 (오른팔)", "SKU-01 tag verified": "SKU-01 태그 확인",
    "Handover right → left": "핸드오버 오른팔 → 왼팔", "Release in box (HALT)": "박스에 놓기 (정지)", "Order complete": "주문 완료",
    "EE speed R / L": "EE 속도 R / L", "Gripper clearance": "그리퍼 간격", "Tag score (top cam)": "태그 점수 (상단 카메라)",
    "Gripper R / L": "그리퍼 R / L", "at handover": "핸드오버 시",
    "TOP CAMERA": "상단 카메라", "LEFT WRIST CAM": "왼쪽 손목 카메라", "RIGHT WRIST CAM": "오른쪽 손목 카메라",
}


class Overlay:
    def __init__(self, plan, lang="en"):
        from PIL import ImageFont
        self.plan, self.cfg, self.ko = plan, plan.cfg, lang == "ko"
        v = self.cfg["video"]
        if self.ko:
            self.F = lambda s, b=False: ImageFont.truetype(KO_FONT_B if b else KO_FONT, s, index=1)
        else:
            self.F = lambda s, b=False: ImageFont.truetype(v["font_bold"] if b else v["font"], s)
        self.fonts = {k: self.F(*k) for k in [(16, False), (18, False), (20, True), (22, False), (26, True),
                                             (30, True), (44, True), (24, True), (14, False), (34, True)]}
        self.events = []      # (t, text) log for the status panel
        self.verified_t = None
        self.det_run = 0

    def f(self, size, bold=False):
        if (size, bold) not in self.fonts:
            self.fonts[(size, bold)] = self.F(size, bold)
        return self.fonts[(size, bold)]

    def T(self, s):
        return TEXT_KO.get(s, s) if self.ko else s

    def update_detection(self, t, score):
        sc = self.cfg["scan"]
        s0, s1 = self.plan.scan_seg["t0"], self.plan.scan_seg["t1"] + 1.2
        if self.verified_t is None and s0 <= t <= s1:
            self.det_run = self.det_run + 1 if score >= sc["min_score"] else 0
            if self.det_run >= sc["consecutive"]:
                self.verified_t = t

    def banners(self, t):
        ev, tx = self.plan.ev_t, self.cfg["text"]
        out = []
        scan_end = self.plan.scan_seg["t1"] + 1.2
        if self.verified_t is not None and t >= self.verified_t and t < ev["attach_L"]:
            out.append((self.T(tx["verified"]), (40, 200, 90)))
        elif self.verified_t is None and scan_end <= t < ev["attach_L"]:
            out.append((self.T(tx["not_verified"]), (220, 60, 50)))
        if ev["handover_done"] <= t < ev["release"]:
            out.append((self.T(tx["handover"]), (40, 200, 90)))
        if ev["release"] <= t < ev["complete_at_start"]:
            out.append((self.T(tx["halt"]), (235, 150, 30)))
        if t >= ev["complete_at_start"]:
            out.append((self.T(tx["complete"]), (40, 200, 90)))
        return out

    def _text_box(self, d, xy, text, font, fg=(255, 255, 255), bg=(0, 0, 0, 150), pad=8, anchor="la"):
        bb = d.textbbox(xy, text, font=font, anchor=anchor)
        d.rounded_rectangle([bb[0] - pad, bb[1] - pad, bb[2] + pad, bb[3] + pad], radius=6, fill=bg)
        d.text(xy, text, font=font, fill=fg, anchor=anchor)

    def draw_top(self, img, t):
        from PIL import Image, ImageDraw
        W, H = img.size
        sc = W / 1280.0
        base = img.convert("RGBA")
        lay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        tx = self.cfg["text"]
        f = self.plan.frames[min(int(round(t * self.cfg["video"]["fps"])), len(self.plan.frames) - 1)]
        if t < 3.0:
            a = 1.0 if t < 2.4 else max(0.0, (3.0 - t) / 0.6)
            d.rectangle([0, int(H * 0.36), W, int(H * 0.62)], fill=(10, 14, 22, int(185 * a)))
            d.text((W // 2, int(H * 0.46)), self.T(tx["title"]), font=self.f(int(44 * sc), True),
                   fill=(255, 255, 255, int(255 * a)), anchor="mm")
            d.text((W // 2, int(H * 0.545)), self.T(tx["title_sub"]), font=self.f(int(22 * sc)),
                   fill=(210, 220, 235, int(255 * a)), anchor="mm")
        else:
            self._text_box(d, (int(18 * sc), int(18 * sc)), self.T(f["act"]), self.f(int(24 * sc), True))
        y = int(70 * sc)
        for text, col in self.banners(t):
            self._text_box(d, (W // 2, y), text, self.f(int(30 * sc), True), fg=(255, 255, 255),
                           bg=col + (215,), pad=int(10 * sc), anchor="ma")
            y += int(58 * sc)
        cap = self.T(self.cfg["video"]["caption"])
        self._text_box(d, (W - int(14 * sc), H - int(14 * sc)), cap, self.f(int(16 * sc)), anchor="rd",
                       bg=(0, 0, 0, 140), pad=int(6 * sc))
        self._text_box(d, (int(14 * sc), H - int(14 * sc)), self.T(self.cfg["video"]["phase_tag"]), self.f(int(14 * sc)),
                       anchor="ld", bg=(0, 0, 0, 120), pad=int(6 * sc), fg=(220, 225, 230))
        return Image.alpha_composite(base, lay).convert("RGB")

    def status_panel(self, size, t, frame_idx, score):
        from PIL import Image, ImageDraw
        W, H = size
        img = Image.new("RGB", size, (16, 20, 28))
        d = ImageDraw.Draw(img)
        tx, ev = self.cfg["text"], self.plan.ev_t
        f = self.plan.frames[frame_idx]
        pf = self.plan.per_frame[frame_idx] if hasattr(self.plan, "per_frame") else None
        d.text((22, 18), self.T(tx["title"]), font=self.f(26, True), fill=(255, 255, 255))
        d.text((22, 54), self.T(tx["title_sub"]), font=self.f(16), fill=(150, 165, 185))
        d.text((22, 86), self.T(f["act"]), font=self.f(20, True), fill=(120, 200, 255))
        # progress bar
        T = self.plan.T_total
        d.rounded_rectangle([22, 118, W - 22, 128], radius=5, fill=(45, 52, 66))
        d.rounded_rectangle([22, 118, 22 + int((W - 44) * min(1, t / T)), 128], radius=5, fill=(120, 200, 255))
        d.text((W - 22, 134), f"{t:5.1f} / {T:.1f} s", font=self.f(14), fill=(150, 165, 185), anchor="ra")
        steps = [("Rest → observe", 3.0), ("Pick (right arm)", ev["attach_R"]),
                 ("SKU-01 tag verified", self.verified_t if self.verified_t is not None else 1e9),
                 ("Handover right → left", ev["handover_done"]), ("Release in box (HALT)", ev["release"]),
                 ("Order complete", ev["complete_at_start"])]
        y = 156
        for name, te in steps:
            done = t >= te
            col = (90, 210, 120) if done else (110, 120, 135)
            d.text((22, y), "✓" if done else "○", font=self.f(20, True), fill=col)
            d.text((52, y + 1), self.T(name), font=self.f(18), fill=(235, 238, 242) if done else (140, 148, 160))
            if done and te < 1e8:
                d.text((W - 22, y + 3), f"{te:5.1f}s", font=self.f(14), fill=(120, 130, 145), anchor="ra")
            y += 27
        y += 4
        d.line([22, y, W - 22, y], fill=(45, 52, 66), width=1)
        y += 9
        rows = []
        if pf:
            rows += [("EE speed R / L", f"{pf['vR']:.3f} / {pf['vL']:.3f} m/s  (≤ {self.cfg['limits']['ee_speed_max']:.2f})"),
                     ("Gripper clearance", f"{pf['clear']:.3f} m  (≥ {self.cfg['limits']['min_clearance']:.2f} {self.T('at handover')})")]
        rows += [("Tag score (top cam)", "—" if score is None else f"{score:.2f}  (≥ {self.cfg['scan']['min_score']:.2f})"),
                 ("Gripper R / L", f"{math.degrees(f['gR']):5.1f}° / {math.degrees(f['gL']):5.1f}°")]
        for k, v in rows:
            d.text((22, y), self.T(k), font=self.f(14), fill=(150, 165, 185))
            d.text((200, y), v, font=self.f(14), fill=(225, 230, 236))
            y += 20
        d.text((22, H - 50), self.T(tx["controller"]), font=self.f(14), fill=(150, 165, 185))
        d.text((22, H - 28), self.T(self.cfg["video"]["caption"]), font=self.f(14), fill=(150, 165, 185))
        return img


def tag_score(rgb, cfg, expected_px):
    """Green-tag detector on the top-camera image: largest square-ish green blob area / expected area."""
    import cv2
    sc = cfg["scan"]
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    m = cv2.inRange(hsv, np.array(sc["hsv_lo"]), np.array(sc["hsv_hi"]))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = 0.0
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 30:
            continue
        x, y, w, h = cv2.boundingRect(c)
        fill = area / max(w * h, 1)
        aspect = w / max(h, 1)
        if fill > 0.55 and 0.4 < aspect < 2.5:
            best = max(best, area / expected_px)
    return min(best, 1.5)


# ======================================================================================
# Isaac Sim / Isaac Lab rendering
# ======================================================================================
def patched_urdf(cfg):
    src = P(cfg["paths"]["urdf"])
    out_dir = P(cfg["paths"]["build_dir"])
    os.makedirs(out_dir, exist_ok=True)
    tree = ET.parse(src)
    root = tree.getroot()
    c = cfg["render"]["arm_print_color"]
    for m in root.iter("material"):
        if m.get("name") == "3d_printed" and m.find("color") is not None:
            m.find("color").set("rgba", f"{c[0]} {c[1]} {c[2]} 1.0")
    src_dir = os.path.dirname(src)
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename")
        if not os.path.isabs(fn):
            mesh.set("filename", os.path.join(src_dir, fn))
    dst = os.path.join(out_dir, "so101_concept.urdf")
    tree.write(dst)
    return dst


def quat_wxyz(Rm):
    x, y, z, w = Rot.from_matrix(Rm).as_quat()
    return (float(w), float(x), float(y), float(z))


def _legacy_environment(sim_utils, sc, rc, cube, quat_wxyz):
    sim_utils.DomeLightCfg(intensity=rc["dome_intensity"], color=(0.92, 0.94, 1.0)).func(
        "/World/Light/Dome", sim_utils.DomeLightCfg(intensity=rc["dome_intensity"], color=(0.92, 0.94, 1.0)))
    kl = sim_utils.DistantLightCfg(intensity=rc["key_light_intensity"], angle=2.5, color=(1.0, 0.98, 0.94))
    kl.func("/World/Light/Key", kl, orientation=quat_wxyz(Rot.from_euler("xyz", [-25, 35, 20], degrees=True).as_matrix()))
    cube("/World/Floor", (8, 8, 0.02), (0.4, 0, rc["background_floor_z"]), (0.30, 0.32, 0.35), 0.9)
    tb = sc["table"]
    cube("/World/Table/Top", tb["size"], (tb["center_xy"][0], tb["center_xy"][1], -tb["size"][2] / 2), tb["color"], 0.7)
    for i, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        cube(f"/World/Table/Leg{i}", (0.04, 0.04, -rc["background_floor_z"] - tb["size"][2]),
             (tb["center_xy"][0] + sx * (tb["size"][0] / 2 - 0.05), tb["center_xy"][1] + sy * (tb["size"][1] / 2 - 0.05),
              (rc["background_floor_z"] - tb["size"][2]) / 2), (0.55, 0.57, 0.6), 0.5)


def stack_light_state(plan, t, verified_t=None):
    """Signal tower: amber while starting, green while running, amber during HALT, blinking green when done."""
    ev = plan.ev_t
    if t < 3.0:
        return {"amber": 1.0}
    if "release" in ev and ev["release"] <= t < ev.get("complete_at_start", 1e9):
        return {"amber": 1.0}
    if t >= ev.get("complete_at_start", 1e9):
        return {"green": 1.0 if int(t * 2) % 2 == 0 else 0.15}
    return {"green": 1.0}


def render(plan, args, extras=None):
    cfg = plan.cfg
    from isaaclab.app import AppLauncher
    launcher = AppLauncher(headless=not args.gui, enable_cameras=True)
    app = launcher.app

    import torch
    import imageio.v2 as imageio
    from PIL import Image
    import isaaclab.sim as sim_utils
    from isaaclab.sim.converters import UrdfConverterCfg
    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import Camera, CameraCfg
    from pxr import Gf, UsdGeom
    import omni.usd

    rc, sc, vc = cfg["render"], cfg["scene"], cfg["video"]
    fps = vc["fps"]
    sim_cfg = sim_utils.SimulationCfg(dt=rc["physics_dt"], device="cuda:0",
                                      render=sim_utils.RenderCfg(rendering_mode=rc["rendering_mode"]))
    sim = sim_utils.SimulationContext(sim_cfg)
    sim.set_camera_view([-0.35, 0.0, 0.9], [0.45, 0.0, 0.05])
    stage = omni.usd.get_context().get_stage()

    def mat(c, rough=0.6, metal=0.0):
        return sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(c), roughness=rough, metallic=metal)

    def cube(path, size, pos, color, rough=0.6, rot=(1, 0, 0, 0)):
        sim_utils.CuboidCfg(size=tuple(size), visual_material=mat(color, rough)).func(
            path, sim_utils.CuboidCfg(size=tuple(size), visual_material=mat(color, rough)),
            translation=tuple(pos), orientation=rot)

    envh = None
    env_cfg = cfg.get("environment", {})
    if env_cfg.get("enabled"):
        import warehouse_env
        envh = warehouse_env.build(stage, sim_utils, env_cfg, sc["table"], mat)
        tb = sc["table"]
        cube("/World/Table/Top", tb["size"], (tb["center_xy"][0], tb["center_xy"][1], -tb["size"][2] / 2), tb["color"], 0.7)
    else:
        _legacy_environment(sim_utils, sc, rc, cube, quat_wxyz)
    # open box
    for name, lo, hi in plan.geo["obstacles"]:
        if name.startswith("box"):
            cube(f"/World/Box/{name.replace('-', 'n').replace('+', 'p')}", hi - lo, (lo + hi) / 2, sc["box"]["color"], 0.45)
    if sc.get("box_label"):
        import hw_details as _hw
        os.makedirs(os.path.join(HERE, "build", "signs"), exist_ok=True)
        _png = _hw.sign_png(os.path.join(HERE, "build", "signs", "bin_a.png"), sc["box_label"], (768, 320),
                            bg=(245, 245, 240), fg=(20, 24, 30), stripe=(30, 110, 220))
        _hw.box_labels(stage, "/World/Box/Labels", _png, sc["box"]["center"][:2], sc["box"]["inner"], sc["box"]["wall"])
    # perforated stand
    st = sc["stand"]
    c0, s3 = np.array(st["center"], float), np.array(st["size"], float)
    cube("/World/Stand/Plate", (s3[0], s3[1], st["plate"]), (c0[0], c0[1], s3[2] - st["plate"] / 2), st["color"], 0.5)
    for name, lo, hi in plan.geo["obstacles"]:
        if name.startswith("stand_leg"):
            cube(f"/World/Stand/{name}", (hi - lo) - [0, 0, st["plate"]], (lo + hi) / 2 - [0, 0, st["plate"] / 2],
                 st["color"], 0.5)
    hp = st["hole_pitch"]
    hole = sim_utils.CylinderCfg(radius=st["hole_radius"], height=0.0012, visual_material=mat((0.25, 0.26, 0.28), 0.8))
    nx, ny = int((s3[0] - 0.012) // hp), int((s3[1] - 0.012) // hp)
    k = 0
    for ix in range(nx):
        for iy in range(ny):
            x = c0[0] - (nx - 1) * hp / 2 + ix * hp
            y = c0[1] - (ny - 1) * hp / 2 + iy * hp
            hole.func(f"/World/Stand/Holes/h{k}", hole, translation=(x, y, s3[2] + 0.0003))
            k += 1
    # plush (visual only, pose scripted each frame)
    pl = sc["plush"]
    Lp, rp = pl["length"], pl["radius"]
    root = stage.DefinePrim("/World/Plush", "Xform")
    xf = UsdGeom.Xformable(root)
    op_t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    op_r = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    body = sim_utils.CapsuleCfg(radius=rp, height=Lp - 2 * rp, axis="X", visual_material=mat(pl["color"], 0.95))
    body.func("/World/Plush/Body", body)
    ear = sim_utils.ConeCfg(radius=pl["ear_radius"], height=pl["ear_height"], axis="Z", visual_material=mat(pl["ear_color"], 0.95))
    for side in (-1, 1):
        tilt = Rot.from_euler("xy", [side * -18, 14], degrees=True).as_matrix()
        ear.func(f"/World/Plush/Ear{'L' if side < 0 else 'R'}", ear,
                 translation=(Lp / 2 - pl["ear_back"], side * pl["ear_spread"], rp * 0.82 + pl["ear_height"] * 0.4),
                 orientation=quat_wxyz(tilt))
    tag = sim_utils.CuboidCfg(size=(pl["tag_thickness"], pl["tag_size"], pl["tag_size"]),
                              visual_material=mat(pl["tag_color"], 0.55))
    tag.func("/World/Plush/Tag", tag, translation=(Lp / 2 + pl["tag_thickness"] / 2 + 0.0005, 0, 0))
    eye = sim_utils.SphereCfg(radius=0.0035, visual_material=mat(pl["eye_color"], 0.3))
    for side in (-1, 1):
        eye.func(f"/World/Plush/Eye{side + 1}", eye, translation=(Lp / 2 - 0.012, side * 0.0095, 0.0175))

    def set_plush(T):
        op_t.Set(Gf.Vec3d(*map(float, T[:3, 3])))
        w, x, y, z = quat_wxyz(T[:3, :3])
        op_r.Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

    # robots
    urdf = patched_urdf(cfg)
    usd_dir = os.path.join(P(cfg["paths"]["build_dir"]), "usd")
    gains = UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=400.0, damping=20.0))
    robots = {}
    for arm, pname in (("right", "RobotR"), ("left", "RobotL")):
        rcfg = ArticulationCfg(
            prim_path=f"/World/{pname}",
            spawn=sim_utils.UrdfFileCfg(
                asset_path=urdf, usd_dir=usd_dir, usd_file_name="so101_concept.usd", fix_base=True, force_usd_conversion=True,
                merge_fixed_joints=True, joint_drive=gains, self_collision=False,
                rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
                articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
            init_state=ArticulationCfg.InitialStateCfg(pos=tuple(sc["arms"][arm]["base"]),
                                                       joint_pos={n: float(v) for n, v in zip(JOINTS5, plan.targets[arm]["rest"])}),
            actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=20.0)},
        )
        robots[arm] = Articulation(rcfg)

    # cameras
    tc = sc["top_camera"]
    W, H = vc["top_res"]
    ap = 20.955

    def pinhole(hfov, w, h, near=0.01):
        fl = ap / (2 * math.tan(math.radians(hfov) / 2))
        return sim_utils.PinholeCameraCfg(focal_length=fl, horizontal_aperture=ap, vertical_aperture=ap * h / w,
                                          clipping_range=(near, 20.0))
    q_top = quat_wxyz(Rot.from_euler("y", tc["pitch_down_deg"], degrees=True).as_matrix())
    cams = {"top": Camera(CameraCfg(prim_path="/World/TopCam", width=W, height=H, data_types=["rgb"],
                                    spawn=pinhole(tc["hfov_deg"], W, H),
                                    offset=CameraCfg.OffsetCfg(pos=tuple(plan.geo["cam_pos"]), rot=q_top,
                                                               convention="world")))}
    wc = sc["wrist_camera"]
    ww, wh = vc["wrist_res"]
    # wrist camera pose in the gripper_link frame (ROS convention: +Z forward, -Y up)
    T_gl_tcp = plan.kin.joint_of["gripper_frame_link"][2]
    z_c = unit(np.subtract(wc["aim_tcp"], wc["pos_tcp"]))          # optical axis (ROS +Z)
    up = np.array([-1.0, 0, 0])      # moving-jaw side is image-up (review 12-15: fixed-jaw-up rendered the world upside down in the pick poses)
    y_c = -unit(up - np.dot(up, z_c) * z_c)                           # ROS +Y = image down
    x_c = np.cross(y_c, z_c)
    T_tcp_cam = tf(np.c_[x_c, y_c, z_c], wc["pos_tcp"])
    T_gl_cam = T_gl_tcp @ T_tcp_cam
    for arm, pname in (("right", "RobotR"), ("left", "RobotL")):
        cams[arm] = Camera(CameraCfg(prim_path=f"/World/{pname}/gripper_link/wrist_cam", width=ww, height=wh,
                                     data_types=["rgb"], spawn=pinhole(wc["hfov_deg"], ww, wh, near=0.005),
                                     offset=CameraCfg.OffsetCfg(pos=tuple(T_gl_cam[:3, 3]), rot=quat_wxyz(T_gl_cam[:3, :3]),
                                                                convention="ros")))

    # visible hardware for every camera feed: top camera on a mast, wrist cameras on the grippers
    import hw_details
    R_top = Rot.from_euler("y", tc["pitch_down_deg"], degrees=True).as_matrix()
    cp = np.asarray(plan.geo["cam_pos"], float)
    tb_ = sc["table"]
    if tc.get("mast", True):
        hw_details.mast_camera(sim_utils, mat, "/World/Hardware/TopCamMast", cp, cp + R_top[:, 0],
                               (tb_["center_xy"][0] - tb_["size"][0] / 2 + 0.05, cp[1]), 0.0, kind="usb",
                               style=tc.get("mast_style", "profile"), color=tuple(tc.get("mast_color", (0.72, 0.74, 0.77))))
    if sc.get("bench_kit"):
        bk = sc["bench_kit"]
        hw_details.bench_kit(sim_utils, mat, "/World/Hardware/Bench", bk["estop"], bk["ctrl"],
                             [sc["arms"][a]["base"][:2] for a in ("right", "left")])
    T_wcam = T_gl_cam.copy()
    T_wcam[:3, :3] = np.c_[T_gl_cam[:3, 2], -T_gl_cam[:3, 0], -T_gl_cam[:3, 1]]
    for pname in ("RobotR", "RobotL"):
        hw_details.camera_body(sim_utils, mat, f"/World/{pname}/gripper_link/wrist_cam_body", T_wcam, kind="mini")

    if envh is not None:
        import warehouse_env
        hw, hh = envh["env"]["hero_res"]
        cams["hero"] = Camera(CameraCfg(prim_path="/World/HeroCam", width=hw, height=hh, data_types=["rgb"],
                                        spawn=pinhole(envh["env"]["hero_hfov_deg"], hw, hh, near=0.02),
                                        offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))

    if extras is not None:
        extras.build({"stage": stage, "sim_utils": sim_utils, "mat": mat, "UsdGeom": UsdGeom, "Gf": Gf,
                      "ArticulationCfg": ArticulationCfg, "Articulation": Articulation, "UrdfConverterCfg": UrdfConverterCfg,
                      "ImplicitActuatorCfg": ImplicitActuatorCfg, "Camera": Camera, "CameraCfg": CameraCfg,
                      "pinhole": pinhole, "cams": cams, "torch": torch, "top_res": (W, H), "robots": robots,
                      "q_top": q_top, "R_top": R_top, "cam_pos": cp, "T_wcam": T_wcam, "plan": plan,
                      "floor_z": (envh["env"]["floor_z"] if envh is not None else rc["background_floor_z"])})

    def place_hero(t):
        if "hero" in cams:
            pos, tgt = warehouse_env.hero_pose(envh["env"], t)
            cams["hero"].set_world_poses_from_view(torch.tensor([pos], dtype=torch.float32, device=cams["hero"].device),
                                                   torch.tensor([tgt], dtype=torch.float32, device=cams["hero"].device))

    sim.reset()
    for arm in robots:
        robots[arm].update(0.0)
    if extras is not None:
        extras.after_reset()
    jidx = {arm: [robots[arm].joint_names.index(n) for n in JOINTS5 + ["gripper"]] for arm in robots}
    print("[concept] joint names:", robots["right"].joint_names)
    ctrl = ScriptedController(plan)
    ovl = Overlay(plan)
    dev = robots["right"].device

    def apply(action):
        for arm, sl in (("right", slice(0, 6)), ("left", slice(6, 12))):
            r = robots[arm]
            q = r.data.default_joint_pos.clone()
            q[0, jidx[arm]] = torch.tensor(action[sl], dtype=q.dtype, device=dev)
            r.write_joint_state_to_sim(q, torch.zeros_like(q))
            r.set_joint_position_target(q)
            r.write_data_to_sim()

    steps_per_frame = max(1, int(round(1.0 / (fps * rc["physics_dt"]))))
    sim_dt = rc["physics_dt"]

    def advance():
        for k in range(steps_per_frame):
            sim.step(render=(k == steps_per_frame - 1))
        for r in robots.values():
            r.update(sim_dt * steps_per_frame)
        if extras is not None:
            extras.update(sim_dt * steps_per_frame)
        for c in cams.values():
            c.update(sim_dt * steps_per_frame)

    # expected facing tag area (pixels) at the scan pose, for the detector score
    T_scan_tag = plan.arms["right"].G(plan.targets["right"]["scan"]) @ np.linalg.inv(np.eye(4))
    f_px = (W / 2) / math.tan(math.radians(tc["hfov_deg"]) / 2)
    scan_frame = plan.frames[int(plan.scan_seg["t1"] * fps)]
    tag_c = (scan_frame["plush"] @ tf(t=[Lp / 2, 0, 0]))[:3, 3]
    dist = np.linalg.norm(plan.geo["cam_pos"] - tag_c)
    expected_px = (pl["tag_size"] * f_px / dist) ** 2
    _ = T_scan_tag

    out_dir = P(cfg["paths"]["out_dir"])
    os.makedirs(out_dir, exist_ok=True)
    if args.probe_frames:
        os.makedirs(out_dir, exist_ok=True)
        ovl.verified_t = plan.scan_seg["t0"] + 1.0     # probe snapshots only: assume the detected state
        for i in [int(x) for x in args.probe_frames.split(",")]:
            f = plan.frames[i]
            for k in range(14 if i else vc["warmup_frames"]):
                apply(ctrl.act(i))
                if extras is not None:
                    extras.apply(i)
                set_plush(f["plush"])
                place_hero(f["t"])
                if envh is not None:
                    envh["stack_light"].set(stack_light_state(plan, f["t"]))
                advance()
            rgb = {k: c.data.output["rgb"][0, ..., :3].cpu().numpy().astype(np.uint8) for k, c in cams.items()}
            Image.fromarray(rgb["top"]).save(os.path.join(out_dir, f"probe_top_{i:04d}.jpg"), quality=88)
            if "topB" in rgb:
                Image.fromarray(rgb["topB"]).save(os.path.join(out_dir, f"probe_topB_{i:04d}.jpg"), quality=88)
            if "hero" in rgb:
                Image.fromarray(rgb["hero"]).save(os.path.join(out_dir, f"probe_hero_{i:04d}.jpg"), quality=88)
            Image.fromarray(np.concatenate([rgb["left"], rgb["right"]], axis=1)).save(
                os.path.join(out_dir, f"probe_wrist_{i:04d}.jpg"), quality=85)
            print(f"[concept] probe frame {i} saved", flush=True)
        os._exit(0)
    i0 = args.start_frame
    n = len(plan.frames) if args.max_frames is None else min(i0 + args.max_frames, len(plan.frames))
    ovl_ko = Overlay(plan, "ko")
    langs = ((ovl, ""), (ovl_ko, "_ko"))

    def writer(name):
        return imageio.get_writer(os.path.join(out_dir, name), fps=fps, codec="libx264", quality=vc["crf_quality"],
                                  pixelformat="yuv420p", macro_block_size=8)

    def ko_name(fn, sfx):
        return fn.replace(".mp4", f"{sfx}.mp4")
    W_ = {}
    for _, sfx in langs:
        W_[("top", sfx)] = writer(ko_name(cfg["paths"]["video_top"], sfx))
        W_[("grid", sfx)] = writer(ko_name(cfg["paths"]["video_grid"], sfx))
        if extras is not None and "topB" in cams:
            W_[("split", sfx)] = writer(ko_name(extras.cfg["videos"]["video_split"], sfx))
        if "hero" in cams:
            W_[("hero", sfx)] = writer(ko_name(cfg["video_hero"], sfx))
    place_hero(plan.frames[i0]["t"])
    apply(ctrl.act(i0))
    set_plush(plan.frames[i0]["plush"])
    for _ in range(vc["warmup_frames"]):
        apply(ctrl.act(i0))
        if extras is not None:
            extras.apply(i0)
        advance()
    scores = []
    snap_every = args.snapshots
    from PIL import ImageDraw

    def emit(o, sfx, rgb, f, i, score):
        top = o.draw_top(Image.fromarray(rgb["top"]), f["t"])
        W_[("top", sfx)].append_data(np.asarray(top))
        hero = None
        if ("hero", sfx) in W_:
            hero = o.draw_top(Image.fromarray(rgb["hero"]), f["t"])
            W_[("hero", sfx)].append_data(np.asarray(hero))
        # 2x2 grid: top | left wrist / right wrist | status
        cw, ch = vc["wrist_res"]
        grid = Image.new("RGB", (2 * cw, 2 * ch), (8, 10, 14))
        tsmall = top.resize((cw, int(cw * H / W)), Image.LANCZOS)
        grid.paste(tsmall, (0, (ch - tsmall.size[1]) // 2))
        grid.paste(Image.fromarray(rgb["left"]), (cw, 0))
        grid.paste(Image.fromarray(rgb["right"]), (0, ch))
        grid.paste(o.status_panel((cw, ch), f["t"], i, score), (cw, ch))
        d = ImageDraw.Draw(grid, "RGBA")
        for (x, y, lab) in ((0, 0, "TOP CAMERA"), (cw, 0, "LEFT WRIST CAM"), (0, ch, "RIGHT WRIST CAM")):
            o._text_box(d, (x + 12, y + 12), o.T(lab), o.f(14), bg=(0, 0, 0, 150), pad=5)
        o._text_box(d, (2 * cw - 12, ch - 12), o.T(vc["caption"]), o.f(14), anchor="rd", bg=(0, 0, 0, 150), pad=5)
        W_[("grid", sfx)].append_data(np.asarray(grid))
        split = None
        if ("split", sfx) in W_:
            topB = o.draw_top(Image.fromarray(rgb["topB"]), f["t"])
            split = Image.new("RGB", (1920, 540), (8, 10, 14))
            split.paste(top.resize((960, 540), Image.LANCZOS), (0, 0))
            split.paste(topB.resize((960, 540), Image.LANCZOS), (960, 0))
            ds = ImageDraw.Draw(split, "RGBA")
            for x, lab in ((0, "SO-ARM101 ×2"), (960, "reBot Arm B601 ×2")):
                o._text_box(ds, (x + 480, 520), lab, o.f(20, True), anchor="md", bg=(0, 0, 0, 170), pad=7)
            W_[("split", sfx)].append_data(np.asarray(split))
        if snap_every and i % snap_every == 0:
            top.save(os.path.join(out_dir, f"snap_top{sfx}_{i:04d}.jpg"), quality=85)
            grid.save(os.path.join(out_dir, f"snap_grid{sfx}_{i:04d}.jpg"), quality=85)
            if hero is not None:
                hero.save(os.path.join(out_dir, f"snap_hero{sfx}_{i:04d}.jpg"), quality=85)
            if split is not None:
                split.save(os.path.join(out_dir, f"snap_split{sfx}_{i:04d}.jpg"), quality=85)
    if i0 > 0:   # replay detection state for a partial render
        ovl.verified_t = None
    for i in range(i0, n):
        f = plan.frames[i]
        apply(ctrl.act(i))
        if extras is not None:
            extras.apply(i)
        set_plush(f["plush"])
        place_hero(f["t"])
        if envh is not None:
            envh["stack_light"].set(stack_light_state(plan, f["t"]))
        advance()
        rgb = {k: c.data.output["rgb"][0, ..., :3].cpu().numpy().astype(np.uint8) for k, c in cams.items()}
        s0, s1 = plan.scan_seg["t0"], plan.scan_seg["t1"] + 1.2
        score = tag_score(rgb["top"], cfg, expected_px) if s0 - 0.5 <= f["t"] <= s1 else None
        if score is not None:
            ovl.update_detection(f["t"], score)
        scores.append((round(f["t"], 3), score))
        ovl_ko.verified_t = ovl.verified_t
        for o, sfx in langs:
            emit(o, sfx, rgb, f, i, score)
        if i % 60 == 0:
            print(f"[concept] frame {i}/{n}  t={f['t']:.1f}s  {f['seg']}", flush=True)
    for w_ in W_.values():
        w_.close()
    with open(os.path.join(out_dir, "render_report.json"), "w") as fh:
        json.dump({"frames": n - i0, "verified_t": ovl.verified_t, "expected_tag_px": expected_px,
                   "tag_scores": [s for s in scores if s[1] is not None]}, fh, indent=1)
    print(f"[concept] wrote {n - i0} frames; tag verified at t={ovl.verified_t}", flush=True)
    # Kit's shutdown can hang in headless mode on this setup; outputs are already flushed and closed.
    os._exit(0)


# ======================================================================================
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan-only", action="store_true", help="plan + validate without Isaac Sim")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--start-frame", type=int, default=0, help="render from this frame (quick looks)")
    ap.add_argument("--snapshots", type=int, default=0, help="save a JPEG every N frames")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--probe-frames", default="", help="comma list of frame indices: save stills only")
    args, _ = ap.parse_known_args()
    print("[concept] planning ...")
    plan = build_plan(CONFIG)
    print("[concept] validating ...")
    rep = validate(plan)
    os.makedirs(P(CONFIG["paths"]["out_dir"]), exist_ok=True)
    with open(os.path.join(P(CONFIG["paths"]["out_dir"]), CONFIG["paths"]["plan_report"]), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    print("[concept] speed + handover clearance:", "PASS" if rep["pass_speed_and_handover_clearance"] else "FAIL")
    if args.plan_only:
        return
    render(plan, args)


if __name__ == "__main__":
    sys.exit(main())
