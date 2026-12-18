#!/usr/bin/env python3
"""Phase 3 concept video: SO-101 cell with a TOOL CHANGER (parallel gripper <-> suction).

CONCEPT VIDEO: scripted joint trajectories (cubic keyframes), not a learned policy.
Right arm carries a tool-changer master plate on the wrist-roll flange; a two-slot fork rack holds the
parallel-gripper tool and the suction tool. Order #1025: SKU-01 plush (porous fabric -> gripper) and
SKU-07 carton (flat sealed top -> suction). Left arm: standby (no changer in this phase).

Reuses kinematics / IK / helpers from concept_cell.py and the warehouse dressing from warehouse_env.py.

  ~/isaaclab_ws/venv/bin/python phase3_toolchange.py --plan-only
  OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase3_toolchange.py
"""

# ======================================================================================
# CONFIG -- every pose, position and timing in one place
# ======================================================================================
CONFIG = {
    "paths": {
        "urdf": "assets/so101/so101_new_calib.urdf",
        "build_dir": "build",
        "out_dir": "out_phase3",
        "video_top": "phase3_toolchange.mp4",
        "video_grid": "phase3_toolchange_grid.mp4",
        "video_hero": "phase3_toolchange_cinematic.mp4",
        "plan_report": "plan_report.json",
    },
    "video": {
        "fps": 30, "top_res": (1280, 720), "wrist_res": (640, 480), "rack_res": (640, 480),
        "caption": "Concept video – Isaac Sim",
        "phase_tag": "Phase 3 · tool changer (gripper ↔ suction) · scripted joint trajectories (not a learned policy)",
        "font": "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "font_bold": "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "warmup_frames": 30, "crf_quality": 8,
    },
    "render": {"physics_dt": 1.0 / 60.0, "rendering_mode": "quality", "arm_print_color": (0.93, 0.93, 0.95)},
    "environment": {
        "enabled": True,
        "hero_path": [
            (0.0, (-3.6, 2.9, 2.1), (0.6, 0.0, -0.1)),
            (5.0, (-0.95, 0.95, 0.62), (0.42, 0.05, 0.05)),
            (16.0, (-0.45, 0.85, 0.45), (0.40, 0.10, 0.08)),
            (20.0, (0.05, 0.95, 0.42), (0.27, 0.32, 0.12)),      # close on the tool rack
            (30.0, (0.10, 0.95, 0.40), (0.27, 0.32, 0.12)),
            (36.0, (-0.45, -0.80, 0.50), (0.40, 0.0, 0.06)),
            (46.0, (-0.40, -0.70, 0.45), (0.40, 0.0, 0.06)),
            (50.0, (0.05, 0.95, 0.42), (0.27, 0.32, 0.12)),
            (60.0, (-0.9, 1.2, 0.85), (0.42, 0.05, 0.05)),
        ],
    },
    "scene": {
        "table": {"size": (1.2, 0.8, 0.04), "center_xy": (0.40, 0.0), "color": (0.60, 0.61, 0.63)},
        "arms": {"left": {"base": (0.178, -0.125, 0.0)}, "right": {"base": (0.178, +0.125, 0.0)}},
        "box": {"center": (0.45, -0.05, 0.0), "inner": (0.30, 0.12, 0.08), "wall": 0.005, "color": (0.97, 0.74, 0.05)},
        "stand": {"center": (0.432, 0.18, 0.0), "size": (0.12, 0.30, 0.10), "plate": 0.006, "leg": 0.014,
                  "hole_radius": 0.0045, "hole_pitch": 0.018, "color": (0.96, 0.96, 0.96)},
        "plush": {"radius": 0.025, "length": 0.12, "x": 0.415, "y": 0.20,
                  "ear_radius": 0.010, "ear_height": 0.024, "ear_back": 0.026, "ear_spread": 0.012,
                  "color": (1.0, 0.80, 0.22), "ear_color": (0.96, 0.70, 0.15), "eye_color": (0.08, 0.06, 0.05),
                  "tag_size": 0.035, "tag_color": (0.05, 0.72, 0.18)},
        "carton": {"size": (0.06, 0.05, 0.045), "x": 0.42, "y": 0.085, "yaw_deg": 0.0,
                   "color": (0.72, 0.55, 0.36), "tape_color": (0.80, 0.66, 0.45), "label_color": (0.97, 0.97, 0.95)},
        "rack": {"slots": {"gripper": (0.215, 0.345), "suction": (0.300, 0.345)},
                 "plate_top_z": 0.165,          # tool-plate top (= tool origin) when parked
                 "fork_gap": 0.030, "prong": (0.012, 0.055, 0.006), "back_y": 0.385,
                 "color": (0.22, 0.23, 0.25), "accent": {"gripper": (1.0, 0.45, 0.05), "suction": (0.10, 0.45, 1.0)}},
        "top_camera": {"height": 0.90, "behind_bases": 0.17, "pitch_down_deg": 60.0, "hfov_deg": 70.0},
        "wrist_camera": {"hfov_deg": 70.0, "pos_tcp": (-0.010, 0.052, -0.078), "aim_tcp": (-0.020, 0.0, 0.07)},
        "rack_camera": {"pos": (0.56, 0.20, 0.30), "look_at": (0.26, 0.34, 0.10), "hfov_deg": 58.0},
    },
    "changer": {"master_t": 0.007, "plate_t": 0.007, "neck_len": 0.010, "plate_r": 0.024, "neck_r": 0.011,
                "master_r": 0.026},
    "suction_tool": {"adapter_r": 0.016, "adapter_len": 0.012, "body_r": 0.009, "body_len": 0.062,
                     "cup_r": 0.013, "cup_len": 0.018},   # TCP = cup lip
    "poses_deg": {"rest": [0.0, -99.5, 75.0, 95.0, 0.0], "rest_tuck": [0.0, -99.5, 55.0, 95.0, 0.0], "rest_left": [9.0, -99.5, 95.0, 53.0, 0.0],
                  "observe_right": [-3.0, -80.0, 24.4, 60.0, -4.7], "observe_left": [3.0, -80.0, 24.4, 70.0, 4.7]},
    "gripper_rad": {"closed_empty": 0.0, "open": 1.0, "on_plush": 0.52},
    "grasp": {"g_offset_tcp": (-0.023, 0.0, -0.020), "pick_above_centre": 0.004, "pregrasp_clear": 0.07},
    "motion": {"lift": 0.10, "dock_slide": 0.07, "dock_lift": 0.06, "place_above": 0.05,
               "plush_place_xy": (0.45, -0.035), "carton_place_xy": (0.348, -0.045), "rim_clear": 0.02},
    "limits": {"ee_speed_max": 0.15, "speed_margin": 0.93, "joint_margin_deg": 0.5},
    # steps executed as straight Cartesian lines of the tool (per-frame IK): insertions, lifts, descents
    "linear_steps": ["R_desc_plush", "R_lift_plush", "R_lower1", "R_up1", "slideA_in", "upA", "mateB", "slideB_out",
                     "R_desc_carton", "R_lift_carton", "R_lower2", "R_up2", "slideB_in", "upB", "mateA", "slideA_out"],
    "dock_clearance": 0.0025,        # tool plate hovers this much above the fork prongs while sliding
    "timeline": [
        # name, act, min duration, right target, right gripper, events at END
        ("intro", "Intro", 1.2, "rest_tuck", None, []),
        ("intro2", "Intro", 1.8, "observe", None, []),
        ("plan", "Tool planning", 1.8, None, None, []),
        ("R_open", "Act 1 · Gripper picks SKU-01", 0.8, None, "open", []),
        ("R_pre_plush", "Act 1 · Gripper picks SKU-01", 2.2, "pre_plush", None, []),
        ("R_desc_plush", "Act 1 · Gripper picks SKU-01", 1.6, "grasp_plush", None, []),
        ("R_close", "Act 1 · Gripper picks SKU-01", 0.8, None, "on_plush", ["attach_plush"]),
        ("R_lift_plush", "Act 1 · Gripper picks SKU-01", 1.5, "lift_plush", None, []),
        ("R_to_tote1", "Act 1 · Gripper picks SKU-01", 2.4, "above_place_plush", None, []),
        ("R_lower1", "Act 1 · Gripper picks SKU-01", 1.2, "place_plush", None, []),
        ("R_release1", "Act 1 · Gripper picks SKU-01", 0.8, None, "open", ["release_plush"]),
        ("R_up1", "Act 1 · Gripper picks SKU-01", 1.2, "above_place_plush", "closed_empty", []),
        ("transit1", "Act 2 · Tool change: gripper → suction", 1.8, "observe", None, []),
        ("to_dockA", "Act 2 · Tool change: gripper → suction", 2.2, "predock_gripper", None, []),
        ("slideA_in", "Act 2 · Tool change: gripper → suction", 1.6, "dock_gripper", None, []),
        ("unlockA", "Act 2 · Tool change: gripper → suction", 0.8, None, None, ["unlock_gripper"]),
        ("upA", "Act 2 · Tool change: gripper → suction", 1.2, "updock_gripper", None, []),
        ("overB", "Act 2 · Tool change: gripper → suction", 1.6, "updock_suction", None, []),
        ("mateB", "Act 2 · Tool change: gripper → suction", 1.2, "dock_suction", None, []),
        ("lockB", "Act 2 · Tool change: gripper → suction", 0.8, None, None, ["lock_suction"]),
        ("slideB_out", "Act 2 · Tool change: gripper → suction", 1.6, "predock_suction", None, []),
        ("transit2", "Act 3 · Suction picks SKU-07", 1.8, "observe", None, []),
        ("R_pre_carton", "Act 3 · Suction picks SKU-07", 2.0, "pre_carton", None, []),
        ("R_desc_carton", "Act 3 · Suction picks SKU-07", 1.2, "grasp_carton", None, []),
        ("vac_on", "Act 3 · Suction picks SKU-07", 0.8, None, None, ["attach_carton"]),
        ("R_lift_carton", "Act 3 · Suction picks SKU-07", 1.5, "lift_carton", None, []),
        ("R_to_tote2", "Act 3 · Suction picks SKU-07", 2.4, "above_place_carton", None, []),
        ("R_lower2", "Act 3 · Suction picks SKU-07", 1.2, "place_carton", None, []),
        ("vac_off", "Act 3 · Suction picks SKU-07", 0.8, None, None, ["release_carton"]),
        ("R_up2", "Act 3 · Suction picks SKU-07", 1.2, "above_place_carton", None, ["order_complete"]),
        ("transit3", "Act 4 · Tool change: suction → gripper", 1.8, "observe", None, []),
        ("to_dockB", "Act 4 · Tool change: suction → gripper", 2.2, "predock_suction", None, []),
        ("slideB_in", "Act 4 · Tool change: suction → gripper", 1.6, "dock_suction", None, []),
        ("unlockB", "Act 4 · Tool change: suction → gripper", 0.8, None, None, ["unlock_suction"]),
        ("upB", "Act 4 · Tool change: suction → gripper", 1.2, "updock_suction", None, []),
        ("overA", "Act 4 · Tool change: suction → gripper", 1.6, "updock_gripper", None, []),
        ("mateA", "Act 4 · Tool change: suction → gripper", 1.2, "dock_gripper", None, []),
        ("lockA", "Act 4 · Tool change: suction → gripper", 0.8, None, None, ["lock_gripper"]),
        ("slideA_out", "Act 4 · Tool change: suction → gripper", 1.6, "predock_gripper", None, []),
        ("to_tuck", "Return to rest", 2.0, "rest_tuck", None, []),
        ("to_rest", "Return to rest", 1.5, "rest", None, []),
        ("outro", "Return to rest", 2.0, None, None, []),
    ],
    "text": {
        "title": "Order #1025 – SKU-01 + SKU-07",
        "title_sub": "Phase 3 · SO-101 cell with tool changer (gripper ↔ suction)",
        "plan": "TOOL PLAN  SKU-01 plush → GRIPPER   ·   SKU-07 carton → SUCTION",
        "tc1": "TOOL CHANGE gripper → suction ✓",
        "tc2": "TOOL CHANGE suction → gripper ✓",
        "vac": "VACUUM ON",
        "p1": "SKU-01 PLACED ✓",
        "p2": "SKU-07 PLACED ✓",
        "complete": "ORDER COMPLETE",
        "ready": "Default tool restored · cell ready",
        "controller": "Controller: scripted keyframes · tool rule = surface type → end effector",
    },
    "skus": [
        {"id": "SKU-01", "name": "plush toy", "surface": "porous fabric", "tool": "GRIPPER"},
        {"id": "SKU-07", "name": "carton", "surface": "flat sealed top", "tool": "SUCTION"},
    ],
}

# ======================================================================================
import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import concept_cell as cc  # noqa: E402
from concept_cell import (JOINTS5, SO101Kin, Arm, tf, unit, smoothstep, mesh_points, penetration,  # noqa: E402
                          quat_wxyz)


def P(rel):
    return rel if os.path.isabs(rel) else os.path.join(HERE, rel)


# ======================================================================================
# Tools
# ======================================================================================
class ToolArm(Arm):
    """Arm whose TCP depends on the mounted tool (T_gl_tcp: gripper_link -> tool TCP)."""

    def __init__(self, name, kin, base, g_offset):
        super().__init__(name, kin, base, g_offset)
        self.T_gl_tcp = kin.joint_of["gripper_frame_link"][2]

    def tcp(self, q5):
        return self.Tb @ self.kin.fk(q5)["gripper_link"] @ self.T_gl_tcp

    def use(self, T_gl_tcp, g_offset=(0, 0, 0)):
        self.T_gl_tcp = T_gl_tcp
        self.Tg = tf(t=g_offset)
        return self


def tool_frames(cfg, kin):
    """gripper_link -> tool origin (plate top), and tool origin -> TCP for each tool."""
    ch = cfg["changer"]
    T_gl_tool = tf(t=[0, 0, -ch["master_t"]])                     # tool origin = plate top face
    body_off = ch["plate_t"] + ch["neck_len"]                       # tool body starts below the neck
    # gripper tool: original gripper geometry (gripper_link frame) shifted down by body_off
    T_tool_gbody = tf(t=[0, 0, -body_off])
    T_tool_tcp_g = T_tool_gbody @ kin.joint_of["gripper_frame_link"][2]
    st = cfg["suction_tool"]
    L = body_off + st["adapter_len"] + st["body_len"] + st["cup_len"]
    T_tool_tcp_s = tf(Rot.from_euler("y", 180, degrees=True).as_matrix(), [0, 0, -L])
    return {"T_gl_tool": T_gl_tool, "T_tool_gbody": T_tool_gbody, "body_off": body_off,
            "gripper": T_tool_tcp_g, "suction": T_tool_tcp_s, "suction_len": L}


def suction_points(cfg, TF, n=24):
    """Points on the suction tool (tool frame)."""
    st, ch = cfg["suction_tool"], cfg["changer"]
    pts = []
    z = -TF["body_off"]
    for r, l in ((st["adapter_r"], st["adapter_len"]), (st["body_r"], st["body_len"]), (st["cup_r"], st["cup_len"])):
        for zz in np.linspace(z, z - l, 4):
            for a in np.linspace(0, 2 * np.pi, n, endpoint=False):
                pts.append([r * math.cos(a), r * math.sin(a), zz])
        z -= l
    for a in np.linspace(0, 2 * np.pi, n, endpoint=False):     # plate (bottom face) + neck
        pts.append([ch["plate_r"] * math.cos(a), ch["plate_r"] * math.sin(a), -ch["plate_t"]])
        pts.append([ch["neck_r"] * math.cos(a), ch["neck_r"] * math.sin(a), -ch["plate_t"] - ch["neck_len"] / 2])
    pts.append([0.028, 0, -TF["body_off"] - 0.03])                # ejector block
    return np.array(pts)


def carton_points(cfg):
    sx, sy, sz = cfg["scene"]["carton"]["size"]
    g = np.array(np.meshgrid(np.linspace(-sx / 2, sx / 2, 5), np.linspace(-sy / 2, sy / 2, 5), np.linspace(-sz / 2, sz / 2, 4))).reshape(3, -1).T
    return g


# ======================================================================================
# Geometry
# ======================================================================================
def derived(cfg):
    base = {"scene": {**cfg["scene"], "plush": {**cfg["scene"]["plush"], "tail_overhang": 0.0}}}
    geo = cc.derived_geometry(base)
    sc = cfg["scene"]
    pl = sc["plush"]
    geo["plush_rest_c"] = np.array([pl["x"], pl["y"], sc["stand"]["size"][2] + pl["radius"]])
    ca = sc["carton"]
    geo["carton_rest_c"] = np.array([ca["x"], ca["y"], sc["stand"]["size"][2] + ca["size"][2] / 2])
    rk = sc["rack"]
    # rack AABBs: two prongs per slot + back bar + posts + base
    pt = rk["prong"]
    obst = []
    z_prong_top = rk["plate_top_z"] - cfg["changer"]["plate_t"] - 0.0005
    for name, (sx, sy) in rk["slots"].items():
        for side in (-1, 1):
            cx = sx + side * (rk["fork_gap"] / 2 + pt[0] / 2)
            lo = np.array([cx - pt[0] / 2, rk["back_y"] - pt[1], z_prong_top - pt[2]])
            hi = np.array([cx + pt[0] / 2, rk["back_y"], z_prong_top])
            obst.append((f"rack_prong_{name}_{side + 1}", lo, hi))
    xs = [s[0] for s in rk["slots"].values()]
    x0, x1 = min(xs) - 0.05, max(xs) + 0.05
    obst.append(("rack_bar", np.array([x0, rk["back_y"], z_prong_top - 0.02]), np.array([x1, rk["back_y"] + 0.012, z_prong_top + 0.004])))
    for i, x in enumerate((x0, x1)):
        obst.append((f"rack_post{i}", np.array([x - 0.01, rk["back_y"], 0.0]), np.array([x + 0.01, rk["back_y"] + 0.012, z_prong_top + 0.004])))
    obst.append(("rack_base", np.array([x0 - 0.02, rk["back_y"] - 0.03, 0.0]), np.array([x1 + 0.02, rk["back_y"] + 0.015, 0.006])))
    geo["rack_obstacles"] = obst
    geo["z_prong_top"] = z_prong_top
    geo["obstacles"] = geo["obstacles"] + obst
    return geo


# ======================================================================================
# Planner
# ======================================================================================
class Plan:
    pass


def build_plan(cfg, verbose=True):
    lim = cfg["limits"]
    kin = SO101Kin(P(cfg["paths"]["urdf"]), lim["joint_margin_deg"])
    TF = tool_frames(cfg, kin)
    g = cfg["grasp"]
    mo = cfg["motion"]
    R = ToolArm("right", kin, cfg["scene"]["arms"]["right"]["base"], g["g_offset_tcp"])
    Lf = ToolArm("left", kin, cfg["scene"]["arms"]["left"]["base"], g["g_offset_tcp"])
    geo = derived(cfg)
    pl, ca = cfg["scene"]["plush"], cfg["scene"]["carton"]
    rp = pl["radius"]
    log = []

    def note(m):
        log.append(m)
        if verbose:
            print("  " + m)
    deg = {k: np.radians(v) for k, v in cfg["poses_deg"].items()}
    T = {"rest": kin.clamp(deg["rest"]), "observe": kin.clamp(deg["observe_right"])}
    T["rest_tuck"] = kin.clamp(deg["rest_tuck"])   # wrist folded down, lifted clear of the stand
    seeds = [T["observe"], T["rest"], np.radians([0, -40, 40, 60, 0]), np.radians([-60, -30, 40, 60, 0]),
             np.radians([-80, -40, 50, 70, 0]), np.radians([30, -20, 30, 50, 0])]
    Z = np.array([0, 0, 1.0])

    def ik_pose(arm, pos, axes, seed, w=0.35, label=""):
        q, pe, ae = arm.ik(pos, [(np.eye(3)[i], v, w) for i, v in axes], seed, seeds)
        note(f"{label} IK: pos err {pe * 1000:.1f} mm, axis err {', '.join(f'{a:.1f}' for a in ae)} deg")
        return q

    # ---- gripper tool mounted (TCP + grasp offset) ----
    R.use(TF["T_gl_tool"] @ TF["gripper"], g["g_offset_tcp"])
    Tp_rest = tf(t=geo["plush_rest_c"])
    gp = geo["plush_rest_c"] + [0, 0, g["pick_above_centre"]]
    best = None
    for ys in (1, -1):
        q, pe, ae = R.ik(gp, [(np.array([0, 0, 1.0]), -Z, 0.35), (np.array([1.0, 0, 0]), np.array([0, ys, 0.0]), 0.35)], T["observe"], seeds)
        sc_ = pe + 0.002 * sum(ae)
        if best is None or sc_ < best[0]:
            best = (sc_, q, pe, ae)
    T["grasp_plush"] = best[1]
    note(f"plush grasp IK: pos err {best[2] * 1000:.1f} mm, axes {best[3][0]:.1f}/{best[3][1]:.1f} deg")
    TG = R.G(T["grasp_plush"])
    T_rel_plush = np.linalg.inv(TG) @ Tp_rest
    T["pre_plush"] = ik_pose(R, TG[:3, 3] + [0, 0, g["pregrasp_clear"]], [(0, TG[:3, 0]), (2, TG[:3, 2])], T["grasp_plush"], 1.0, "plush pregrasp")
    T["lift_plush"] = ik_pose(R, TG[:3, 3] + [0, 0, mo["lift"]], [(0, TG[:3, 0]), (2, TG[:3, 2])], T["grasp_plush"], 1.0, "plush lift")
    # place: plush axis along X, top-down, release with the plush bottom rim_clear above the rim
    zc = geo["box_rim_z"] + mo["rim_clear"] + rp
    px, py = mo["plush_place_xy"]
    gpl = np.array([px, py, zc + g["pick_above_centre"]])
    axis_in_G = T_rel_plush[:3, :3] @ np.array([1.0, 0, 0])
    q, pe, ae = R.ik(gpl, [(np.array([0, 0, 1.0]), -Z, 0.35), (axis_in_G, np.array([1.0, 0, 0]), 0.25)], T["lift_plush"], seeds)
    if np.dot((R.G(q) @ T_rel_plush)[:3, 0], [1, 0, 0]) < 0:
        pass
    T["place_plush"] = q
    note(f"plush place IK: pos err {pe * 1000:.1f} mm, axes {ae[0]:.1f}/{ae[1]:.1f} deg")
    TGp = R.G(q)
    T["above_place_plush"] = ik_pose(R, TGp[:3, 3] + [0, 0, mo["place_above"]], [(0, TGp[:3, 0]), (2, TGp[:3, 2])], q, 1.0, "plush above-place")

    # ---- docking (tool origin frame, tool hanging straight down: tool z = +Z) ----
    rk = cfg["scene"]["rack"]
    zt = rk["plate_top_z"]
    for tool in ("gripper", "suction"):
        R.use(TF["T_gl_tool"], (0, 0, 0))
        sx, sy = rk["slots"][tool]
        dock = np.array([sx, sy, zt + cfg["dock_clearance"]])
        # roll: tool x axis along world +-Y (jaws face along the fork); pick the sign nearest the observe roll
        best = None
        for xs in (-1.0, 1.0):
            q, pe, ae = R.ik(dock, [(np.eye(3)[2], Z, 1.0), (np.eye(3)[0], np.array([0, xs, 0]), 1.0)], T["observe"], seeds)
            sc_ = pe + 0.0005 * sum(ae) + 0.002 * abs(q[4] - T["observe"][4])
            if best is None or sc_ < best[0]:
                best = (sc_, q, pe, ae)
        q = best[1]
        note(f"dock {tool} IK: pos err {best[2] * 1000:.1f} mm, axis err {best[3][0]:.1f}, {best[3][1]:.1f} deg")
        T[f"dock_{tool}"] = q
        Td = R.G(q)
        T[f"predock_{tool}"] = ik_pose(R, Td[:3, 3] - [0, mo["dock_slide"], 0], [(0, Td[:3, 0]), (2, Td[:3, 2])], q, 1.0, f"predock {tool}")
        T[f"updock_{tool}"] = ik_pose(R, Td[:3, 3] + [0, 0, mo["dock_lift"]], [(0, Td[:3, 0]), (2, Td[:3, 2])], q, 1.0, f"updock {tool}")
    T_park = {}
    for tool in ("gripper", "suction"):    # parked tool: same pose as docked, settled onto the prongs
        Tp = R.G(T[f"dock_{tool}"]).copy()
        Tp[2, 3] -= cfg["dock_clearance"] - 0.0005
        T_park[tool] = Tp

    # ---- suction tool mounted: carton pick/place (top-down on the carton top) ----
    R.use(TF["T_gl_tool"] @ TF["suction"], (0, 0, 0))
    Tc_rest = tf(Rot.from_euler("z", ca["yaw_deg"], degrees=True).as_matrix(), geo["carton_rest_c"])
    top = geo["carton_rest_c"] + [0, 0, ca["size"][2] / 2]
    T["grasp_carton"] = ik_pose(R, top, [(2, -Z)], T["predock_suction"], 0.4, "carton grasp")
    TGc = R.G(T["grasp_carton"])
    T_rel_carton = np.linalg.inv(TGc) @ Tc_rest
    T["pre_carton"] = ik_pose(R, TGc[:3, 3] + [0, 0, 0.06], [(2, TGc[:3, 2]), (0, TGc[:3, 0])], T["grasp_carton"], 1.0, "carton pre")
    T["lift_carton"] = ik_pose(R, TGc[:3, 3] + [0, 0, mo["lift"]], [(2, TGc[:3, 2]), (0, TGc[:3, 0])], T["grasp_carton"], 1.0, "carton lift")
    cx_, cy_ = mo["carton_place_xy"]
    ptop = np.array([cx_, cy_, geo["box_rim_z"] + mo["rim_clear"] * 0.75 + ca["size"][2]])
    T["place_carton"] = ik_pose(R, ptop, [(2, -Z), (0, TGc[:3, 0])], T["lift_carton"], 0.35, "carton place")
    TGcp = R.G(T["place_carton"])
    T["above_place_carton"] = ik_pose(R, TGcp[:3, 3] + [0, 0, mo["place_above"]], [(2, TGcp[:3, 2]), (0, TGcp[:3, 0])], T["place_carton"], 1.0, "carton above-place")

    # ---- timeline ----
    fps = cfg["video"]["fps"]
    vmax = lim["ee_speed_max"] * lim["speed_margin"]
    gv = cfg["gripper_rad"]
    tool_tcp = {"gripper": TF["T_gl_tool"] @ TF["gripper"], "suction": TF["T_gl_tool"] @ TF["suction"],
                None: TF["T_gl_tool"]}
    cur_q, cur_g, tool = T["rest"].copy(), gv["closed_empty"], "gripper"
    segs, t = [], 0.0
    for name, act, dmin, tgt, gk, events in cfg["timeline"]:
        q0, q1 = cur_q, (T[tgt] if tgt else cur_q)
        g0, g1 = cur_g, (gv[gk] if gk else cur_g)
        need = dmin
        lin = name in cfg["linear_steps"] and not np.allclose(q0, q1)
        if lin:
            R.use(TF["T_gl_tool"])
            A, B = R.G(q0), R.G(q1)
            need = max(need, 1.5 * np.linalg.norm(B[:3, 3] - A[:3, 3]) / vmax)
        elif not np.allclose(q0, q1):
            R.use(tool_tcp[tool])
            ss = np.linspace(0, 1, 121)
            pts = np.array([R.tcp(q0 + (q1 - q0) * smoothstep(s))[:3, 3] for s in ss])
            need = max(need, np.linalg.norm(np.diff(pts, axis=0), axis=1).max() * 120 / vmax)
        dur = math.ceil(need * fps) / fps
        qpath = None
        if lin:
            n = int(round(dur * fps)) + 1
            slr = Slerp([0, 1], Rot.from_matrix([A[:3, :3], B[:3, :3]]))
            qpath, qs, worst = [], q0.copy(), 0.0
            for k in range(n):
                x = smoothstep(k / (n - 1))
                Rm = slr(x).as_matrix()
                pos = A[:3, 3] + (B[:3, 3] - A[:3, 3]) * x
                qs, pe, _ = R.ik(pos, [(np.eye(3)[i], Rm[:, i], 1.0) for i in (0, 2)], qs)
                worst = max(worst, pe)
                qpath.append(qs.copy())
            qpath[0], qpath[-1] = q0.copy(), q1.copy()
            if worst > 0.002:
                note(f"linear step '{name}': max line deviation {worst * 1000:.1f} mm")
        if dur > dmin + 1e-6:
            note(f"step '{name}' stretched {dmin:.2f}s -> {dur:.2f}s for the EE speed limit")
        segs.append({"name": name, "act": act, "t0": t, "t1": t + dur, "dur": dur, "q": (q0.copy(), q1.copy()),
                     "g": (g0, g1), "events": events, "tool": tool, "qpath": qpath})
        t += dur
        cur_q, cur_g = q1, g1
        for e in events:
            if e.startswith("unlock_"):
                tool = None
            elif e.startswith("lock_"):
                tool = e.split("_", 1)[1]
    T_total = t
    ev = {e: s["t1"] for s in segs for e in s["events"]}
    ev["tc1_start"] = [s for s in segs if s["name"] == "transit1"][0]["t0"]
    ev["tc2_start"] = [s for s in segs if s["name"] == "transit3"][0]["t0"]

    def at(tt):
        for s in segs:
            if tt <= s["t1"] + 1e-9 or s is segs[-1]:
                x = np.clip((tt - s["t0"]) / max(s["dur"], 1e-9), 0, 1)
                k = smoothstep(x)
                if s["qpath"] is not None:
                    j = min(len(s["qpath"]) - 1, int(round(x * (len(s["qpath"]) - 1))))
                    return s, s["qpath"][j], s["g"][0] + (s["g"][1] - s["g"][0]) * k
                return s, s["q"][0] + (s["q"][1] - s["q"][0]) * k, s["g"][0] + (s["g"][1] - s["g"][0]) * k

    def mounted(tt):
        tl = "gripper"
        for e, te in sorted(((e, te) for e, te in ev.items() if e.startswith(("lock_", "unlock_"))), key=lambda x: x[1]):
            if tt >= te:
                tl = None if e.startswith("unlock_") else e.split("_", 1)[1]
        return tl

    # drop animations into the tote
    def drop(T_from, z_floor_c, half_h, t_rel, tt, yaw_fit=None, box_half=None):
        R_from = T_from[:3, :3]
        u = R_from @ np.array([1.0, 0, 0])
        yaw = math.atan2(u[1], u[0]) if yaw_fit is None else yaw_fit
        roll = Rot.from_matrix(R_from).as_euler("ZYX")[2]
        R_to = Rot.from_euler("ZYX", [yaw, 0, roll]).as_matrix()
        p_to = np.array([T_from[0, 3], T_from[1, 3], z_floor_c])
        h = T_from[2, 3] - z_floor_c
        tf_ = math.sqrt(2 * max(h, 1e-3) / 9.81)
        dt = tt - t_rel
        if dt >= tf_ + 0.3:
            return tf(R_to, p_to)
        s = min(1.0, dt / (tf_ + 0.3))
        Rm = Slerp([0, 1], Rot.from_matrix([R_from, R_to]))(smoothstep(s)).as_matrix()
        pos = T_from[:3, 3] + (p_to - T_from[:3, 3]) * min(1.0, (dt / tf_) ** 2)
        if box_half is not None:      # box: keep the lowest corner on the floor
            hx, hy, hz = box_half
            cz = max(abs(Rm[2, 0]) * hx + abs(Rm[2, 1]) * hy + abs(Rm[2, 2]) * hz, hz)
            pos[2] = max(pos[2], z_floor_c - hz + cz + 0.0005)
        else:
            tilt = abs((Rm @ np.array([1.0, 0, 0]))[2])
            pos[2] = max(pos[2], z_floor_c + half_h * tilt)
        return tf(Rm, pos)

    R.use(tool_tcp["gripper"], g["g_offset_tcp"])
    T_rel_plush_rel = R.G(T["place_plush"]) @ T_rel_plush
    R.use(tool_tcp["suction"])
    T_rel_carton_rel = R.G(T["place_carton"]) @ T_rel_carton
    floor = geo["box_floor_z"]

    frames = []
    for i in range(int(round(T_total * fps)) + 1):
        tt = i / fps
        s, q, gr = at(tt)
        tl = mounted(tt)
        Tgl = R.Tb @ kin.fk(q)["gripper_link"]
        Ttool = Tgl @ TF["T_gl_tool"]
        parked = {k: T_park[k] for k in ("gripper", "suction") if k != tl}
        # plush
        if tt < ev["attach_plush"]:
            Tpl = Tp_rest
        elif tt < ev["release_plush"]:
            R.use(tool_tcp["gripper"], g["g_offset_tcp"])
            Tpl = R.G(q) @ T_rel_plush
        else:
            Tpl = drop(T_rel_plush_rel, floor + rp + 0.001, pl["length"] / 2 - rp, ev["release_plush"], tt, yaw_fit=0.0)
        if tt < ev["attach_carton"]:
            Tca = Tc_rest
        elif tt < ev["release_carton"]:
            R.use(tool_tcp["suction"])
            Tca = R.G(q) @ T_rel_carton
        else:
            Tca = drop(T_rel_carton_rel, floor + ca["size"][2] / 2 + 0.001, 0.0, ev["release_carton"], tt,
                       box_half=np.array(ca["size"]) / 2)
        R.use(tool_tcp[tl] if tl else tool_tcp[None])
        frames.append({"t": tt, "seg": s["name"], "act": s["act"], "q": q, "grip": gr, "tool": tl,
                       "T_tool": Ttool, "parked": parked, "plush": Tpl, "carton": Tca,
                       "tcp": R.tcp(q)[:3, 3], "qL": kin.clamp(deg["observe_left"]) if tt >= 3.0 else None})
    # left arm: rest -> observe during intro, observe until the final step, then rest
    qLr, qLo = kin.clamp(deg["rest_left"]), kin.clamp(deg["observe_left"])
    _a = [s for s in segs if s["name"] == "to_tuck"][0]
    _b = [s for s in segs if s["name"] == "to_rest"][0]
    t_rest0 = {"t0": _a["t0"], "dur": _b["t1"] - _a["t0"]}
    for f in frames:
        tt = f["t"]
        if tt <= 3.0:
            f["qL"] = qLr + (qLo - qLr) * smoothstep(tt / 3.0)
        elif tt >= t_rest0["t0"]:
            x = np.clip((tt - t_rest0["t0"]) / t_rest0["dur"], 0, 1)
            f["qL"] = qLo + (qLr - qLo) * smoothstep(x)
        else:
            f["qL"] = qLo
    plan = Plan()
    plan.cfg, plan.kin, plan.TF, plan.geo, plan.R, plan.L = cfg, kin, TF, geo, R, Lf
    plan.T, plan.segs, plan.frames, plan.ev, plan.T_total, plan.log = T, segs, frames, ev, T_total, log
    plan.T_park, plan.tool_tcp = T_park, tool_tcp
    return plan


# ======================================================================================
# Validator
# ======================================================================================
def validate(plan, verbose=True):
    cfg, kin, geo, TF = plan.cfg, plan.kin, plan.geo, plan.TF
    fps = cfg["video"]["fps"]
    arm_links = [l for l in kin.order if kin.visuals.get(l) and l not in ("base_link", "gripper_link", "moving_jaw_so101_v1_link")]
    lp = mesh_points(kin, arm_links + ["gripper_link", "moving_jaw_so101_v1_link"], n_per_mesh=160)
    sp = suction_points(cfg, TF)
    jaw_T = kin.joint_of["moving_jaw_so101_v1_link"][2]
    tcp = np.array([f["tcp"] for f in plan.frames])
    v = np.r_[0, np.linalg.norm(np.diff(tcp, axis=0), axis=1) * fps]
    # speed: ignore the instant of a tool swap (TCP definition jumps)
    swap = {i for i in range(1, len(plan.frames)) if plan.frames[i]["tool"] != plan.frames[i - 1]["tool"]}
    vv = [v[i] for i in range(len(v)) if i not in swap]
    pen = {}

    def tool_pts(tool, Ttool, grip):
        if tool == "gripper":
            Tb = Ttool @ TF["T_tool_gbody"]
            a = (Tb[:3, :3] @ lp["gripper_link"].T).T + Tb[:3, 3]
            Tj = Tb @ jaw_T @ tf(Rot.from_euler("z", grip).as_matrix())
            b = (Tj[:3, :3] @ lp["moving_jaw_so101_v1_link"].T).T + Tj[:3, 3]
            return np.vstack([a, b])
        return (Ttool[:3, :3] @ sp.T).T + Ttool[:3, 3]
    own_slot = {"gripper": [o for o in geo["obstacles"] if "rack_prong_gripper" in o[0]],
                "suction": [o for o in geo["obstacles"] if "rack_prong_suction" in o[0]]}
    for f in plan.frames:
        q = f["q"]
        L = plan.R.links(q)
        pts = np.vstack([(L[n][:3, :3] @ lp[n].T).T + L[n][:3, 3] for n in arm_links])
        obst = geo["obstacles"]
        p, o = penetration(pts, obst)
        if p > 0.001:
            k = f"arm:{f['seg']}"
            if p > pen.get(k, (0, ""))[0]:
                pen[k] = (p, o)
        if f["tool"]:
            tp = tool_pts(f["tool"], f["T_tool"], f["grip"] if f["tool"] == "gripper" else 0)
            p, o = penetration(tp, obst)
            if p > 0.001:
                k = f"tool_{f['tool']}:{f['seg']}"
                if p > pen.get(k, (0, ""))[0]:
                    pen[k] = (p, o)
        for name in ("carton",):
            Tc = f[name]
            cp = (Tc[:3, :3] @ carton_points(cfg).T).T + Tc[:3, 3]
            p, o = penetration(cp + [0, 0, 0.0008], obst, skip=("stand_plate",) if f["t"] < plan.ev["attach_carton"] + 0.3 else ())
            if p > 0.002:
                k = f"carton:{f['seg']}"
                if p > pen.get(k, (0, ""))[0]:
                    pen[k] = (p, o)
    rep = {"duration_s": plan.T_total, "frames": len(plan.frames), "ee_speed_max": float(max(vv)),
           "penetrations_mm": {k: [round(a * 1000, 1), b] for k, (a, b) in sorted(pen.items())},
           "events_s": {k: round(x, 2) for k, x in plan.ev.items()},
           "steps": [{"name": s["name"], "t0": round(s["t0"], 2), "dur": round(s["dur"], 2)} for s in plan.segs],
           "notes": plan.log}
    rep["pass_speed"] = rep["ee_speed_max"] < cfg["limits"]["ee_speed_max"]
    plan.v = v
    if verbose:
        print(f"  duration {plan.T_total:.1f}s, frames {len(plan.frames)}, EE speed max {rep['ee_speed_max']:.3f} m/s")
        print(f"  penetrations (mm): {rep['penetrations_mm'] or 'none'}")
    return rep


# ======================================================================================
# Overlays
# ======================================================================================
class Overlay3(cc.Overlay):
    def __init__(self, plan):
        self.plan = plan
        self.cfg = plan.cfg
        from PIL import ImageFont
        v = self.cfg["video"]
        self.F = lambda s, b=False: ImageFont.truetype(v["font_bold"] if b else v["font"], s)
        self.fonts = {}

    def f(self, size, bold=False):
        if (size, bold) not in self.fonts:
            self.fonts[(size, bold)] = self.F(size, bold)
        return self.fonts[(size, bold)]

    def banners(self, t):
        ev, tx = self.plan.ev, self.cfg["text"]
        out = []
        plan_seg = [s for s in self.plan.segs if s["name"] == "plan"][0]
        if plan_seg["t0"] <= t < ev["attach_plush"]:
            out.append((tx["plan"], (60, 90, 140)))
        if ev["release_plush"] <= t < ev["tc1_start"] + 1.5:
            out.append((tx["p1"], (40, 200, 90)))
        if ev["lock_suction"] <= t < ev["lock_suction"] + 3.5:
            out.append((tx["tc1"], (40, 200, 90)))
        if ev["attach_carton"] <= t < ev["release_carton"]:
            out.append((tx["vac"], (30, 120, 230)))
        if ev["release_carton"] <= t < ev["tc2_start"]:
            out.append((tx["p2"], (40, 200, 90)))
        if ev["order_complete"] <= t:
            out.append((tx["complete"], (40, 200, 90)))
        if ev["lock_gripper"] <= t:
            out.append((tx["ready"], (70, 80, 95)))
        return out

    def draw_top(self, img, t):
        from PIL import Image, ImageDraw
        W, H = img.size
        sc = W / 1280.0
        lay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        tx = self.cfg["text"]
        f = self.plan.frames[min(int(round(t * self.cfg["video"]["fps"])), len(self.plan.frames) - 1)]
        if t < 3.0:
            a = 1.0 if t < 2.4 else max(0.0, (3.0 - t) / 0.6)
            d.rectangle([0, int(H * 0.36), W, int(H * 0.62)], fill=(10, 14, 22, int(185 * a)))
            d.text((W // 2, int(H * 0.46)), tx["title"], font=self.f(int(44 * sc), True), fill=(255, 255, 255, int(255 * a)), anchor="mm")
            d.text((W // 2, int(H * 0.545)), tx["title_sub"], font=self.f(int(22 * sc)), fill=(210, 220, 235, int(255 * a)), anchor="mm")
        else:
            self._text_box(d, (int(18 * sc), int(18 * sc)), f["act"], self.f(int(24 * sc), True))
            tool = {"gripper": "GRIPPER", "suction": "SUCTION", None: "— (changing)"}[f["tool"]]
            self._text_box(d, (W - int(18 * sc), int(18 * sc)), f"Tool: {tool}", self.f(int(20 * sc), True), anchor="ra",
                           bg=((30, 120, 230, 200) if f["tool"] == "suction" else (230, 110, 20, 200) if f["tool"] == "gripper" else (90, 90, 90, 200)))
        y = int(70 * sc)
        for text, col in self.banners(t):
            self._text_box(d, (W // 2, y), text, self.f(int(26 * sc), True), bg=col + (215,), pad=int(9 * sc), anchor="ma")
            y += int(52 * sc)
        self._text_box(d, (W - int(14 * sc), H - int(14 * sc)), self.cfg["video"]["caption"], self.f(int(16 * sc)), anchor="rd", pad=int(6 * sc))
        self._text_box(d, (int(14 * sc), H - int(14 * sc)), self.cfg["video"]["phase_tag"], self.f(int(14 * sc)), anchor="ld",
                       bg=(0, 0, 0, 120), pad=int(6 * sc), fg=(220, 225, 230))
        return Image.alpha_composite(img.convert("RGBA"), lay).convert("RGB")

    def status_panel(self, size, t, i):
        from PIL import Image, ImageDraw
        W, H = size
        img = Image.new("RGB", size, (16, 20, 28))
        d = ImageDraw.Draw(img)
        tx, ev = self.cfg["text"], self.plan.ev
        f = self.plan.frames[i]
        d.text((22, 16), tx["title"], font=self.f(24, True), fill=(255, 255, 255))
        d.text((22, 48), "Phase 3 · tool changer cell", font=self.f(15), fill=(150, 165, 185))
        d.text((22, 76), f["act"], font=self.f(18, True), fill=(120, 200, 255))
        T = self.plan.T_total
        d.rounded_rectangle([22, 106, W - 22, 115], radius=4, fill=(45, 52, 66))
        d.rounded_rectangle([22, 106, 22 + int((W - 44) * min(1, t / T)), 115], radius=4, fill=(120, 200, 255))
        d.text((W - 22, 120), f"{t:5.1f} / {T:.1f} s", font=self.f(13), fill=(150, 165, 185), anchor="ra")
        y = 142
        d.text((22, y), "SKU      item         surface           tool", font=self.f(13), fill=(120, 130, 145))
        y += 20
        for sku, te in zip(self.cfg["skus"], (ev["release_plush"], ev["release_carton"])):
            done = t >= te
            col = (90, 210, 120) if done else (225, 230, 236)
            d.text((22, y), "✓" if done else "○", font=self.f(16, True), fill=(90, 210, 120) if done else (110, 120, 135))
            d.text((44, y + 1), f"{sku['id']}  {sku['name']:<11s}  {sku['surface']:<16s}", font=self.f(13), fill=col)
            tc = (30, 120, 230) if sku["tool"] == "SUCTION" else (230, 110, 20)
            d.rounded_rectangle([W - 112, y - 1, W - 22, y + 19], radius=5, fill=tc)
            d.text((W - 67, y + 9), sku["tool"], font=self.f(12, True), fill=(255, 255, 255), anchor="mm")
            y += 26
        y += 6
        d.line([22, y, W - 22, y], fill=(45, 52, 66))
        y += 10
        locked = f["tool"] is not None
        vac = ev["attach_carton"] <= t < ev["release_carton"]
        rows = [("Mounted tool", {"gripper": "parallel gripper", "suction": "suction cup", None: "none"}[f["tool"]]),
                ("Changer", "LOCKED" if locked else "UNLOCKED"),
                ("Vacuum", "ON" if vac else "off"),
                ("Rack A / B", f"{'gripper' if 'gripper' in f['parked'] else '—'} / {'suction' if 'suction' in f['parked'] else '—'}"),
                ("EE speed", f"{self.plan.v[i]:.3f} m/s  (≤ {self.cfg['limits']['ee_speed_max']:.2f})"),
                ("Left arm", "standby")]
        for k, val in rows:
            d.text((22, y), k, font=self.f(14), fill=(150, 165, 185))
            colv = (225, 230, 236)
            if k == "Changer":
                colv = (90, 210, 120) if locked else (235, 160, 40)
            if k == "Vacuum" and vac:
                colv = (90, 160, 255)
            d.text((190, y), val, font=self.f(14, k in ("Changer", "Vacuum")), fill=colv)
            y += 21
        d.text((22, H - 48), tx["controller"], font=self.f(13), fill=(150, 165, 185))
        d.text((22, H - 27), self.cfg["video"]["caption"], font=self.f(13), fill=(150, 165, 185))
        return img


def stack_state(plan, t):
    ev = plan.ev
    if t < 3.0:
        return {"amber": 1.0}
    in_tc = (ev["tc1_start"] <= t < ev["lock_suction"]) or (ev["tc2_start"] <= t < ev["lock_gripper"])
    if in_tc:
        return {"amber": 1.0 if int(t * 3) % 2 == 0 else 0.2, "green": 0.0}
    if t >= ev["order_complete"]:
        return {"green": 1.0 if int(t * 2) % 2 == 0 else 0.2}
    return {"green": 1.0}


# ======================================================================================
# Rendering
# ======================================================================================
def stl_mesh(stage, path, stl_file, T_local, color, rough, UsdGeom, Gf, Vt, mat_cache, mkmat):
    import trimesh
    m = trimesh.load(stl_file, force="mesh")
    m.apply_transform(T_local)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(m.vertices.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(m.faces), 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(m.faces.astype(np.int32).ravel()))
    mesh.CreateSubdivisionSchemeAttr("none")
    mkmat(mesh.GetPrim(), color, rough)


def render(plan, args):
    cfg = plan.cfg
    from isaaclab.app import AppLauncher
    app = AppLauncher(headless=True, enable_cameras=True).app
    import torch
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw
    import isaaclab.sim as sim_utils
    from isaaclab.sim.converters import UrdfConverterCfg
    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sensors import Camera, CameraCfg
    from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt
    import omni.usd
    import warehouse_env

    rc, sc, vc = cfg["render"], cfg["scene"], cfg["video"]
    fps = vc["fps"]
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=rc["physics_dt"], device="cuda:0",
                                                              render=sim_utils.RenderCfg(rendering_mode=rc["rendering_mode"])))
    stage = omni.usd.get_context().get_stage()

    def mat(c, rough=0.6, metal=0.0):
        return sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(c), roughness=rough, metallic=metal)

    def cube(path, size, pos, color, rough=0.6, rot=(1, 0, 0, 0), metal=0.0):
        c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos), orientation=tuple(float(v) for v in rot))

    def cyl(path, r, h, pos, color, rough=0.5, metal=0.0, axis="Z"):
        c = sim_utils.CylinderCfg(radius=float(r), height=float(h), axis=axis, visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos))

    mats = {}

    def mkmat(prim, color, rough=0.5, metal=0.0, emissive=None):
        key = (tuple(round(c, 3) for c in color), rough, metal, emissive)
        if key not in mats or emissive is not None:
            p = f"/World/Looks/m{len(mats)}"
            m = UsdShade.Material.Define(stage, p)
            sh = UsdShade.Shader.Define(stage, p + "/Shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
            sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
            em = sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f)
            em.Set(Gf.Vec3f(*(emissive or (0, 0, 0))))
            m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            mats[key] = (m, em)
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mats[key][0])
        return mats[key][1]

    envh = warehouse_env.build(stage, sim_utils, cfg["environment"], sc["table"], mat)
    tb = sc["table"]
    cube("/World/Table/Top", tb["size"], (tb["center_xy"][0], tb["center_xy"][1], -tb["size"][2] / 2), tb["color"], 0.7)
    for name, lo, hi in plan.geo["obstacles"]:
        if name.startswith("box"):
            cube(f"/World/Box/{name.replace('-', 'n').replace('+', 'p')}", hi - lo, (lo + hi) / 2, sc["box"]["color"], 0.45)
        if name.startswith("stand_leg"):
            cube(f"/World/Stand/{name}", (hi - lo) - [0, 0, sc["stand"]["plate"]], (lo + hi) / 2 - [0, 0, sc["stand"]["plate"] / 2], sc["stand"]["color"], 0.5)
        if name.startswith("rack_"):
            cube(f"/World/Rack/{name}", hi - lo, (lo + hi) / 2, sc["rack"]["color"], 0.35, metal=0.4)
    st = sc["stand"]
    c0, s3 = np.array(st["center"], float), np.array(st["size"], float)
    cube("/World/Stand/Plate", (s3[0], s3[1], st["plate"]), (c0[0], c0[1], s3[2] - st["plate"] / 2), st["color"], 0.5)
    hp = st["hole_pitch"]
    hole = sim_utils.CylinderCfg(radius=st["hole_radius"], height=0.0012, visual_material=mat((0.25, 0.26, 0.28), 0.8))
    nx, ny = int((s3[0] - 0.012) // hp), int((s3[1] - 0.012) // hp)
    for ix in range(nx):
        for iy in range(ny):
            hole.func(f"/World/Stand/Holes/h{ix}_{iy}", hole, translation=(c0[0] - (nx - 1) * hp / 2 + ix * hp, c0[1] - (ny - 1) * hp / 2 + iy * hp, s3[2] + 0.0003))
    # rack slot accents (colour code A = gripper orange, B = suction blue)
    rk = sc["rack"]
    for tool, (sx, sy) in rk["slots"].items():
        cube(f"/World/Rack/accent_{tool}", (0.05, 0.004, 0.014), (sx, rk["back_y"] + 0.014, plan.geo["z_prong_top"] - 0.008), rk["accent"][tool], 0.4)

    def xform(path):
        x = UsdGeom.Xform.Define(stage, path)
        return x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble), x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)

    def setT(ops, T):
        ops[0].Set(Gf.Vec3d(*map(float, T[:3, 3])))
        w, x, y, z = quat_wxyz(T[:3, :3])
        ops[1].Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

    # plush
    pl = sc["plush"]
    Lp, rp = pl["length"], pl["radius"]
    plush_ops = xform("/World/Plush")
    b = sim_utils.CapsuleCfg(radius=rp, height=Lp - 2 * rp, axis="X", visual_material=mat(pl["color"], 0.95))
    b.func("/World/Plush/Body", b)
    ear = sim_utils.ConeCfg(radius=pl["ear_radius"], height=pl["ear_height"], axis="Z", visual_material=mat(pl["ear_color"], 0.95))
    for side in (-1, 1):
        ear.func(f"/World/Plush/Ear{side + 1}", ear, translation=(Lp / 2 - pl["ear_back"], side * pl["ear_spread"], rp * 0.82 + pl["ear_height"] * 0.4),
                 orientation=quat_wxyz(Rot.from_euler("xy", [side * -18, 14], degrees=True).as_matrix()))
    tag = sim_utils.CuboidCfg(size=(0.002, pl["tag_size"], pl["tag_size"]), visual_material=mat(pl["tag_color"], 0.55))
    tag.func("/World/Plush/Tag", tag, translation=(Lp / 2 + 0.0015, 0, 0))
    eye = sim_utils.SphereCfg(radius=0.0035, visual_material=mat(pl["eye_color"], 0.3))
    for side in (-1, 1):
        eye.func(f"/World/Plush/Eye{side + 1}", eye, translation=(Lp / 2 - 0.012, side * 0.0095, 0.0175))
    # carton
    ca = sc["carton"]
    carton_ops = xform("/World/Carton")
    cube("/World/Carton/Body", ca["size"], (0, 0, 0), ca["color"], 0.85)
    cube("/World/Carton/Tape", (ca["size"][0] + 0.0008, 0.012, ca["size"][2] + 0.0008), (0, 0, 0), ca["tape_color"], 0.4)
    cube("/World/Carton/Label", (0.032, 0.022, 0.0006), (0.008, 0.0, ca["size"][2] / 2 + 0.0004), ca["label_color"], 0.6)
    for k in range(7):
        cube(f"/World/Carton/Bar{k}", (0.0012 + 0.0008 * (k % 3), 0.012, 0.0007), (-0.002 + k * 0.0035, 0.0, ca["size"][2] / 2 + 0.0007), (0.05, 0.05, 0.05), 0.6)

    # tools (visual assemblies, posed each frame)
    kin, TF = plan.kin, plan.TF
    ch = cfg["changer"]
    import xml.etree.ElementTree as ET
    root = ET.parse(P(cfg["paths"]["urdf"])).getroot()
    vis_mat = {}
    for l in root.findall("link"):
        for v in l.findall("visual"):
            mname = v.find("material").get("name") if v.find("material") is not None else "3d_printed"
            vis_mat.setdefault(l.get("name"), []).append(mname)
    printed, dark = rc["arm_print_color"], (0.1, 0.1, 0.11)

    def plate(path, z0):
        cyl(path + "/Plate", ch["plate_r"], ch["plate_t"], (0, 0, -ch["plate_t"] / 2), (0.55, 0.57, 0.6), 0.3, 0.7)
        cyl(path + "/Neck", ch["neck_r"], ch["neck_len"], (0, 0, -ch["plate_t"] - ch["neck_len"] / 2), (0.45, 0.47, 0.5), 0.3, 0.7)

    g_ops = xform("/World/ToolGripper")
    plate("/World/ToolGripper", 0.0 - 0.0)
    gb_ops = xform("/World/ToolGripper/Body")
    setT(gb_ops, TF["T_tool_gbody"])
    for k, (f_, Tv) in enumerate(kin.visuals["gripper_link"]):
        col = dark if vis_mat["gripper_link"][k] == "sts3215" else printed
        stl_mesh(stage, f"/World/ToolGripper/Body/m{k}", f_, Tv, col, 0.5, UsdGeom, Gf, Vt, mats, lambda p, c, r: mkmat(p, c, r))
    jaw_ops = xform("/World/ToolGripper/Body/Jaw")
    for k, (f_, Tv) in enumerate(kin.visuals["moving_jaw_so101_v1_link"]):
        stl_mesh(stage, f"/World/ToolGripper/Body/Jaw/m{k}", f_, Tv, printed, 0.5, UsdGeom, Gf, Vt, mats, lambda p, c, r: mkmat(p, c, r))
    jaw_T = kin.joint_of["moving_jaw_so101_v1_link"][2]
    # orange ID ring on the gripper tool plate
    cyl("/World/ToolGripper/IdRing", ch["plate_r"] + 0.0008, 0.0025, (0, 0, -ch["plate_t"] * 0.5), rk["accent"]["gripper"], 0.4)

    s_ops = xform("/World/ToolSuction")
    plate("/World/ToolSuction", 0.0)
    cyl("/World/ToolSuction/IdRing", ch["plate_r"] + 0.0008, 0.0025, (0, 0, -ch["plate_t"] * 0.5), rk["accent"]["suction"], 0.4)
    stc = cfg["suction_tool"]
    z = -TF["body_off"]
    cyl("/World/ToolSuction/Adapter", stc["adapter_r"], stc["adapter_len"], (0, 0, z - stc["adapter_len"] / 2), (0.15, 0.16, 0.18), 0.4, 0.5)
    z -= stc["adapter_len"]
    cyl("/World/ToolSuction/Body", stc["body_r"], stc["body_len"], (0, 0, z - stc["body_len"] / 2), (0.78, 0.8, 0.83), 0.25, 0.9)
    cube("/World/ToolSuction/Ejector", (0.026, 0.020, 0.024), (0.022, 0, -TF["body_off"] - 0.024), (0.10, 0.40, 0.95), 0.35, metal=0.3)
    cyl("/World/ToolSuction/Fitting", 0.004, 0.012, (0.038, 0, -TF["body_off"] - 0.024), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")
    z -= stc["body_len"]
    for k, (r, h) in enumerate([(stc["cup_r"] * 0.75, 0.005), (stc["cup_r"], 0.005), (stc["cup_r"] * 0.8, 0.003), (stc["cup_r"] * 1.05, 0.005)]):
        cyl(f"/World/ToolSuction/Cup{k}", r, h, (0, 0, z - h / 2), (0.06, 0.06, 0.07), 0.8)
        z -= h

    # robots
    urdf = cc.patched_urdf(cfg)
    usd_dir = os.path.join(P(cfg["paths"]["build_dir"]), "usd")
    gains = UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=400.0, damping=20.0))
    robots = {}
    for arm, pname in (("right", "RobotR"), ("left", "RobotL")):
        robots[arm] = Articulation(ArticulationCfg(
            prim_path=f"/World/{pname}",
            spawn=sim_utils.UrdfFileCfg(asset_path=urdf, usd_dir=usd_dir, usd_file_name="so101_concept.usd", fix_base=True,
                                        merge_fixed_joints=True, joint_drive=gains, self_collision=False,
                                        rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
                                        articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
            init_state=ArticulationCfg.InitialStateCfg(pos=tuple(sc["arms"][arm]["base"])),
            actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=20.0)}))
    # changer master plate + status LED ring on the right wrist flange
    cyl("/World/RobotR/gripper_link/ChangerMaster", ch["master_r"], ch["master_t"], (0, 0, -ch["master_t"] / 2), (0.16, 0.17, 0.19), 0.35, 0.6)
    ring = UsdGeom.Cylinder.Define(stage, "/World/RobotR/gripper_link/ChangerLED")
    ring.CreateRadiusAttr(ch["master_r"] + 0.0012)
    ring.CreateHeightAttr(0.0022)
    ring.AddTranslateOp().Set(Gf.Vec3d(0, 0, -ch["master_t"] * 0.5))
    led = mkmat(ring.GetPrim(), (0.2, 0.2, 0.2), 0.3, 0.0, emissive=(0, 0, 0))

    # cameras
    tc = sc["top_camera"]
    W, H = vc["top_res"]
    ap = 20.955

    def pinhole(hfov, w, h, near=0.01):
        fl = ap / (2 * math.tan(math.radians(hfov) / 2))
        return sim_utils.PinholeCameraCfg(focal_length=fl, horizontal_aperture=ap, vertical_aperture=ap * h / w, clipping_range=(near, 60.0))
    cams = {"top": Camera(CameraCfg(prim_path="/World/TopCam", width=W, height=H, data_types=["rgb"], spawn=pinhole(tc["hfov_deg"], W, H),
                                    offset=CameraCfg.OffsetCfg(pos=tuple(plan.geo["cam_pos"]),
                                                               rot=quat_wxyz(Rot.from_euler("y", tc["pitch_down_deg"], degrees=True).as_matrix()),
                                                               convention="world")))}
    wc = sc["wrist_camera"]
    ww, wh = vc["wrist_res"]
    T_gl_tcp = TF["T_gl_tool"] @ TF["gripper"]
    z_c = unit(np.subtract(wc["aim_tcp"], wc["pos_tcp"]))
    up = np.array([1.0, 0, 0])
    y_c = -unit(up - np.dot(up, z_c) * z_c)
    T_gl_cam = T_gl_tcp @ tf(np.c_[np.cross(y_c, z_c), y_c, z_c], wc["pos_tcp"])
    cams["wrist"] = Camera(CameraCfg(prim_path="/World/RobotR/gripper_link/wrist_cam", width=ww, height=wh, data_types=["rgb"],
                                     spawn=pinhole(wc["hfov_deg"], ww, wh, near=0.005),
                                     offset=CameraCfg.OffsetCfg(pos=tuple(T_gl_cam[:3, 3]), rot=quat_wxyz(T_gl_cam[:3, :3]), convention="ros")))
    rcam = sc["rack_camera"]
    rw, rh = vc["rack_res"]
    cams["rack"] = Camera(CameraCfg(prim_path="/World/RackCam", width=rw, height=rh, data_types=["rgb"], spawn=pinhole(rcam["hfov_deg"], rw, rh),
                                    offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))
    env = envh["env"]
    hw, hh = env["hero_res"]
    cams["hero"] = Camera(CameraCfg(prim_path="/World/HeroCam", width=hw, height=hh, data_types=["rgb"],
                                    spawn=pinhole(env["hero_hfov_deg"], hw, hh, near=0.02),
                                    offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))

    def look(cam, pos, tgt):
        cam.set_world_poses_from_view(torch.tensor([pos], dtype=torch.float32, device=cam.device),
                                      torch.tensor([tgt], dtype=torch.float32, device=cam.device))

    sim.reset()
    # hide the robot's built-in gripper visuals (the tool assemblies replace them)
    hidden = []
    for p in stage.Traverse():
        sp = str(p.GetPath())
        if sp.startswith("/World/RobotR/") and p.GetName() == "visuals" and \
                ("/gripper_link/" in sp or "/moving_jaw_so101_v1_link/" in sp):
            UsdGeom.Imageable(p).MakeInvisible()
            hidden.append(sp)
    print("[phase3] hidden robot gripper visuals:", hidden, flush=True)
    look(cams["rack"], rcam["pos"], rcam["look_at"])
    for r in robots.values():
        r.update(0.0)
    jidx = {a: [robots[a].joint_names.index(n) for n in JOINTS5 + ["gripper"]] for a in robots}
    dev = robots["right"].device

    def apply(f):
        for arm, q, gr in (("right", f["q"], 0.0), ("left", f["qL"], 0.0)):
            r = robots[arm]
            qq = r.data.default_joint_pos.clone()
            qq[0, jidx[arm]] = torch.tensor(np.r_[q, gr], dtype=qq.dtype, device=dev)
            r.write_joint_state_to_sim(qq, torch.zeros_like(qq))
            r.set_joint_position_target(qq)
            r.write_data_to_sim()
        # tools
        for name, ops in (("gripper", g_ops), ("suction", s_ops)):
            Tt = f["T_tool"] if f["tool"] == name else f["parked"].get(name)
            if Tt is not None:
                setT(ops, Tt)
        gr = f["grip"] if f["tool"] == "gripper" else 0.0
        setT(jaw_ops, jaw_T @ tf(Rot.from_euler("z", gr).as_matrix()))
        setT(plush_ops, f["plush"])
        setT(carton_ops, f["carton"])
        led.Set(Gf.Vec3f(*((0.2, 3.0, 0.6) if f["tool"] else (3.0, 1.6, 0.1))))
        pos, tgt = warehouse_env.hero_pose(env, f["t"])
        look(cams["hero"], pos, tgt)
        envh["stack_light"].set(stack_state(plan, f["t"]))

    spf = max(1, int(round(1.0 / (fps * rc["physics_dt"]))))

    def advance():
        for k in range(spf):
            sim.step(render=(k == spf - 1))
        for r in robots.values():
            r.update(rc["physics_dt"] * spf)
        for c in cams.values():
            c.update(rc["physics_dt"] * spf)

    ovl = Overlay3(plan)
    out_dir = P(cfg["paths"]["out_dir"])
    os.makedirs(out_dir, exist_ok=True)

    def grab():
        return {k: c.data.output["rgb"][0, ..., :3].cpu().numpy().astype(np.uint8) for k, c in cams.items()}

    def compose(rgb, f, i):
        top = ovl.draw_top(Image.fromarray(rgb["top"]), f["t"])
        cw, chh = vc["wrist_res"]
        grid = Image.new("RGB", (2 * cw, 2 * chh), (8, 10, 14))
        ts = top.resize((cw, int(cw * H / W)), Image.LANCZOS)
        grid.paste(ts, (0, (chh - ts.size[1]) // 2))
        grid.paste(Image.fromarray(rgb["rack"]), (cw, 0))
        grid.paste(Image.fromarray(rgb["wrist"]), (0, chh))
        grid.paste(ovl.status_panel((cw, chh), f["t"], i), (cw, chh))
        d = ImageDraw.Draw(grid, "RGBA")
        for (x, y, lab) in ((0, 0, "TOP CAMERA"), (cw, 0, "TOOL RACK CAMERA"), (0, chh, "RIGHT WRIST CAM")):
            ovl._text_box(d, (x + 12, y + 12), lab, ovl.f(14), bg=(0, 0, 0, 150), pad=5)
        ovl._text_box(d, (2 * cw - 12, chh - 12), vc["caption"], ovl.f(14), anchor="rd", bg=(0, 0, 0, 150), pad=5)
        hero = ovl.draw_top(Image.fromarray(rgb["hero"]), f["t"])
        return top, grid, hero

    if args.probe_frames:
        for i in [int(x) for x in args.probe_frames.split(",")]:
            f = plan.frames[i]
            for k in range(14 if i else vc["warmup_frames"]):
                apply(f)
                advance()
            top, grid, hero = compose(grab(), f, i)
            top.save(os.path.join(out_dir, f"probe_top_{i:04d}.jpg"), quality=88)
            grid.save(os.path.join(out_dir, f"probe_grid_{i:04d}.jpg"), quality=88)
            hero.save(os.path.join(out_dir, f"probe_hero_{i:04d}.jpg"), quality=88)
            print(f"[phase3] probe frame {i} saved", flush=True)
        os._exit(0)

    writers = {k: imageio.get_writer(os.path.join(out_dir, cfg["paths"][f"video_{k}"]), fps=fps, codec="libx264",
                                     quality=vc["crf_quality"], pixelformat="yuv420p", macro_block_size=8)
               for k in ("top", "grid", "hero")}
    n = len(plan.frames) if args.max_frames is None else min(args.max_frames, len(plan.frames))
    for _ in range(vc["warmup_frames"]):
        apply(plan.frames[0])
        advance()
    for i in range(n):
        f = plan.frames[i]
        apply(f)
        advance()
        top, grid, hero = compose(grab(), f, i)
        writers["top"].append_data(np.asarray(top))
        writers["grid"].append_data(np.asarray(grid))
        writers["hero"].append_data(np.asarray(hero))
        if args.snapshots and i % args.snapshots == 0:
            grid.save(os.path.join(out_dir, f"snap_grid_{i:04d}.jpg"), quality=85)
            hero.save(os.path.join(out_dir, f"snap_hero_{i:04d}.jpg"), quality=85)
        if i % 90 == 0:
            print(f"[phase3] frame {i}/{n} t={f['t']:.1f}s {f['seg']}", flush=True)
    for w in writers.values():
        w.close()
    print(f"[phase3] wrote {n} frames", flush=True)
    os._exit(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--snapshots", type=int, default=0)
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[phase3] planning ...")
    plan = build_plan(CONFIG)
    print("[phase3] validating ...")
    rep = validate(plan)
    os.makedirs(P(CONFIG["paths"]["out_dir"]), exist_ok=True)
    with open(os.path.join(P(CONFIG["paths"]["out_dir"]), CONFIG["paths"]["plan_report"]), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    if args.plan_only:
        return
    render(plan, args)


if __name__ == "__main__":
    main()
