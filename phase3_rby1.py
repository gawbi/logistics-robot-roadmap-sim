"""Phase 3 concept video: wheeled dual-arm mobile manipulator (Rainbow Robotics RB-Y1 model, official URDF from
RainbowRobotics/rby1-sdk, Apache-2.0) with a quick tool changer on the right wrist and a tool caddy bolted to
the wheeled base. The robot drives to a pick station, swaps its right-arm gripper for a suction tool from the
caddy, picks a plush toy (left gripper) and a flat carton (right suction) into a tote, returns the suction tool,
and drives off. Scripted base path + keyframe/IK motion, not a learned policy.

    OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase3_rby1.py [--plan-only] [--probe-frames 0,300]
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp

import urdf_kin as uk
from urdf_kin import tf, unit

HERE = os.path.dirname(os.path.abspath(__file__))


def P(rel):
    return rel if os.path.isabs(rel) else os.path.join(HERE, rel)


ARM_R = [f"right_arm_{i}" for i in range(7)]
ARM_L = [f"left_arm_{i}" for i in range(7)]
TORSO = [f"torso_{i}" for i in range(6)]
HEAD = ["head_0", "head_1"]

CONFIG = {
    "paths": {"urdf": "assets/rby1a/model_v1.2.urdf", "out_dir": "out_phase3_rby1",
              "video_hero": "phase3_rby1_cinematic.mp4", "video_grid": "phase3_rby1_grid.mp4",
              "video_head": "phase3_rby1_headcam.mp4"},
    "video": {"fps": 30, "res": (1280, 720), "cam_res": (640, 360), "warmup_frames": 30, "crf_quality": 8,
              "caption": "Concept video – Isaac Sim",
              "phase_tag": "Phase 3 · wheeled dual-arm (RB-Y1 model) + quick tool changer · scripted base path + joint trajectories (not a learned policy)",
              "font": "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
              "font_bold": "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"},
    "render": {"physics_dt": 1.0 / 60.0, "rendering_mode": "quality"},
    # cell frame: table top z = 0, warehouse floor z = -0.75; robot faces +x when docked
    "base_dock": (-0.02, 0.0, -0.75),
    "table": {"size": (0.75, 1.10, 0.04), "center_xy": (0.725, 0.0), "color": (0.60, 0.61, 0.63)},
    "stand": {"center": (0.55, 0.29), "size": (0.12, 0.22, 0.08), "plate": 0.006, "leg": 0.014, "color": (0.30, 0.32, 0.36)},
    "plush": {"radius": 0.03, "length": 0.20, "color": (1.0, 0.80, 0.22), "ear_color": (0.96, 0.70, 0.15),
              "tag_size": 0.045, "tag_color": (0.05, 0.72, 0.18)},
    "carton": {"center_xy": (0.57, -0.27), "size": (0.20, 0.15, 0.06), "color": (0.72, 0.55, 0.36)},
    "tote": {"center_xy": (0.72, 0.0), "inner": (0.30, 0.32, 0.13), "wall": 0.006, "color": (0.18, 0.36, 0.62)},
    "place": {"plush_xy": (0.70, 0.085), "carton_xy": (0.72, -0.075), "clear": 0.03},
    # tool caddy on the base (base frame): post on the deck, cantilever arm with two fork slots
    "caddy": {"post_xy": (0.17, -0.235), "deck_z": 0.358, "height": 0.74, "slots": {"gripper": (0.20, -0.32), "suction": (0.20, -0.42)},
              "fork_gap": 0.072, "prong": (0.12, 0.012, 0.008), "accent": {"gripper": (0.95, 0.45, 0.08), "suction": (0.10, 0.45, 0.95)}},
    "changer": {"master_t": 0.012, "plate_t": 0.010, "plate_r": 0.045},
    "tcp": {"gripper": -0.132, "suction": -0.135, "left": -0.110},     # along ee z (tool points along -z_ee)
    "grip": {"open": 0.045, "on_plush": 0.028, "closed": 0.0},
    "poses": {
        "ready_R": [0.3, -0.25, 0.0, -1.9, 0.0, 0.5, 0.0], "ready_L": [0.3, 0.25, 0.0, -1.9, 0.0, 0.5, 0.0],
        "torso_up": [0, 0, 0, 0, 0, 0], "head_fwd": [0, 0.15], "head_table": [0, 0.62], "head_rack": [-0.85, 0.75],
    },
    "dock_lift": 0.13, "pick_clear": 0.10, "lift": 0.12,
    "ee_speed_max": 0.20, "speed_margin": 0.93,
    "base": {"drive_in": {"from": (-2.7, -0.75), "heading_deg": 15.0}, "drive_out": {"reverse": 0.55, "to": (-2.7, 0.05)},
             "wheel_r": 0.1, "half_track": 0.265},
    "timeline": [
        # name, act, min dur, {group: target}, events, linear arms
        ("drive_in", "Drive to pick station", 9.0, {}, [], []),
        ("dock", "Docked · station B", 1.0, {"head": "head_table"}, ["docked"], []),
        ("plan", "Tool plan", 2.2, {}, [], []),
        ("tc1_reach", "Tool change · gripper → suction", 3.0, {"torso": "torso_tc", "R": "aboveG", "head": "head_rack"}, [], []),
        ("tc1_insert", "Tool change · gripper → suction", 1.6, {"R": "dockG"}, [], ["R"]),
        ("tc1_unlock", "Tool change · gripper → suction", 0.8, {}, ["unlock_gripper"], []),
        ("tc1_up", "Tool change · gripper → suction", 1.3, {"R": "aboveG"}, [], ["R"]),
        ("tc1_shift", "Tool change · gripper → suction", 1.6, {"R": "aboveS"}, [], ["R"]),
        ("tc1_mate", "Tool change · gripper → suction", 1.6, {"R": "dockS"}, [], ["R"]),
        ("tc1_lock", "Tool change · gripper → suction", 0.8, {}, ["lock_suction"], []),
        ("tc1_lift", "Tool change · gripper → suction", 1.3, {"R": "aboveS"}, [], ["R"]),
        ("to_work", "Dual-arm pick", 3.2, {"torso": "torso_work", "R": "pre_carton", "L": "pre_plush", "head": "head_table"}, [], []),
        ("descend", "Dual-arm pick", 1.6, {"R": "carton", "L": "grasp_plush"}, [], ["R", "L"]),
        ("grip", "Dual-arm pick", 0.9, {"gL": "on_plush"}, ["attach_plush", "attach_carton"], []),
        ("lift", "Dual-arm pick", 1.4, {"R": "lift_carton", "L": "lift_plush"}, [], ["R", "L"]),
        ("L_to_tote", "Place into tote", 2.4, {"L": "above_tote_L"}, [], []),
        ("L_lower", "Place into tote", 1.2, {"L": "place_L"}, [], ["L"]),
        ("L_release", "Place into tote", 0.7, {"gL": "open"}, ["release_plush"], []),
        ("swap", "Place into tote", 2.4, {"torso": "torso_place", "L": "above_tote_L_up", "R": "above_tote_R"}, [], []),
        ("R_lower", "Place into tote", 1.2, {"R": "place_R"}, [], ["R"]),
        ("vac_off", "Place into tote", 0.7, {}, ["release_carton"], []),
        ("R_up", "Place into tote", 1.1, {"R": "above_tote_R"}, [], ["R"]),
        ("retract", "Tool change · suction → gripper", 2.6, {"torso": "torso_up", "R": "ready_R", "L": "ready_L", "head": "head_fwd", "gL": "closed"}, ["order_complete"], []),
        ("tc2_reach", "Tool change · suction → gripper", 3.0, {"torso": "torso_tc", "R": "aboveS", "head": "head_rack"}, [], []),
        ("tc2_insert", "Tool change · suction → gripper", 1.6, {"R": "dockS"}, [], ["R"]),
        ("tc2_unlock", "Tool change · suction → gripper", 0.8, {}, ["unlock_suction"], []),
        ("tc2_up", "Tool change · suction → gripper", 1.3, {"R": "aboveS"}, [], ["R"]),
        ("tc2_shift", "Tool change · suction → gripper", 1.6, {"R": "aboveG"}, [], ["R"]),
        ("tc2_mate", "Tool change · suction → gripper", 1.6, {"R": "dockG"}, [], ["R"]),
        ("tc2_lock", "Tool change · suction → gripper", 0.8, {}, ["lock_gripper"], []),
        ("tc2_lift", "Tool change · suction → gripper", 1.3, {"R": "aboveG"}, [], ["R"]),
        ("to_ready", "Drive to outbound", 3.0, {"torso": "torso_up", "R": "ready_R", "L": "ready_L", "head": "head_fwd"}, [], []),
        ("drive_out", "Drive to outbound", 10.0, {}, [], []),
    ],
    "text": {"title": "Order #1026 – SKU-01 + SKU-07", "title_sub": "Phase 3 · wheeled dual-arm robot + quick tool changer",
             "plan": "TOOL PLAN  SKU-01 plush → GRIPPER (left)  ·  SKU-07 carton → SUCTION (right)"},
    "environment": {"enabled": True, "props_extra": [],
                    "floor_tape": {"size": (2.7, 1.6), "center": (0.30, 0.0), "width": 0.06},
                    "stack_light": {"pos": (0.40, 0.50), "pole": 0.35},      # robot-side corner: 0.109 m arm clearance, out of the hero lines
                    "station_sign_xy": (0.55, 0.95),      # behind the table on +y: background in the -y hero shots, out of the 28.5 s frame
                    "hero_path": [(0.0, (0.3, -2.8, 1.9), (-1.3, -0.45, -0.3)), (7.0, (-0.2, -2.4, 1.5), (-0.3, -0.1, -0.1)),
                                  (10.5, (1.60, -1.90, 1.35), (-0.05, -0.15, 0.40)),      # wide: whole robot incl. head camera
                                  (14.5, (1.05, -1.35, 0.80), (0.05, -0.25, 0.0)), (23.0, (1.10, -1.35, 0.85), (0.10, -0.28, 0.12)),
                                  (26.0, (1.75, 0.25, 1.30), (0.25, -0.12, 0.42)),      # review: keeps the head in frame in the 23 -> 28.5 s swing
                                  (28.5, (1.85, 1.00, 1.25), (0.35, -0.08, 0.28)), (38.0, (1.85, -0.35, 1.20), (0.45, -0.02, 0.22)),
                                  (46.0, (1.35, -1.55, 1.10), (0.05, -0.25, 0.28)), (56.0, (1.05, -1.30, 0.75), (0.05, -0.28, 0.05)),
                                  (62.0, (1.30, -1.70, 1.30), (-0.3, -0.2, 0.2)), (72.0, (1.0, -1.3, 1.6), (-1.6, 0.0, -0.3))]},
}


# ======================================================================================
def smoothstep(s):
    s = np.clip(s, 0.0, 1.0)
    return s * s * (3 - 2 * s)


def hermite(p0, p1, m0, m1, s):
    h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
    return h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1


def T_base(x, y, z, yaw):
    return tf(Rot.from_euler("z", yaw).as_matrix(), [x, y, z])


def geometry(cfg):
    obst = []
    tb = cfg["table"]
    cx, cy = tb["center_xy"]
    sx, sy, th = tb["size"]
    obst.append(("table", np.array([cx - sx / 2, cy - sy / 2, -th]), np.array([cx + sx / 2, cy + sy / 2, 0.0])))
    st = cfg["stand"]
    c, s = np.array([*st["center"], 0.0]), np.array(st["size"], float)
    obst.append(("stand_plate", c + [-s[0] / 2, -s[1] / 2, s[2] - st["plate"]], c + [s[0] / 2, s[1] / 2, s[2]]))
    for i, (ix, iy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        lc = c + [ix * (s[0] / 2 - st["leg"] / 2), iy * (s[1] / 2 - st["leg"] / 2), 0]
        obst.append((f"stand_leg{i}", lc + [-st["leg"] / 2, -st["leg"] / 2, 0], lc + [st["leg"] / 2, st["leg"] / 2, s[2] - st["plate"]]))
    to = cfg["tote"]
    bc, bi, w = np.array([*to["center_xy"], 0.0]), np.array(to["inner"], float), to["wall"]
    obst.append(("tote_floor", bc + [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], bc + [bi[0] / 2 + w, bi[1] / 2 + w, w]))
    for name, lo, hi in [("tote_-x", [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], [-bi[0] / 2, bi[1] / 2 + w, bi[2] + w]),
                         ("tote_+x", [bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2 + w, bi[1] / 2 + w, bi[2] + w]),
                         ("tote_-y", [-bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2, -bi[1] / 2, bi[2] + w]),
                         ("tote_+y", [-bi[0] / 2, bi[1] / 2, 0], [bi[0] / 2, bi[1] / 2 + w, bi[2] + w])]:
        obst.append((name, bc + lo, bc + hi))
    pl = cfg["plush"]
    plush_c = np.array([st["center"][0], st["center"][1], s[2] + pl["radius"]])
    ca = cfg["carton"]
    carton_c = np.array([*ca["center_xy"], ca["size"][2] / 2])
    return {"obstacles": obst, "plush_c": plush_c, "carton_c": carton_c, "tote_floor_z": w, "tote_rim_z": bi[2] + w}


def caddy_obstacles(cfg):
    """Caddy AABBs in the BASE frame."""
    cd = cfg["caddy"]
    out = []
    px, py = cd["post_xy"]
    H = cd["height"]
    out.append(("caddy_post", np.array([px - 0.02, py - 0.02, cd["deck_z"]]), np.array([px + 0.02, py + 0.02, H])))
    L, wdt, th = cd["prong"]
    for tool, (sx, sy) in cd["slots"].items():
        for k, sgn in enumerate((-1, 1)):
            yc = sy + sgn * (cd["fork_gap"] / 2 + wdt / 2)
            out.append((f"prong_{tool}_{k}", np.array([sx - L / 2, yc - wdt / 2, H - th]), np.array([sx + L / 2, yc + wdt / 2, H])))
    ys = [s[1] for s in cd["slots"].values()]
    out.append(("caddy_arm", np.array([px - 0.02 - 0.06, min(ys) - 0.05, H - 0.02]), np.array([px - 0.02 - 0.02, py + 0.02, H])))
    return out


def plush_points(cfg, n_ring=10, n_len=7):
    pl = cfg["plush"]
    Lp, rp = pl["length"], pl["radius"]
    pts = [[x, rp * math.cos(a), rp * math.sin(a)] for x in np.linspace(-Lp / 2 + rp, Lp / 2 - rp, n_len)
           for a in np.linspace(0, 2 * np.pi, n_ring, endpoint=False)]
    return np.array(pts + [[-Lp / 2, 0, 0], [Lp / 2, 0, 0]])


def box_points(size, n=5):
    sx, sy, sz = size
    g = np.linspace(-0.5, 0.5, n)
    pts = [[a * sx, b * sy, c * sz] for a in g for b in g for c in (-0.5, 0.5)]
    pts += [[a * sx, c * sy, b * sz] for a in g for b in g for c in (-0.5, 0.5)]
    pts += [[c * sx, a * sy, b * sz] for a in g for b in g for c in (-0.5, 0.5)]
    return np.array(pts)


def penetration(points, obstacles, skip=()):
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


class Plan:
    pass


def build_plan(cfg, verbose=True):
    log = []

    def note(m):
        log.append(m)
        if verbose:
            print("  " + m, flush=True)
    kin = uk.URDFKin(P(cfg["paths"]["urdf"]))
    geo = geometry(cfg)
    bd = cfg["base_dock"]
    Tb0 = T_base(*bd, 0.0)
    ch, tcp = cfg["changer"], cfg["tcp"]
    X, Y, Z = np.eye(3)
    po = cfg["poses"]
    q0 = {}
    q0.update(dict(zip(TORSO, po["torso_up"])))
    q0.update(dict(zip(ARM_R, po["ready_R"])))
    q0.update(dict(zip(ARM_L, po["ready_L"])))
    T = {"torso": {"torso_up": {j: 0.0 for j in TORSO}}, "R": {"ready_R": {j: q0[j] for j in ARM_R}},
         "L": {"ready_L": {j: q0[j] for j in ARM_L}},
         "head": {k: dict(zip(HEAD, po[k])) for k in ("head_fwd", "head_table", "head_rack")}}

    def ik(side, tip_off, pos, aligns, seed, free_torso=False, name="", w_torso=0.02):
        tip = "ee_right" if side == "R" else "ee_left"
        joints = (TORSO if free_torso else []) + (ARM_R if side == "R" else ARM_L)
        solver = uk.ChainIK(kin, tip, joints, Tg=tf(t=[0, 0, tip_off]), Tbase=Tb0)
        wref = {j: w_torso for j in TORSO}
        qd, pe, ae = solver.solve(seed, pos, aligns, ref=seed, w_ref=wref, w_reg=0.004,
                                  seeds=[dict(seed, **{j: v for j, v in zip(TORSO, [0, 0.4, -0.6, 0.4, 0, 0])})] if free_torso else [])
        note(f"{side} {name}: pos err {pe * 1000:.1f} mm, axis err {', '.join(f'{a:.1f}' for a in ae)} deg")
        return qd

    # ---- tool change poses (caddy in base frame -> cell frame at the dock) ----
    cd = cfg["caddy"]
    H = cd["height"]
    dock_z = H + ch["plate_t"] + ch["master_t"]              # ee origin when the tool plate rests on the prongs
    slots_w = {k: (Tb0 @ np.r_[v[0], v[1], dock_z, 1.0])[:3] for k, v in cd["slots"].items()}
    down = [(Z, Z, 1.0), (X, X, 0.8)]                        # ee z up (tool hangs down), ee x along the prongs
    qa = ik("R", 0.0, slots_w["gripper"] + [0, 0, cfg["dock_lift"]], down, q0, True, "aboveG (torso free)")
    T["torso"]["torso_tc"] = {j: qa[j] for j in TORSO}
    T["R"]["aboveG"] = {j: qa[j] for j in ARM_R}
    seed = dict(qa)
    for name, p in (("dockG", slots_w["gripper"]), ("aboveS", slots_w["suction"] + [0, 0, cfg["dock_lift"]]), ("dockS", slots_w["suction"])):
        q = ik("R", 0.0, p, down, seed, False, name)
        T["R"][name] = {j: q[j] for j in ARM_R}
        seed = q

    # ---- work posture: torso from the left pre-grasp, then each arm on its own ----
    pl, ca, pc = cfg["plush"], cfg["carton"], cfg["place"]
    Lp, rp = pl["length"], pl["radius"]
    gp = geo["plush_c"]
    top = [(Z, Z, 1.0), (X, Y, 0.8)]                         # top-down; fingers close across the plush (ee x along world y)
    qw = ik("L", tcp["left"], gp + [0, 0, cfg["pick_clear"]], top, q0, True, "pre_plush (torso free)", w_torso=0.01)
    T["torso"]["torso_work"] = {j: qw[j] for j in TORSO}
    base = dict(q0)
    base.update(T["torso"]["torso_work"])
    seedL = dict(qw)
    for name, p, al in (("pre_plush", gp + [0, 0, cfg["pick_clear"]], top), ("grasp_plush", gp, top), ("lift_plush", gp + [0, 0, cfg["lift"]], top)):
        q = ik("L", tcp["left"], p, al, seedL, False, name)
        T["L"][name] = {j: q[j] for j in ARM_L}
        seedL = q
    place_L = np.array([pc["plush_xy"][0], pc["plush_xy"][1], geo["tote_rim_z"] + pc["clear"] + rp])
    for name, p in (("above_tote_L", place_L + [0, 0, 0.10]), ("place_L", place_L)):
        q = ik("L", tcp["left"], p, top, seedL, False, name)
        T["L"][name] = {j: q[j] for j in ARM_L}
        seedL = q
    cc_ = geo["carton_c"]
    ctop = cc_ + [0, 0, ca["size"][2] / 2]
    sdown = [(Z, Z, 1.0), (X, X, 0.3)]
    seedR = dict(base)
    seedR.update(T["R"]["aboveS"])
    for name, p in (("pre_carton", ctop + [0, 0, cfg["pick_clear"]]), ("carton", ctop), ("lift_carton", ctop + [0, 0, cfg["lift"]])):
        q = ik("R", tcp["suction"], p, sdown, seedR, False, name)
        T["R"][name] = {j: q[j] for j in ARM_R}
        seedR = q
    place_R = np.array([pc["carton_xy"][0], pc["carton_xy"][1], geo["tote_rim_z"] + pc["clear"] + ca["size"][2]])
    # placing posture: torso re-solved for the right arm over the tote (the left arm only retracts meanwhile)
    qp = ik("R", tcp["suction"], place_R + [0, 0, 0.10], [(Z, Z, 1.0)], seedR, True, "above_tote_R (torso free)", w_torso=0.01)
    T["torso"]["torso_place"] = {j: qp[j] for j in TORSO}
    T["R"]["above_tote_R"] = {j: qp[j] for j in ARM_R}
    q = ik("R", tcp["suction"], place_R, [(Z, Z, 1.0)], qp, False, "place_R")      # suction cup is axisymmetric
    T["R"]["place_R"] = {j: q[j] for j in ARM_R}
    if cfg.get("shared_place_torso"):
        # far order tote (conveyor station): the left arm places with the same leaned-in torso as the right arm
        sL = dict(seedL)
        sL.update(T["torso"]["torso_place"])
        for name, p in (("above_tote_L", place_L + [0, 0, 0.10]), ("place_L", place_L)):
            q = ik("L", tcp["left"], p, top, sL, False, name + " (place torso)")
            T["L"][name] = {j: q[j] for j in ARM_L}
            sL = q
        seedL = sL
    seedL2 = dict(seedL)
    seedL2.update(T["torso"]["torso_place"])
    q = ik("L", tcp["left"], place_L + [0, 0, 0.14], top, seedL2, False, "above_tote_L_up")
    T["L"]["above_tote_L_up"] = {j: q[j] for j in ARM_L}

    # ---- timeline ----
    fps = cfg["video"]["fps"]
    vmax = cfg["ee_speed_max"] * cfg["speed_margin"]
    gv = cfg["grip"]
    cur = {"torso": dict(T["torso"]["torso_up"]), "R": dict(T["R"]["ready_R"]), "L": dict(T["L"]["ready_L"]), "head": dict(T["head"]["head_fwd"])}
    curg = gv["closed"]
    tool = "gripper"
    tool_tcp = {"gripper": tcp["gripper"], "suction": tcp["suction"], None: 0.0}
    segs, t = [], 0.0

    def full(c):
        q = {}
        for g in ("torso", "R", "L", "head"):
            q.update(c[g])
        return q

    def tcp_pos(qd, side, off):
        return (Tb0 @ kin.fk(qd)["ee_right" if side == "R" else "ee_left"] @ tf(t=[0, 0, off]))[:3, 3]
    for name, act, dmin, tg, events, linear in cfg["timeline"]:
        new = {g: (dict(T[g][tg[g]]) if g in tg else dict(cur[g])) for g in ("torso", "R", "L", "head")}
        g1 = gv[tg["gL"]] if "gL" in tg else curg
        need = dmin
        a, b = full(cur), full(new)
        for side, off in (("R", tool_tcp[tool]), ("L", tcp["left"])):
            ss = np.linspace(0, 1, 61)
            if side in linear:
                d = np.linalg.norm(tcp_pos(b, side, off) - tcp_pos(a, side, off))
                need = max(need, 1.5 * d / vmax)
            else:
                pts = np.array([tcp_pos({k: a[k] + (b[k] - a[k]) * smoothstep(s) for k in a}, side, off) for s in ss])
                need = max(need, np.linalg.norm(np.diff(pts, axis=0), axis=1).max() * 60 / vmax)
        dur = math.ceil(need * fps) / fps
        if dur > dmin + 1e-6:
            note(f"step '{name}' stretched {dmin:.2f}s -> {dur:.2f}s for the EE speed limit")
        seg = {"name": name, "act": act, "t0": t, "t1": t + dur, "dur": dur, "a": a, "b": b, "g": (curg, g1),
               "events": events, "tool": tool, "paths": {}}
        # straight-line Cartesian paths for insertions, lifts and descents (arm-only IK per frame, torso fixed)
        n = int(round(dur * fps)) + 1
        for side in linear:
            off = tool_tcp[tool] if side == "R" else tcp["left"]
            if side == "R" and name.startswith("tc"):
                off = 0.0
            tip = "ee_right" if side == "R" else "ee_left"
            joints = ARM_R if side == "R" else ARM_L
            solver = uk.ChainIK(kin, tip, joints, Tg=tf(t=[0, 0, off]), Tbase=Tb0)
            A, B = solver.G(a), solver.G(b)
            sl = Slerp([0, 1], Rot.from_matrix([A[:3, :3], B[:3, :3]]))
            path, qs, worst = [], dict(a), 0.0
            for k in range(n):
                x = smoothstep(k / (n - 1))
                Rm = sl(x).as_matrix()
                pos = A[:3, 3] + (B[:3, 3] - A[:3, 3]) * x
                qs, pe, _ = solver.solve(qs, pos, [(X, Rm[:, 0], 1.0), (Z, Rm[:, 2], 1.0)], w_reg=1e-3)
                worst = max(worst, pe)
                path.append(np.array([qs[j] for j in joints]))
            path[0] = np.array([a[j] for j in joints])
            path[-1] = np.array([b[j] for j in joints])
            seg["paths"][side] = (joints, path)
            if worst > 0.002:
                note(f"linear step '{name}' ({side}): max line deviation {worst * 1000:.1f} mm")
        for e in events:
            if e == "unlock_gripper" or e == "unlock_suction":
                tool = None
            elif e == "lock_suction":
                tool = "suction"
            elif e == "lock_gripper":
                tool = "gripper"
        segs.append(seg)
        cur, curg = new, g1
        t += dur
    T_total = t
    ev = {}
    for s in segs:
        for e in s["events"]:
            ev[e] = s["t1"] if not e.endswith("_at_start") else s["t0"]
        if s["name"] == "plan":
            ev["plan_t0"] = s["t0"]
    for s in segs:
        if s["name"] == "tc1_reach":
            ev["tc1_start"] = s["t0"]
        if s["name"] == "retract":
            ev["tc2_start"] = s["t0"]
        if s["name"] == "drive_out":
            ev["drive_out_t0"], ev["drive_out_t1"] = s["t0"], s["t1"]
        if s["name"] == "drive_in":
            ev["drive_in_t1"] = s["t1"]

    def state(tt):
        s = next((x for x in segs if tt <= x["t1"] + 1e-9), segs[-1])
        x = 0.0 if s["dur"] == 0 else float(np.clip((tt - s["t0"]) / s["dur"], 0, 1))
        k = smoothstep(x)
        q = {j: s["a"][j] + (s["b"][j] - s["a"][j]) * k for j in s["a"]}
        for side, (joints, path) in s["paths"].items():
            idx = min(len(path) - 1, int(round(x * (len(path) - 1))))
            q.update(dict(zip(joints, path[idx])))
        return s, q, s["g"][0] + (s["g"][1] - s["g"][0]) * k

    # base path
    bc = cfg["base"]

    def base_pose(tt):
        din, dout = bc["drive_in"], bc["drive_out"]
        if tt <= ev["drive_in_t1"]:
            s = smoothstep(tt / ev["drive_in_t1"])
            p0, p1 = np.array(din["from"], float), np.array(bd[:2], float)
            L = np.linalg.norm(p1 - p0)
            h0 = math.radians(din["heading_deg"])
            m0, m1 = L * np.array([math.cos(h0), math.sin(h0)]), L * np.array([1.0, 0.0])
            p = hermite(p0, p1, m0, m1, s)
            e = 1e-3
            d = hermite(p0, p1, m0, m1, min(1.0, s + e)) - hermite(p0, p1, m0, m1, max(0.0, s - e))
            return p[0], p[1], math.atan2(d[1], d[0])
        if tt < ev["drive_out_t0"]:
            return bd[0], bd[1], 0.0
        x = np.clip((tt - ev["drive_out_t0"]) / (ev["drive_out_t1"] - ev["drive_out_t0"]), 0, 1)
        r = dout["reverse"]
        if x < 0.25:
            return bd[0] - r * smoothstep(x / 0.25), bd[1], 0.0
        if x < 0.55:
            return bd[0] - r, bd[1], math.pi * smoothstep((x - 0.25) / 0.30)
        k = smoothstep((x - 0.55) / 0.45)
        p0, p1 = np.array([bd[0] - r, bd[1]]), np.array(dout["to"], float)
        p = p0 + (p1 - p0) * k
        return p[0], p[1], math.pi

    # objects
    T_rel = {}
    frames = []
    wl = wr = 0.0
    prev = None
    sol_R = {k: uk.ChainIK(kin, "ee_right", ARM_R, Tg=tf(t=[0, 0, v]), Tbase=Tb0) for k, v in tool_tcp.items()}
    sol_L = uk.ChainIK(kin, "ee_left", ARM_L, Tg=tf(t=[0, 0, tcp["left"]]), Tbase=Tb0)
    Tp_rest = tf(t=geo["plush_c"])
    Tc_rest = tf(t=geo["carton_c"])
    q_att_L = full({"torso": T["torso"]["torso_work"], "R": T["R"]["carton"], "L": T["L"]["grasp_plush"], "head": T["head"]["head_table"]})
    T_rel["plush"] = np.linalg.inv(sol_L.G(q_att_L)) @ Tp_rest
    T_rel["carton"] = np.linalg.inv(sol_R["suction"].G(q_att_L)) @ Tc_rest
    q_rel_L = full({"torso": T["torso"]["torso_place" if cfg.get("shared_place_torso") else "torso_work"], "R": T["R"]["lift_carton"],
                    "L": T["L"]["place_L"], "head": T["head"]["head_table"]})
    q_rel_R = full({"torso": T["torso"]["torso_place"], "R": T["R"]["place_R"], "L": T["L"]["above_tote_L_up"], "head": T["head"]["head_table"]})
    T_drop = {"plush": sol_L.G(q_rel_L) @ T_rel["plush"], "carton": sol_R["suction"].G(q_rel_R) @ T_rel["carton"]}
    floor = geo["tote_floor_z"]
    T_final = {"plush": tf(Rot.from_euler("z", 0.0).as_matrix(), [*T_drop["plush"][:2, 3], floor + rp + 0.001]),
               "carton": tf(Rot.from_euler("z", Rot.from_matrix(T_drop["carton"][:3, :3]).as_euler("ZYX")[0]).as_matrix(),
                            [*T_drop["carton"][:2, 3], floor + ca["size"][2] / 2 + 0.001])}

    def dropped(obj, tt, t_rel):
        A, B = T_drop[obj], T_final[obj]
        h = A[2, 3] - B[2, 3]
        tf_ = math.sqrt(2 * max(h, 1e-3) / 9.81) + 0.25
        dt = tt - t_rel
        if dt >= tf_:
            return B
        s = dt / tf_
        Rm = Slerp([0, 1], Rot.from_matrix([A[:3, :3], B[:3, :3]]))(smoothstep(s)).as_matrix()
        return tf(Rm, A[:3, 3] + (B[:3, 3] - A[:3, 3]) * min(1.0, s * s))
    # parked tools in the base frame (tool frame == ee frame at the dock pose)
    qG = full({"torso": T["torso"]["torso_tc"], "R": T["R"]["dockG"], "L": T["L"]["ready_L"], "head": T["head"]["head_rack"]})
    qS = full({"torso": T["torso"]["torso_tc"], "R": T["R"]["dockS"], "L": T["L"]["ready_L"], "head": T["head"]["head_rack"]})
    Tpark = {"gripper": np.linalg.inv(Tb0) @ sol_R[None].G(qG), "suction": np.linalg.inv(Tb0) @ sol_R[None].G(qS)}
    for k in Tpark:      # settle the parked tool exactly onto the prongs, upright
        Tpark[k][:3, :3] = np.eye(3)
        Tpark[k][2, 3] = H + ch["plate_t"] + ch["master_t"]
        Tpark[k][:2, 3] = cd["slots"][k]
    for i in range(int(round(T_total * fps)) + 1):
        tt = i / fps
        s, q, gL = state(tt)
        x, y, yaw = base_pose(tt)
        Tb = T_base(x, y, bd[2], yaw)
        if prev is not None:     # differential-drive wheel angles
            ds = (x - prev[0]) * math.cos(prev[2]) + (y - prev[1]) * math.sin(prev[2])
            dyaw = (yaw - prev[2])
            wr += (ds + dyaw * bc["half_track"]) / bc["wheel_r"]
            wl += (ds - dyaw * bc["half_track"]) / bc["wheel_r"]
        prev = (x, y, yaw)
        Tdock_to_now = Tb @ np.linalg.inv(Tb0)
        tool_on = s["tool"]
        for e in s["events"]:
            pass
        Fk = kin.fk(q)
        Tee_R = Tdock_to_now @ Tb0 @ Fk["ee_right"]
        Tee_L = Tdock_to_now @ Tb0 @ Fk["ee_left"]
        mounted = tool_on
        if "unlock_gripper" in ev and ev["unlock_gripper"] <= tt < ev["lock_suction"]:
            mounted = None
        elif "lock_suction" in ev and ev["lock_suction"] <= tt < ev["unlock_suction"]:
            mounted = "suction"
        elif ev["unlock_suction"] <= tt < ev["lock_gripper"]:
            mounted = None
        else:
            mounted = "gripper"
        tools = {}
        for k in ("gripper", "suction"):
            tools[k] = Tee_R.copy() if mounted == k else Tb @ Tpark[k]
        if tt < ev["attach_plush"]:
            Tpl = Tp_rest
        elif tt < ev["release_plush"]:
            Tpl = Tee_L @ tf(t=[0, 0, tcp["left"]]) @ T_rel["plush"]
        else:
            Tpl = dropped("plush", tt, ev["release_plush"])
        if tt < ev["attach_carton"]:
            Tca = Tc_rest
        elif tt < ev["release_carton"]:
            Tca = Tee_R @ tf(t=[0, 0, tcp["suction"]]) @ T_rel["carton"]
        else:
            Tca = dropped("carton", tt, ev["release_carton"])
        qq = dict(q)
        qq["right_wheel"], qq["left_wheel"] = wr, wl
        qq["gripper_finger_l1"], qq["gripper_finger_l2"] = -gL, gL
        frames.append({"t": tt, "seg": s["name"], "act": s["act"], "q": qq, "base": (x, y, yaw), "Tb": Tb, "mounted": mounted,
                       "tools": tools, "plush": Tpl, "carton": Tca, "gL": gL,
                       "tcpR": (Tee_R @ tf(t=[0, 0, tool_tcp[mounted]]))[:3, 3], "tcpL": (Tee_L @ tf(t=[0, 0, tcp["left"]]))[:3, 3]})
    plan = Plan()
    plan.cfg, plan.kin, plan.geo, plan.T, plan.segs, plan.ev, plan.frames = cfg, kin, geo, T, segs, ev, frames
    plan.T_total, plan.log, plan.Tb0, plan.Tpark = T_total, log, Tb0, Tpark
    return plan


def link_points(kin, links, n=150, seed=0):
    import trimesh
    rng = np.random.default_rng(seed)
    out = {}
    for l in links:
        pts = []
        for path, T in kin.visuals.get(l, []):
            glb = os.path.join(os.path.dirname(os.path.dirname(path)), "meshes_glb", os.path.basename(path).replace(".dae", ".glb"))
            sc = trimesh.load(glb)
            m = sc.to_geometry() if hasattr(sc, "to_geometry") else sc
            p, _ = trimesh.sample.sample_surface(m, n, seed=int(rng.integers(1e9)))
            pts.append(trimesh.transform_points(p, T))
        if pts:
            out[l] = np.vstack(pts)
    return out


def validate(plan, verbose=True):
    cfg, kin = plan.cfg, plan.kin
    fps = cfg["video"]["fps"]
    arm_links = [l for l in kin.visuals if kin.visuals[l] and (l.startswith("link_right_arm") or l.startswith("link_left_arm")
                                                                 or l.startswith("link_torso") or l in ("ee_left", "ee_finger_l1", "ee_finger_l2"))]
    lp = link_points(kin, arm_links)
    swap = set()
    pr = np.array([f["tcpR"] for f in plan.frames])
    pl = np.array([f["tcpL"] for f in plan.frames])
    for i in range(1, len(plan.frames)):
        if plan.frames[i]["mounted"] != plan.frames[i - 1]["mounted"]:
            swap.add(i)
    vr = np.r_[0, np.linalg.norm(np.diff(pr, axis=0), axis=1) * fps]
    vl = np.r_[0, np.linalg.norm(np.diff(pl, axis=0), axis=1) * fps]
    drive = {s["name"] for s in plan.segs if s["name"].startswith("drive")}
    vmax_R = max(v for i, v in enumerate(vr) if i not in swap and plan.frames[i]["seg"] not in drive)
    vmax_L = max(v for i, v in enumerate(vl) if plan.frames[i]["seg"] not in drive)
    pen = {}
    cad = caddy_obstacles(cfg)
    for f in plan.frames[::3]:
        if f["seg"] in drive:
            continue
        Fk = kin.fk(f["q"])
        Tw = f["Tb"]
        pts = np.vstack([(Tw @ Fk[l])[:3, :3] @ lp[l].T + (Tw @ Fk[l])[:3, 3:4] for l in lp]).T if False else \
            np.vstack([((Tw @ Fk[l])[:3, :3] @ lp[l].T).T + (Tw @ Fk[l])[:3, 3] for l in lp])
        p, o = penetration(pts, plan.geo["obstacles"])
        if p > 0.002:
            k = f"arm:{f['seg']}"
            if p > pen.get(k, (0, ""))[0]:
                pen[k] = (p, o)
        # arms vs caddy (base frame)
        pb = (np.linalg.inv(Tw) @ np.c_[pts, np.ones(len(pts))].T).T[:, :3]
        p, o = penetration(pb, cad)
        if p > 0.002:
            k = f"arm-caddy:{f['seg']}"
            if p > pen.get(k, (0, ""))[0]:
                pen[k] = (p, o)
        # tool tips vs table/tote
        for k_, T_ in f["tools"].items():
            tip = (T_ @ np.array([0, 0, cfg["tcp"][k_] - 0.005, 1.0]))[:3]
            p, o = penetration(tip[None], plan.geo["obstacles"])
            if p > 0.002:
                kk = f"tool_{k_}:{f['seg']}"
                if p > pen.get(kk, (0, ""))[0]:
                    pen[kk] = (p, o)
    rep = {"duration_s": plan.T_total, "frames": len(plan.frames), "tcp_speed_max": {"right": float(vmax_R), "left": float(vmax_L)},
           "penetrations_mm": {k: [round(a * 1000, 1), b] for k, (a, b) in sorted(pen.items())},
           "events_s": {k: round(v, 2) for k, v in plan.ev.items()}, "notes": plan.log}
    if verbose:
        print(f"  duration {plan.T_total:.1f}s, frames {len(plan.frames)}, TCP speed max R {vmax_R:.3f} / L {vmax_L:.3f} m/s (limit {cfg['ee_speed_max']})")
        print(f"  penetrations (mm): {rep['penetrations_mm'] or 'none'}")
    return rep


# ======================================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--snapshots", type=int, default=0)
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[rby1] planning ...", flush=True)
    plan = build_plan(CONFIG)
    print("[rby1] validating ...", flush=True)
    rep = validate(plan)
    out = P(CONFIG["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "plan_report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    if args.plan_only:
        return
    import phase3_rby1_render
    try:
        phase3_rby1_render.render(plan, args)
    except BaseException:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)      # Kit shutdown hangs after an exception


if __name__ == "__main__":
    sys.exit(main())
