"""Second Phase-1 cell: two Seeed Studio reBot Arm B601-DM arms on their own table, running the same
pick -> scan -> handover -> place storyline as the SO-101 cell, synchronised to the SO-101 timeline.

Robot model: Seeed-Projects/reBot-DevArm, Rebot_Arm_description/DM (CERN-OHL-W-2.0), unmodified.
Scripted keyframe motion (IK + cubic joint interpolation), not a learned policy.
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot, Slerp

from concept_cell import tf, unit, smoothstep, penetration, quat_wxyz

HERE = os.path.dirname(os.path.abspath(__file__))
RJ = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
FINGERS = ["finger_left", "finger_right"]

REBOT_CFG = {
    "urdf": "assets/rebot_b601/urdf/ReBot_Arm_DM.urdf",
    # cell B origin in the SO-101 cell frame (same table height, robots face +x like cell A)
    "offset": (0.0, 1.45, 0.0),
    "table": {"size": (1.40, 1.10, 0.04), "center_xy": (0.52, 0.0), "color": (0.60, 0.61, 0.63)},
    "arms": {"right": (0.10, +0.30, 0.0), "left": (0.10, -0.30, 0.0)},
    "stand": {"center": (0.60, 0.34), "size": (0.18, 0.40, 0.14), "plate": 0.008, "leg": 0.02,
              "hole_radius": 0.0065, "hole_pitch": 0.026, "color": (0.96, 0.96, 0.96)},
    "box": {"center": (0.60, -0.14), "inner": (0.42, 0.20, 0.12), "wall": 0.006, "color": (0.97, 0.74, 0.05)},
    "plush": {"radius": 0.038, "length": 0.26, "color": (0.30, 0.72, 0.95), "ear_color": (0.20, 0.58, 0.85),
              "tag_size": 0.06, "tag_color": (0.05, 0.72, 0.18), "eye_color": (0.08, 0.06, 0.05), "x_tail_overhang": 0.06},
    "g_offset": (-0.032, 0.0, 0.0),        # grasp centre between the finger pads, end_link frame (x = approach)
    "finger_m": {"closed_empty": 0.0, "open": 0.050, "on_plush": 0.040},
    "grasp": {"right_inset": 0.045, "pregrasp_clear": 0.10, "lift": 0.16, "left_depth": 0.020},
    "scan": {"roll_sweep_deg": 150.0},
    "handover": {"plush_centre": (0.42, 0.0, 0.46), "left_pitch_down_deg": 10.0, "left_standoff": 0.09,
                 "right_retreat": 0.08},
    "place": {"nose_down_deg": 30.0, "rim_clear": 0.03, "preplace_up": 0.08, "retreat_up": 0.10},
    "poses_deg": {"rest": [0, 0, 0, 0, 0, 0]},
    "wrist_cam_link6": (0.052, 0.0, 0.035),   # wrist camera on top of the gripper base (link6 frame)
    "top_camera": {"pos": (-0.30, 0.0, 1.30), "look_at": (0.52, 0.0, 0.05), "hfov_deg": 70.0},
    "ee_speed_max": 0.15, "speed_margin": 0.93,
    "arm_colors": None,                    # keep the URDF's own colours (matte black + Seeed green-yellow accents)
}


# --------------------------------------------------------------------------------------
class RebotKin:
    def __init__(self, urdf_path):
        root = ET.parse(urdf_path).getroot()
        self.urdf_path = urdf_path
        self.urdf_dir = os.path.dirname(urdf_path)
        self.joint_of = {}
        lims = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            a = j.find("axis")
            T = tf(Rot.from_euler("xyz", [float(v) for v in o.get("rpy").split()]).as_matrix(),
                   [float(v) for v in o.get("xyz").split()])
            self.joint_of[j.find("child").get("link")] = (
                j.get("name"), j.find("parent").get("link"), T, j.get("type"),
                np.array([float(v) for v in a.get("xyz").split()]) if a is not None else None)
            lim = j.find("limit")
            if lim is not None:
                lims[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        self.order = ["link1", "link2", "link3", "link4", "link5", "link6", "end_link", "finger_left_link", "finger_right_link"]
        m = math.radians(1.0)
        self.lo = np.array([lims[n][0] + m for n in RJ])
        self.hi = np.array([lims[n][1] - m for n in RJ])
        self.visuals = {}
        for l in root.findall("link"):
            vis = []
            for v in l.findall("visual"):
                o = v.find("origin")
                T = tf(Rot.from_euler("xyz", [float(a) for a in o.get("rpy").split()]).as_matrix(),
                       [float(a) for a in o.get("xyz").split()])
                vis.append((os.path.normpath(os.path.join(self.urdf_dir, v.find("geometry/mesh").get("filename"))), T))
            self.visuals[l.get("name")] = vis

    def clamp(self, q):
        return np.clip(q, self.lo, self.hi)

    def fk(self, q6, f=0.0):
        q = dict(zip(RJ, q6))
        q["finger_left"], q["finger_right"] = f, -f
        out = {"base_link": np.eye(4)}
        for link in self.order:
            name, parent, T, typ, ax = self.joint_of[link]
            M = out[parent] @ T
            if typ == "revolute":
                M = M @ tf(Rot.from_rotvec(ax * q.get(name, 0.0)).as_matrix())
            elif typ == "prismatic":
                M = M @ tf(t=ax * q.get(name, 0.0))
            out[link] = M
        return out


class RArm:
    def __init__(self, kin, base_xyz, g_offset):
        self.kin = kin
        self.Tb = tf(t=base_xyz)
        self.Tg = tf(t=g_offset)

    def links(self, q, f=0.0):
        return {k: self.Tb @ v for k, v in self.kin.fk(q, f).items()}

    def G(self, q):
        return self.Tb @ self.kin.fk(q)["end_link"] @ self.Tg

    def ik(self, pos, aligns, seed, extra_seeds=(), w_rot=0.08):
        pos = np.asarray(pos, float)

        def res(q):
            T = self.G(q)
            r = [T[:3, 3] - pos]
            for v_tool, v_world, w in aligns:
                r.append(w * w_rot * (T[:3, :3] @ v_tool - unit(v_world)))
            r.append(3e-4 * (q - seed))
            return np.concatenate(r)
        best = None
        for s in [seed, *extra_seeds]:
            s = np.clip(np.asarray(s, float), self.kin.lo + 1e-6, self.kin.hi - 1e-6)
            sol = least_squares(res, s, bounds=(self.kin.lo, self.kin.hi), xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=1500)
            if best is None or sol.cost < best.cost - 1e-9:
                best = sol
        T = self.G(best.x)
        perr = float(np.linalg.norm(T[:3, 3] - pos))
        aerr = [float(np.degrees(np.arccos(np.clip(np.dot(T[:3, :3] @ v, unit(w)), -1, 1)))) for v, w, _ in aligns]
        return best.x, perr, aerr


def mesh_points(kin, n_per_link=220, seed=0):
    import trimesh
    rng = np.random.default_rng(seed)
    out = {}
    for link, vis in kin.visuals.items():
        pts = []
        for path, T in vis:
            m = trimesh.load(path, force="mesh")
            p, _ = trimesh.sample.sample_surface(m, max(30, n_per_link // max(1, len(vis))), seed=int(rng.integers(1e9)))
            pts.append(trimesh.transform_points(np.vstack([p, m.bounds]), T))
        if pts:
            out[link] = np.vstack(pts)
    return out


def geometry(rc):
    st, bx, pl = rc["stand"], rc["box"], rc["plush"]
    tb = rc["table"]
    obst = [("table", np.array([tb["center_xy"][0] - tb["size"][0] / 2, -tb["size"][1] / 2, -tb["size"][2]]),
             np.array([tb["center_xy"][0] + tb["size"][0] / 2, tb["size"][1] / 2, 0.0]))]
    c, s = np.array([*st["center"], 0.0]), np.array(st["size"], float)
    obst.append(("stand_plate", c + [-s[0] / 2, -s[1] / 2, s[2] - st["plate"]], c + [s[0] / 2, s[1] / 2, s[2]]))
    for i, (ix, iy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        lc = c + [ix * (s[0] / 2 - st["leg"] / 2), iy * (s[1] / 2 - st["leg"] / 2), 0]
        obst.append((f"stand_leg{i}", lc + [-st["leg"] / 2, -st["leg"] / 2, 0], lc + [st["leg"] / 2, st["leg"] / 2, s[2] - st["plate"]]))
    bc, bi, w = np.array([*bx["center"], 0.0]), np.array(bx["inner"], float), bx["wall"]
    obst.append(("box_floor", bc + [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], bc + [bi[0] / 2 + w, bi[1] / 2 + w, w]))
    for name, lo, hi in [("box_wall_-x", [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], [-bi[0] / 2, bi[1] / 2 + w, bi[2] + w]),
                         ("box_wall_+x", [bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2 + w, bi[1] / 2 + w, bi[2] + w]),
                         ("box_wall_-y", [-bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2, -bi[1] / 2, bi[2] + w]),
                         ("box_wall_+y", [-bi[0] / 2, bi[1] / 2, 0], [bi[0] / 2, bi[1] / 2 + w, bi[2] + w])]:
        obst.append((name, bc + lo, bc + hi))
    Lp, rp = pl["length"], pl["radius"]
    plush_c = np.array([st["center"][0] - s[0] / 2 - pl["x_tail_overhang"] + Lp / 2, st["center"][1], s[2] + rp])
    return {"obstacles": obst, "plush_rest_c": plush_c, "box_floor_z": w, "box_rim_z": bi[2] + w,
            "cam_pos": np.array(rc["top_camera"]["pos"], float)}


def plush_points(rc, n_ring=12, n_len=9):
    pl = rc["plush"]
    Lp, rp = pl["length"], pl["radius"]
    pts = []
    for x in np.linspace(-Lp / 2 + rp, Lp / 2 - rp, n_len):
        for a in np.linspace(0, 2 * np.pi, n_ring, endpoint=False):
            pts.append([x, rp * math.cos(a), rp * math.sin(a)])
    pts += [[-Lp / 2, 0, 0], [Lp / 2, 0, 0]]
    return np.array(pts)


# --------------------------------------------------------------------------------------
def build_plan(rc, so_plan, verbose=True):
    """Keyframes for cell B; timing taken from the SO-101 plan's segments (same step names)."""
    kin = RebotKin(os.path.join(HERE, rc["urdf"]))
    R = RArm(kin, rc["arms"]["right"], rc["g_offset"])
    L = RArm(kin, rc["arms"]["left"], rc["g_offset"])
    geo = geometry(rc)
    pl, g = rc["plush"], rc["grasp"]
    Lp, rp = pl["length"], pl["radius"]
    log = []

    def note(m):
        log.append(m)
        if verbose:
            print("  [reBot] " + m)
    X, Y, Z = np.eye(3)
    rest = kin.clamp(np.radians(rc["poses_deg"]["rest"]))
    seeds = [rest, np.radians([0, -60, -90, 0, 0, 0]), np.radians([0, -90, -90, 30, 0, 0]),
             np.radians([30, -70, -100, 20, 0, 0]), np.radians([-30, -70, -100, 20, 0, 0]),
             np.radians([0, -45, -60, -30, 0, 0])]
    T = {"right": {"rest": rest.copy()}, "left": {"rest": rest.copy()}}

    def solve(arm, name, pos, aligns, seed, side):
        q, pe, ae = arm.ik(pos, aligns, seed, seeds)
        note(f"{side} {name}: pos err {pe * 1000:.1f} mm, axis err {', '.join(f'{a:.1f}' for a in ae)} deg")
        T[side][name] = q
        return q

    # observe poses: gripper above the front of the table, pointing forward-down
    for side, arm in (("right", R), ("left", L)):
        b = np.array(rc["arms"][side])
        solve(arm, "observe", b + [0.26, -0.05 * np.sign(b[1]), 0.34], [(X, [1, 0, -1.2], 0.6)], rest, side)

    # Act 1: right crosswise top-down grasp near the tail
    pc = geo["plush_rest_c"]
    gp = pc - X * (Lp / 2 - g["right_inset"])
    best = None
    for ys in (1, -1):
        q, pe, ae = R.ik(gp, [(X, -Z, 1.0), (Y, [0, ys, 0], 1.0)], T["right"]["observe"], seeds)
        sc = pe + 0.001 * sum(ae)
        if best is None or sc < best[0]:
            best = (sc, q, pe, ae)
    T["right"]["grasp"] = best[1]
    note(f"right grasp: pos err {best[2] * 1000:.1f} mm, axis err {best[3][0]:.1f}/{best[3][1]:.1f} deg")
    TG = R.G(best[1])
    solve(R, "pregrasp", TG[:3, 3] + [0, 0, g["pregrasp_clear"]], [(X, TG[:3, 0], 1.0), (Y, TG[:3, 1], 1.0)], best[1], "right")
    solve(R, "lift", TG[:3, 3] + [0, 0, g["lift"]], [(X, TG[:3, 0], 1.0), (Y, TG[:3, 1], 1.0)], best[1], "right")
    Tp_rest = tf(t=pc)
    T_rel_R = np.linalg.inv(TG) @ Tp_rest
    ax_GR = T_rel_R[:3, :3] @ X

    # Act 2: present the head tag to the top camera, then sweep the wrist roll toward it
    lift_pt = TG[:3, 3] + [0, 0, g["lift"]]
    cdir = unit(geo["cam_pos"] - lift_pt)
    q_scan = T["right"]["lift"]
    for _ in range(3):
        q_scan, pe, ae = R.ik(lift_pt, [(ax_GR, cdir, 1.0)], q_scan, seeds)
        tag = (R.G(q_scan) @ T_rel_R @ tf(t=[Lp / 2, 0, 0]))[:3, 3]
        cdir = unit(geo["cam_pos"] - tag)
    note(f"right scan: pos err {pe * 1000:.1f} mm, tag-to-camera err {ae[0]:.1f} deg")
    T["right"]["scan"] = q_scan
    sweep = math.radians(rc["scan"]["roll_sweep_deg"])
    qp = q_scan.copy()
    qp[5] = q_scan[5] - sweep if q_scan[5] - sweep > kin.lo[5] else q_scan[5] + sweep
    T["right"]["scan_present"] = qp

    # Act 2.5: handover in mid-air between the arms; the left arm grips the head end-on
    ho = rc["handover"]
    C = np.array(ho["plush_centre"], float)
    lb = np.array(rc["arms"]["left"], float)
    beta = math.radians(ho["left_pitch_down_deg"])
    u = np.array([0, -1.0, 0])
    for _ in range(30):
        hg = C + u * (Lp / 2 - g["left_depth"])
        h = unit((hg - lb)[:2])
        u = -np.array([h[0] * math.cos(beta), h[1] * math.cos(beta), -math.sin(beta)])
    rg = C - u * (Lp / 2 - g["right_inset"])
    q_hR, pe, ae = R.ik(rg, [(ax_GR, u, 1.0), (X, [0.3, 0.3, -1.0], 0.15)], q_scan, seeds)
    note(f"right handover: pos err {pe * 1000:.1f} mm, plush axis err {ae[0]:.1f} deg")
    T["right"]["handover"] = q_hR
    T_plush_H = R.G(q_hR) @ T_rel_R
    u_act = T_plush_H[:3, :3] @ X
    hg = T_plush_H[:3, 3] + u_act * (Lp / 2 - g["left_depth"])
    aL = -u_act
    yL = unit(np.cross(aL, Z))
    best = None
    for ys in (1, -1):
        q, pe, ae = L.ik(hg, [(X, aL, 1.0), (Y, ys * yL, 0.6)], T["left"]["observe"], seeds)
        sc = pe + 0.001 * ae[0] + 0.0002 * ae[1]
        if best is None or sc < best[0]:
            best = (sc, q, pe, ae)
    q_hL = best[1]
    note(f"left handover: pos err {best[2] * 1000:.1f} mm, approach err {best[3][0]:.1f} deg")
    T["left"]["handover"] = q_hL
    TGL = L.G(q_hL)
    solve(L, "pre_handover", TGL[:3, 3] - TGL[:3, 0] * ho["left_standoff"], [(X, TGL[:3, 0], 1.0), (Y, TGL[:3, 1], 1.0)], q_hL, "left")
    T_rel_L = np.linalg.inv(TGL) @ T_plush_H
    TGR = R.G(q_hR)
    solve(R, "retreat", TGR[:3, 3] - TGR[:3, 0] * ho["right_retreat"] + [0, 0.05, 0.04], [(X, TGR[:3, 0], 0.5), (Y, TGR[:3, 1], 0.5)], q_hR, "right")

    # Act 3: left places the plush into the box (head held, tail lower), release above the rim
    pc_ = rc["place"]
    gam = math.radians(pc_["nose_down_deg"])
    zc = geo["box_rim_z"] + pc_["rim_clear"] + rp + (Lp / 2 - rp) * math.sin(gam)
    Cp = np.array([rc["box"]["center"][0], rc["box"]["center"][1], zc])
    u = np.array([0, -1.0, 0])
    for _ in range(30):
        hgp = Cp + u * (Lp / 2 - g["left_depth"])
        h = unit((hgp - lb)[:2])
        u = -np.array([h[0] * math.cos(gam), h[1] * math.cos(gam), -math.sin(gam)])
    hgp = Cp + u * (Lp / 2 - g["left_depth"])
    ax_GL = T_rel_L[:3, :3] @ X
    q_pl, pe, ae = L.ik(hgp, [(ax_GL, u, 1.0)], q_hL, seeds)
    note(f"left place: pos err {pe * 1000:.1f} mm, plush axis err {ae[0]:.1f} deg")
    T["left"]["place"] = q_pl
    TGP = L.G(q_pl)
    solve(L, "pre_place", TGP[:3, 3] + [0, 0, pc_["preplace_up"]], [(X, TGP[:3, 0], 1.0), (Y, TGP[:3, 1], 1.0)], q_pl, "left")
    solve(L, "post_place", TGP[:3, 3] + [0, 0, pc_["retreat_up"]], [(X, TGP[:3, 0], 1.0), (Y, TGP[:3, 1], 1.0)], q_pl, "left")
    T_release = TGP @ T_rel_L
    bi = rc["box"]["inner"]
    u_rel = T_release[:3, :3] @ X
    yaw = math.atan2(u_rel[1], u_rel[0])
    base_yaw = 0.0 if math.cos(yaw) >= 0 else math.pi
    max_dev = math.asin(np.clip((bi[1] - 2 * rp - 0.01) / (Lp - 2 * rp), -1, 1))
    dev = float(np.clip((yaw - base_yaw + math.pi) % (2 * math.pi) - math.pi, -max_dev, max_dev))
    roll_keep = Rot.from_matrix(T_release[:3, :3]).as_euler("ZYX")[2]
    T_box_rest = tf(Rot.from_euler("ZYX", [base_yaw + dev, 0, roll_keep]).as_matrix(),
                    [rc["box"]["center"][0], rc["box"]["center"][1], geo["box_floor_z"] + rp + 0.001])

    plan = type("RebotPlan", (), {})()
    plan.rc, plan.kin, plan.arms, plan.geo, plan.targets, plan.log = rc, kin, {"right": R, "left": L}, geo, T, log
    plan.T_rel = (T_rel_R, T_rel_L)
    plan.Tp_rest, plan.T_release, plan.T_box_rest = Tp_rest, T_release, T_box_rest
    retime(plan, so_plan)
    return plan


def required_durations(plan, so_cfg):
    """Per-step duration the reBot cell needs for the EE speed limit (step -> s)."""
    rc = plan.rc
    vmax = rc["ee_speed_max"] * rc["speed_margin"]
    cur = {s: plan.targets[s]["rest"].copy() for s in ("right", "left")}
    need = {}
    for step in so_cfg["timeline"]:
        n = 0.0
        for side, key in (("right", "R"), ("left", "L")):
            q0 = cur[side]
            q1 = plan.targets[side][step[key]] if step.get(key) else q0
            if not np.allclose(q0, q1):
                ss = np.linspace(0, 1, 121)
                pts = np.array([plan.arms[side].G(q0 + (q1 - q0) * smoothstep(s))[:3, 3] for s in ss])
                n = max(n, np.linalg.norm(np.diff(pts, axis=0), axis=1).max() * 120 / vmax)
            cur[side] = q1
        need[step["name"]] = n
    return need


def retime(plan, so_plan):
    """Per-frame reBot states on the SO-101 plan's clock."""
    rc, cfg = plan.rc, so_plan.cfg
    fm = rc["finger_m"]
    steps = {s["name"]: s for s in cfg["timeline"]}
    cur = {s: plan.targets[s]["rest"].copy() for s in ("right", "left")}
    curf = {s: fm["closed_empty"] for s in ("right", "left")}
    segs = []
    for sg in so_plan.segs:
        st = steps[sg["name"]]
        e = {"t0": sg["t0"], "t1": sg["t1"], "dur": sg["dur"], "name": sg["name"]}
        for side, key, gk in (("right", "R", "gR"), ("left", "L", "gL")):
            q0 = cur[side]
            q1 = plan.targets[side][st[key]] if st.get(key) else q0
            f0 = curf[side]
            f1 = fm[st[gk]] if st.get(gk) else f0
            e[side] = (q0.copy(), q1.copy(), f0, f1)
            cur[side], curf[side] = q1, f1
        segs.append(e)
    ev = so_plan.ev_t
    R, L = plan.arms["right"], plan.arms["left"]
    T_rel_R, T_rel_L = plan.T_rel
    Lp, rp = rc["plush"]["length"], rc["plush"]["radius"]
    t_rel = ev["release"]
    drop_h = plan.T_release[2, 3] - plan.T_box_rest[2, 3]
    t_fall = math.sqrt(2 * max(drop_h, 1e-3) / 9.81)
    sl = Slerp([0, 1], Rot.from_matrix([plan.T_release[:3, :3], plan.T_box_rest[:3, :3]]))
    frames = []
    for f in so_plan.frames:
        tt = f["t"]
        s = next((x for x in segs if tt <= x["t1"] + 1e-9), segs[-1])
        x = 0.0 if s["dur"] == 0 else np.clip((tt - s["t0"]) / s["dur"], 0, 1)
        k = smoothstep(x)
        out = {"t": tt}
        for side in ("right", "left"):
            q0, q1, f0, f1 = s[side]
            out["q" + side[0].upper()] = q0 + (q1 - q0) * k
            out["f" + side[0].upper()] = f0 + (f1 - f0) * k
        if tt < ev["attach_R"]:
            Tp = plan.Tp_rest
        elif tt < ev["attach_L"]:
            Tp = R.G(out["qR"]) @ T_rel_R
        elif tt < t_rel:
            Tp = L.G(out["qL"]) @ T_rel_L
        else:
            dt = tt - t_rel
            if dt < t_fall + 0.35:
                a = min(1.0, dt / (t_fall + 0.35))
                Rm = sl(smoothstep(a)).as_matrix()
                pos = plan.T_release[:3, 3] + (plan.T_box_rest[:3, 3] - plan.T_release[:3, 3]) * min(1.0, (dt / t_fall) ** 2)
                pos[2] = max(pos[2], plan.T_box_rest[2, 3] + (Lp / 2 - rp) * abs((Rm @ np.array([1.0, 0, 0]))[2]))
                Tp = tf(Rm, pos)
            else:
                Tp = plan.T_box_rest
        out["plush"] = Tp
        frames.append(out)
    plan.frames = frames
    plan.segs = segs


def validate(plan, verbose=True):
    rc = plan.rc
    fps = 30
    lp = mesh_points(plan.kin)
    arm_links = [l for l in lp if l != "base_link"]
    grip_links = ["link6", "end_link", "finger_left_link", "finger_right_link"]
    G = {s: np.array([plan.arms[s].G(f["q" + s[0].upper()])[:3, 3] for f in plan.frames]) for s in ("right", "left")}
    vmax = max(float((np.linalg.norm(np.diff(G[s], axis=0), axis=1) * fps).max()) for s in G)
    pen, clear = {}, []
    names = [f["seg"] if "seg" in f else None for f in plan.frames]
    ppts = plush_points(rc)
    for i, f in enumerate(plan.frames[::2]):
        seg = next((s["name"] for s in plan.segs if f["t"] <= s["t1"] + 1e-9), plan.segs[-1]["name"])
        W = {}
        for s in ("right", "left"):
            Ls = plan.arms[s].links(f["q" + s[0].upper()], f["f" + s[0].upper()])
            W[s] = {l: (Ls[l][:3, :3] @ lp[l].T).T + Ls[l][:3, 3] for l in arm_links}
            pts = np.vstack(list(W[s].values()))
            p, o = penetration(pts, plan.geo["obstacles"])
            if p > 0.002:
                k = f"{s}:{seg}"
                if p > pen.get(k, (0, ""))[0]:
                    pen[k] = (p, o)
        a = np.vstack([W["right"][l] for l in grip_links])
        b = np.vstack([W["left"][l] for l in grip_links])
        d, _ = cKDTree(b).query(a)
        clear.append((float(d.min()), seg))
        arm_d, _ = cKDTree(np.vstack(list(W["left"].values()))).query(np.vstack(list(W["right"].values())))
        if arm_d.min() < 0.01:
            pen[f"arm-arm:{seg}"] = (0.01 - float(arm_d.min()), "other arm")
        Tp = f["plush"]
        pp = (Tp[:3, :3] @ ppts.T).T + Tp[:3, 3]
        p, o = penetration(pp, plan.geo["obstacles"], skip=("stand_plate",) if seg in ("intro", "R_open", "R_pregrasp", "R_descend", "R_close") else ())
        if p > 0.003:
            k = f"plush:{seg}"
            if p > pen.get(k, (0, ""))[0]:
                pen[k] = (p, o)
    ho = [c for c in clear if c[1] in ("L_close", "R_release")]
    rep = {"ee_speed_max": vmax, "handover_gripper_clearance_min": min(c[0] for c in ho) if ho else None,
           "penetrations_mm": {k: [round(v[0] * 1000, 1), v[1]] for k, v in sorted(pen.items())}, "notes": plan.log}
    if verbose:
        print(f"  [reBot] EE speed max {vmax:.3f} m/s, handover gripper clearance {rep['handover_gripper_clearance_min']}")
        print(f"  [reBot] penetrations (mm): {rep['penetrations_mm'] or 'none'}")
    return rep


# --------------------------------------------------------------------------------------
def patched_urdf(urdf_path, out_dir):
    """Inline each visual's named material colour (the importer ignores global named materials) + absolute mesh paths."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    colors = {m.get("name"): m.find("color").get("rgba") for m in root.findall("material") if m.find("color") is not None}
    for v in root.iter("visual"):
        m = v.find("material")
        if m is not None and m.find("color") is None and m.get("name") in colors:
            ET.SubElement(m, "color", {"rgba": colors[m.get("name")]})
    src_dir = os.path.dirname(urdf_path)
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename")
        if not os.path.isabs(fn):
            mesh.set("filename", os.path.normpath(os.path.join(src_dir, fn)))
    os.makedirs(out_dir, exist_ok=True)
    dst = os.path.join(out_dir, "rebot_b601_colored.urdf")
    tree.write(dst)
    return dst


class RebotScene:
    """Render hook for concept_cell.render(): builds cell B and drives it every frame."""

    def __init__(self, plan, cfg):
        self.plan, self.cfg = plan, cfg
        self.off = np.array(plan.rc["offset"], float)

    def W(self, p):
        return tuple(float(v) for v in (np.asarray(p, float) + self.off))

    def build(self, ctx):
        rc, geo = self.plan.rc, self.plan.geo
        sim_utils, mat, stage = ctx["sim_utils"], ctx["mat"], ctx["stage"]
        UsdGeom, Gf = ctx["UsdGeom"], ctx["Gf"]

        def box(path, size, pos, color, rough=0.5, metal=0.0):
            c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
            c.func(path, c, translation=self.W(pos))
        # table top + aluminium bench
        tb = rc["table"]
        cx, cy = tb["center_xy"]
        sx, sy, th = tb["size"]
        box("/World/CellB/Table/Top", (sx, sy, th), (cx, cy, -th / 2), tb["color"], 0.7)
        fz = ctx["floor_z"]
        alu = (0.72, 0.74, 0.77)
        leg_h = -fz - th
        for i, (ix, iy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
            box(f"/World/CellB/Bench/Leg{i}", (0.045, 0.045, leg_h), (cx + ix * (sx / 2 - 0.04), cy + iy * (sy / 2 - 0.04), -th - leg_h / 2), alu, 0.3)
            box(f"/World/CellB/Bench/Foot{i}", (0.09, 0.09, 0.012), (cx + ix * (sx / 2 - 0.04), cy + iy * (sy / 2 - 0.04), fz + 0.006), (0.12, 0.12, 0.13))
        for iy in (-1, 1):
            box(f"/World/CellB/Bench/RailX{iy + 1}", (sx - 0.05, 0.04, 0.04), (cx, cy + iy * (sy / 2 - 0.04), -th - 0.04), alu, 0.3)
            box(f"/World/CellB/Bench/LowRailX{iy + 1}", (sx - 0.05, 0.04, 0.04), (cx, cy + iy * (sy / 2 - 0.04), fz + 0.18), alu, 0.3)
        box("/World/CellB/Bench/Shelf", (sx - 0.1, sy - 0.1, 0.015), (cx, cy, fz + 0.21), (0.32, 0.33, 0.35), 0.6)
        # box + stand
        for name, lo, hi in geo["obstacles"]:
            if name.startswith("box"):
                box(f"/World/CellB/Box/{name.replace('-', 'n').replace('+', 'p')}", hi - lo, (lo + hi) / 2, rc["box"]["color"], 0.45)
            if name.startswith("stand"):
                box(f"/World/CellB/Stand/{name}", hi - lo, (lo + hi) / 2, rc["stand"]["color"], 0.5)
        if rc.get("box_label"):
            import hw_details
            os.makedirs(os.path.join(HERE, "build", "signs"), exist_ok=True)
            _png = hw_details.sign_png(os.path.join(HERE, "build", "signs", "bin_b.png"), rc["box_label"], (768, 320),
                                       bg=(245, 245, 240), fg=(20, 24, 30), stripe=(30, 110, 220))
            hw_details.box_labels(stage, "/World/CellB/Box/Labels", _png, self.W((*rc["box"]["center"], 0))[:2], rc["box"]["inner"], rc["box"]["wall"])
        st = rc["stand"]
        s3 = np.array(st["size"], float)
        hp = st["hole_pitch"]
        hole = sim_utils.CylinderCfg(radius=st["hole_radius"], height=0.0012, visual_material=mat((0.25, 0.26, 0.28), 0.8))
        nx, ny = int((s3[0] - 0.016) // hp), int((s3[1] - 0.016) // hp)
        k = 0
        for ix in range(nx):
            for iy in range(ny):
                x = st["center"][0] - (nx - 1) * hp / 2 + ix * hp
                y = st["center"][1] - (ny - 1) * hp / 2 + iy * hp
                hole.func(f"/World/CellB/Stand/Holes/h{k}", hole, translation=self.W((x, y, s3[2] + 0.0003)))
                k += 1
        # plush (scripted pose)
        pl = rc["plush"]
        Lp, rp = pl["length"], pl["radius"]
        root = stage.DefinePrim("/World/CellB/Plush", "Xform")
        xf = UsdGeom.Xformable(root)
        self.op_t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self.op_r = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        self.Gf = Gf
        b = sim_utils.CapsuleCfg(radius=rp, height=Lp - 2 * rp, axis="X", visual_material=mat(pl["color"], 0.95))
        b.func("/World/CellB/Plush/Body", b)
        ear = sim_utils.ConeCfg(radius=rp * 0.4, height=rp * 1.05, axis="Z", visual_material=mat(pl["ear_color"], 0.95))
        for side in (-1, 1):
            tilt = Rot.from_euler("xy", [side * -18, 14], degrees=True).as_matrix()
            ear.func(f"/World/CellB/Plush/Ear{side + 1}", ear, translation=(Lp / 2 - rp * 1.2, side * rp * 0.52, rp * 0.82 + rp * 0.42),
                     orientation=quat_wxyz(tilt))
        tag = sim_utils.CuboidCfg(size=(0.002, pl["tag_size"], pl["tag_size"]), visual_material=mat(pl["tag_color"], 0.55))
        tag.func("/World/CellB/Plush/Tag", tag, translation=(Lp / 2 + 0.0015, 0, 0))
        eye = sim_utils.SphereCfg(radius=0.005, visual_material=mat(pl["eye_color"], 0.3))
        for side in (-1, 1):
            eye.func(f"/World/CellB/Plush/Eye{side + 1}", eye, translation=(Lp / 2 - 0.018, side * 0.014, rp * 0.7))
        # robots
        ArticulationCfg, Articulation = ctx["ArticulationCfg"], ctx["Articulation"]
        UrdfConverterCfg, Act = ctx["UrdfConverterCfg"], ctx["ImplicitActuatorCfg"]
        gains = UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=2000.0, damping=100.0))
        self.robots = {}
        for side, pname in (("right", "RebotR"), ("left", "RebotL")):
            cfg_ = ArticulationCfg(
                prim_path=f"/World/CellB/{pname}",
                spawn=sim_utils.UrdfFileCfg(
                    asset_path=patched_urdf(self.plan.kin.urdf_path, os.path.join(HERE, "build", "rebot")),
                    usd_dir=os.path.join(HERE, "build", "usd_rebot_colored"), usd_file_name="rebot_b601_colored.usd", fix_base=True, merge_fixed_joints=False, joint_drive=gains,
                    self_collision=False, rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
                    articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
                init_state=ArticulationCfg.InitialStateCfg(pos=self.W(rc["arms"][side]),
                                                           joint_pos={n: 0.0 for n in RJ + FINGERS}),
                actuators={"all": Act(joint_names_expr=[".*"], stiffness=2000.0, damping=100.0)})
            self.robots[side] = Articulation(cfg_)
        self._debug_materials(stage)
        self._paint(stage, sim_utils, mat)
        self._debug_materials(stage)
        import hw_details
        tc_ = rc["top_camera"]
        hw_details.mast_camera(sim_utils, mat, "/World/CellB/Hardware/TopCamMast", self.W(tc_["pos"]), self.W(tc_["look_at"]),
                               self.W((tc_["pos"][0] - 0.12, tc_["pos"][1], 0))[:2], ctx["floor_z"], kind="depth",
                               style=tc_.get("mast_style", "profile"), color=tuple(tc_.get("mast_color", (0.72, 0.74, 0.77))))
        if rc.get("bench_kit"):
            bk = rc["bench_kit"]
            hw_details.bench_kit(sim_utils, mat, "/World/CellB/Hardware/Bench", self.W((*bk["estop"], 0))[:2], self.W((*bk["ctrl"], 0))[:2],
                                 [self.W((*rc["arms"][a][:2], 0))[:2] for a in ("right", "left")])
        ax = np.array([-0.35, 0, 1.0])
        Rw = hw_details._frame_from_axis(ax / np.linalg.norm(ax), up=(1.0, 0, 0))
        Tw = np.eye(4)
        Tw[:3, :3], Tw[:3, 3] = Rw, rc["wrist_cam_link6"]
        for pname in ("RebotR", "RebotL"):
            hw_details.camera_body(sim_utils, mat, f"/World/CellB/{pname}/link6/wrist_cam_body", Tw, kind="mini")
        # top camera for cell B
        Camera, CameraCfg, pinhole = ctx["Camera"], ctx["CameraCfg"], ctx["pinhole"]
        tc = rc["top_camera"]
        W_, H_ = ctx["top_res"]
        self.cam = Camera(CameraCfg(prim_path="/World/CellB/TopCam", width=W_, height=H_, data_types=["rgb"],
                                    spawn=pinhole(tc["hfov_deg"], W_, H_),
                                    offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))
        ctx["cams"]["topB"] = self.cam
        self.torch = ctx["torch"]

    # URDF colours (the importer drops them for this model): bind by the visual's name suffix
    PAINT = [("seeed_yellow", (0.73, 0.84, 0.12), 0.45, 0.0), ("travel_stop", (0.73, 0.84, 0.12), 0.45, 0.0),
             ("matte_black", (0.067, 0.075, 0.071), 0.62, 0.0), ("hardware_black", (0.02, 0.027, 0.024), 0.4, 0.3),
             ("finger_left_body", (0.067, 0.075, 0.071), 0.6, 0.0), ("finger_right_body", (0.067, 0.075, 0.071), 0.6, 0.0),
             ("anodized_grey", (0.62, 0.64, 0.63), 0.35, 0.6), ("silver_trim", (0.80, 0.81, 0.80), 0.3, 0.7),
             ("carriage", (0.24, 0.28, 0.27), 0.5, 0.2), ("crossed_rack", (0.75, 0.76, 0.75), 0.3, 0.7),
             ("_metal", (0.75, 0.76, 0.75), 0.3, 0.7)]

    def _paint(self, stage, sim_utils, mat):
        from pxr import UsdShade
        mats = {}
        for key, col, rough, metal in self.PAINT:
            path = f"/World/CellB/Looks/{key.strip('_')}"
            m = mat(col, rough, metal)
            m.func(path, m)
            mats[key] = UsdShade.Material(stage.GetPrimAtPath(path))
        from pxr import Usd
        n, seen = 0, []
        for root in ("/World/CellB/RebotR", "/World/CellB/RebotL"):
            # the URDF importer makes visuals instanceable: de-instance so the meshes can take a binding
            for _ in range(4):
                inst = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsInstance()]
                if not inst:
                    break
                for p in inst:
                    p.SetInstanceable(False)
            for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
                ps = str(prim.GetPath())
                if prim.GetTypeName() != "Mesh" or "/visuals/" not in ps:
                    continue
                prim = prim  # bind on the mesh itself; the key comes from the visual's name in the path
                vis_name = ps.split("/visuals/")[1].split("/")[0]
                name = vis_name
                if len(seen) < 12 and prim.GetTypeName() == "Mesh":
                    seen.append(ps)
                for key, *_ in self.PAINT:
                    if key in name:
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mats[key], UsdShade.Tokens.strongerThanDescendants)
                        n += 1
                        break
        print(f"[reBot] painted {n} prims; sample meshes: {seen[:6]}", flush=True)

    def _debug_materials(self, stage):
        from pxr import Usd, UsdShade, UsdGeom
        root = stage.GetPrimAtPath("/World/CellB/RebotR")
        k = 0
        for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
            if p.GetTypeName() == "Mesh" and "/visuals/" in str(p.GetPath()) and "link2" in str(p.GetPath()):
                m, rel = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
                dc = UsdGeom.Gprim(p).GetDisplayColorAttr().Get()
                print(f"[reBot-dbg] {p.GetPath()} inst_proxy={p.IsInstanceProxy()} bound={m.GetPath() if m else None} "
                      f"via={rel.GetPath() if rel else None} displayColor={dc}", flush=True)
                k += 1
                if k >= 3:
                    break

    def after_reset(self):
        torch = self.torch
        tc = self.plan.rc["top_camera"]
        self.cam.set_world_poses_from_view(torch.tensor([self.W(tc["pos"])], dtype=torch.float32, device=self.cam.device),
                                           torch.tensor([self.W(tc["look_at"])], dtype=torch.float32, device=self.cam.device))
        for r in self.robots.values():
            r.update(0.0)
        self.jidx = {s: [r.joint_names.index(n) for n in RJ + FINGERS] for s, r in self.robots.items()}
        print("[reBot] joint names:", self.robots["right"].joint_names, flush=True)

    def apply(self, i):
        torch = self.torch
        f = self.plan.frames[i]
        for side, r in self.robots.items():
            k = side[0].upper()
            v = list(map(float, f["q" + k])) + [float(f["f" + k]), -float(f["f" + k])]
            q = r.data.default_joint_pos.clone()
            q[0, self.jidx[side]] = torch.tensor(v, dtype=q.dtype, device=q.device)
            r.write_joint_state_to_sim(q, torch.zeros_like(q))
            r.set_joint_position_target(q)
            r.write_data_to_sim()
        Tp = f["plush"]
        self.op_t.Set(self.Gf.Vec3d(*self.W(Tp[:3, 3])))
        w, x, y, z = quat_wxyz(Tp[:3, :3])
        self.op_r.Set(self.Gf.Quatd(w, self.Gf.Vec3d(x, y, z)))

    def update(self, dt):
        for r in self.robots.values():
            r.update(dt)
