"""Phase 2 concept video: XLeRobot-style mobile dual SO-ARM101 (purple arms on a black 3-tier mesh cart with a
printed lattice camera mast), modelled on the user's own build. The cart drives to a pick station, docks,
runs the Phase-1 order (pick -> scan -> handover -> place) and drives off to the next station.
Scripted base path + keyframe arm motion (IK + cubic joint interpolation), not a learned policy.

    OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase2_xlerobot.py [--plan-only] [--probe-frames 0,300]
"""
import argparse
import copy
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import concept_cell as cc
import hw_details as hw

P2 = {
    "out_dir": "out_phase2",
    "videos": {"video_top": "phase2_xlerobot_top.mp4", "video_grid": "phase2_xlerobot_grid.mp4",
               "video_hero": "phase2_xlerobot_cinematic.mp4"},
    "so_arm_color": (0.20, 0.05, 0.55),
    "phase_tag": "Phase 2 · XLeRobot-style mobile dual SO-ARM101 · scripted base path + joint trajectories (not a learned policy)",
    "title": "Order #1025 – SKU-01 (mobile)",
    "title_sub": "Phase 2 · mobile dual SO-ARM101 on a cart",
    # pick-station table in front of the docked cart (cell frame; the cart's arm plane is z = 0)
    "station_table": {"size": (0.72, 0.90, 0.04), "center_xy": (0.645, 0.0), "color": (0.60, 0.61, 0.63)},
    # cart geometry (cart frame = cell frame when docked)
    "cart": {"center_x": 0.075, "size_xy": (0.36, 0.46), "tiers_rim_z": (-0.005, -0.30, -0.53), "basket_depth": 0.095,
             "floor_z": -0.75, "wheel_r": 0.036, "color": (0.035, 0.037, 0.04)},
    "mast": {"base_xy": (0.035, 0.0), "base_half": 0.075, "top_half": 0.032, "top_z": 0.66, "color": (0.03, 0.03, 0.035)},
    # base path: drive in (cubic Hermite, heading follows the path), dock, ..., reverse out, turn, leave
    "drive_in": {"dur": 10.0, "from": (-2.7, -1.25), "from_heading_deg": 35.0},
    "drive_out": {"dur": 14.0, "reverse": 0.60, "to": (-2.6, 0.05)},
    "hero_path": [
        (0.0, (0.2, -2.7, 1.75), (-1.35, -0.55, -0.45)),
        (2.0, (-1.4, 0.5, 0.5), (-2.4, -1.0, -0.4)),
        # review_03: low tracking shot from the +y side (casters spinning), ~1.2 m from the cart, clear of the dolly
        (3.5, (-2.35, 0.45, -0.38), (-2.0, -0.80, -0.50)),
        (6.0, (-1.75, 0.70, -0.36), (-0.95, -0.20, -0.50)),
        (8.5, (-1.25, -1.05, 0.85), (-0.15, 0.0, 0.0)),
        # review_03: docking seen from the front-right (mast behind the arms) instead of from behind the cart
        (11.5, (1.05, -1.00, 0.80), (0.05, 0.0, 0.05)),
        (19.0, (0.30, 1.30, 0.72), (0.33, 0.0, 0.03)),       # side-on: arms in profile, mast behind (review_01: mast occluded arms)
        (30.0, (0.80, 0.85, 0.62), (0.30, -0.02, 0.06)),
        (38.0, (0.95, -0.25, 0.66), (0.28, 0.0, 0.08)),      # across the table: robot faces the camera for the handover
        (46.0, (1.05, -0.95, 0.72), (0.30, 0.05, 0.08)),     # review_03: from the front so the mast stays behind the left arm
        (52.0, (0.9, -1.6, 1.25), (-0.3, 0.0, -0.2)),
        (58.0, (-0.4, 1.2, 0.55), (-0.6, 0.0, -0.25)),       # pivot seen from the +y side (the belt conveyor at y -1.65 blocks low -y views)
        (60.5, (-0.45, 1.2, 0.45), (-0.6, 0.0, -0.30)),      # end of the pivot (cart at x -0.6)
        (63.0, (-1.45, 1.0, -0.25), (-1.2, 0.0, -0.58)),     # low tracking shot of the drive-off (casters); look-at follows the cart
        (65.5, (-2.0, 1.15, 0.05), (-2.25, 0.03, -0.48)),
        (67.0, (-2.1, 1.2, 0.35), (-2.6, 0.05, -0.25)),      # crane up: the whole cart leaves for the next station
    ],
}


def make_cfg():
    cfg = copy.deepcopy(cc.CONFIG)
    cfg["paths"]["out_dir"] = P2["out_dir"]
    cfg["paths"]["video_top"] = P2["videos"]["video_top"]
    cfg["paths"]["video_grid"] = P2["videos"]["video_grid"]
    cfg["paths"]["build_dir"] = "build_duo"
    cfg["video_hero"] = P2["videos"]["video_hero"]
    cfg["render"]["arm_print_color"] = P2["so_arm_color"]
    cfg["video"]["phase_tag"] = P2["phase_tag"]
    cfg["text"]["title"] = P2["title"]
    cfg["text"]["title_sub"] = P2["title_sub"]
    cfg["text"]["controller"] = "Controller: scripted base path + keyframes · policy slot = Isaac Lab base velocity + 2×6 joint actions"
    cfg["scene"]["table"] = dict(P2["station_table"])
    cfg["scene"]["top_camera"] = dict(cfg["scene"]["top_camera"], mast=False)
    din, dout = P2["drive_in"], P2["drive_out"]
    cfg["timeline"] = ([{"name": "drive_in", "act": "Phase 2 · Drive to pick station", "dur": din["dur"]},
                        {"name": "dock", "act": "Phase 2 · Docked at station A", "dur": 1.0}]
                       + cfg["timeline"]
                       + [{"name": "drive_out", "act": "Phase 2 · Drive to next station", "dur": dout["dur"]}])
    cfg["scene"]["box_label"] = ["BIN C-01", "ORDER #1025 · SKU-01"]
    cfg["scene"].pop("bench_kit", None)          # bench kit belongs to the Phase 1 desk, not the station table
    cfg["environment"] = {"enabled": True, "props_extra": [], "hero_path": P2["hero_path"],
                          "floor_tape": {"size": (2.6, 1.35), "center": (0.35, 0.0), "width": 0.06}}
    return cfg


# --------------------------------------------------------------------------------------
def hermite(p0, p1, m0, m1, s):
    h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
    return h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1


def base_pose(plan, t):
    """Cart pose (x, y, yaw) in the cell frame at time t."""
    segs = {s["name"]: s for s in plan.segs}
    din, dout = P2["drive_in"], P2["drive_out"]
    a = segs["drive_in"]
    if t <= a["t1"]:
        s = cc.smoothstep(np.clip((t - a["t0"]) / a["dur"], 0, 1))
        p0, p1 = np.array(din["from"], float), np.zeros(2)
        L = np.linalg.norm(p1 - p0)
        h0 = math.radians(din["from_heading_deg"])
        m0, m1 = L * np.array([math.cos(h0), math.sin(h0)]), L * np.array([1.0, 0.0])
        p = hermite(p0, p1, m0, m1, s)
        e = 1e-3
        q = hermite(p0, p1, m0, m1, min(1.0, s + e)) - hermite(p0, p1, m0, m1, max(0.0, s - e))
        yaw = math.atan2(q[1], q[0]) if np.linalg.norm(q) > 1e-9 else 0.0
        return p[0], p[1], yaw
    b = segs["drive_out"]
    if t < b["t0"]:
        return 0.0, 0.0, 0.0
    x = np.clip((t - b["t0"]) / b["dur"], 0, 1)
    r = dout["reverse"]
    if x < 0.25:                                 # reverse straight out of the dock
        return -r * cc.smoothstep(x / 0.25), 0.0, 0.0
    if x < 0.55:                                 # pivot 180 deg in place
        return -r, 0.0, math.pi * cc.smoothstep((x - 0.25) / 0.30)
    k = cc.smoothstep((x - 0.55) / 0.45)         # drive away down the free corridor (-x)
    p0, p1 = np.array([-r, 0.0]), np.array(dout["to"], float)
    p = p0 + (p1 - p0) * k
    return p[0], p[1], math.pi


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


class Phase2Cart:
    """Render hook: builds the cart (+mast, camera, electronics) and moves cart, arms and top camera along the path."""

    def __init__(self, plan):
        self.plan = plan
        self.cfg = {"videos": P2["videos"]}

    def build(self, ctx):
        sim_utils, mat, stage = ctx["sim_utils"], ctx["mat"], ctx["stage"]
        UsdGeom, Gf = ctx["UsdGeom"], ctx["Gf"]
        self.torch, self.robots, self.cams, self.Gf = ctx["torch"], ctx["robots"], ctx["cams"], Gf
        self.q_top, self.cam_pos = ctx["q_top"], np.asarray(ctx["cam_pos"], float)
        root = stage.DefinePrim("/World/Cart", "Xform")
        xf = UsdGeom.Xformable(root)
        self.op_t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self.op_r = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        self.spin_ops = []
        # wheel roll angle per frame from the forward distance travelled (pivot-in-place ignored: casters swivel)
        path = np.array([base_pose(self.plan, f["t"]) for f in self.plan.frames])
        ds = np.r_[0.0, np.diff(path[:, 0]) * np.cos(path[:-1, 2]) + np.diff(path[:, 1]) * np.sin(path[:-1, 2])]
        self.wheel_angle = np.cumsum(ds) / P2["cart"]["wheel_r"]
        c = P2["cart"]
        col = c["color"]
        cx, (sx, sy) = c["center_x"], c["size_xy"]

        def box(path, size, pos, color=col, rough=0.55, metal=0.25, rot=None):
            cfg_ = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
            kw = {"translation": tuple(float(v) for v in pos)}
            if rot is not None:
                kw["orientation"] = rot
            cfg_.func(path, cfg_, **kw)

        def cyl(path, r, h, pos, color=col, axis="Z", rough=0.5, metal=0.3):
            cfg_ = sim_utils.CylinderCfg(radius=float(r), height=float(h), axis=axis, visual_material=mat(color, rough, metal))
            cfg_.func(path, cfg_, translation=tuple(float(v) for v in pos))
        # three mesh baskets: perforated floor (bar grid) + solid side walls + rolled rim
        d = c["basket_depth"]
        for k, rim in enumerate(c["tiers_rim_z"]):
            zf = rim - d
            base = f"/World/Cart/Tier{k}"
            box(f"{base}/FloorFrame", (sx - 0.01, sy - 0.01, 0.004), (cx, 0, zf), col)
            nx, ny = 13, 17
            for i in range(nx):
                box(f"{base}/BarX{i}", (0.004, sy - 0.03, 0.006), (cx - sx / 2 + 0.02 + i * (sx - 0.04) / (nx - 1), 0, zf + 0.004), col, 0.5, 0.4)
            for j in range(ny):
                box(f"{base}/BarY{j}", (sx - 0.03, 0.004, 0.006), (cx, -sy / 2 + 0.02 + j * (sy - 0.04) / (ny - 1), zf + 0.006), col, 0.5, 0.4)
            for nm, size, pos in [("WallF", (0.004, sy, d), (cx + sx / 2, 0, zf + d / 2)), ("WallB", (0.004, sy, d), (cx - sx / 2, 0, zf + d / 2)),
                                  ("WallL", (sx, 0.004, d), (cx, sy / 2, zf + d / 2)), ("WallR", (sx, 0.004, d), (cx, -sy / 2, zf + d / 2))]:
                box(f"{base}/{nm}", size, pos, col, 0.6, 0.2)
            for nm, size, pos in [("RimF", (0.014, sy + 0.01, 0.014), (cx + sx / 2, 0, rim)), ("RimB", (0.014, sy + 0.01, 0.014), (cx - sx / 2, 0, rim)),
                                  ("RimL", (sx + 0.01, 0.014, 0.014), (cx, sy / 2, rim)), ("RimR", (sx + 0.01, 0.014, 0.014), (cx, -sy / 2, rim))]:
                box(f"{base}/{nm}", size, pos, col, 0.35, 0.5)
        # side posts (two per side) + bottom frame + casters
        fz, wr = c["floor_z"], c["wheel_r"]
        z_bot = fz + 2 * wr + 0.03
        for iy, y in enumerate((sy / 2 + 0.012, -sy / 2 - 0.012)):
            for ix, x in enumerate((cx + sx / 2 - 0.03, cx - sx / 2 + 0.03)):
                h = c["tiers_rim_z"][0] - z_bot
                cyl(f"/World/Cart/Post{iy}{ix}", 0.011, h, (x, y, z_bot + h / 2), col, rough=0.35, metal=0.5)
            box(f"/World/Cart/BottomRail{iy}", (sx, 0.02, 0.02), (cx, y, z_bot), col, 0.35, 0.5)
        for i, (x, y) in enumerate([(cx + sx / 2 - 0.04, sy / 2 - 0.04), (cx + sx / 2 - 0.04, -sy / 2 + 0.04),
                                    (cx - sx / 2 + 0.04, sy / 2 - 0.04), (cx - sx / 2 + 0.04, -sy / 2 + 0.04)]):
            box(f"/World/Cart/Caster{i}/Plate", (0.05, 0.05, 0.006), (x, y, z_bot - 0.012), (0.55, 0.56, 0.58), 0.3, 0.8)
            box(f"/World/Cart/Caster{i}/Fork", (0.03, 0.04, 0.045), (x, y, fz + wr + 0.012), (0.55, 0.56, 0.58), 0.3, 0.8)
            # spinning wheel: Xform rotated about y each frame; light spoke marks make the rotation visible
            sp = UsdGeom.Xformable(stage.DefinePrim(f"/World/Cart/Caster{i}/Spin", "Xform"))
            sp.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(float(x), float(y), float(fz + wr)))
            self.spin_ops.append(sp.AddOrientOp(UsdGeom.XformOp.PrecisionDouble))
            cyl(f"/World/Cart/Caster{i}/Spin/Wheel", wr, 0.024, (0, 0, 0), (0.05, 0.05, 0.05), axis="Y", rough=0.8, metal=0.0)
            cyl(f"/World/Cart/Caster{i}/Spin/Hub", 0.014, 0.026, (0, 0, 0), (0.75, 0.76, 0.78), axis="Y", rough=0.3, metal=0.8)
            for k_, ang in enumerate((0.0, 90.0)):
                qa = Rot.from_euler("y", ang, degrees=True).as_quat()
                box(f"/World/Cart/Caster{i}/Spin/Spoke{k_}", (2 * wr * 0.78, 0.027, 0.006), (0, 0, 0), (0.80, 0.80, 0.82), 0.4, 0.3,
                    rot=(float(qa[3]), float(qa[0]), float(qa[1]), float(qa[2])))
        # drive module under the bottom tier (hub motors + battery box)
        box("/World/Cart/DriveBase", (0.26, 0.30, 0.05), (cx, 0, z_bot - 0.005), (0.08, 0.085, 0.09), 0.6, 0.2)
        # printed arm risers (purple) from the top basket floor to the arm plane
        purple = P2["so_arm_color"]
        for side, yb in (("R", 0.125), ("L", -0.125)):
            box(f"/World/Cart/Riser{side}", (0.085, 0.10, d - 0.004), (0.178, yb, -d / 2), purple, 0.55, 0.0)
            for k in range(3):
                for j in range(3):
                    # children of the riser prim: coordinates are riser-local (was world -> holes floated beside the cart)
                    cyl(f"/World/Cart/Riser{side}/Hole{k}{j}", 0.0055, 0.002, (-0.025 + k * 0.025, math.copysign(0.051, yb), -d / 2 + 0.02 + j * 0.025),
                        (0.06, 0.02, 0.15), axis="Y")
        # lattice camera mast (tapered truss) + head column + camera
        m = P2["mast"]
        mx, my = m["base_xy"]
        z0, z1 = c["tiers_rim_z"][0] - d, m["top_z"]
        b0, b1 = m["base_half"], m["top_half"]
        mc = m["color"]
        corners0 = [(mx + sx_ * b0, my + sy_ * b0) for sx_, sy_ in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        corners1 = [(mx + sx_ * b1, my + sy_ * b1) for sx_, sy_ in ((1, 1), (1, -1), (-1, -1), (-1, 1))]

        def strut(path, a, b, w=0.010):
            a, b = np.asarray(a, float), np.asarray(b, float)
            v = b - a
            L = float(np.linalg.norm(v))
            Rm = hw._frame_from_axis(v / L)
            x, y, z, wq = Rot.from_matrix(Rm).as_quat()
            box(path, (L, w, w), (a + b) / 2, mc, 0.55, 0.05, rot=(float(wq), float(x), float(y), float(z)))
        levels = 6
        for i in range(4):
            a0 = np.array([*corners0[i], z0])
            a1 = np.array([*corners1[i], z1])
            strut(f"/World/Cart/Mast/Leg{i}", a0, a1, 0.014)
        for lv in range(levels + 1):
            t = lv / levels
            ring = [np.array([*(np.array(corners0[i]) * (1 - t) + np.array(corners1[i]) * t), z0 + (z1 - z0) * t]) for i in range(4)]
            for i in range(4):
                strut(f"/World/Cart/Mast/Ring{lv}_{i}", ring[i], ring[(i + 1) % 4], 0.008)
            if lv < levels:
                t2 = (lv + 1) / levels
                ring2 = [np.array([*(np.array(corners0[i]) * (1 - t2) + np.array(corners1[i]) * t2), z0 + (z1 - z0) * t2]) for i in range(4)]
                for i in range(4):
                    a_, b_ = (ring[i], ring2[(i + 1) % 4]) if lv % 2 == 0 else (ring[(i + 1) % 4], ring2[i])
                    strut(f"/World/Cart/Mast/Diag{lv}_{i}", a_, b_, 0.007)
        box("/World/Cart/Mast/Base", (2 * b0 + 0.04, 2 * b0 + 0.04, 0.012), (mx, my, z0 + 0.006), mc, 0.6, 0.0)
        cp = self.cam_pos
        col_top = cp[2] + 0.050          # bracket ABOVE the camera so nothing enters the downward view
        box("/World/Cart/Mast/Column", (0.035, 0.035, col_top - z1), (mx - 0.065, my, (z1 + col_top) / 2), mc, 0.6, 0.0)
        box("/World/Cart/Mast/Bracket", (abs(cp[0] - mx) + 0.10, 0.035, 0.02), ((cp[0] + mx - 0.065) / 2, my, col_top), mc, 0.6, 0.0)
        R_top = ctx["R_top"]
        hw.camera_body(sim_utils, mat, "/World/Cart/Mast/TopCam", np.r_[np.c_[R_top, cp], [[0, 0, 0, 1]]], kind="usb")
        cyl("/World/Cart/Mast/Cable", 0.003, cp[2] - z0, (mx - b1 - 0.004, my + 0.01, (cp[2] + z0) / 2), (0.02, 0.02, 0.02), rough=0.7, metal=0.0)
        # electronics: SBC + servo driver boards + battery on the lower tiers, cable runs from the arms
        rim1, rim2 = c["tiers_rim_z"][1] - d, c["tiers_rim_z"][2] - d
        box("/World/Cart/Elec/Battery", (0.17, 0.08, 0.065), (cx - 0.05, -0.10, rim1 + 0.04), (0.10, 0.10, 0.11), 0.6, 0.1)
        box("/World/Cart/Elec/BatteryLabel", (0.08, 0.0015, 0.03), (cx - 0.05, -0.141, rim1 + 0.045), (0.85, 0.65, 0.1), 0.5, 0.0)
        for k, y in enumerate((0.06, 0.15)):
            box(f"/World/Cart/Elec/ServoBoard{k}", (0.065, 0.045, 0.004), (cx + 0.08, y, rim1 + 0.012), (0.05, 0.25, 0.65), 0.4, 0.1)
            box(f"/World/Cart/Elec/ServoBoard{k}/Chip", (0.012, 0.012, 0.003), (cx + 0.08, y, rim1 + 0.0155), (0.05, 0.05, 0.05))
            for j, cc_ in enumerate(((0.75, 0.1, 0.1), (0.9, 0.9, 0.9))):
                cyl(f"/World/Cart/Elec/ServoCable{k}{j}", 0.0022, rim1 + 0.01 - (-d) if False else (-0.002 - rim1), (cx + 0.11 + 0.005 * j, y, (rim1 - 0.002) / 2), cc_, rough=0.6, metal=0.0)
        box("/World/Cart/Elec/SBC", (0.085, 0.056, 0.003), (cx + 0.05, 0.08, rim2 + 0.015), (0.05, 0.42, 0.18), 0.4, 0.1)
        box("/World/Cart/Elec/SBC/Heatsink", (0.03, 0.03, 0.012), (cx + 0.05, 0.08, rim2 + 0.024), (0.7, 0.72, 0.75), 0.3, 0.8)
        for k in range(4):
            box(f"/World/Cart/Elec/SBC/USB{k}", (0.017, 0.013, 0.015), (cx + 0.09, 0.062 + k * 0.012, rim2 + 0.024), (0.75, 0.76, 0.78), 0.3, 0.8)
        box("/World/Cart/Elec/PowerBank", (0.14, 0.07, 0.025), (cx - 0.06, -0.08, rim2 + 0.02), (0.85, 0.86, 0.88), 0.4, 0.1)
        box("/World/Cart/Elec/Estop/Box", (0.06, 0.06, 0.05), (cx - sx / 2 + 0.02, sy / 2 - 0.06, 0.025), (0.95, 0.80, 0.05), 0.5, 0.0)
        cyl("/World/Cart/Elec/Estop/Button", 0.018, 0.02, (cx - sx / 2 + 0.02, sy / 2 - 0.06, 0.06), (0.85, 0.05, 0.05), rough=0.4, metal=0.0)

    def after_reset(self):
        self.apply(0)

    def apply(self, i):
        torch = self.torch
        f = self.plan.frames[i]
        x, y, yaw = base_pose(self.plan, f["t"])
        Rz = Rot.from_euler("z", yaw).as_matrix()
        qz = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        self.op_t.Set(self.Gf.Vec3d(float(x), float(y), 0.0))
        self.op_r.Set(self.Gf.Quatd(qz[0], self.Gf.Vec3d(*qz[1:])))
        a = float(self.wheel_angle[i])
        for op in self.spin_ops:
            op.Set(self.Gf.Quatd(math.cos(a / 2), self.Gf.Vec3d(0.0, math.sin(a / 2), 0.0)))
        sc = self.plan.cfg["scene"]
        for arm, r in self.robots.items():
            b = np.array(sc["arms"][arm]["base"], float)
            p = Rz @ b + [x, y, 0]
            pose = torch.tensor([[*map(float, p), *qz]], dtype=torch.float32, device=r.device)
            r.write_root_pose_to_sim(pose)
        cam = self.cams["top"]
        cp = Rz @ self.cam_pos + [x, y, 0]
        q = quat_mul(qz, self.q_top)
        cam.set_world_poses(torch.tensor([cp], dtype=torch.float32, device=cam.device),
                            torch.tensor([q], dtype=torch.float32, device=cam.device), convention="world")

    def update(self, dt):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--start-frame", type=int, default=0)
    ap.add_argument("--snapshots", type=int, default=0)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[phase2] planning ...")
    cfg = make_cfg()
    plan = cc.build_plan(cfg)
    print("[phase2] validating ...")
    rep = cc.validate(plan)
    path = [base_pose(plan, f["t"]) for f in plan.frames]
    v = np.linalg.norm(np.diff(np.array(path)[:, :2], axis=0), axis=1) * cfg["video"]["fps"]
    rep["base_speed_max"] = float(v.max())
    out = cc.P(cfg["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "plan_report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False, default=str)
    print(f"[phase2] duration {plan.T_total:.1f}s, frames {len(plan.frames)}, base speed max {v.max():.2f} m/s")
    if args.plan_only:
        return
    cc.render(plan, args, extras=Phase2Cart(plan))


if __name__ == "__main__":
    sys.exit(main())
