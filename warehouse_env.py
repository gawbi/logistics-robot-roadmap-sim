"""Warehouse dressing shared by the concept-cell videos (Phase 1 and Phase 3).

Uses NVIDIA Isaac Sim 5.1 assets (Simple_Warehouse environment + props), referenced unmodified from a
local asset pack. Cell frame: table top at z=0, robots face +X. The warehouse is placed around the cell.

Note: /Isaac/Environments assets are under NVIDIA's "Limited Use" supplement: use them unmodified, for your
own use; do not redistribute the asset files themselves.
"""
import math
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

ENV_DEFAULT = {
    "enabled": True,
    "asset_root": "/media/hsgawbi/b39fd4b4-d328-4509-9ed0-da8fe638889b/tmp/seodang_assets/Assets/Isaac/5.1/Isaac",
    "warehouse": "Environments/Simple_Warehouse/full_warehouse.usd",
    # where the cell origin sits inside the warehouse (warehouse metres) and the warehouse direction the
    # robots face (deg, 90 = warehouse +Y, toward the rack rows)
    "cell_in_warehouse_xy": (-10.5, 5.0),
    "robots_face_warehouse_deg": 90.0,
    "floor_z": -0.75,                       # warehouse floor in cell frame (table height 0.75 m)
    "cell_light": {"radius": 0.45, "height": 1.55, "intensity": 1100.0, "color": (1.0, 0.97, 0.92)},
    "dome": {"intensity": 120.0, "color": (0.85, 0.9, 1.0)},
    # props: (asset path relative to asset_root, (x, y, z_above_floor), yaw_deg)
    "props": [
        ("Props/Pallet/pallet.usd", (1.75, 1.45, 0.0), 90),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxA_01.usd", (1.62, 1.25, 0.143), 90),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxB_01.usd", (1.80, 1.70, 0.143), 0),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxC_01.usd", (1.65, 1.25, 0.643), 15),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxD_01.usd", (1.85, 1.62, 0.643), -10),
        ("Props/Pallet/pallet.usd", (1.75, -1.55, 0.0), 90),
        ("Environments/Simple_Warehouse/Props/SM_CratePlastic_A_01.usd", (1.62, -1.32, 0.143), 0),
        ("Environments/Simple_Warehouse/Props/SM_CratePlastic_A_01.usd", (1.62, -1.82, 0.143), 0),
        ("Environments/Simple_Warehouse/Props/SM_CratePlastic_A_01.usd", (1.95, -1.55, 0.143), 90),
        ("Props/Conveyors/ConveyorBelt_A05.usd", (-1.0, -1.65, 0.0), 0),
        ("Props/Conveyors/ConveyorBelt_A05.usd", (1.0, -1.65, 0.0), 0),
        ("Props/Dolly/dolly.usd", (-0.85, 1.35, 0.0), 20),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxD_01.usd", (-0.85, 1.35, 0.441), 20),
        ("Environments/Simple_Warehouse/Props/SM_CardBoxD_01.usd", (-0.83, 1.33, 0.441 + 0.149), 5),
    ],
    # outbound cartons on the far end of the table (cell frame, z = table top)
    "table_boxes": [],
    "floor_tape": {"size": (2.3, 1.25), "center": (0.40, 0.0), "width": 0.06},
    "stack_light": {"pos": (0.95, -0.34), "pole": 0.35},
    # cinematic camera: keyframes (t_s, position, look-at) in the cell frame, cubic-blended
    "hero_path": [
        (0.0, (-3.6, 2.9, 2.1), (0.6, 0.0, -0.1)),
        (5.0, (-0.95, 0.95, 0.62), (0.42, 0.0, 0.05)),
        (20.0, (-0.50, 0.80, 0.48), (0.40, 0.02, 0.08)),
        (36.0, (-0.42, -0.80, 0.48), (0.40, -0.02, 0.08)),
        (60.0, (-0.9, -1.4, 0.95), (0.42, 0.0, 0.05)),
    ],
    "hero_res": (1280, 720),
    "hero_hfov_deg": 55.0,
}


def quat_wxyz(Rm):
    x, y, z, w = Rot.from_matrix(Rm).as_quat()
    return (float(w), float(x), float(y), float(z))


def merged(env):
    out = dict(ENV_DEFAULT)
    out.update(env or {})
    return out


def hero_pose(env, t):
    """Smooth camera path through the keyframes (smoothstep between consecutive keys)."""
    keys = env["hero_path"]
    if t <= keys[0][0]:
        return np.array(keys[0][1]), np.array(keys[0][2])
    for (t0, p0, l0), (t1, p1, l1) in zip(keys, keys[1:]):
        if t <= t1:
            s = (t - t0) / (t1 - t0)
            s = s * s * (3 - 2 * s)
            return np.array(p0) + (np.array(p1) - np.array(p0)) * s, np.array(l0) + (np.array(l1) - np.array(l0)) * s
    return np.array(keys[-1][1]), np.array(keys[-1][2])


class StackLight:
    """Three-segment signal tower with emissive lenses; set(state) each frame."""
    COLORS = {"green": (0.1, 1.0, 0.25), "amber": (1.0, 0.6, 0.05), "red": (1.0, 0.08, 0.05)}

    def __init__(self, stage, path, base_xyz, pole_h):
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        self.inputs = {}
        root = UsdGeom.Xform.Define(stage, path)
        root.AddTranslateOp().Set(Gf.Vec3d(*base_xyz))

        def material(name, diffuse, emissive=(0, 0, 0), rough=0.4):
            m = UsdShade.Material.Define(stage, f"{path}/Looks/{name}")
            sh = UsdShade.Shader.Define(stage, f"{path}/Looks/{name}/Shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*diffuse))
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
            em = sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f)
            em.Set(Gf.Vec3f(*emissive))
            m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return m, em

        def cyl(name, r, h, z, mat):
            c = UsdGeom.Cylinder.Define(stage, f"{path}/{name}")
            c.CreateRadiusAttr(r)
            c.CreateHeightAttr(h)
            c.AddTranslateOp().Set(Gf.Vec3d(0, 0, z))
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)

        dark, _ = material("Dark", (0.08, 0.08, 0.09), rough=0.5)
        steel, _ = material("Steel", (0.6, 0.62, 0.65), rough=0.35)
        cyl("Base", 0.035, 0.012, 0.006, dark)
        cyl("Pole", 0.008, pole_h, pole_h / 2, steel)
        z = pole_h
        for name in ("red", "amber", "green")[::-1]:
            m, em = material(f"Lens_{name}", tuple(0.25 * c for c in self.COLORS[name]), rough=0.2)
            cyl(f"Lens_{name}", 0.022, 0.045, z + 0.0225, m)
            self.inputs[name] = em
            z += 0.047
        cyl("Cap", 0.022, 0.012, z + 0.006, dark)
        self.Gf = Gf
        self.state = None

    def set(self, on):
        """on: dict name -> brightness 0..1"""
        key = tuple(sorted((k, round(v, 2)) for k, v in on.items()))
        if key == self.state:
            return
        self.state = key
        for name, em in self.inputs.items():
            b = on.get(name, 0.0)
            c = self.COLORS[name]
            em.Set(self.Gf.Vec3f(*(8.0 * b * v for v in c)))


def build(stage, sim_utils, env, table_cfg, mat):
    """Reference the warehouse + props around the cell. Returns {'stack_light': StackLight}."""
    env = merged(env)
    root = env["asset_root"]
    fz = env["floor_z"]
    # warehouse transform: cell = Rz(-a) * (wh - C) + (0, 0, floor_z), a = facing angle
    a = math.radians(env["robots_face_warehouse_deg"])
    Rw = Rot.from_euler("z", -a).as_matrix()
    C = np.array([*env["cell_in_warehouse_xy"], 0.0])
    t = -Rw @ C + np.array([0, 0, fz])
    wh = sim_utils.UsdFileCfg(usd_path=os.path.join(root, env["warehouse"]))
    wh.func("/World/Warehouse", wh, translation=tuple(t), orientation=quat_wxyz(Rw))

    # lights: soft overhead light for the cell + low dome fill (the warehouse brings its own ceiling lights)
    cl = env["cell_light"]
    dl = sim_utils.DiskLightCfg(intensity=cl["intensity"], radius=cl["radius"], color=cl["color"])
    lc = env.get("cell_light_center", (0.40, 0.0))
    dl.func("/World/Light/CellSoftbox", dl, translation=(lc[0], lc[1], cl["height"]))
    dm = sim_utils.DomeLightCfg(intensity=env["dome"]["intensity"], color=env["dome"]["color"])
    dm.func("/World/Light/Dome", dm)

    for i, (rel, (x, y, z), yaw) in enumerate(env["props"]):
        p = os.path.join(root, rel)
        if not os.path.exists(p):
            print(f"[env] missing asset {p}")
            continue
        c = sim_utils.UsdFileCfg(usd_path=p)
        c.func(f"/World/Props/p{i:02d}", c, translation=(x, y, fz + z),
               orientation=quat_wxyz(Rot.from_euler("z", yaw, degrees=True).as_matrix()))
    for i, ((x, y), yaw) in enumerate(env["table_boxes"]):
        c = sim_utils.UsdFileCfg(usd_path=os.path.join(root, "Environments/Simple_Warehouse/Props/SM_CardBoxD_01.usd"))
        c.func(f"/World/Props/tbox{i}", c, translation=(x, y, 0.0),
               orientation=quat_wxyz(Rot.from_euler("z", yaw, degrees=True).as_matrix()))

    # workbench: aluminium-profile frame under the table top, lower shelf (skipped when table_cfg is None)
    def box(path, size, pos, color, rough=0.45):
        c = sim_utils.CuboidCfg(size=tuple(size), visual_material=mat(color, rough))
        c.func(path, c, translation=tuple(pos))
    if table_cfg is not None:
        _bench(table_cfg, fz, box)
    # floor safety tape (yellow/black) around the cell
    ft = env["floor_tape"]
    (fx, fy), (w, hgt), tw = ft["center"], ft["size"], ft["width"]
    for name, size, pos in [("N", (w, tw, 0.002), (fx, fy + hgt / 2, fz + 0.001)), ("S", (w, tw, 0.002), (fx, fy - hgt / 2, fz + 0.001)),
                            ("E", (tw, hgt, 0.002), (fx + w / 2, fy, fz + 0.001)), ("W", (tw, hgt, 0.002), (fx - w / 2, fy, fz + 0.001))]:
        box(f"/World/FloorTape/{name}", size, pos, (0.95, 0.75, 0.05), 0.7)
    sl = env["stack_light"]
    light = StackLight(stage, "/World/StackLight", (sl["pos"][0], sl["pos"][1], sl.get("z", 0.0)), sl["pole"])
    return {"stack_light": light, "env": env}


def _bench(tb, fz, box):
    cx, cy = tb["center_xy"]
    sx, sy, th = tb["size"]
    alu = (0.72, 0.74, 0.77)
    leg_h = -fz - th
    for i, (ix, iy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        box(f"/World/Bench/Leg{i}", (0.045, 0.045, leg_h), (cx + ix * (sx / 2 - 0.04), cy + iy * (sy / 2 - 0.04), -th - leg_h / 2), alu, 0.3)
        box(f"/World/Bench/Foot{i}", (0.09, 0.09, 0.012), (cx + ix * (sx / 2 - 0.04), cy + iy * (sy / 2 - 0.04), fz + 0.006), (0.12, 0.12, 0.13))
    for iy in (-1, 1):
        box(f"/World/Bench/RailX{iy + 1}", (sx - 0.05, 0.04, 0.04), (cx, cy + iy * (sy / 2 - 0.04), -th - 0.04), alu, 0.3)
        box(f"/World/Bench/LowRailX{iy + 1}", (sx - 0.05, 0.04, 0.04), (cx, cy + iy * (sy / 2 - 0.04), fz + 0.18), alu, 0.3)
    box("/World/Bench/Shelf", (sx - 0.1, sy - 0.1, 0.015), (cx, cy, fz + 0.21), (0.32, 0.33, 0.35), 0.6)
