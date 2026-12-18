"""Isaac Sim renderer for phase3_rby1 (see that file for the scenario)."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from urdf_kin import tf as TF

HERE = os.path.dirname(os.path.abspath(__file__))


def quat_wxyz(Rm):
    x, y, z, w = Rot.from_matrix(Rm).as_quat()
    return (float(w), float(x), float(y), float(z))


def patched_urdf(src, out_dir):
    tree = ET.parse(src)
    root = tree.getroot()
    d = os.path.dirname(src)
    root.set("name", "RBY1_A")
    mdir = os.path.join(out_dir, "meshes")
    os.makedirs(mdir, exist_ok=True)
    for m in root.iter("mesh"):
        fn = m.get("filename")
        if not os.path.isabs(fn):
            fn = os.path.normpath(os.path.join(d, fn))
        stem, ext = os.path.splitext(os.path.basename(fn))
        link = os.path.join(mdir, stem.replace(".", "_").replace("-", "_") + ext)   # '.' in names breaks USD prim paths
        if not os.path.lexists(link):
            os.symlink(fn, link)
        m.set("filename", link)
    os.makedirs(out_dir, exist_ok=True)
    dst = os.path.join(out_dir, "rby1a_v1.2_abs.urdf")
    tree.write(dst)
    return dst


class Overlay:
    def __init__(self, plan):
        from PIL import ImageFont
        self.plan, self.cfg = plan, plan.cfg
        v = self.cfg["video"]
        self._F = {}
        self.font = lambda s, b=False: self._F.setdefault((s, b), ImageFont.truetype(v["font_bold"] if b else v["font"], s))

    def box(self, d, xy, text, font, fg=(255, 255, 255), bg=(0, 0, 0, 150), pad=8, anchor="la"):
        bb = d.textbbox(xy, text, font=font, anchor=anchor)
        d.rounded_rectangle([bb[0] - pad, bb[1] - pad, bb[2] + pad, bb[3] + pad], radius=6, fill=bg)
        d.text(xy, text, font=font, fill=fg, anchor=anchor)

    def banners(self, t):
        ev, tx = self.plan.ev, self.cfg["text"]
        out = []
        if ev["plan_t0"] <= t < ev["tc1_start"] + 1.0:
            out.append((tx["plan"], (30, 110, 200)))
        tc2 = ev["tc2_start"] + 0.5 <= t < ev["lock_gripper"]
        if ev["tc1_start"] <= t < ev["lock_suction"]:
            out.append(("TOOL CHANGE IN PROGRESS", (235, 150, 30)))
        elif tc2:
            out.append(("ORDER COMPLETE ✓ · returning suction tool" if t >= ev["order_complete"] else "TOOL CHANGE IN PROGRESS", (235, 150, 30)))
        if ev["lock_suction"] <= t < ev["lock_suction"] + 1.6:
            out.append(("SUCTION LOCKED ✓", (40, 200, 90)))
        if ev["lock_gripper"] <= t < ev["lock_gripper"] + 1.6:
            out.append(("GRIPPER LOCKED ✓ · default tool restored", (40, 200, 90)))
        if ev["attach_carton"] <= t < ev["release_carton"]:
            out.append(("VACUUM ON", (20, 120, 220)))
        if (ev["order_complete"] <= t < ev["order_complete"] + 3.5 and not tc2) or t >= ev["drive_out_t0"]:
            out.append(("ORDER COMPLETE", (40, 200, 90)))
        return out

    def tool_badge(self, f):
        m = f["mounted"]
        return ("Right tool: GRIPPER", (235, 120, 20)) if m == "gripper" else \
               ("Right tool: SUCTION", (20, 110, 220)) if m == "suction" else ("Right tool: — (changing)", (120, 120, 120))

    def draw(self, img, f):
        from PIL import Image, ImageDraw
        W, H = img.size
        sc = W / 1280.0
        t = f["t"]
        base = img.convert("RGBA")
        lay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(lay)
        tx = self.cfg["text"]
        if t < 3.2:
            a = 1.0 if t < 2.6 else max(0.0, (3.2 - t) / 0.6)
            d.rectangle([0, int(H * 0.36), W, int(H * 0.62)], fill=(10, 14, 22, int(185 * a)))
            d.text((W // 2, int(H * 0.46)), tx["title"], font=self.font(int(44 * sc), True), fill=(255, 255, 255, int(255 * a)), anchor="mm")
            d.text((W // 2, int(H * 0.545)), tx["title_sub"], font=self.font(int(22 * sc)), fill=(210, 220, 235, int(255 * a)), anchor="mm")
        else:
            self.box(d, (int(18 * sc), int(18 * sc)), f["act"], self.font(int(24 * sc), True))
            lab, col = self.tool_badge(f)
            self.box(d, (W - int(18 * sc), int(18 * sc)), lab, self.font(int(20 * sc), True), bg=col + (215,), anchor="ra")
        y = int(70 * sc)
        for text, col in self.banners(t):
            self.box(d, (W // 2, y), text, self.font(int(26 * sc), True), bg=col + (215,), pad=int(10 * sc), anchor="ma")
            y += int(54 * sc)
        v = self.cfg["video"]
        self.box(d, (W - int(14 * sc), H - int(14 * sc)), v["caption"], self.font(int(16 * sc)), anchor="rd", bg=(0, 0, 0, 140), pad=int(6 * sc))
        self.box(d, (int(14 * sc), H - int(14 * sc)), v["phase_tag"], self.font(max(10, int(13 * sc))), anchor="ld", bg=(0, 0, 0, 120),
                 pad=int(6 * sc), fg=(220, 225, 230))
        return Image.alpha_composite(base, lay).convert("RGB")

    def status(self, size, f):
        from PIL import Image, ImageDraw
        W, H = size
        im = Image.new("RGB", size, (14, 18, 26))
        d = ImageDraw.Draw(im)
        ev, t = self.plan.ev, f["t"]
        d.text((16, 12), self.cfg["text"]["title"], font=self.font(19, True), fill=(235, 240, 248))
        d.text((16, 38), "Phase 3 · wheeled dual-arm + tool changer", font=self.font(13), fill=(160, 170, 185))
        d.rectangle([16, 62, W - 16, 68], fill=(40, 46, 58))
        d.rectangle([16, 62, 16 + int((W - 32) * t / self.plan.T_total), 68], fill=(80, 160, 240))
        x, y_, yaw = f["base"]
        rows = [("Base", f"x {x:+.2f}  y {y_:+.2f}  yaw {math.degrees(yaw):+.0f}°"),
                ("Right tool", self.tool_badge(f)[0].split(": ")[1]),
                ("Changer", "LOCKED" if f["mounted"] else "UNLOCKED"),
                ("Vacuum", "ON" if ev["attach_carton"] <= t < ev["release_carton"] else "off"),
                ("Left gripper", f"{f['gL'] * 2000:.0f} mm open"),
                ("SKU-01 plush", "in tote ✓" if t >= ev["release_plush"] else "left gripper" if t >= ev["attach_plush"] else "on stand"),
                ("SKU-07 carton", "in tote ✓" if t >= ev["release_carton"] else "suction cup" if t >= ev["attach_carton"] else "on table")]
        yy = 84
        for k, v in rows:
            d.text((16, yy), k, font=self.font(14), fill=(150, 160, 175))
            d.text((150, yy), v, font=self.font(14, True), fill=(230, 235, 242))
            yy += 24
        d.text((16, H - 22), "Controller: scripted keyframes · policy slot = base vel + 2×7 arm + torso", font=self.font(11), fill=(120, 130, 145))
        return im


def mesh_prim(stage, path, glb, T, color, mats, mk, UsdGeom, Gf, Vt):
    import trimesh
    sc = trimesh.load(glb)
    m = sc.to_geometry() if hasattr(sc, "to_geometry") else sc
    v = trimesh.transform_points(m.vertices, T)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in v]))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(m.faces)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray([int(i) for i in m.faces.reshape(-1)]))
    mesh.CreateSubdivisionSchemeAttr("none")
    mk(path, color)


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
    from pxr import Gf, UsdGeom, Vt, UsdShade, Usd
    import omni.usd
    import warehouse_env
    import hw_details as hw
    from phase3_rby1 import caddy_obstacles, P

    rc, vc = cfg["render"], cfg["video"]
    fps = vc["fps"]
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=rc["physics_dt"], device="cuda:0",
                                                              render=sim_utils.RenderCfg(rendering_mode=rc["rendering_mode"])))
    stage = omni.usd.get_context().get_stage()

    def mat(c, rough=0.6, metal=0.0):
        return sim_utils.PreviewSurfaceCfg(diffuse_color=tuple(float(x) for x in c), roughness=rough, metallic=metal)

    def cube(path, size, pos, color, rough=0.6, metal=0.0, rot=(1, 0, 0, 0)):
        c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos), orientation=tuple(float(v) for v in rot))

    def cyl(path, r, h, pos, color, rough=0.5, metal=0.0, axis="Z", rot=(1, 0, 0, 0)):
        c = sim_utils.CylinderCfg(radius=float(r), height=float(h), axis=axis, visual_material=mat(color, rough, metal))
        c.func(path, c, translation=tuple(float(v) for v in pos), orientation=tuple(float(v) for v in rot))
    mats = {}

    def mkmat(path, color, rough=0.5, metal=0.1):
        key = (tuple(round(c, 3) for c in color), rough, metal)
        if key not in mats:
            mp = f"/World/Looks/m{len(mats)}"
            m = mat(color, rough, metal)
            m.func(mp, m)
            mats[key] = UsdShade.Material(stage.GetPrimAtPath(mp))
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(mats[key])

    def xform(path):
        prim = stage.DefinePrim(path, "Xform")
        x = UsdGeom.Xformable(prim)
        return x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble), x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)

    def set_pose(ops, T):
        ops[0].Set(Gf.Vec3d(*map(float, T[:3, 3])))
        w, x, y, z = quat_wxyz(T[:3, :3])
        ops[1].Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

    # ---- environment + station ----
    envh = warehouse_env.build(stage, sim_utils, cfg["environment"], cfg["table"], mat)
    tb = cfg["table"]
    cube("/World/Table/Top", tb["size"], (tb["center_xy"][0], tb["center_xy"][1], -tb["size"][2] / 2), tb["color"], 0.7)
    for name, lo, hi in plan.geo["obstacles"]:
        if name.startswith("stand"):
            cube(f"/World/Stand/{name}", hi - lo, (lo + hi) / 2, cfg["stand"]["color"], 0.5)
        if name.startswith("tote"):
            cube(f"/World/Tote/{name.replace('-', 'n').replace('+', 'p')}", hi - lo, (lo + hi) / 2, cfg["tote"]["color"], 0.55)
    to = cfg["tote"]
    # printed signage: tote labels (both ends) + a two-sided station sign on a post at the far table corner
    sdir = os.path.join(HERE, "build", "signs")
    os.makedirs(sdir, exist_ok=True)
    tote_png = hw.sign_png(os.path.join(sdir, "tote_t07.png"), ["TOTE T-07", "ORDER #1026 · OUTBOUND"], (768, 320),
                           bg=(245, 245, 240), fg=(20, 24, 30), stripe=(30, 110, 220))
    st_png = hw.sign_png(os.path.join(sdir, "station_b.png"), ["PICK STATION B", "mobile pick · tool change zone"])
    hx = to["inner"][0] / 2 + to["wall"] + 0.0012
    for k, sgn in enumerate((-1, 1)):
        Rz = Rot.from_euler("z", 0 if sgn > 0 else 180, degrees=True).as_matrix()
        hw.text_panel(stage, f"/World/Tote/Label{k}", tote_png, (0.14, 0.058), TF(Rz, [to["center_xy"][0] + sgn * hx, 0, 0.075]))
    # sign board faces +-y (readable from the side cameras, edge-on to the +x cameras so it never blocks the robot)
    sx_, sy_ = cfg["environment"].get("station_sign_xy", cfg.get("station_sign_xy", (0.95, 0.53)))
    cyl("/World/StationSign/Post", 0.012, 0.50, (sx_, sy_, 0.25), (0.55, 0.57, 0.6), 0.3, 0.7)
    cyl("/World/StationSign/Foot", 0.05, 0.012, (sx_, sy_, 0.006), (0.12, 0.12, 0.13), 0.5)
    cube("/World/StationSign/Board", (0.33, 0.012, 0.13), (sx_, sy_, 0.565), (0.85, 0.86, 0.88), 0.4, 0.5)
    for k, sgn in enumerate((-1, 1)):
        Rz = Rot.from_euler("z", 90 if sgn > 0 else -90, degrees=True).as_matrix()
        hw.text_panel(stage, f"/World/StationSign/Face{k}", st_png, (0.31, 0.116), TF(Rz, [sx_, sy_ + sgn * 0.0068, 0.565]))
    # plush
    pl = cfg["plush"]
    Lp, rp = pl["length"], pl["radius"]
    ops_plush = xform("/World/Plush")
    b = sim_utils.CapsuleCfg(radius=rp, height=Lp - 2 * rp, axis="X", visual_material=mat(pl["color"], 0.95))
    b.func("/World/Plush/Body", b)
    ear = sim_utils.ConeCfg(radius=rp * 0.4, height=rp * 1.0, axis="Z", visual_material=mat(pl["ear_color"], 0.95))
    for side in (-1, 1):
        ear.func(f"/World/Plush/Ear{side + 1}", ear, translation=(Lp / 2 - rp * 1.2, side * rp * 0.5, rp * 1.2),
                 orientation=quat_wxyz(Rot.from_euler("xy", [side * -18, 14], degrees=True).as_matrix()))
    tag = sim_utils.CuboidCfg(size=(0.002, pl["tag_size"], pl["tag_size"]), visual_material=mat(pl["tag_color"], 0.55))
    tag.func("/World/Plush/Tag", tag, translation=(Lp / 2 + 0.0015, 0, 0))
    eye = sim_utils.SphereCfg(radius=0.004, visual_material=mat((0.08, 0.06, 0.05), 0.3))
    for side in (-1, 1):
        eye.func(f"/World/Plush/Eye{side + 1}", eye, translation=(Lp / 2 - 0.014, side * 0.011, rp * 0.7))
    # carton
    ca = cfg["carton"]
    sx, sy, sz = ca["size"]
    ops_carton = xform("/World/Carton")
    cube("/World/Carton/Body", (sx, sy, sz), (0, 0, 0), ca["color"], 0.85)
    cube("/World/Carton/Tape", (sx + 0.001, 0.045, sz + 0.001), (0, 0, 0), (0.80, 0.68, 0.48), 0.4)
    cube("/World/Carton/Label", (0.07, 0.05, 0.001), (0.045, -0.04, sz / 2 + 0.0008), (0.97, 0.97, 0.95), 0.6)
    for k in range(9):
        cube(f"/World/Carton/Bar{k}", (0.0015 + 0.001 * (k % 3), 0.022, 0.0005), (0.02 + k * 0.0055, -0.042, sz / 2 + 0.0015), (0.05, 0.05, 0.05))

    # ---- robot ----
    urdf = patched_urdf(P(cfg["paths"]["urdf"]), os.path.join(HERE, "build", "rby1"))
    gains = UrdfConverterCfg.JointDriveCfg(gains=UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=5000.0, damping=300.0))
    rcfg = ArticulationCfg(
        prim_path="/World/RBY1",
        spawn=sim_utils.UrdfFileCfg(asset_path=urdf, usd_dir=os.path.join(HERE, "build", "usd_rby1"), usd_file_name="rby1a.usd",
                                    fix_base=True, merge_fixed_joints=False, joint_drive=gains, self_collision=False,
                                    rigid_props=sim_utils.RigidBodyPropertiesCfg(disable_gravity=True),
                                    articulation_props=sim_utils.ArticulationRootPropertiesCfg(enabled_self_collisions=False)),
        init_state=ArticulationCfg.InitialStateCfg(pos=tuple(plan.Tb0[:3, 3])),
        actuators={"all": ImplicitActuatorCfg(joint_names_expr=[".*"], stiffness=5000.0, damping=300.0)})
    robot = Articulation(rcfg)
    # hide the built-in right gripper: the quick changer carries interchangeable tools instead
    for p in ("/World/RBY1/ee_right", "/World/RBY1/ee_finger_r1", "/World/RBY1/ee_finger_r2"):
        root = stage.GetPrimAtPath(p)
        if not root:
            continue
        for _ in range(3):
            for q in Usd.PrimRange(root):
                if q.IsInstance():
                    q.SetInstanceable(False)
        for q in Usd.PrimRange(root):
            if q.GetName() == "visuals":
                UsdGeom.Imageable(q).MakeInvisible()
    ch = cfg["changer"]
    cyl("/World/RBY1/ee_right/changer_master", ch["plate_r"] - 0.004, ch["master_t"], (0, 0, -ch["master_t"] / 2), (0.25, 0.26, 0.28), 0.35, 0.7)
    cyl("/World/RBY1/ee_right/changer_led", ch["plate_r"] - 0.003, 0.003, (0, 0, -ch["master_t"] * 0.5), (0.1, 0.9, 0.3), 0.3, 0.0)
    cube("/World/RBY1/ee_right/changer_port", (0.016, 0.022, 0.010), (-(ch["plate_r"] - 0.006), 0, -ch["master_t"] / 2), (0.85, 0.75, 0.15), 0.4, 0.6)

    # ---- tools (scripted world poses) ----
    glb = lambda n: os.path.join(HERE, "assets", "rby1a", "meshes_glb", f"{n}.glb")
    off = ch["master_t"] + ch["plate_t"]
    ops_tool = {"gripper": xform("/World/Tools/Gripper"), "suction": xform("/World/Tools/Suction")}
    for k, acc in cfg["caddy"]["accent"].items():
        root = f"/World/Tools/{k.capitalize()}"
        cyl(f"{root}/Plate", ch["plate_r"], ch["plate_t"], (0, 0, -ch["master_t"] - ch["plate_t"] / 2), (0.62, 0.64, 0.67), 0.3, 0.8)
        cyl(f"{root}/IdRing", ch["plate_r"] + 0.001, 0.003, (0, 0, -ch["master_t"] - ch["plate_t"] / 2), acc, 0.4)

    mesh_prim(stage, "/World/Tools/Gripper/Body", glb("EE_BODY"), TF(t=[0, 0, -off]), (0.27, 0.27, 0.28), mats, lambda p, c: mkmat(p, c, 0.45, 0.2), UsdGeom, Gf, Vt)
    ops_fing = []
    for k, (x0, rz) in enumerate(((0.003, 0.0), (-0.003, math.pi))):
        ops_f = xform(f"/World/Tools/Gripper/F{k}")
        set_pose(ops_f, TF(Rot.from_euler("z", rz).as_matrix(), [x0, 0, -0.075 - off]))
        mesh_prim(stage, f"/World/Tools/Gripper/F{k}/m", glb("EE_FINGER"), np.eye(4), (0.75, 0.75, 0.76), mats, lambda p, c: mkmat(p, c, 0.4, 0.3), UsdGeom, Gf, Vt)
        ops_fing.append(ops_f)
    zs = -off
    for name, r, h, col, rough, metal in (("Adapter", 0.020, 0.023, (0.15, 0.16, 0.18), 0.4, 0.5), ("Body", 0.016, 0.060, (0.78, 0.80, 0.83), 0.25, 0.9),
                                         ("Bellow0", 0.017, 0.010, (0.06, 0.06, 0.07), 0.85, 0.0), ("Bellow1", 0.022, 0.008, (0.06, 0.06, 0.07), 0.85, 0.0),
                                         ("Bellow2", 0.019, 0.006, (0.06, 0.06, 0.07), 0.85, 0.0), ("Lip", 0.024, 0.006, (0.06, 0.06, 0.07), 0.85, 0.0)):
        cyl(f"/World/Tools/Suction/{name}", r, h, (0, 0, zs - h / 2), col, rough, metal)
        zs -= h
    cube("/World/Tools/Suction/Ejector", (0.032, 0.022, 0.026), (0.028, 0, -off - 0.035), (0.10, 0.40, 0.95), 0.35, 0.3)
    cyl("/World/Tools/Suction/Fitting", 0.0045, 0.014, (0.050, 0, -off - 0.035), (0.75, 0.6, 0.2), 0.3, 0.8, axis="X")
    # pneumatics pass through the changer: ejector supply hose up into the tool plate, coupling module under the master port
    cyl("/World/Tools/Suction/SupplyHose", 0.0042, 0.024, (0.030, 0, -off - 0.011), (0.10, 0.40, 0.95), 0.6, axis="Z")
    cyl("/World/Tools/Suction/Silencer", 0.005, 0.016, (0.058, 0, -off - 0.035), (0.35, 0.36, 0.38), 0.7, axis="X")
    for k in ("Gripper", "Suction"):
        cube(f"/World/Tools/{k}/Coupling", (0.016, 0.024, ch["plate_t"] + 0.004), (-(ch["plate_r"] - 0.004), 0, -ch["master_t"] - ch["plate_t"] / 2),
             (0.85, 0.75, 0.15), 0.4, 0.6)

    # ---- tool caddy on the base ----
    ops_caddy = xform("/World/Caddy")
    cd = cfg["caddy"]
    for name, lo, hi in caddy_obstacles(cfg):
        col = (0.55, 0.57, 0.60) if not name.startswith("prong") else (0.30, 0.31, 0.33)
        cube(f"/World/Caddy/{name}", hi - lo, (lo + hi) / 2, col, 0.35, 0.7)
    for k, (sx_, sy_) in cd["slots"].items():
        cube(f"/World/Caddy/tag_{k}", (0.004, cd["fork_gap"] + 0.024, 0.02), (sx_ + cd["prong"][0] / 2 + 0.002, sy_, cd["height"] - 0.012), cd["accent"][k], 0.5)
    px, py = cd["post_xy"]
    cube("/World/Caddy/VacPump", (0.12, 0.09, 0.08), (px - 0.05, py + 0.10, cd["deck_z"] + 0.04), (0.12, 0.13, 0.15), 0.5, 0.2)
    cube("/World/Caddy/VacPumpLabel", (0.002, 0.06, 0.03), (px + 0.011, py + 0.10, cd["deck_z"] + 0.045), (0.10, 0.40, 0.95), 0.5)
    cyl("/World/Caddy/Hose", 0.005, cd["height"] - cd["deck_z"], (px + 0.03, py, (cd["height"] + cd["deck_z"]) / 2), (0.15, 0.35, 0.85), 0.6)

    # ---- cameras: head camera, right wrist camera (with visible bodies), cinematic camera ----
    ap = 20.955

    def pinhole(hfov, w, h, near=0.01):
        return sim_utils.PinholeCameraCfg(focal_length=ap / (2 * math.tan(math.radians(hfov) / 2)), horizontal_aperture=ap,
                                          vertical_aperture=ap * h / w, clipping_range=(near, 30.0))
    W, H = vc["res"]
    cw, chh = vc["cam_res"]
    cams = {}
    # stereo head camera on a bracket above the neck tilt link (the URDF head is just the neck stage)
    ph = np.array([0.050, 0.0, 0.085])
    cams["head"] = Camera(CameraCfg(prim_path="/World/RBY1/link_head_2/head_cam", width=W, height=H, data_types=["rgb"],
                                    spawn=pinhole(78, W, H, 0.03),
                                    offset=CameraCfg.OffsetCfg(pos=tuple(ph), rot=(1, 0, 0, 0), convention="world")))
    hw.camera_body(sim_utils, mat, "/World/RBY1/link_head_2/head_cam_body", TF(np.eye(3), ph), kind="depth")
    cube("/World/RBY1/link_head_2/head_bracket", (0.05, 0.05, 0.05), (0.018, 0.0, 0.06), (0.10, 0.10, 0.11), 0.5, 0.3)
    cube("/World/RBY1/link_head_2/head_bracket_plate", (0.07, 0.11, 0.006), (0.030, 0.0, 0.069), (0.20, 0.21, 0.23), 0.4, 0.5)
    # side-mounted wrist camera (+y of the flange), looking down past the tool plate at the tool tip
    dirw = np.array([0.0, -0.24, -1.0])
    Rw = hw._frame_from_axis(dirw / np.linalg.norm(dirw), up=(0.0, 1.0, 0))      # tool plate at the bottom of the image
    pw = np.array([0.0, 0.070, -0.100])
    cams["wrist"] = Camera(CameraCfg(prim_path="/World/RBY1/link_right_arm_6/wrist_cam", width=cw, height=chh, data_types=["rgb"],
                                     spawn=pinhole(80, cw, chh, 0.01),
                                     offset=CameraCfg.OffsetCfg(pos=tuple(pw), rot=quat_wxyz(Rw), convention="world")))
    Tw = np.eye(4)
    Tw[:3, :3], Tw[:3, 3] = Rw, pw
    hw.camera_body(sim_utils, mat, "/World/RBY1/link_right_arm_6/wrist_cam_body", Tw, kind="mini")
    cube("/World/RBY1/link_right_arm_6/wrist_cam_clamp", (0.030, 0.026, 0.012), (0.0, 0.050, -0.094), (0.10, 0.10, 0.11), 0.5, 0.2)
    cams["hero"] = Camera(CameraCfg(prim_path="/World/HeroCam", width=W, height=H, data_types=["rgb"], spawn=pinhole(55, W, H, 0.02),
                                    offset=CameraCfg.OffsetCfg(pos=(0, 0, 1), rot=(1, 0, 0, 0), convention="world")))

    sim.reset()
    robot.update(0.0)
    names = robot.joint_names
    print("[rby1] joints:", names, flush=True)
    dev = robot.device
    ovl = Overlay(plan)

    def apply(i):
        f = plan.frames[i]
        Tb = f["Tb"]
        pose = torch.tensor([[*map(float, Tb[:3, 3]), *quat_wxyz(Tb[:3, :3])]], dtype=torch.float32, device=dev)
        robot.write_root_pose_to_sim(pose)
        q = robot.data.default_joint_pos.clone()
        for j, n in enumerate(names):
            q[0, j] = float(f["q"].get(n, 0.0))
        robot.write_joint_state_to_sim(q, torch.zeros_like(q))
        robot.set_joint_position_target(q)
        robot.write_data_to_sim()
        for k, T_ in f["tools"].items():
            set_pose(ops_tool[k], T_)
        set_pose(ops_plush, f["plush"])
        set_pose(ops_carton, f["carton"])
        set_pose(ops_caddy, Tb)
        pos, tgt = warehouse_env.hero_pose(envh["env"], f["t"])
        cams["hero"].set_world_poses_from_view(torch.tensor([pos], dtype=torch.float32, device=dev),
                                               torch.tensor([tgt], dtype=torch.float32, device=dev))
        ev, t = plan.ev, f["t"]
        if t < ev["drive_in_t1"]:
            envh["stack_light"].set({"amber": 1.0})
        elif ev["tc1_start"] <= t < ev["lock_suction"] or ev["tc2_start"] <= t < ev["lock_gripper"]:
            envh["stack_light"].set({"amber": 1.0 if int(t * 2) % 2 == 0 else 0.2})
        elif t >= ev["order_complete"]:
            envh["stack_light"].set({"green": 1.0 if int(t * 2) % 2 == 0 else 0.15})
        else:
            envh["stack_light"].set({"green": 1.0})

    spf = max(1, int(round(1.0 / (fps * rc["physics_dt"]))))

    def advance():
        for k in range(spf):
            sim.step(render=(k == spf - 1))
        robot.update(rc["physics_dt"] * spf)
        for c in cams.values():
            c.update(rc["physics_dt"] * spf)

    def grab():
        return {k: c.data.output["rgb"][0, ..., :3].cpu().numpy().astype(np.uint8) for k, c in cams.items()}

    def compose(rgb, f):
        hero = ovl.draw(Image.fromarray(rgb["hero"]), f)
        head = ovl.draw(Image.fromarray(rgb["head"]), f)
        grid = Image.new("RGB", (2 * cw, 2 * chh), (8, 10, 14))
        grid.paste(Image.fromarray(rgb["head"]).resize((cw, chh), Image.LANCZOS), (0, 0))
        grid.paste(Image.fromarray(rgb["wrist"]), (cw, 0))
        grid.paste(Image.fromarray(rgb["hero"]).resize((cw, chh), Image.LANCZOS), (0, chh))
        grid.paste(ovl.status((cw, chh), f), (cw, chh))
        d = ImageDraw.Draw(grid, "RGBA")
        for (x, y, lab) in ((0, 0, "HEAD CAMERA"), (cw, 0, "RIGHT WRIST CAMERA (tool changer)"), (0, chh, "CINEMATIC")):
            ovl.box(d, (x + 10, y + 10), lab, ovl.font(13), bg=(0, 0, 0, 150), pad=5)
        ovl.box(d, (2 * cw - 10, chh - 10), vc["caption"], ovl.font(12), anchor="rd", bg=(0, 0, 0, 150), pad=5)
        return hero, head, grid

    out = P(cfg["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    if args.probe_frames:
        for i in [int(x) for x in args.probe_frames.split(",")]:
            for k in range(14 if i else vc["warmup_frames"]):
                apply(i)
                advance()
            hero, head, grid = compose(grab(), plan.frames[i])
            hero.save(os.path.join(out, f"probe_hero_{i:04d}.jpg"), quality=88)
            head.save(os.path.join(out, f"probe_head_{i:04d}.jpg"), quality=88)
            grid.save(os.path.join(out, f"probe_grid_{i:04d}.jpg"), quality=88)
            print(f"[rby1] probe frame {i} saved", flush=True)
        os._exit(0)
    wr = {k: imageio.get_writer(os.path.join(out, cfg["paths"][f"video_{k}"]), fps=fps, codec="libx264", quality=vc["crf_quality"],
                                pixelformat="yuv420p", macro_block_size=8) for k in ("hero", "grid", "head")}
    for _ in range(vc["warmup_frames"]):
        apply(0)
        advance()
    n = len(plan.frames) if args.max_frames is None else min(args.max_frames, len(plan.frames))
    for i in range(n):
        apply(i)
        advance()
        hero, head, grid = compose(grab(), plan.frames[i])
        wr["hero"].append_data(np.asarray(hero))
        wr["head"].append_data(np.asarray(head))
        wr["grid"].append_data(np.asarray(grid))
        if args.snapshots and i % args.snapshots == 0:
            hero.save(os.path.join(out, f"snap_hero_{i:04d}.jpg"), quality=85)
            grid.save(os.path.join(out, f"snap_grid_{i:04d}.jpg"), quality=85)
        if i % 90 == 0:
            print(f"[rby1] frame {i}/{n} t={plan.frames[i]['t']:.1f}s {plan.frames[i]['seg']}", flush=True)
    for w in wr.values():
        w.close()
    print(f"[rby1] wrote {n} frames", flush=True)
    os._exit(0)
