"""Visible hardware for the concept videos: camera bodies, camera masts, cable runs.
Every camera feed shown in a video gets a physical camera model in the scene (visual-only prims)."""
import math

import numpy as np
from scipy.spatial.transform import Rotation as Rot


def _q(Rm):
    x, y, z, w = Rot.from_matrix(Rm).as_quat()
    return (float(w), float(x), float(y), float(z))


def _frame_from_axis(axis, up=(0, 0, 1.0)):
    """Rotation whose +X is the optical axis, +Z as close as possible to `up`."""
    x = np.asarray(axis, float)
    x /= np.linalg.norm(x)
    up = np.asarray(up, float)
    if abs(np.dot(up, x)) > 0.98:
        up = np.array([0, 1.0, 0])
    y = np.cross(up, x)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    return np.c_[x, y, z]


def _box(sim_utils, mat, path, size, T, color, rough=0.5, metal=0.0):
    c = sim_utils.CuboidCfg(size=tuple(float(v) for v in size), visual_material=mat(color, rough, metal))
    c.func(path, c, translation=tuple(float(v) for v in T[:3, 3]), orientation=_q(T[:3, :3]))


def _cyl(sim_utils, mat, path, r, h, T, color, rough=0.4, metal=0.0, axis="X"):
    c = sim_utils.CylinderCfg(radius=float(r), height=float(h), axis=axis, visual_material=mat(color, rough, metal))
    c.func(path, c, translation=tuple(float(v) for v in T[:3, 3]), orientation=_q(T[:3, :3]))


def _T(Rm, t):
    T = np.eye(4)
    T[:3, :3] = Rm
    T[:3, 3] = t
    return T


def camera_body(sim_utils, mat, path, T_cam, kind="usb", led=True):
    """Camera body behind the optical centre. T_cam: pose with +X = optical axis (in the parent's frame)."""
    Rm, p = T_cam[:3, :3], T_cam[:3, 3]
    ax = Rm[:, 0]
    if kind == "usb":            # desktop USB camera (~C920 size)
        _box(sim_utils, mat, f"{path}/Body", (0.030, 0.095, 0.030), _T(Rm, p - ax * 0.019), (0.06, 0.065, 0.07), 0.45)
        _cyl(sim_utils, mat, f"{path}/Bezel", 0.012, 0.004, _T(Rm, p - ax * 0.003), (0.02, 0.02, 0.025), 0.2, 0.3)
        _cyl(sim_utils, mat, f"{path}/Lens", 0.0075, 0.002, _T(Rm, p - ax * 0.0005), (0.05, 0.12, 0.25), 0.05, 0.6)
        if led:
            _cyl(sim_utils, mat, f"{path}/Led", 0.0018, 0.002, _T(Rm, p - ax * 0.002 + Rm[:, 1] * 0.032), (0.1, 0.9, 0.2), 0.3)
        _box(sim_utils, mat, f"{path}/Clamp", (0.020, 0.030, 0.020), _T(Rm, p - ax * 0.019 + Rm[:, 2] * 0.024), (0.1, 0.1, 0.11), 0.5)
    elif kind == "depth":        # stereo depth camera (D435-like bar)
        _box(sim_utils, mat, f"{path}/Body", (0.025, 0.090, 0.025), _T(Rm, p - ax * 0.0135), (0.55, 0.56, 0.58), 0.35, 0.6)
        _box(sim_utils, mat, f"{path}/Face", (0.002, 0.084, 0.019), _T(Rm, p - ax * 0.0005), (0.02, 0.02, 0.025), 0.15)
        for k, dy in enumerate((-0.025, 0.0, 0.025)):
            _cyl(sim_utils, mat, f"{path}/Lens{k}", 0.0045, 0.0015, _T(Rm, p + Rm[:, 1] * dy), (0.06, 0.1, 0.22), 0.05, 0.6)
    else:                        # "mini": wrist board camera (~UVC 32 mm module in a printed shell)
        _box(sim_utils, mat, f"{path}/Body", (0.012, 0.034, 0.034), _T(Rm, p - ax * 0.0075), (0.07, 0.075, 0.08), 0.5)
        _cyl(sim_utils, mat, f"{path}/Lens", 0.0065, 0.006, _T(Rm, p - ax * 0.001), (0.02, 0.02, 0.025), 0.2, 0.3)
        _cyl(sim_utils, mat, f"{path}/Glass", 0.0042, 0.0015, _T(Rm, p + ax * 0.0018), (0.05, 0.12, 0.25), 0.05, 0.6)


def truss_post(sim_utils, mat, path, foot, h, w=0.045, pitch=0.09, color=(0.05, 0.05, 0.06)):
    """Square 3D-printed lattice column (4 chords, rungs, zig-zag diagonals on every face) from foot (x, y, z) up h."""
    fx, fy, fz = foot
    I = np.eye(3)
    r = 0.0045
    for k, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        _box(sim_utils, mat, f"{path}/Chord{k}", (2 * r, 2 * r, h), _T(I, (fx + sx * w / 2, fy + sy * w / 2, fz + h / 2)), color, 0.6)
    n = max(1, int(h // pitch))
    dz = h / n
    faces = [((0, -1), 0), ((0, 1), 0), ((-1, 0), 1), ((1, 0), 1)]
    diag = math.hypot(w, dz)
    ang = math.atan2(dz, w)
    for i in range(n + 1):
        z = fz + i * dz
        _box(sim_utils, mat, f"{path}/RingX{i}a", (w, 2 * r, 2 * r), _T(I, (fx, fy - w / 2, z)), color, 0.6)
        _box(sim_utils, mat, f"{path}/RingX{i}b", (w, 2 * r, 2 * r), _T(I, (fx, fy + w / 2, z)), color, 0.6)
        _box(sim_utils, mat, f"{path}/RingY{i}a", (2 * r, w, 2 * r), _T(I, (fx - w / 2, fy, z)), color, 0.6)
        _box(sim_utils, mat, f"{path}/RingY{i}b", (2 * r, w, 2 * r), _T(I, (fx + w / 2, fy, z)), color, 0.6)
        if i == n:
            break
        sgn = 1 if i % 2 == 0 else -1
        for j, ((ox, oy), along) in enumerate(faces):
            if along == 0:      # face normal y: diagonal in the x-z plane
                Rm = Rot.from_euler("y", -sgn * ang).as_matrix()
                c = (fx, fy + oy * w / 2, z + dz / 2)
                _box(sim_utils, mat, f"{path}/Diag{i}_{j}", (diag, 1.6 * r, 1.6 * r), _T(Rm, c), color, 0.6)
            else:               # face normal x: diagonal in the y-z plane
                Rm = Rot.from_euler("x", sgn * ang).as_matrix()
                c = (fx + ox * w / 2, fy, z + dz / 2)
                _box(sim_utils, mat, f"{path}/Diag{i}_{j}", (1.6 * r, diag, 1.6 * r), _T(Rm, c), color, 0.6)


def bench_kit(sim_utils, mat, path, estop_xy, ctrl_xy, arm_bases, z=0.0, ctrl_yaw=0.0):
    """Desk hardware for a dual-arm bench: E-stop, controller box (servo bus driver + SBC, LEDs, USB hub) and
    cable runs taped along the table from the controller to each arm base."""
    I = np.eye(3)
    ex, ey = estop_xy
    _box(sim_utils, mat, f"{path}/EStop/Box", (0.075, 0.075, 0.055), _T(I, (ex, ey, z + 0.0275)), (0.98, 0.80, 0.05), 0.45)
    _cyl(sim_utils, mat, f"{path}/EStop/Collar", 0.024, 0.010, _T(I, (ex, ey, z + 0.060)), (0.12, 0.12, 0.12), 0.5, axis="Z")
    _cyl(sim_utils, mat, f"{path}/EStop/Mushroom", 0.020, 0.016, _T(I, (ex, ey, z + 0.073)), (0.85, 0.05, 0.04), 0.35, axis="Z")
    _box(sim_utils, mat, f"{path}/EStop/Label", (0.002, 0.05, 0.014), _T(I, (ex + 0.0385, ey, z + 0.030)), (0.1, 0.1, 0.1), 0.6)
    cx, cy = ctrl_xy
    Rc = Rot.from_euler("z", ctrl_yaw).as_matrix()
    T0 = _T(Rc, (cx, cy, z))

    def at(p, R=None):
        Tl = _T(np.eye(3) if R is None else R, p)
        return T0 @ Tl
    _box(sim_utils, mat, f"{path}/Ctrl/Case", (0.16, 0.11, 0.045), at((0, 0, 0.0225)), (0.10, 0.10, 0.11), 0.55)
    _box(sim_utils, mat, f"{path}/Ctrl/Lid", (0.15, 0.10, 0.003), at((0, 0, 0.0465)), (0.18, 0.19, 0.21), 0.3, 0.4)
    _box(sim_utils, mat, f"{path}/Ctrl/Board", (0.065, 0.045, 0.004), at((-0.035, 0, 0.050)), (0.05, 0.35, 0.15), 0.45)
    _box(sim_utils, mat, f"{path}/Ctrl/Heatsink", (0.030, 0.030, 0.012), at((-0.035, 0, 0.058)), (0.55, 0.57, 0.6), 0.3, 0.8)
    _box(sim_utils, mat, f"{path}/Ctrl/BusBoard", (0.045, 0.035, 0.004), at((0.045, 0.02, 0.050)), (0.08, 0.12, 0.45), 0.45)
    for k, col in enumerate(((0.1, 0.95, 0.25), (0.95, 0.6, 0.05), (0.1, 0.5, 1.0))):
        _cyl(sim_utils, mat, f"{path}/Ctrl/Led{k}", 0.003, 0.003, at((0.081, -0.03 + 0.015 * k, 0.03), Rot.from_euler("y", 90, degrees=True).as_matrix()),
             col, 0.3, axis="Z")
    _box(sim_utils, mat, f"{path}/Ctrl/UsbHub", (0.09, 0.03, 0.018), at((0.0, -0.08, 0.009)), (0.05, 0.05, 0.055), 0.4)
    _box(sim_utils, mat, f"{path}/Ctrl/PSU", (0.11, 0.06, 0.035), at((-0.02, 0.10, 0.0175)), (0.15, 0.15, 0.16), 0.6)
    # cable runs: controller -> each arm base (L-shaped, flat on the table), dark grey ribbon + red/black power pair
    c0 = (T0 @ np.r_[0.08, 0, 0.004, 1.0])[:3]
    for k, (bx, by) in enumerate(arm_bases):
        for m, (dy, col, wdt) in enumerate(((0.0, (0.06, 0.06, 0.07), 0.010), (0.008, (0.75, 0.08, 0.06), 0.004), (-0.008, (0.04, 0.04, 0.04), 0.004))):
            y0 = c0[1] + dy
            xm = bx - 0.07 + dy
            Lx = abs(xm - c0[0])
            if Lx > 1e-3:
                _box(sim_utils, mat, f"{path}/Cable{k}_{m}x", (Lx, wdt, 0.004), _T(I, ((xm + c0[0]) / 2, y0, z + 0.002 + 0.001 * m)), col, 0.7)
            Ly = abs(by - y0)
            if Ly > 1e-3:
                _box(sim_utils, mat, f"{path}/Cable{k}_{m}y", (wdt, Ly, 0.004), _T(I, (xm, (by + y0) / 2, z + 0.002 + 0.001 * m)), col, 0.7)


def mast_camera(sim_utils, mat, path, cam_pos, look_at, foot_xy, foot_z, kind="usb", color=(0.72, 0.74, 0.77), style="profile"):
    """Mast standing at foot_xy (on a table top or the floor), a horizontal boom to the camera.
    style: 'profile' (aluminium extrusion) or 'truss' (black printed lattice column like the user's real build)."""
    cam_pos, look_at = np.asarray(cam_pos, float), np.asarray(look_at, float)
    Rc = _frame_from_axis(look_at - cam_pos)
    camera_body(sim_utils, mat, f"{path}/Cam", _T(Rc, cam_pos), kind)
    top = cam_pos[2] + 0.06
    fx, fy = foot_xy
    h = top - foot_z
    I = np.eye(3)
    if style == "truss":
        truss_post(sim_utils, mat, f"{path}/Truss", (fx, fy, foot_z + 0.010), h - 0.010, color=color)
    else:
        _box(sim_utils, mat, f"{path}/Post", (0.03, 0.03, h), _T(I, (fx, fy, foot_z + h / 2)), color, 0.3, 0.6)
    _box(sim_utils, mat, f"{path}/Foot", (0.16, 0.12, 0.010), _T(I, (fx, fy, foot_z + 0.005)), (0.12, 0.12, 0.13), 0.5)
    d = np.array([cam_pos[0] - fx, cam_pos[1] - fy, 0.0])
    L = float(np.linalg.norm(d))
    if L > 1e-3:
        yaw = math.atan2(d[1], d[0])
        Rb = Rot.from_euler("z", yaw).as_matrix()
        _box(sim_utils, mat, f"{path}/Boom", (L + 0.03, 0.025, 0.025), _T(Rb, (fx + d[0] / 2, fy + d[1] / 2, top)), color, 0.3, 0.6)
        _box(sim_utils, mat, f"{path}/Corner", (0.05, 0.05, 0.05), _T(Rb, (fx, fy, top)), (0.2, 0.2, 0.22), 0.5)
    # drop rod from the boom to the camera clamp
    drop = top - (cam_pos[2] + 0.03)
    if drop > 0.005:
        _cyl(sim_utils, mat, f"{path}/Drop", 0.006, drop, _T(I, (cam_pos[0], cam_pos[1], top - drop / 2)), (0.15, 0.15, 0.16), 0.4, 0.5, axis="Z")
    # USB cable down the post
    _cyl(sim_utils, mat, f"{path}/Cable", 0.0028, h - 0.02, _T(I, (fx + (0.030 if style == "truss" else 0.019), fy, foot_z + h / 2)),
         (0.03, 0.03, 0.03) if style != "truss" else (0.75, 0.75, 0.78), 0.6, axis="Z")


def text_panel(stage, path, png, size, T, rough=0.6, emissive=0.0):
    """Flat textured quad (visual only) showing `png`; size=(w, h) in metres, quad in the local Y-Z plane facing +X.
    Built directly with UsdPreviewSurface + UsdUVTexture (Isaac Lab's PreviewSurfaceCfg has no texture input)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt
    w, h = size
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(0, -w / 2, -h / 2), Gf.Vec3f(0, w / 2, -h / 2),
                                         Gf.Vec3f(0, w / 2, h / 2), Gf.Vec3f(0, -w / 2, h / 2)]))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([4]))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray([0, 1, 2, 3]))
    mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(1, 0, 0)] * 4))
    mesh.SetNormalsInterpolation("vertex")
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(False)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.varying)
    st.Set(Vt.Vec2fArray([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)]))
    x = UsdGeom.Xformable(mesh)
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, T[:3, 3])))
    w_, x_, y_, z_ = _q(T[:3, :3])
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w_, Gf.Vec3d(x_, y_, z_)))
    mp = path + "_Mat"
    m = UsdShade.Material.Define(stage, mp)
    sh = UsdShade.Shader.Define(stage, mp + "/PBR")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    rd = UsdShade.Shader.Define(stage, mp + "/st")
    rd.CreateIdAttr("UsdPrimvarReader_float2")
    rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tx = UsdShade.Shader.Define(stage, mp + "/tex")
    tx.CreateIdAttr("UsdUVTexture")
    tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(png)
    tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result")
    tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    rgb = tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
    if emissive > 0:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(m)


def sign_png(path, lines, size_px=(1024, 384), bg=(20, 60, 140), fg=(255, 255, 255), stripe=(250, 200, 20)):
    """Render a warehouse sign to PNG: first line big, the rest smaller; hazard stripe at the bottom."""
    from PIL import Image, ImageDraw, ImageFont
    W, H = size_px
    im = Image.new("RGB", size_px, bg)
    d = ImageDraw.Draw(im)
    fb = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    d.rectangle([0, H - int(H * 0.10), W, H], fill=stripe)
    n = len(lines)
    y = int(H * 0.30) if n > 1 else int(H * 0.45)
    for k, l in enumerate(lines):
        s = int(H * (0.30 if k == 0 else 0.15))
        hangul = any("\uac00" <= ch <= "\ud7a3" for ch in l)
        mk = (lambda sz: ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", sz, index=1)) if hangul else \
             (lambda sz: ImageFont.truetype(fb, sz))
        ft = mk(s)
        while d.textlength(l, font=ft) > W * 0.92 and s > 8:          # shrink long lines to fit the sign
            s -= 2
            ft = mk(s)
        d.text((W // 2, y), l, font=ft, fill=fg, anchor="mm")
        y += int(s * 1.35) if k == 0 else int(s * 1.3)
    d.rectangle([6, 6, W - 7, H - 7], outline=(255, 255, 255), width=6)
    im.save(path)
    return path


def box_labels(stage, path, png, center_xy, inner, wall, z0=0.0, faces="y"):
    """Printed labels on both long faces (+-y) of an open bin; label size scales with the face."""
    ix, iy, iz = inner
    w = min(0.16, ix * 0.55)
    h = min(0.06, (iz + wall) * 0.6, w * 0.42)
    off = iy / 2 + wall + 0.0012
    for k, sgn in enumerate((-1, 1)):
        Rz = Rot.from_euler("z", 90 if sgn > 0 else -90, degrees=True).as_matrix()
        text_panel(stage, f"{path}/Label{k}", png, (w, h), _T(Rz, (center_xy[0], center_xy[1] + sgn * off, z0 + (iz + wall) / 2)))
