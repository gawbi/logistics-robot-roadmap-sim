"""Generic URDF forward kinematics + whole-chain IK (numpy/scipy), used for the RB-Y1 Phase-3 planner."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot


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


class URDFKin:
    def __init__(self, urdf_path, root="base"):
        self.path = urdf_path
        r = ET.parse(urdf_path).getroot()
        self.root = root
        self.joint_of, self.limits, self.jtype = {}, {}, {}
        for j in r.findall("joint"):
            o = j.find("origin")
            a = j.find("axis")
            xyz = [float(v) for v in o.get("xyz").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in o.get("rpy").split()] if o is not None and o.get("rpy") else [0, 0, 0]
            ax = unit([float(v) for v in a.get("xyz").split()]) if a is not None else None
            child = j.find("child").get("link")
            self.joint_of[child] = (j.get("name"), j.find("parent").get("link"), tf(Rot.from_euler("xyz", rpy).as_matrix(), xyz), j.get("type"), ax)
            self.jtype[j.get("name")] = j.get("type")
            lim = j.find("limit")
            if lim is not None and lim.get("lower") is not None:
                self.limits[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        order, seen = [], {root}

        def visit(l):
            if l in seen:
                return
            visit(self.joint_of[l][1])
            seen.add(l)
            order.append(l)
        for l in self.joint_of:
            visit(l)
        self.order = order
        self.visuals = {}
        d = os.path.dirname(urdf_path)
        for l in r.findall("link"):
            vis = []
            for v in l.findall("visual"):
                o = v.find("origin")
                xyz = [float(a) for a in o.get("xyz").split()] if o is not None else [0, 0, 0]
                rpy = [float(a) for a in o.get("rpy").split()] if o is not None and o.get("rpy") else [0, 0, 0]
                m = v.find("geometry/mesh")
                if m is not None:
                    vis.append((os.path.normpath(os.path.join(d, m.get("filename"))), tf(Rot.from_euler("xyz", rpy).as_matrix(), xyz)))
            self.visuals[l.get("name")] = vis

    def chain(self, tip):
        """Movable joint names from the root to `tip`."""
        out, l = [], tip
        while l != self.root:
            name, parent, _, typ, _ = self.joint_of[l]
            if typ in ("revolute", "continuous", "prismatic"):
                out.append(name)
            l = parent
        return out[::-1]

    def fk(self, q):
        """q: dict joint -> value. Returns link -> 4x4 in the root frame."""
        out = {self.root: np.eye(4)}
        for link in self.order:
            name, parent, T, typ, ax = self.joint_of[link]
            M = out[parent] @ T
            v = q.get(name, 0.0)
            if typ in ("revolute", "continuous"):
                M = M @ tf(Rot.from_rotvec(ax * v).as_matrix())
            elif typ == "prismatic":
                M = M @ tf(t=ax * v)
            out[link] = M
        return out


class ChainIK:
    """IK on a subset of joints (e.g. torso + one arm) with the rest held; frame offset Tg on the tip link."""

    def __init__(self, kin, tip, joints, Tg=np.eye(4), margin_deg=1.0, Tbase=np.eye(4)):
        self.kin, self.tip, self.joints, self.Tg, self.Tbase = kin, tip, list(joints), Tg, Tbase
        m = math.radians(margin_deg)
        self.lo = np.array([kin.limits.get(j, (-math.pi, math.pi))[0] + m for j in self.joints])
        self.hi = np.array([kin.limits.get(j, (-math.pi, math.pi))[1] - m for j in self.joints])

    def G(self, qd):
        return self.Tbase @ self.kin.fk(qd)[self.tip] @ self.Tg

    def solve(self, qd_seed, pos, aligns, w_rot=0.10, w_reg=3e-3, ref=None, w_ref=None, seeds=()):
        """aligns: [(v_in_G, v_world, weight)]. ref/w_ref: optional per-joint preferred values (posture)."""
        pos = np.asarray(pos, float)
        base = dict(qd_seed)
        x_seed = np.array([base.get(j, 0.0) for j in self.joints])
        ref_v = x_seed if ref is None else np.array([ref.get(j, base.get(j, 0.0)) for j in self.joints])
        w_ref_v = np.full(len(self.joints), w_reg) if w_ref is None else np.array([w_ref.get(j, w_reg) for j in self.joints])

        def res(x):
            qd = dict(base)
            qd.update(zip(self.joints, x))
            T = self.G(qd)
            r = [T[:3, 3] - pos]
            for v, w, wt in aligns:
                r.append(wt * w_rot * (T[:3, :3] @ v - unit(w)))
            r.append(w_ref_v * (x - ref_v))
            return np.concatenate(r)
        best = None
        for s in [x_seed, *[np.array([sd.get(j, base.get(j, 0.0)) for j in self.joints]) for sd in seeds]]:
            s = np.clip(s, self.lo + 1e-6, self.hi - 1e-6)
            sol = least_squares(res, s, bounds=(self.lo, self.hi), xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=2000)
            if best is None or sol.cost < best.cost - 1e-9:
                best = sol
        qd = dict(base)
        qd.update(zip(self.joints, best.x))
        T = self.G(qd)
        perr = float(np.linalg.norm(T[:3, 3] - pos))
        aerr = [float(np.degrees(np.arccos(np.clip(np.dot(T[:3, :3] @ v, unit(w)), -1, 1)))) for v, w, _ in aligns]
        return qd, perr, aerr
