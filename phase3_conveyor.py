"""Phase 3 concept video, conveyor station version: the RB-Y1-model wheeled dual-arm robot works at a conveyor
pick station. An empty order tote arrives on the outbound lane and a source tote (SKU-01 plush + SKU-07 carton)
on the inbound lane; the source tote is scanned, both stop at pop-up stoppers (photo-eyes report TOTE PRESENT).
The robot docks, swaps its right-arm gripper for the suction tool, moves both items into the order tote, signals
PICK COMPLETE, both stoppers drop and the totes leave (order tote -> packing, source tote -> storage) while the
robot returns the suction tool, the next totes index in and the robot drives off.

Robot motion re-uses phase3_rby1.build_plan (same tool-change / pick / place structure) with a new station
geometry; conveyor and tote motion are scripted from the plan's event times. Not a learned policy.

    OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase3_conveyor.py [--plan-only] [--probe-frames 0,300]
"""
import argparse
import copy
import json
import math
import os
import sys

import numpy as np

import phase3_rby1 as p3
from urdf_kin import tf

P = p3.P

LANE_IN = float(os.environ.get("LANE_IN", 0.56))
LANE_OUT = LANE_IN + 0.34
CFG = copy.deepcopy(p3.CONFIG)
CFG["paths"].update({"out_dir": "out_phase3_conveyor", "video_hero": "phase3_conveyor_cinematic.mp4",
                     "video_grid": "phase3_conveyor_grid.mp4", "video_head": "phase3_conveyor_headcam.mp4"})
CFG["video"]["phase_tag"] = ("Phase 3 · wheeled dual-arm (RB-Y1 model) + quick tool changer at a conveyor pick station · "
                             "scripted base path + joint trajectories (not a learned policy)")
CFG["text"] = {"title": "Order #1026 – SKU-01 + SKU-07", "title_sub": "Phase 3 · wheeled dual-arm robot at a conveyor pick station",
               "plan": "TOOL PLAN  SKU-01 plush → GRIPPER (left)  ·  SKU-07 carton → SUCTION (right)"}
# roller conveyor: two parallel lanes along +y in front of the docked robot (top of rollers = z 0 = old table height)
CFG["conveyor"] = {
    "lanes": {"in": LANE_IN, "out": LANE_OUT},   # lane centre x
    "y_range": (-2.7, 3.0), "inner": 0.28, "frame": (0.035, 0.14), "frame_top": 0.030, "robot_side_top": 0.0,
    "roller_r": 0.024, "pitch": 0.075, "leg_every": 1.15,
    "frame_color": (0.10, 0.30, 0.65), "roller_color": (0.74, 0.75, 0.77),
    "stop_y": 0.0, "scan_y": -0.95, "speed": 0.55,
}
ITEM_Y = float(os.environ.get("ITEM_Y", 0.13))
CFG["src_tote"] = {"inner": (0.236, 0.44, 0.10), "wall": 0.006, "color": (0.36, 0.40, 0.45), "id": "TOTE T-07", "sub": "STORAGE · SKU-01 / SKU-07"}
CFG["tote"] = {"center_xy": (LANE_OUT, 0.0), "inner": (0.236, 0.34, 0.12), "wall": 0.006, "color": (0.18, 0.36, 0.62)}
CFG["plush_xy"] = (LANE_IN, ITEM_Y)
CFG["carton"]["center_xy"] = (LANE_IN, -ITEM_Y)
CFG["place"] = {"plush_xy": (LANE_OUT - 0.005, 0.085), "carton_xy": (LANE_OUT - 0.008, -0.075), "clear": 0.03}
CFG["pick_clear"] = float(os.environ.get("PICK_CLEAR", 0.12))
CFG["lift"] = float(os.environ.get("LIFT", 0.30))
CFG["shared_place_torso"] = True
CFG["dock_lift"] = float(os.environ.get("DOCK_LIFT", 0.13))                # tool tip clears the lane frames (z 0.03) before moving forward from the caddy
CFG["timeline"] = [(n, a, d, (dict(tg, torso="torso_place") if n == "L_to_tote" else tg), e, l) for n, a, d, tg, e, l in CFG["timeline"]]
CFG.pop("table", None)
CFG.pop("stand", None)
_ENV_PROPS = None


def env_props():
    import importlib.util
    spec = importlib.util.spec_from_file_location("we_props", P("warehouse_env.py"))
    src = open(spec.origin).read()
    # the default prop list without its two decorative belt conveyors (this station has its own lanes)
    start = src.index('"props": [')
    end = src.index("],", start)
    block = src[start + len('"props": ['):end]
    items = [l.strip().rstrip(",") for l in block.splitlines() if l.strip().startswith("(")]
    return [eval(l) for l in items if "Conveyor" not in l]


CFG["environment"] = {
    "enabled": True, "props_extra": [], "props": env_props(),
    "floor_tape": {"size": (2.9, 1.7), "center": (0.30, 0.0), "width": 0.06},
    "stack_light": {"pos": (0.335, 0.66), "pole": 0.35, "z": 0.030},        # on the inbound lane's robot-side frame
    "cell_light_center": (0.55, 0.0),
    "hero_path": [(0.0, (0.3, -2.8, 1.9), (-1.3, -0.45, -0.3)),
                  (6.0, (-0.25, -2.5, 1.45), (0.25, -0.35, -0.05)),                 # robot driving in, source tote on the inbound lane
                  (10.5, (1.75, -2.05, 1.40), (0.10, -0.15, 0.35)),                 # wide: robot + both lanes
                  (14.5, (1.30, -1.40, 0.85), (0.05, -0.25, 0.05)), (23.0, (1.30, -1.40, 0.90), (0.10, -0.28, 0.12)),
                  (26.0, (1.85, 0.30, 1.35), (0.30, -0.10, 0.35)),
                  (29.5, (1.95, 1.00, 1.30), (0.45, -0.05, 0.25)), (39.0, (1.95, -0.35, 1.25), (0.50, -0.02, 0.20)),
                  (46.0, (1.55, -1.60, 1.20), (0.25, 0.10, 0.20)),                  # totes released toward +y behind the robot
                  (52.0, (1.75, 1.70, 1.35), (0.40, 0.30, 0.05)),                   # follow the order tote to packing
                  (57.0, (1.30, -1.45, 0.85), (0.05, -0.28, 0.08)),
                  (62.0, (1.40, -1.80, 1.35), (-0.3, -0.2, 0.2)), (72.0, (1.0, -1.3, 1.6), (-1.6, 0.0, -0.3))],
}


def rail_top(cv, lane, s):
    """Side-frame top: guide lip above the rollers, except the robot-side frame of the inbound lane, which is flush
    with the rollers so the arms and tools can sweep in low (guided by the opposite lip + the stopper)."""
    return cv["robot_side_top"] if (lane == "in" and s < 0) else cv["frame_top"]


def geometry(cfg):
    """Obstacles + object rest poses for the conveyor station (same keys as phase3_rby1.geometry)."""
    obst = []
    cv = cfg["conveyor"]
    y0, y1 = cv["y_range"]
    fw, fh = cv["frame"]
    for lane, xc in cv["lanes"].items():
        for s in (-1, 1):
            xi = xc + s * cv["inner"] / 2
            lo, hi = sorted((xi, xi + s * fw))
            top = rail_top(cv, lane, s)
            obst.append((f"rail_{lane}{s:+d}", np.array([lo, y0, top - fh]), np.array([hi, y1, top])))
        obst.append((f"rollers_{lane}", np.array([xc - cv["inner"] / 2, y0, -2 * cv["roller_r"]]), np.array([xc + cv["inner"] / 2, y1, 0.0])))

    def tote_boxes(prefix, cxy, inner, w):
        bc, bi = np.array([*cxy, 0.0]), np.array(inner, float)
        out = [(f"{prefix}_floor", bc + [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], bc + [bi[0] / 2 + w, bi[1] / 2 + w, w])]
        for name, lo, hi in [("-x", [-bi[0] / 2 - w, -bi[1] / 2 - w, 0], [-bi[0] / 2, bi[1] / 2 + w, bi[2] + w]),
                             ("+x", [bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2 + w, bi[1] / 2 + w, bi[2] + w]),
                             ("-y", [-bi[0] / 2, -bi[1] / 2 - w, 0], [bi[0] / 2, -bi[1] / 2, bi[2] + w]),
                             ("+y", [-bi[0] / 2, bi[1] / 2, 0], [bi[0] / 2, bi[1] / 2 + w, bi[2] + w])]:
            out.append((f"{prefix}_{name}", bc + lo, bc + hi))
        return out
    st = cfg["src_tote"]
    obst += tote_boxes("src", (cv["lanes"]["in"], cv["stop_y"]), st["inner"], st["wall"])
    to = cfg["tote"]
    obst += tote_boxes("tote", to["center_xy"], to["inner"], to["wall"])
    pl, ca = cfg["plush"], cfg["carton"]
    fz = st["wall"]
    plush_c = np.array([*cfg["plush_xy"], fz + pl["radius"]])
    carton_c = np.array([*ca["center_xy"], fz + ca["size"][2] / 2])
    w = to["wall"]
    return {"obstacles": obst, "plush_c": plush_c, "carton_c": carton_c, "tote_floor_z": w, "tote_rim_z": to["inner"][2] + w,
            "src_rim_z": st["inner"][2] + st["wall"]}


# ---------------------------------------------------------------------------------------------- conveyor schedule
def smooth_move(t, t0, t1, a, b):
    if t <= t0:
        return a
    if t >= t1:
        return b
    s = (t - t0) / (t1 - t0)
    # trapezoid-like profile: smootherstep (zero accel at both ends)
    s = s * s * s * (s * (6 * s - 15) + 10)
    return a + (b - a) * s


def conveyor_schedule(ev, cfg):
    cv = cfg["conveyor"]
    ys = cv["stop_y"]
    y_in = cv["y_range"][0] + 0.35
    t_rel = ev["order_complete"] + 0.3
    D = ys - y_in
    t_move = abs(D) / cv["speed"] * 1.35              # cruise speed with smooth accel / decel
    out_end = cv["y_range"][1] - 0.35
    t_out = (out_end - ys) / cv["speed"] * 1.35
    sch = {
        "t_rel": t_rel,
        "order": [(0.4, 0.4 + t_move, y_in, ys), (t_rel, t_rel + t_out, ys, out_end)],
        "source": [(3.0, 3.0 + t_move, y_in, ys), (t_rel + 0.4, t_rel + 0.4 + t_out * 0.9, ys, out_end - 0.42)],
        "next_src": [(t_rel + 2.6, t_rel + 2.6 + t_move, y_in, ys)],
        "next_ord": [(t_rel + 3.6, t_rel + 3.6 + t_move, y_in, ys)],
        "start": {"order": 0.4, "source": 3.0, "next_src": t_rel + 2.6, "next_ord": t_rel + 3.6},
    }
    # time the source tote's label passes the scanner
    tt = np.linspace(3.0, 3.0 + t_move, 2000)
    yv = np.array([tote_y(sch, "source", t) for t in tt])
    sch["t_scan"] = float(tt[np.argmin(np.abs(yv - cv["scan_y"]))])
    sch["t_src_stop"] = 3.0 + t_move
    sch["t_ord_stop"] = 0.4 + t_move
    return sch


def tote_y(sch, key, t):
    moves = sch[key]
    if t < sch["start"][key]:
        return None                                    # not on the visible lane yet (hidden)
    y = moves[0][2]
    for t0, t1, a, b in moves:
        if t >= t0:
            y = smooth_move(t, t0, t1, a, b)
    return y


def build_plan(cfg=CFG, verbose=True):
    p3.geometry = geometry                              # station geometry for the shared planner
    plan = p3.build_plan(cfg, verbose)
    ev = plan.ev
    sch = conveyor_schedule(ev, cfg)
    ev["t_rel"], ev["t_scan"], ev["t_src_stop"], ev["t_ord_stop"] = sch["t_rel"], sch["t_scan"], sch["t_src_stop"], sch["t_ord_stop"]
    ys = cfg["conveyor"]["stop_y"]
    for f in plan.frames:
        t = f["t"]
        totes = {k: tote_y(sch, k, t) for k in ("order", "source", "next_src", "next_ord")}
        f["totes"] = totes
        f["stopper_up"] = not (sch["t_rel"] - 0.1 <= t < sch["t_rel"] + 1.6)
        dys = (totes["source"] if totes["source"] is not None else -9.0) - ys
        dyo = (totes["order"] if totes["order"] is not None else -9.0) - ys
        # items ride in the source tote until picked, then in the order tote once placed
        if t < ev["attach_plush"]:
            f["plush"] = tf(t=[0, dys, 0]) @ f["plush"]
        elif t >= ev["release_plush"]:
            f["plush"] = tf(t=[0, dyo, 0]) @ f["plush"]
        if t < ev["attach_carton"]:
            f["carton"] = tf(t=[0, dys, 0]) @ f["carton"]
        elif t >= ev["release_carton"]:
            f["carton"] = tf(t=[0, dyo, 0]) @ f["carton"]
    plan.sch = sch
    return plan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--snapshots", type=int, default=0)
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[conv] planning ...", flush=True)
    plan = build_plan(CFG)
    print("[conv] validating ...", flush=True)
    rep = p3.validate(plan)
    rep["conveyor"] = {k: round(v, 2) for k, v in plan.ev.items() if k.startswith("t_")}
    print("  conveyor events:", rep["conveyor"], flush=True)
    out = P(CFG["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "plan_report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    if args.plan_only:
        return
    import phase3_conveyor_render
    try:
        phase3_conveyor_render.render(plan, args)
    except BaseException:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)


if __name__ == "__main__":
    sys.exit(main())
