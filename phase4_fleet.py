"""Phase 4 concept video: the Phase 3 hardware scaled up instead of upgraded.

Same robot (RB-Y1 model + quick tool changer) and same conveyor pick-station design, but
  * an expanded tool library (tool wall: 2-finger, suction, 4-cup pad, soft finger, needle, bag clamp) and
  * a multi-robot fleet: R1 works station A (gripper -> suction), R2 works station B (soft finger -> 4-cup pad,
    large carton + polybag), R3 waits on a charger. A fleet manager dispatches totes to the station whose robot
    carries the right tools; at the end R1 (low battery) drives to a charger and R3 takes over station A.

Each robot's arm motion is the validated Phase 3 conveyor plan (phase3_rby1.build_plan with the conveyor
geometry), placed at its station and time-shifted; totes, stoppers and the R3 hand-over are scripted on top.
Scripted, not a learned policy.

    OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase4_fleet.py [--plan-only] [--probe-frames 0,300]
"""
import argparse
import copy
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

import phase3_conveyor as pc
import phase3_rby1 as p3
from urdf_kin import tf

P = p3.P
YA, YB = -1.30, 1.30            # station stop positions along the lanes (world y)
OFF_R1 = 4.0                    # R1 starts 4 s after R2
FPS = 30

CFG = copy.deepcopy(pc.CFG)
CFG["paths"].update({"out_dir": "out_phase4", "video_hero": "phase4_fleet_cinematic.mp4", "video_grid": "phase4_fleet_grid.mp4"})
CFG["video"]["phase_tag"] = ("Phase 4 · same RB-Y1-model hardware: expanded tool library + 3-robot fleet at two conveyor stations · "
                             "scripted base paths + joint trajectories (not a learned policy)")
CFG["text"] = {"title": "Order wave W-12 – 2 stations · 3 robots", "title_sub": "Phase 4 · tool library + multi-robot fleet (Phase 3 hardware)"}
CFG["conveyor"].update({"y_range": (-4.3, 4.4), "scan_y": -3.0})
CFG["stations"] = {"A": YA, "B": YB}
CFG["chargers"] = {"C1": (-3.12, -0.30), "C2": (-3.10, YA + 0.05)}      # charger front-plate (x, y); robots dock nose-in (yaw pi)
CFG["tool_wall"] = {"center": (-1.25, 2.95), "facing_deg": -90.0}       # faces -y, toward the stations
CFG["robots"] = {
    "R1": {"station": "A", "tools": ("gripper", "suction"), "battery": (31.0, 24.0)},
    "R2": {"station": "B", "tools": ("soft", "pad4"), "battery": (78.0, 74.0)},
    "R3": {"station": None, "tools": ("gripper", "suction"), "battery": (97.0, 99.0)},
}
CFG_B = copy.deepcopy(CFG)
CFG_B["carton"]["size"] = (0.21, 0.16, 0.06)           # SKU-21 large flat carton (4-cup pad)
CFG_B["carton"]["color"] = (0.62, 0.47, 0.30)
CFG_B["base"]["drive_in"] = {"from": (-2.7, -0.40), "heading_deg": 12.0}   # R2 starts clear of R3 on charger C1


def env_props():
    # default warehouse props without the belt conveyors and without the dolly (it sits on R2's drive-in path)
    return [p for p in pc.env_props() if "Dolly" not in p[0] and not (abs(p[1][0] + 0.85) < 0.1 and abs(p[1][1] - 1.35) < 0.1)]


CFG["environment"] = {
    "enabled": True, "props_extra": [], "props": env_props(),
    "floor_tape": {"size": (3.0, 4.6), "center": (0.30, 0.0), "width": 0.06},
    "stack_light": {"pos": (0.335, 0.0), "pole": 0.35, "z": 0.030},        # between the stations on the inbound frame
    "cell_light_center": (0.40, 0.0),
    "cell_light": {"radius": 0.9, "height": 2.2, "intensity": 1800.0, "color": (1.0, 0.97, 0.92)},
    "hero_path": [(0.0, (3.2, -3.4, 2.6), (-0.6, 0.0, -0.2)),                     # establishing
                  (3.5, (3.0, -3.3, 2.4), (-0.7, -0.1, -0.2)),
                  (7.0, (2.5, -2.9, 1.75), (-0.9, -0.6, -0.2)),                   # robots driving in, totes on the lanes
                  (10.5, (3.7, 0.25, 2.35), (-0.45, 0.0, -0.15)),                 # wide front: both stations
                  (13.5, (3.6, -0.25, 2.30), (-0.45, 0.0, -0.15)),
                  (16.5, (1.50, 0.00, 1.20), (0.0, 1.05, 0.22)),                  # R2 tool change, seen from its caddy side
                  (21.0, (1.45, 0.15, 1.15), (0.0, 1.05, 0.22)),
                  (23.5, (1.30, -2.85, 1.00), (0.0, -1.55, 0.12)),                # R1 tool change, caddy side
                  (27.5, (1.20, -2.75, 0.95), (0.0, -1.55, 0.12)),
                  (30.5, (1.85, 2.30, 1.15), (0.35, 1.25, 0.20)),                 # R2 dual-arm pick (4-cup pad)
                  (35.0, (1.75, 2.15, 1.10), (0.30, 1.25, 0.20)),
                  (37.5, (1.90, -0.55, 1.30), (0.30, -1.25, 0.20)),               # R1 dual-arm pick + place
                  (42.5, (1.80, -0.45, 1.25), (0.25, -1.25, 0.20)),
                  (45.5, (3.5, 0.0, 2.20), (-0.30, 0.0, -0.10)),                  # both placing
                  (50.0, (3.4, 0.2, 2.10), (-0.30, 0.0, -0.10)),
                  (53.0, (1.65, 3.0, 1.25), (0.50, 1.30, 0.00)),                  # B released toward +y
                  (55.5, (1.70, 3.05, 1.20), (0.50, 1.50, 0.00)),
                  (58.5, (2.60, -0.60, 1.90), (0.00, 0.30, -0.10)),               # A released, totes pass B
                  (61.5, (2.55, -0.30, 1.85), (0.00, 0.60, -0.10)),
                  (64.5, (-1.00, 0.75, 0.60), (-1.25, 2.85, 0.32)),               # tool library wall
                  (69.0, (-1.10, 0.95, 0.55), (-1.25, 2.85, 0.32)),
                  (72.5, (-0.30, -3.35, 1.45), (-2.0, -0.9, -0.30)),              # R1 to charger C2, R3 waiting on C1
                  (80.5, (-0.70, -3.20, 1.25), (-2.4, -0.7, -0.30)),              # R1 docks at C2, R3 leaves C1
                  (89.7, (1.75, -2.70, 1.55), (-0.40, -1.20, 0.0))],
}


# ----------------------------------------------------------------------------------------------- schedule helpers
def smooth(t, t0, t1, a, b):
    if t <= t0:
        return a
    if t >= t1:
        return b
    s = (t - t0) / (t1 - t0)
    s = s * s * s * (s * (6 * s - 15) + 10)
    return a + (b - a) * s


def travel(cv, a, b):
    return abs(b - a) / cv["speed"] * 1.35


def tote_schedule(ev):
    """World-y moves of every tote: list of (t0, t1, y0, y1); None before its start time (hidden upstream)."""
    cv = CFG["conveyor"]
    y_in = cv["y_range"][0] + 0.35
    y_end = cv["y_range"][1] - 0.35
    sch = {}
    tB_rel, tA_rel = ev["B_rel"], ev["A_rel"]
    sch["ordB"] = [(0.3, 0.3 + travel(cv, y_in, YB), y_in, YB), (tB_rel, tB_rel + travel(cv, YB, y_end), YB, y_end)]
    sch["srcB"] = [(1.4, 1.4 + travel(cv, y_in, YB), y_in, YB), (tB_rel + 0.4, tB_rel + 0.4 + travel(cv, YB, y_end), YB, y_end)]
    sch["ordA"] = [(6.4, 6.4 + travel(cv, y_in, YA), y_in, YA), (tA_rel, tA_rel + travel(cv, YA, y_end - 0.62), YA, y_end - 0.62)]
    sch["srcA"] = [(7.6, 7.6 + travel(cv, y_in, YA), y_in, YA),
                   (tA_rel + 0.4, tA_rel + 0.4 + travel(cv, YA, y_end - 0.72), YA, y_end - 0.72)]
    sch["nxt_ordA"] = [(tA_rel + 3.0, tA_rel + 3.0 + travel(cv, y_in, YA), y_in, YA)]
    sch["nxt_srcA"] = [(tA_rel + 4.2, tA_rel + 4.2 + travel(cv, y_in, YA), y_in, YA)]
    return sch


def tote_y(moves, t):
    if t < moves[0][0]:
        return None
    y = moves[0][2]
    for t0, t1, a, b in moves:
        if t >= t0:
            y = smooth(t, t0, t1, a, b)
    return y


TOTE_LANE = {"ordB": "out", "srcB": "in", "ordA": "out", "srcA": "in", "nxt_ordA": "out", "nxt_srcA": "in"}


# ----------------------------------------------------------------------------------------------- planning
def station_plan(cfg, verbose):
    p3.geometry = pc.geometry
    return p3.build_plan(cfg, verbose)


def r3_path(ev):
    """R3: leaves charger C1 (nose-in, yaw pi), reverses, pivots, drives to the station A dock."""
    cx, cy = CFG["chargers"]["C1"]
    x0 = cx + 0.40
    t0 = ev["R3_go"]
    t1, t2, t3 = t0 + 2.0, t0 + 4.5, t0 + 12.0
    dock = np.array([-0.02, YA])

    def pose(t):
        if t <= t0:
            return x0, cy, math.pi
        if t <= t1:
            return x0 + 0.45 * p3.smoothstep((t - t0) / (t1 - t0)), cy, math.pi
        if t <= t2:
            return x0 + 0.45, cy, math.pi * (1 - p3.smoothstep((t - t1) / (t2 - t1)))
        s = p3.smoothstep(min(1.0, (t - t2) / (t3 - t2)))
        p0 = np.array([x0 + 0.45, cy])
        L = np.linalg.norm(dock - p0)
        m = L * np.array([1.0, 0.0])
        p = p3.hermite(p0, dock, m, m, s)
        e = 1e-3
        d = p3.hermite(p0, dock, m, m, min(1, s + e)) - p3.hermite(p0, dock, m, m, max(0, s - e))
        return p[0], p[1], math.atan2(d[1], d[0])
    return pose, t3


def build(verbose=True):
    planA = station_plan(CFG, verbose)
    planB = station_plan(CFG_B, verbose)
    evA, evB = planA.ev, planB.ev
    ev = {"B_rel": evB["order_complete"] + 0.3, "A_rel": OFF_R1 + evA["order_complete"] + 0.3,
          "R1_out0": OFF_R1 + evA["drive_out_t0"], "R1_out1": OFF_R1 + evA["drive_out_t1"]}
    ev["R3_go"] = ev["R1_out0"] + 5.0      # after R1 has passed the C1 lane
    r3pose, r3_end = r3_path(ev)
    ev["R3_docked"] = r3_end
    T_total = r3_end + 2.0
    sch = tote_schedule(ev)
    # station A stoppers stay down until the B totes have passed station A
    tB_pass = max(next(t for t in np.arange(0, 30, 0.05) if (tote_y(sch[k], t) or -9) > YA + 0.6) for k in ("ordB", "srcB"))
    ev["A_stop_up"] = tB_pass
    # fleet events (global time)
    ev.update({"wave": 0.0, "dispB": 0.0, "dispA": OFF_R1,
               "R2_lock": evB["lock_suction"], "R1_lock": OFF_R1 + evA["lock_suction"],
               "R2_done": evB["order_complete"], "R1_done": OFF_R1 + evA["order_complete"],
               "R2_back": evB["lock_gripper"], "R1_back": OFF_R1 + evA["lock_gripper"],
               "R1_attach": OFF_R1 + evA["attach_carton"], "R2_attach": evB["attach_carton"],
               "R1_rel_c": OFF_R1 + evA["release_carton"], "R2_rel_c": evB["release_carton"],
               "R1_rel_p": OFF_R1 + evA["release_plush"], "R2_rel_p": evB["release_plush"]})
    n = int(round(T_total * FPS)) + 1
    frames = []
    wl3 = wr3 = 0.0
    prev3 = None
    bc = CFG["base"]
    TA, TB = tf(t=[0, YA, 0]), tf(t=[0, YB, 0])
    f0 = planA.frames[0]
    rel_tools0 = {k: np.linalg.inv(f0["Tb"]) @ T for k, T in f0["tools"].items()}
    for i in range(n):
        t = i / FPS
        out = {"t": t, "robots": {}, "items": {}}
        # R2 at station B (holds the last docked frame instead of driving out)
        tB = min(t, evB["drive_out_t0"] - 1.0 / FPS)
        fB = planB.frames[min(len(planB.frames) - 1, int(round(tB * FPS)))]
        tA = min(max(0.0, t - OFF_R1), planA.T_total)
        fA = planA.frames[min(len(planA.frames) - 1, int(round(tA * FPS)))]
        for name, f, T_S in (("R1", fA, TA), ("R2", fB, TB)):
            out["robots"][name] = {"Tb": T_S @ f["Tb"], "q": f["q"], "tools": {k: T_S @ v for k, v in f["tools"].items()},
                                   "mounted": f["mounted"], "seg": f["seg"], "act": f["act"]}
        # R3: static ready pose, gripper mounted, moves only for the hand-over
        x, y, yaw = r3pose(t)
        Tb3 = p3.T_base(x, y, p3.CONFIG["base_dock"][2], yaw)
        if prev3 is not None:
            ds = (x - prev3[0]) * math.cos(prev3[2]) + (y - prev3[1]) * math.sin(prev3[2])
            dyaw = yaw - prev3[2]
            wr3 += (ds + dyaw * bc["half_track"]) / bc["wheel_r"]
            wl3 += (ds - dyaw * bc["half_track"]) / bc["wheel_r"]
        prev3 = (x, y, yaw)
        q3 = dict(f0["q"])
        q3["right_wheel"], q3["left_wheel"] = wr3, wl3
        out["robots"]["R3"] = {"Tb": Tb3, "q": q3, "tools": {k: Tb3 @ v for k, v in rel_tools0.items()}, "mounted": "gripper",
                               "seg": "standby", "act": "standby"}
        # totes
        totes = {k: tote_y(m, t) for k, m in sch.items()}
        out["totes"] = totes
        # items ride in their source tote until picked and in their order tote once placed
        for st, f, plan, src, ordk, tl in (("A", fA, planA, "srcA", "ordA", tA), ("B", fB, planB, "srcB", "ordB", tB)):
            ys = CFG["stations"][st]
            T_S = tf(t=[0, ys, 0])
            e = plan.ev
            for obj, att, rel in (("plush", "attach_plush", "release_plush"), ("carton", "attach_carton", "release_carton")):
                T = f[obj]
                tt = tl if st == "B" else t - OFF_R1
                if tt < e[att]:
                    dy = (totes[src] if totes[src] is not None else -20.0) - ys
                elif tt >= e[rel]:
                    dy = (totes[ordk] if totes[ordk] is not None else -20.0) - ys
                else:
                    dy = 0.0
                out["items"][f"{obj}{st}"] = tf(t=[0, dy, 0]) @ T_S @ T
        # stoppers / batteries
        out["stopper"] = {"A": (t >= ev["A_stop_up"]) and not (ev["A_rel"] - 0.1 <= t < ev["A_rel"] + 1.6),
                          "B": t < ev["B_rel"] - 0.1}
        frames.append(out)
    plan = p3.Plan()
    plan.cfg, plan.frames, plan.ev, plan.T_total, plan.sch = CFG, frames, ev, T_total, sch
    plan.planA, plan.planB, plan.Tb0 = planA, planB, planA.Tb0
    return plan


def validate(plan):
    rep = {"duration_s": round(plan.T_total, 2), "frames": len(plan.frames)}
    for k, pl in (("station_A_R1", plan.planA), ("station_B_R2", plan.planB)):
        r = p3.validate(pl, verbose=False)
        rep[k] = {"tcp_speed_max": r["tcp_speed_max"], "penetrations_mm": r["penetrations_mm"]}
    # robot-robot base clearance (centres) and tote spacing on each lane
    dmin, who = 9.0, ""
    for f in plan.frames:
        c = {n: r["Tb"][:2, 3] for n, r in f["robots"].items()}
        for a, b in (("R1", "R2"), ("R1", "R3"), ("R2", "R3")):
            d = float(np.linalg.norm(c[a] - c[b]))
            if d < dmin:
                dmin, who = d, f"{a}-{b} @ {f['t']:.1f}s"
    rep["robot_centre_min_m"] = [round(dmin, 3), who]
    gap = 9.0
    for f in plan.frames:
        for lane in ("in", "out"):
            ys = sorted(v for k, v in f["totes"].items() if v is not None and TOTE_LANE[k] == lane)
            for a, b in zip(ys, ys[1:]):
                gap = min(gap, b - a)
    rep["tote_centre_gap_min_m"] = round(gap, 3)
    rep["events_s"] = {k: round(v, 2) for k, v in plan.ev.items()}
    return rep


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[fleet] planning ...", flush=True)
    plan = build(verbose=False)
    rep = validate(plan)
    print(json.dumps({k: v for k, v in rep.items() if k != "events_s"}, indent=1), flush=True)
    print("  events:", rep["events_s"], flush=True)
    out = P(CFG["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "plan_report.json"), "w") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    if args.plan_only:
        return
    import phase4_fleet_render
    try:
        phase4_fleet_render.render(plan, args)
    except BaseException:
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(1)


if __name__ == "__main__":
    sys.exit(main())
