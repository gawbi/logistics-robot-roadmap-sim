"""Phase 1 duo concept video: a purple dual SO-ARM101 cell and a dual Seeed Studio reBot Arm B601 cell,
each on its own table in the same warehouse, running the same order (pick -> scan -> handover -> place)
in lock-step. Scripted keyframe motion (IK + cubic joint interpolation), not a learned policy.

    OMNI_KIT_ACCEPT_EULA=YES ~/isaaclab_ws/venv/bin/python phase1_duo.py [--plan-only] [--probe-frames 0,300]
"""
import argparse
import copy
import json
import os
import sys

import numpy as np

import concept_cell as cc
import rebot_cell as rb

DUO = {
    "out_dir": "out_duo",
    "videos": {"video_top": "phase1_duo_soarm_top.mp4", "video_grid": "phase1_duo_soarm_grid.mp4",
               "video_hero": "phase1_duo_cinematic.mp4", "video_split": "phase1_duo_split.mp4"},
    "so_arm_color": (0.20, 0.05, 0.55),            # purple printed parts (servos stay black)
    "phase_tag": "Phase 1 · dual SO-ARM101 + dual reBot Arm B601 · scripted joint trajectories (not a learned policy)",
    "title": "Order #1024 – SKU-01 (two cells)",
    "title_sub": "Phase 1 · SO-ARM101 ×2  |  reBot Arm B601 ×2",
    # cinematic camera (cell-A frame; cell B sits at +y 1.45 m)
    "hero_path": [
        # review_04: both masts stand on the -x side of their cells -> every key now looks from +x / the sides,
        # so the masts stay behind the arms (background) instead of cutting through the frame
        (0.0, (3.4, -1.9, 2.2), (0.3, 0.8, -0.1)),
        (5.0, (1.9, -0.55, 0.95), (0.35, 0.40, 0.0)),
        (9.0, (2.4, 1.0, 1.45), (0.40, 0.90, 0.05)),        # front, both cells (keeps the path clear of table B, x<=1.22)
        (13.0, (1.4, 3.0, 1.30), (0.35, 1.30, 0.05)),       # front-left of cell B, pallet props out of frame
        (23.0, (2.1, 0.72, 1.45), (0.25, 0.72, 0.08)),
        (33.0, (1.45, -1.0, 1.0), (0.35, 0.25, 0.05)),
        (46.0, (2.6, -0.4, 1.7), (0.30, 0.80, 0.0)),
    ],
    # props moved clear of cell B (cell-A frame, z above floor)
    "props_shift": {0: (1.95, 2.45), 1: (1.85, 2.25), 2: (2.05, 2.70), 3: (1.88, 2.25), 4: (2.08, 2.62),
                    11: (-1.05, 2.55), 12: (-1.05, 2.55), 13: (-1.03, 2.53)},
    "floor_tape": {"size": (2.3, 2.75), "center": (0.45, 0.72), "width": 0.06},
    "cell_light_center": (0.45, 0.72),
    # review_04: default front corner (0.95, -0.34) stood in front of the arms in the +x hero views -> back edge, beside the mast
    "stack_light": {"pos": (0.02, -0.36), "pole": 0.35},
}


def make_cfg():
    cfg = copy.deepcopy(cc.CONFIG)
    cfg["paths"]["out_dir"] = DUO["out_dir"]
    cfg["paths"]["video_top"] = DUO["videos"]["video_top"]
    cfg["paths"]["video_grid"] = DUO["videos"]["video_grid"]
    cfg["paths"]["build_dir"] = "build_duo"
    cfg["video_hero"] = DUO["videos"]["video_hero"]
    cfg["render"]["arm_print_color"] = DUO["so_arm_color"]
    cfg["video"]["phase_tag"] = DUO["phase_tag"]
    cfg["text"]["title"] = DUO["title"]
    cfg["text"]["title_sub"] = DUO["title_sub"]
    # review_01: black printed truss masts like the real builds, desk hardware (E-stop, controller, cable runs)
    cfg["scene"]["top_camera"]["mast_style"] = "truss"
    cfg["scene"]["top_camera"]["mast_color"] = (0.05, 0.05, 0.06)
    cfg["scene"]["bench_kit"] = {"estop": (-0.10, -0.32), "ctrl": (-0.09, 0.25)}
    rb.REBOT_CFG["top_camera"]["mast_style"] = "truss"
    rb.REBOT_CFG["top_camera"]["mast_color"] = (0.05, 0.05, 0.06)
    rb.REBOT_CFG["bench_kit"] = {"estop": (-0.08, -0.47), "ctrl": (-0.07, 0.40)}
    cfg["scene"]["box_label"] = ["BIN A-01", "ORDER #1024 · SKU-01"]
    rb.REBOT_CFG["box_label"] = ["BIN B-01", "ORDER #1024 · SKU-01"]
    import warehouse_env
    props = list(warehouse_env.ENV_DEFAULT["props"])
    for i, (x, y) in DUO["props_shift"].items():
        rel, (_, _, z), yaw = props[i]
        props[i] = (rel, (x, y, z), yaw)
    cfg["environment"] = {"enabled": True, "props_extra": [], "props": props, "hero_path": DUO["hero_path"],
                          "floor_tape": DUO["floor_tape"], "stack_light": DUO["stack_light"], "cell_light_center": DUO["cell_light_center"],
                          "cell_light": {"radius": 0.7, "height": 1.75, "intensity": 1500.0, "color": (1.0, 0.97, 0.92)}}
    return cfg


def plan_both(verbose=True):
    cfg = make_cfg()
    so = cc.build_plan(cfg, verbose=verbose)
    rbp = rb.build_plan(rb.REBOT_CFG, so, verbose=verbose)
    need = rb.required_durations(rbp, cfg)
    fps = cfg["video"]["fps"]
    changed = False
    for step, seg in zip(cfg["timeline"], so.segs):
        n = np.ceil(need[step["name"]] * fps) / fps
        if n > seg["dur"] + 1e-6:
            if verbose:
                print(f"  [duo] step '{step['name']}' {seg['dur']:.2f}s -> {n:.2f}s (reBot EE speed limit)")
            step["dur"] = float(n)
            changed = True
        else:
            step["dur"] = float(seg["dur"])
    if changed:
        so = cc.build_plan(cfg, verbose=False)
        rb.retime(rbp, so)
    return cfg, so, rbp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--start-frame", type=int, default=0)
    ap.add_argument("--snapshots", type=int, default=0)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--probe-frames", default="")
    args, _ = ap.parse_known_args()
    print("[duo] planning ...")
    cfg, so, rbp = plan_both()
    print("[duo] validating ...")
    rep_so = cc.validate(so)
    rep_rb = rb.validate(rbp)
    out = cc.P(cfg["paths"]["out_dir"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "plan_report.json"), "w") as fh:
        json.dump({"so_arm101": rep_so, "rebot_b601": rep_rb, "duration_s": so.T_total}, fh, indent=1, ensure_ascii=False, default=str)
    print(f"[duo] duration {so.T_total:.1f}s, frames {len(so.frames)}")
    if args.plan_only:
        return
    cc.render(so, args, extras=rb.RebotScene(rbp, DUO))


if __name__ == "__main__":
    sys.exit(main())
