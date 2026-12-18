# Phase 3 (RB-Y1 + tool changer) review 01 — probes (2026-12-14 ~22:20)

Plan: 72.2 s, 2167 frames, IK err ≤ 0.3 mm, TCP max R 0.185 / L 0.183 m/s (limit 0.20), no penetrations.

## Probe round 1 (10 frames)
| Item | Score | Note |
|---|---|---|
| Robot import | ok | URDF mesh names with '.' broke USD paths → symlinked sanitized names |
| Story / motion | 8/10 | drive-in, caddy tool change, dual pick (left gripper + right suction), tote place, tc2, exit all read clearly |
| Wrist cam | 3/10 | changer port + plate filled the frame |
| Cinematic | 6/10 | robot head (and head camera) cropped in every docked shot |
| Status panel | bug | "SKU-01 plush: gripper" before the pick |

Fixes: wrist cam moved to the +y side of the flange (clamp + mini body), port moved to -x; wide shot at 10.5 s; status rows time-aware; stereo head camera + bracket on link_head_2 (URDF head is only the neck stage).

## Probe round 2 (7 frames)
- Wrist cam now shows carton / suction cup / plush; plate stack ~25 % of frame → camera rolled so the tool sits at the image bottom.
- Wide shot shows full robot incl. head camera. Tool-change close-ups good.
- Launched full render (cinematic / grid / headcam).

## Next ideas
- station signage ("STATION B"), carton label more legible, vacuum hose from pump to the suction tool while mounted.
- lighter stand colour contrast vs white table.

## Full render v1 (21:58, 2167 frames) — out_phase3_rby1/phase3_rby1_{cinematic,grid,headcam}.mp4
| Item | Score |
|---|---|
| Story / motion | 8.5/10 |
| Hardware detail (caddy, changer, head stereo cam, wrist cam) | 7.5/10 |
| Cinematic framing | 8/10 (wide shot shows head cam; tool-change close-ups) |
| Wrist cam | 7/10 (tool at image bottom, sees carton/suction contact) |
| Overlay | 8/10 |
Remaining: stand low contrast on white table; no vacuum hose to the mounted suction tool; no station signage.

## Full render v2 (22:14)
- stand dark grey → plush/tag pop; blue supply hose + yellow pneumatic coupling visible on the tool plates. Hardware 7.5 → 8/10.

## Round 4 (22:5x) — signage + clutter
- New helper hw_details.text_panel / sign_png (UsdPreviewSurface + UsdUVTexture quad): tote labels "TOTE T-07 · ORDER #1026" on both ends,
  two-sided "PICK STATION B" sign on a post.
- First sign placement (1.08, 0.46) facing ±x blocked the robot in the 28 s shot → moved to (0.95, 0.53), board facing ±y (edge-on to +x cams).
- Stack light at (1.02, −0.47) blocked the tote in the 43 s shot → moved to the robot-side corner (0.40, +0.50); checked over all frames:
  min horizontal arm clearance 0.109 m below z 0.56 (the −y corner would hit the right arm: 2 mm).
- Full render v4 launched.
- v4 (22:40): tote unobstructed, labels legible, stack light in the background. Hardware/realism 8/10, framing 8.5/10.

## 05:30 round (Dec 15) — v5
Re-evaluation of v4 (contact sheet, 24–45 s every 3 s):
- **Largest remaining problem:** at ~30 s the "PICK STATION B" board filled the right third of the frame, and the 28.5 s hero camera cropped the robot head.
- **Fix:**
  - Sign moved behind the table to (0.55, 0.95), with the board facing ±y. It now reads as background in the -y wide shot (10.5 s) and is out of the 28.5 s frame.
  - 28.5 s hero key moved (1.60, 0.85, 1.00)→(1.85, 1.00, 1.25), looking at (0.35, -0.08, 0.28). The robot is now framed in full, head included.
- **Checks:**
  - Plan-only unchanged: 72.2 s, TCP max 0.185/0.183 m/s, no penetrations.
  - Probe stills 315/780/900/990: the sign no longer occludes; the 30 s shot shows the full robot.
- **Accepted:** at 26 s and 33 s the head is still cut off at the top (tight close-ups on the tools).
- **Scores:** framing 8.5→9, story 8.5, hardware 8.

## v6 (user request: fix the head cut-off in the close-ups)
- **Hero-path keys changed:**

  | Time | Change | Camera | Look-at |
  |---|---|---|---|
  | 23 s | Raised | (1.10, -1.35, 0.85) | (0.10, -0.28, 0.12) |
  | 26 s | **New key** | (1.75, 0.25, 1.30) | (0.25, -0.12, 0.42) |
  | 38 s | Raised and moved back | (1.85, -0.35, 1.20) | (0.45, -0.02, 0.22) |
  | 46 s | Raised | (1.35, -1.55, 1.10) | (0.05, -0.25, 0.28) |

- **Probe stills 780/840/990/1260/1380/1500:**
  - 26–28 s: the full robot, head included.
  - 42–50 s: the head stays in the frame.
  - 33 s: the top of the head is slightly cut off. Accepted, because the shot focuses on the tool and the tote.
- **Plan:** unchanged.

## v6 full render 07:15 — verified
- **Contact sheet:** 11, 20, 26, 29, 33, 42, 47 and 60 s. The head is in frame at 26, 29, 42, 47 and 60 s; at 33 s it is slightly cut.
- **Still cut off:** the head at 20 s, in the tool-change close-up. Accepted.
- **Framing score:** 9.
- **Archive:** table version saved to `table_v6/` (videos and scripts).
- **Next step:** the user decided on a conveyor in/out station for Phase 3.
