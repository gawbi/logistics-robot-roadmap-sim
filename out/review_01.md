# Phase 1 single (dual SO-101) — scheduled review 00:25 (2026-12-15)

Reviewed: cinematic (every 4 s), grid (every 7 s), plan report.

| Item | Score /10 | Notes |
|---|---|---|
| Collisions / penetration | 8 | only the known 3 mm right-gripper graze of the stand plate at intro / to_rest |
| Motion naturalness / tempo | 8 | 42 s, EE ≤ 0.128 m/s; pick → scan → handover → place reads clearly |
| Camera framing | 6 | **top-camera mast in the right foreground in 5/11 sampled shots** (default hero path passes behind the mast) |
| Lighting | 8 | warehouse + cell softbox fine |
| Text overlap | 9 | banners / acts / tag don't collide |
| Realism / hardware | 6 | grey profile mast, no E-stop / controller / cables / labels (duo already has them) |
| Wrist cams (after 00:0x fix) | 7 | upright, 90° FOV, jaw ~20 % |

## Fixes (this round)
1. Own hero path: side-on 14 s, across-the-table 24 s, other side 34 s → mast at the frame edge (probe 150/420/720/1020 ✓).
2. Same desk hardware as the duo: black truss mast, E-stop, controller box + cable runs, BIN A-01 label.
   (Phase 2 drops the bench kit explicitly: its station table is elsewhere.)
3. Full render launched, then reel rebuild.

## Legacy Phase 3 (SO-101 + tool changer, out_phase3/)
Superseded by the RB-Y1 version (out_phase3_rby1/). Plan report: no penetrations, EE 0.139 m/s. Kept as-is (not re-rendered).

## Full render (00:30) — verified
Contact sheet (every 4 s): mast only at frame edges; side / across-table / side sequence reads the pick, scan, handover, place clearly;
E-stop, controller + cables, BIN A-01 label visible. Framing 6 → 8, hardware 6 → 8.

## 05:30 round (Dec 15) — re-check
Combined contact sheet of all final cinematics (5 frames, every 15 s) re-checked:
- No regressions.
- Scores unchanged from the 00:25 round.
- No new fix needed in this round.
