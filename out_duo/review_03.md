# Review round 00:0x (2026-12-15) — shared SO-101 wrist camera (Phase 1 single, Phase 1 duo, Phase 2)

Strict re-review of the grid videos (not looked at since v1):
- **Wrist cam image was upside down** in the pick / observe poses (table at the top, warehouse sign text inverted): image-up was the
  fixed-jaw side (+x TCP), which points down in those poses. → image-up = moving-jaw side.
- Jaw filled ~1/3 of the frame (70° HFOV, aim 0.07 m beyond the tips) → 90° HFOV (typical wide wrist module), aim 0.16 m.
- Result (probe 120/450/700): upright table + bin + warehouse during pick/observe; jaw ~20 % on the right; handover views still tilted
  (arm geometry, acceptable — real wrist cams do this).
- Phase 3 head-cam video re-checked: fine (table, tote, arms, outbound view).

Re-rendering duo → Phase 2 → Phase 1 single, then the reel.

## 01:31 check of the re-rendered grids (duo 00:0x, Phase 2 00:0x)
- Wrist feeds upright in pick / observe / drive in both videos; table, bin, warehouse readable; jaw on the right edge.
- Holding phases: plush fills the frame (expected for a wrist cam holding the object); rest pose: right cam sees the table top at close range.
- No new issues found.

## 02:30 split video check
- Both cells in lock-step, labels / banners clean. SO top cam (spec: 0.9 m, 60° down) clips the arm bases at the bottom edge —
  kept because it is the original Phase 1 spec camera; raise to ~1.0 m / 62° only if the spec allows.

## 05:30 round (Dec 15) — re-check
Combined contact sheet of all final cinematics (5 frames, every 15 s) re-checked:
- No regressions.
- Scores unchanged from the 00:25 round.
- No new fix needed in this round.
