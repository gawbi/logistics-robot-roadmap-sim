# Phase 1 duo — review 04 (Dec 15, 06:28 round)

## Re-evaluation of the 00:0x render (contact sheet: 4, 9, 14, 19, 24, 29, 34 and 40 s)
- **Largest problem — the truss masts occlude the scene.**
  - 4 s, 9 s, 34 s, 40 s: the black truss masts sit in the foreground or centre of the frame. At 9 s the cell-B mast cuts through the middle of the shot.
  - Cause: both masts stand on the -x side of their cells, and the 0, 5 and 46 s keys looked from -x, from behind the robots.
- **Second problem:** at 34 s and 40 s the purple arms are cut off at the bottom edge.
- **Third problem:** the cell-A stack light stood at the front corner (0.95, -0.34) and blocked the arms in the views from +x.
- **Framing score:** 4/5 (unchanged).

## Fix
- **New hero path.** Every key now looks from +x or from the sides, so both masts stay behind the arms as background:

  | Time | Camera | Look-at | View |
  |---|---|---|---|
  | 0 s | (3.4, -1.9, 2.2) | (0.3, 0.8, -0.1) | Establishing shot from the front diagonal |
  | 5 s | (1.9, -0.55, 0.95) | (0.35, 0.40, 0) | Cell A close-up |
  | 9 s | (2.4, 1.0, 1.45) | — | Both cells, front |
  | 13 s | (1.4, 3.0, 1.3) | — | Cell B, front-left; pallet props out of frame |
  | 23 s | (2.1, 0.72, 1.45) | — | Both cells, front |
  | 33 s | (1.45, -1.0, 1.0) | — | Cell A, diagonal |
  | 46 s | (2.6, -0.4, 1.7) | — | Ending |

- **Path clearance.** The path stays at x ≥ 1.4 near table B (table B edge at x 1.22). The first try, without the 9 s key, swept low over the edge of table B.
- **Stack light.** Moved to the back edge of cell A at (0.02, -0.36), beside the mast.

## Checks
- **Plan-only:** unchanged. 46 s, 1382 frames; only the known 3 mm graze on the stand plate.
- **Probe stills 150/270/390/500/1020/1370:**
  - No mast or stack light in front of the arms.
  - Purple and reBot arms in the frame with the box and the tray.
  - Bin labels readable.
- **Accepted:**
  - 5 s: the near table edge takes up the lower third of the frame.
  - 13–23 s: the far cell is partly cut off at the frame edge.

## Scores
- Framing: 4 → 4.5 / 5.
- Hardware: 4 / 5.

## Full render 06:38 — verified
- **Contact sheet:** 2, 6, 10, 15, 20, 28, 36 and 44 s.
- **Masts:** in the background in every shot.
- **Arms and story beats:** purple and reBot arms visible in every act. Banners (SKU-01 VERIFIED, HANDOVER, ORDER COMPLETE) are clean.
- **Tag check:** verified at t = 17.3 s.
- **Reel:** rebuilt at 06:40.

## Auxiliary videos check (v5)
- **Videos checked:** split, soarm_grid and soarm_top, at 3, 12, 20, 28, 36 and 44 s.
- **Stack light:** moved to (0.02, -0.36), outside every top-cam and wrist-cam frame.
- **Split views:** both cells in step.
- **Status panel and banners:** clean.
- **Result:** no new issues.
