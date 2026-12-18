# Phase 2 review 02 — full render v1 (2026-12-14 21:37, 1831 frames, 61 s)

Reviewed: cinematic contact sheet (every 5 s), grid sheet (every 10 s).

| Item | Score | Note |
|---|---|---|
| Hardware likeness to the real build (IMG_3261) | 8/10 | 3-tier black mesh cart, lattice mast + USB cam, purple arms, E-stop, electronics tiers all readable |
| Motion | 8/10 | drive-in → pick → scan → handover → place → reverse/pivot exit, no prop collisions |
| Cinematic framing | 5/10 | **20–40 s camera sits behind the mast: the truss occludes the arms during scan and handover** |
| Wrist cams | 6/10 | inherited SO-101 wrist cams: half the frame is the gripper jaw, view swings to the ceiling during scan |
| Text / overlay | 8/10 | acts, banners, phase tag, caption OK |

## Fixes applied for v2
- hero_path mid-section rewritten: side-on at 17 s (arms in profile, mast behind), across-the-table front view at 36 s for the handover, other side at 44 s.

## Next
- wheel rotation on the cart casters/drive wheels; servo cable loops along the arms; lower peak base speed (0.67 m/s → ≤0.5 m/s).

## Full render v2 (22:04) — new hero path
- Scan / handover now read clearly (side-on + across-table views), mast stays behind the arms. Framing 5 → 8/10.
- 30 s handover shot is slightly tight (camera close to the arms) — acceptable.

## Full render v3 (22:33) — 67 s
- drive_in 8 → 10 s, drive_out 10 → 14 s: peak base speed 0.67 → 0.48 m/s (realistic for a hobby cart); hero keys shifted to match.
- Framing unchanged from v2 (good). Plan: EE ≤ 0.128 m/s, known 3 mm stand graze at intro/to_rest.

## v4 (22:51) — printed bin label BIN C-01 · ORDER #1025 on the bin; readable in the 40–50 s shots.

## v5 (23:0x)
- **Bug fixed (present since v1):** riser hole cylinders were children of the riser prim but given world coordinates → two 3×3 purple dot
  grids floated beside the cart. Now riser-local, L/R outer faces.
- Casters now spin (Xform per wheel, roll angle from forward distance; two light spoke bars). Barely visible at hero distance, correct when close.

## 05:30 round (Dec 15) — re-check
Combined contact sheet of all final cinematics (5 frames, every 15 s) re-checked:
- No regressions.
- Scores unchanged from the 00:25 round.
- No new fix needed in this round.

## Dec 15 09:4x round (user: "run everything remaining")
**Re-check of v5** (contact sheet, 3–65 s):
- 7–14 s: the truss mast was in the foreground. The camera looked from behind the cart (-x) while it docked.
- 45 s: the mast was in front of the left arm.
- The casters were never readable.

**Fixes (hero path only, plan unchanged at 67 s):**
- **Drive-in (2–8.5 s):** low tracking shot from the +y side, about 1.2 m from the cart, with the casters spinning. The first try at about 0.7 m from the -y side showed only a corner of the cart.
- **Docking (8.5–11.5 s):** sweep to a front-right view, so the mast stays behind the arms.
- **46 s key:** moved to the front, (1.05, -0.95, 0.72), so the mast stays behind the left arm.
- **Drive-off (58–67 s):** side view of the pivot, then a low tracking shot whose look-at follows the cart, then a crane-up ending with the whole cart.
  - All from +y. On the -y side, a low camera ended up inside the belt-conveyor prop at y -1.65 (black frame at 61 s).
  - An earlier look-at that led the cart showed empty floor.

**Probes:** 3 rounds (105–255, 1650–2005, 1815–1965 frames).
**Backup:** the previous videos are in `out_phase2/backup_v5/`.
