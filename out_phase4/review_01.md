# Phase 4 review 01 — tool library + 3-robot fleet (2026-12-15)

Scope (user decision): Phase 4 = Phase 3 hardware unchanged (RB-Y1 model + quick changer), scaled out with an
expanded tool library and a multi-robot fleet. No dexterous hand (that is at most a conditional Phase 5).

## Plan check (plan-only)
- 89.8 s, 2694 frames; both station plans: no penetrations, TCP ≤ 0.19 m/s.
- R2 start moved to (-2.7, -0.40) station frame and C1 to y -0.30: R2–R3 start distance 0.7 → >1.1 m.
- R3 leaves C1 5 s after R1 starts its drive-out; closest approach 0.96 m (R1 passing R3 parked on C1; chargers ~1 m apart).
- Tote centre gap on each lane ≥ 0.62 m.

## Probe 1 (frames 0,330,600,1000,1380,1980,2250,2680) — self-critique
| # | Issue | Severity | Fix |
|---|-------|----------|-----|
| 1 | 11 s / 46 s "both stations" shots too low and close: robots cut at the top | high | wide keys raised and pulled back to ~3.6 m, z 2.2–2.35 |
| 2 | Keys alternated A/B every 7 s with no holds: mid-swoop at 20 s, action unreadable | high | each shot now a held pair of keys (3–5 s) with a small dolly drift |
| 3 | R2 tool change filmed from +y (robot's left): caddy on the right side hidden behind the body | high | tool-change shots from each robot's caddy side (-y) |
| 4 | Tool-wall banner covers the wall header sign | medium | look-at target raised (z 0.32) so the header sits lower in frame |
| 5 | Grid label "R1 HEAD CAMERA · station A" stays after R1 leaves | low | label follows R1 (→ charger C2 / charger C2) |

Good: 4-cup pad on the SKU-21 carton reads clearly; tool wall with 6 labelled tools; chargers with docked R3;
fleet table + status panel consistent with the banners; camera bodies/brackets on every robot.

## Probe 2 (frames 360,570,760,1000,1440,1620,1800,2000)
- Wide shots now hold both stations + chargers + stack light; R1 tool change seen from the caddy side with C1/C2 behind.
- R2 4-cup pad on the SKU-21 carton and the left-arm polybag read clearly; tool wall header no longer under the banner.
- Remaining: 19 s R2 tool-change shot slightly tight (head cut) → pulled back 0.2 m and raised; accepted the rest.
Scores (probe 2): story 8.5 · hardware 8.5 · framing 8. Full render started.

## Full render v1 (10:26) — bilingual pipeline
- GPU pass writes clean footage (raw/hero, raw/head_R1, raw/head_R2); CPU pass composites KO + EN overlays
  (phase4_fleet_cinematic{,_ko}.mp4, phase4_fleet_grid{,_ko}.mp4), 89.8 s each. Re-overlay without GPU:
  `python -c "import phase4_fleet as p, phase4_fleet_render as r; r.overlay_videos(p.build(False))"`.
- In-scene signs bilingual (tool wall header + labels, chargers, station/outbound signs, robot ID plates).
- 15-frame sheet: dispatch → both tool changes (caddy side) → 4-cup pad / suction picks → both releases → tool wall →
  R1 to C2, R3 hand-over. Head cams show suction on SKU-07 and 4-cup pad on SKU-21 clearly.
- Remaining nit: ~74 s R1 passes close to the camera at the right edge (cut-off body) — accept for now; fix with the
  72.5 s key moved 0.5 m further from R1's drive-out path if re-rendered.
Scores: story 9 · hardware 8.5 · framing 8 · text 9 (KO/EN).
