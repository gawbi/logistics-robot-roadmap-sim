# Phase 1 duo — review round 1 (2026-12-14 21:2x)

Scope: purple dual SO-ARM101 cell + dual reBot Arm B601-DM cell, separate tables, one timeline.

| Item | Score (1-5) | Notes |
|---|---|---|
| Motion validity | 4 | SO: 46.0 s, EE 0.128 m/s, handover gap 0.090 m, 3 mm stand graze at intro/rest (known). reBot: EE 0.139 m/s, no penetration, gripper gap at handover 0.12 m |
| Hardware fidelity | 3 | reBot colours from the URDF (anodized grey shells, black joints, lime accents). SO-ARM purple now saturated like the real build. Camera masts present but plain grey tubes; wrist cameras are tiny and hard to see |
| Framing | 3 | Hero path widened; mid-section still close on cell A. Split video (two top cams) gives a clean comparison |
| Realism | 3 | Warehouse + props OK. Missing: cables on arms, controller boxes/E-stops on the tables, labels on totes |
| Text | 4 | Phase tag OK, no TRL |

Fixed this round: reBot visuals (de-instance + colour-inlined URDF), SO-101 USD cache (force reconversion), purple colour, camera hardware module (hw_details.py).

Next: black truss-style masts to match the user's real build, E-stop + controller box per table, cable runs, larger wrist camera bodies; then Phase 2 (XLeRobot cart).
