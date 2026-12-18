# Phase 3 — conveyor pick station version (review 01, Dec 15)

**Decision (user, 07:2x):**
- Phase 3 should include receiving totes from a conveyor and sending them out on a conveyor.
- This is not a separate Phase 4. Phases stay hardware generations.
- The robot moves items only, which is the industry norm.
- The table version is archived in `out_phase3_rby1/table_v6/`.

## Station design (industry-standard conveyor pick cell)
**Lanes.** Two zero-pressure roller lanes run along +y in front of the docked robot:

| Lane | Centre x | Carries |
|---|---|---|
| Inbound | 0.56 | Source tote T-07 (inner 0.236 × 0.44 m), holding SKU-01 plush and SKU-07 carton |
| Outbound | 0.90 | Order tote #1026 |

- Roller tops sit at the old table height.
- The robot-side frame of the inbound lane is flush with the rollers, so the arms and tools can sweep in low. The other frames have a 30 mm guide lip.

**Devices at the pick position:**
- Pop-up stopper blades (yellow).
- Retro-reflective photo-eyes. The sensor LED shows orange for TOTE PRESENT and green when the lane is clear.
- A fixed barcode scanner upstream (y = -0.95), reading the tote label that faces the robot.

**Conveyor hardware:**
- MDR zone cards with run LEDs.
- Legs and braces.
- A cable tray between the lanes.
- End caps.

**Signage:**
- "PICK STATION B · inbound" on the robot-side frame.
- "OUTBOUND → PACKING" on the outer frame.
- Tote labels on both short faces.

**Story / PLC handshake:**
1. The order tote indexes in first, then the source tote, which is scanned (banner: "INBOUND T-07 SCANNED → ORDER #1026 …").
2. The robot docks; tool plan; gripper → suction swap.
3. Dual-arm pick from the source tote; place into the order tote.
4. PICK COMPLETE → arms clear → "ROBOT CLEAR → STOPPERS DOWN". The order tote goes to packing and the source tote back to storage.
5. The robot returns the suction tool while the next totes index in (T-08 with two cartons, then order #1027).
6. The robot drives off.

The status panel shows the inbound and outbound tote states and the PLC handshake state.

## Planning changes (phase3_rby1.build_plan, shared)
**Option `shared_place_torso`.** The left arm places with the same forward-leaning torso as the right arm. The far lane was out of reach for the left arm with the work torso (40–67 mm IK error).
- **Bug fixed with it:** the plush drop pose now uses that same torso. The plush was being dropped at the wrong pose.

**Parameter sweep:**
- Inbound lane at x 0.52 / 0.56 / 0.58.
- Dock lift 0.13–0.22.
- Pick clearance 0.10–0.16.
- Item spacing ±0.088 / ±0.13 in y.

**Result:**
- Inbound lane at 0.56, items at ±0.13 in y, pick clearance 0.12, dock lift 0.13 (the dock error stays 2 mm, as in the table version), lift 0.30.
- With items at ±0.088, the right suction pick tilted 9°.
- With a lift below 0.30, the held carton clipped the order-tote wall by 3 mm while the torso leaned in.
- Carton place x moved 8 mm inward: during the drop it touched the +x wall by 0.8 mm.

**Validation:**
- 76.8 s, 2304 frames; TCP max 0.186 m/s (limit 0.2).
- No arm, tool or caddy penetrations.
- Separate check on the held and dropped items against tote walls and rails: clear.

## Probe stills (120 / 186 / 315 / 600 / 990 / 1200 / 1590 / 1740 / 1920)
- All story beats read correctly: arrival, scan, tool plan, tool change, pick, place, release, indexing of the next totes, drive-out.
- **Fixed:** in the status panel, the "Outbound #1026" label ran into its value; the value column moved to x 156.
- **Accepted:**
  - At 40 s the head is cut off at the top while the robot leans over the far lane.
  - The scanner beam is small at hero distance. The banner carries the scan event.

## Notes
- The machine rebooted at ~07:29 during the first probe. The Isaac partition had to be re-mounted and the sleep inhibitor restarted.

## Full render 07:36 — verified
- **Contact sheet:** 16 frames, 2–75 s. Every story beat reads in order, with no occlusion by stations or signs.
- **Release:** at 53 s the order tote (plush + carton) and the empty source tote are seen leaving along the lanes.
- **Next cycle:** T-08 (two cartons) indexes in at 56–64 s.
- **Accepted:** at 31 s and 42 s the head is cut off at the top, in the leaning-over close-ups.
- **Scores:** story 9, hardware 8.5, framing 8.5.
- **Reel:** rebuilt at 07:40 with this version as Phase 3.
