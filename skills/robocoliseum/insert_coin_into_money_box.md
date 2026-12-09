# insert_coin_into_money_box
## Task
- The instruction: pick the upright coin from the red coin tray, move it above the blue money box
  slot, and drop it inside. The first close decided the episode: held, the coin reached the box
  (L0, L5, V11, V16); slipped out, it fell over or leaned and was never carried again (L10, L15,
  V1, V6, and all four runs without notes). An open costs about 40 steps, a close 10-16.
## Flow
1. Point at the coin (words found nothing): upright in a cell of the tray; see in a wrist picture
   how far it stands above the cell walls. Take its centre with a wrist camera in view: centres
   from the head alone were 6-9 mm off (V1, V6; untested in L). The box is the blue cylinder; the
   slot is the dark line on its top: note its heading (L0-L15, V11, V16).
2. One move to above the coin: `pitch=90`, the smallest opening in the task card's list whose gap
   exceeds the coin's measured thickness (wider, the descent stopped higher and the close took the
   coin's top edge), yaw = `thing.grip_yaw` ±180 (the same closing line; `grip_yaw` itself was
   refused: L0-L15).
3. Lower the grasp point to above the coin's top as the task card says for a low object; close.
   Opened that little the fingers went down between the cell walls to the target (V16 t7, V16 ns
   t11; untested on a first close); opened wider they stopped short and closed on the coin's top
   edge (L0-L15, V1, V6, V16).
4. Lift clear of the tray only after a close about the coin's own thickness or less (the narrow side
   of its measured size; "closed fully" with the coin between the pads in the wrist picture is one
   too): held 4/4 (L0, V11, V16, V16 ns). Closes clearly wider than its thickness slipped out on the
   lift (L10, L15, V1, V6, V16, runs without notes; 0/14; thickness as the bound untested).
5. Carry pointing down, heading along the slot (the yaw along its line, either way, that the arm
   reaches: L0, L5, V11), well above the box top over the slot. In the holding hand's wrist picture
   take the slot's two ends with `to_world('<hand>_wrist', px, z=<box top>)`; move over their middle
   (L0, L5, V11).
6. Lower until the coin's lower edge is just above the box top. It hangs below the grasp point by
   the grasp point's height at the close minus the coin's bottom then: its measured top less its
   diameter (the long side of its measured size; an upright disc is as tall as wide; untested as
   written). Open; lift; wait. In 3/3 when the coin was seen over the slot (L0 t15, L5 t18, V11
   t12).
## Verified parameters
- With the box farther out, `pitch=90` reached about 9 cm above its top, not 13 (L0 t8-t9).
- Left hand to the farther box: a direct move was refused, a waist turn did not help, a swing ended
  11 cm short; first a point nearer the robot at the same angles, then a line, got there (V16
  t9-t16; untested in L).
## Common failures and fixes
- Fully open fingers closed on the cell walls, about 5 cm, and lifted the tray; the coin then fell
  over or leaned and was never carried (V1 ns t4, V6 ns t3, V11 ns t4; L0-L15 earlier runs).
- After a slip every later grasp failed: descents stopped short, closed wide or knocked it flat;
  tilted pitches were blocked; opening and closing 2-3 cm higher knocked it flat (L0-L15, V1, V6).
- "Dropped" and "closed fully (empty)" were reported with the coin held (L5 t10, V11 t6, V16 t7),
  "holding" with nothing between the pads (L15 t26): check with the wrist picture.
- Released with the coin hidden behind the fingers, it landed on the lid about 4 cm off the slot
  (V16 t17-t21; untested in L). One run opened the hand on the held coin over the tray (V16 ns t13).
- A measure at a pixel on the flat coin returned the tray, far larger than the coin (L15 t30).
## Final checks
- After the lift: the coin under the fingers in the wrist picture (L0 t7, L5 t11, V11 t7).
- Over the slot: the coin's edge along the slot's dark line in the wrist picture (L0, L5, V11);
  if the fingers hide it, zoom the head picture on the box before opening (untested).
