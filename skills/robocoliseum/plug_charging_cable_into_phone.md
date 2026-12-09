# plug_charging_cable_into_phone
## Task
- Phone and plug lifted 6/6, the plug in 2/6 (V1, V6, L0, L5 r13; L0, L5 r13b); the other four
  spent 22-33 motions on pushes, pitch changes and re-posing.
## Flow
1. Before either arm moves, `measure` the plug at its pixel in the head picture (later a raised arm
   hid it, after the phone lift it returned the phone: probe L0, L5 r13; 3/3). Readings much longer
   than the plug held the cable, the table or more (probe L0, L5 r13; 17 of 21): try px around it.
2. Phone: level left hand, `pitch=0`, `yaw=grip_yaw`, rolled to the screen's tilt (`to_world` on two
   points up the screen gives it); grasp point just inside the near end, the pads wholly on the
   phone and the far end left free (untested as written), at its measured centre height; stop short
   of it, slide in, close (closed fully = empty), lift clear of the stand (V1, V6, L0, L5 r13; probe
   L0, L5 r13; 23/23).
3. One line to left `pitch=0, yaw=-90, roll=0`: the free end faces the robot's right; step 4 finds
   the port in it (V1, V6, L0, L5 r13; probe L0, L5 r13; all).
4. Port: empty right hand level, `pitch=0, yaw=90, roll=0`, grasp point a few cm before the end face
   at its middle height; `to_world` on every pixel over the face in the right wrist picture: face =
   the nearest flat points, port = the patch a few mm deeper, longer than wide, P = its middle at
   the face's depth (two looks within 2 mm: probe L0, L5 r13). Home the right hand. A face whose
   height changes with its depth: change the left pitch, look again (L5 r13 t13-t24).
5. Plug: `to_world` on a pixel grid over it in the right wrist picture; the points above the table
   give its body line, length, middle and top. Right hand pointing down, yaw along that line toward
   the tip end, grasp point just behind the measured middle, away from the tip (untested as
   written), above the top as the task card says for a low object; close; `robot.wait` a few seconds
   for it to settle in the pads, then lift clear (probe L0 r13: held 5/5 so, 0/2 lifted at once).
6. Tip: right hand `pitch=90, yaw=90, roll=0`, tip a little before P; `to_world` on every pixel of
   the held plug in the right wrist picture; tip = the points nearest the face (probe L0, L5 r13)
7. by= the side and height of P - tip; measure the tip again; by= to bring it just before P; one
   push toward the robot's left, past P by about the length of the plug's metal end (to_world on its
   two ends in step 6's picture), `contact=True`; keep holding, `robot.wait` (L0 r13 t11-t14; probe
   L0 r13: in 2/2; without the second tip measure 0/1).
8. Not in: back to the stand-off, fresh tip, line up, one push (probe L0 r13; 0/1). Pitch changes
   after a miss never went in and used the motions up (V1, V6 r13; L0, L5 r13b).
## Verified parameters
- A port look a few cm out: under 1 mm per pixel, two looks 14 of 17 within 1 mm; from the start
  pose 1.25 mm per pixel and P up to 3.4 cm off (probe L0, L5 r13).
## Common failures and fixes
- P from the start-pose picture or the head: pushes met the face (V1 t5-t13, V6 t17-t35 r13).
- The plug's `grip_yaw` was up to 12 degrees off its body line; 12 off, it fell at the lift; grasped
  1 cm behind its middle it turned or tipped in the hand (probe L0, L5 r13; 1/1, 2/2).
- Each small by= left the hand about 0.5 mm off while the result said ±0 mm (probe L0, L5 r13):
  few moves between the last tip measure and the push.
- On one phone pushes at the seen port stopped 8 mm in or short (probe L5 r13; 2/2); that run went
  in after left pitch trials, each with a fresh port look (L5 r13 t13-t26).
## Final checks
- Before the push: the tip measured after the last side or height move, on P's line (probe L0 r13).
- After the push: keep holding, `robot.wait`, no pitch change (L0, L5 r13).
