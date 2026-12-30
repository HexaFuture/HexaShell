# plug_charging_cable_into_phone
## Task
- Plug the charging cable into the phone.
## Flow
1. Before either arm moves, `measure` the plug at its pixel in the head picture (later a raised arm
   hid it, after the phone lift it returned the phone: probe L0, L5 r13; 3/3). Readings much longer
   than the plug held the cable, the table or more (probe L0, L5 r13; 17 of 21): try px around it.
2. Phone: level left hand, `pitch=0`, `yaw=grip_yaw`, rolled to the screen's tilt (`to_world` on two
   points up the screen gives it); grasp point just inside the near end, the pads wholly on the
   phone and the far end left free (untested as written), at its measured centre height. First a
   stand-off short of it, as a motion of its own; look: the left wrist picture shows the phone's
   end between the open pads, clear of both. Then slide in, close (closed fully = empty), lift
   clear of the stand (V1, V6, L0, L5 r13; probe L0, L5 r13; 23/23). Two motions: held at the first
   close 6/6 (T7 6.3; T3, T4, T7-T9 6.2); one motion through both points or straight in: 2/5 (T2,
   T8 held; T3 pushed the phone, T4 closed empty, T9 blocked, 6.3).
3. One line to left `pitch=0, yaw=-90, roll=0`: the free end faces the robot's right; step 4 finds
   the port in it (V1, V6, L0, L5 r13; probe L0, L5 r13; all).
4. Port: empty right hand level, `pitch=0, yaw=90, roll=0`, grasp point a few cm before the end face
   at its middle height; `to_world` on every pixel over the face in the right wrist picture: face =
   the nearest flat points, port = the patch a few mm deeper, longer than wide, P = its middle at
   the face's depth (compare two looks, probe L0, L5 r13). Home the right hand. A face whose
   height changes with its depth: change the left pitch, look again (L5 r13 t13-t24).
5. Plug: `to_world` on a pixel grid over it in the right wrist picture; the points above the table
   give its body line, length, middle and top. Right hand pointing down, yaw along that line toward
   the tip end, grasp point just behind the measured middle, away from the tip (untested as
   written), above the top as the task card says for a low object; close; `robot.wait` a few seconds
   for it to settle in the pads, then lift clear (probe L0 r13: held 5/5 so, 0/2 lifted at once).
6. Tip: right hand `pitch=90, yaw=90, roll=0`, tip a little before P; `to_world` on every pixel of
   the held plug in the right wrist picture; tip = the points nearest the face (probe L0, L5 r13).
   Compare the wide side of the plug's metal end with the port's long side (step 4): crossed, roll
   the phone a quarter turn (left `roll` ±90, dry run both); P turns with the left hand: carry it in
   the hand's frame to the new pose, check it in a wrist picture, take the tip again (T2 t44-t53,
   T4 t52-t61, T7 t26-t33, T8 t34-t40; T9 turned the plug, t40-t55; all five then went in, 6.3).
7. by= the side and height of P - tip; measure the tip again; by= to bring it just before P; one
   push toward the robot's left, past P by about the length of the plug's metal end (to_world on its
   two ends in step 6's picture), `contact=True`; keep holding, `robot.wait` (L0 r13 t11-t14; probe
   L0 r13: in 2/2; without the second tip measure 0/1).
8. Not in: back to the stand-off, fresh tip, line up, one push (probe L0 r13; 0/1). Pitch changes
   after a miss never went in and used the motions up (V1, V6 r13; L0, L5 r13b).
## Verified parameters
- A close wrist view resolves the port better than the start pose. Compare two views
  in the phone frame before moving the plug (probe L0, L5 r13).
## Common failures and fixes
- Check the plug's axis against its edges before lifting. An off-centre grip can let
  the plug turn (probe L0, L5 r13).
- After any small move check the actual tip even if the motion reports no error.
  If the plug meets the face, back off and remeasure both parts. Correct a phone tilt
  only when the face visibly slopes, then locate the port again (probe L0, L5 r13,
  L5 r13 t13-t26).
- Phone moved or close empty: `measure` it where it now stands, angles from that (pads on its long
  edges), stand off, look, slide (T4 t17-t27, T9 t16-t26 6.3: held at the next close); retries at
  the old angles took six approaches (T3 t15-t26 6.3).
## Final checks
- Before the push: the tip measured after the last side or height move, on P's line (probe L0 r13),
  and the plug's wide side along the port's long side (T2, T4, T7-T9 6.3).
- After the push: keep holding, `robot.wait`, no pitch change (L0, L5 r13).
