# put_the_plates_on_the_shelf

## Task
- Each plate is to end standing in the rack.

## Flow
1. measure('plate'): find both plates, one flat, one deeper; read each one's centre, width, top
   and depth (L0-L15; 4/4).
2. Left hand, deeper plate: pitch 30, yaw 0, roll 90, opened only so far that the lower pad clears
   the island: half the gap at that opening (task card) times cos(pitch) less than the grasp point's
   height above the island (fully open, the lower pad met the island first and the close came up
   empty; untested as written); to_world on its near rim in the head picture; grasp point just
   outside and just above that rim point, the rim inside the open gap (the task card gives the gap
   at each opening); close; lift clear, moving a little back (L0-L15; 4/4 first try; the place from
   the rim point untested as written).
3. Right hand, flat plate: drive sideways till it lies ahead. pointing well down, grasp point just
   past its far rim, above its top by about the fingertips' reach on the task card, so they touch
   it; drag it straight back with contact=True till part of it sticks out past the island's edge
   (to_world on the edge; its centre stays on the island); look (L0 t20-t21, L15 t25; 2/2). Dragged
   further, it tipped over the edge and was lost (L5 t25).
4. Hand up, back up a little; pinch the overhang at pitch 30, roll ±90, opened as in step 2:
   to_world on its near rim, grasp point just outside and just above it, the rim inside the open
   gap, as in step 2; close; lift (L0 t31, L15 t33; 2/2; the place from the rim point untested as
   written).
5. Both hands raised well above the island and anything on the way in the head picture, then the
   body upright and raised (L0 t37, L15 t37; 2/2). The rack: a small dark wire dish rack; find it
   (head yaw up to 44, else turn and look), measure it.
6. Drive to it in legs no longer than one drive allows, around what is in the way, measuring it
   after each (L0 t39-t42, L15 t37-t46). Stop with the rack's middle straight ahead, where a dry run
   of a plate over it passes (L0 t43, L15 t46; 2/2). Finding it and the legs: untested in this form.
7. Right plate over the rack's middle, lowered till it stops in a slot (L0 t48, L15 t51; 2/2);
   open, raise the hand; check that the plate stands in the rack (untested).
8. Put the left plate in at once the same way, at the same lean (untested).

## Verified parameters
- Plates lowered into the rack: grasp point stopped 4 cm above the rack's top at pitch 30, roll 90
  (L0 t48); 15 cm above at pitch 90, yaw 0, roll 0, the plate hanging under it (L15 t51).

## Common failures and fixes
- On the island the right hand lifted no plate in 16 closes at pitch 30-90, roll 0 or ±90
  (L0-L15; 0/16): drag first (Flow 3).
- The gripper's words were wrong: "Dropped" with the plate pinched by its rim, 'closed fully
  (empty)' while holding (L0 t33, t43, L15 t33, t41): check with the wrist picture.
- Held plates fell out: a deeper lean took the hand 0.38 m down onto the counter (L0 t54); a
  crouched drive (L10 t47); a drive that touched a tall cabinet (L15 t39-t40). Keep them high.
- After a deep lean the wire rack read flat or low (L0 t54, L15 t46): measure it upright.
- A plate on the floor or the counter took 23-49 motions and was never lifted again (L0 t50-t84,
  L10 t40-t62, L15 t56-t85): go on with the other plate.

## Final checks
- Before driving: both plates in their wrist pictures, well above the island (L0, L15).
- At the rack: each plate in a slot in the head picture, both hands raised (untested).
