# open_the_door
## Task
- In the eight learning runs no close got below 57 degrees (28 once). tN = turn of the 2nd
  learning run; "1st run" marks the first.
## Flow
1. Measure 'door handle'; drive once: the lever ahead and to the right, where a dry run of the level
   grasp of step 2 passes (L0-L15; 7/8). With it nearly straight ahead, level grasps were BLOCKED
   (L15 1st run).
2. Right hand level on the lever's left half, about halfway between its measured centre and its left
   end (to_world on that end in the head picture; this spot untested as written): pitch 0, yaw 0,
   roll 90, grip=1; close; press it down along its arc about its pivot end, the hand rolling with
   it, contact=True, till it stops (L0-L15; 7/8).
3. Keep it pressed; left fist (grip='close') on the door left of the lever and a little above it,
   contact=True; open and draw back the right hand; push the fist on as far as a dry run allows;
   drive on a short way behind it: 36-60 degrees open (L0-L15; 7/8). Still shut: press the lever
   again, further down (L15 t12).
4. Hands tucked close in front of the body, a little out to each side, fingertips tilted up. Measure
   the doorway now: to_world on the foot of the frame on each side in the head picture (head yaw up
   to 44 if needed); drive straight in, in legs, to that distance, measuring the doorway's distance
   again before each leg; once the frame's feet are out of view at every head yaw up to 44, the base
   is in the doorway. Then the open leaf's free edge, the head turned to its side (yaw up to 44):
   to_world on its foot; drive on by its distance ahead (none if it is out of view: it is beside the
   base) plus the tucked hands' distance ahead, short of anything the head picture shows in the way:
   after the turn the edge and its lever are about at the hands (this form untested). Turn 180
   (L0-L15; 8/8). The door is then wide open.
5. Inside, find the open leaf and its lever in the head picture and measure them before reaching;
   a leaf left alone stayed where it was (L0-L15). Pulled, the lever moves on a circle about the
   hinge: first straight off the leaf's side, then toward the doorway (L0-L15).
6. Point at the lever in the head picture and measure it; level grip at its measured height,
   pitch 0, roll 90 (held 14 times; L0-L15).
7. Arm pull back and a little toward the doorway, along the lever's circle about the hinge (step 5),
   the yaw turned with it, contact=True: 90 to 70 (L10 t32), 81 to 66 (L15 t52), 90 to 82 (L0 t27);
   no gain once (L5 t68).
8. Still holding, drive a short way straight back: 9-14 degrees more though the base barely moved
   (L0 t33, L5 t66, L15 t69). Open fingers hooked round the free edge, driving back: 89 to 63 in
   three drives (L15 t17, t19).
9. Repeat: open, draw the hand a little straight back, drive back a short way, regrip, pull
   (untested).
10. Once the leaf points at you, its room-side face faces you: push it near the free edge toward
   the doorway with a fist, following with the base until shut (untested).
## Common failures and fixes
- Waist turns holding at 77-90 degrees slipped within 1-3 turns (L0 t22, L5 t42, t54, t71, L15
  t45, t56), or left the door at 90 and twisted the base 43 degrees (L10 t16-t18). Only from 69,
  gripped from above at pitch 45, did they reach 28 (L15 1st run).
- Base turns while holding: the hand was pushed 24 cm off and slipped (L0 t38, L10 t19-t20).
- After a slip or release, home(), waist(yaw=0), a tuck or a drive with the hand by the leaf
  swung it back to 84-90 (L0 t23, t39; L5 t46, t55; L15 t35, t57, t76): open, draw back first.
- Drives holding the lever barely moved the base, once with "as asked" in the reply (L0 t33,
  L10 t33, L15 t53): check with the head picture.
- measure('door handle') inside found nothing or a part (L0 t14, L5 t24): point at the lever.
## Final checks
- Before driving in: door open, right hand open, hands tucked (L0-L15).
- After a release: hand clear of the leaf before home(), waist or drive (L0, L5, L15).
