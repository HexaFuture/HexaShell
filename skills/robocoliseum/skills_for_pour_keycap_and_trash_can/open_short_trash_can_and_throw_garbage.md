# open_short_trash_can_and_throw_garbage

## Task
- The instruction: press the trash can pedal with the left gripper to open the lid, pick up the
  paper ball from the table with the right gripper, and drop it into the trash can.
- The lid must stay up until the ball is in; it shut after a later motion (agilex L0 t3-t6; g1
  L0, V1 t30-t44). Fully open = upright behind the can.

## Flow
1. Measure by pointing at pixels (words found the ball 2 of 32 times; L0-L15, V1-V16): can =
   red cylinder; pedal = the dark plate at its foot (find its side); ball = white lump.
2. Left hand closed: first over the plate higher than the can's top, then straight down to a little
   above it (g1 L5, L10, V1-V16). Low lines and swings from the start pose hit the can and pushed it
   3-24 cm (g2op L0, L10, L15, arx L0; g1 V1, V6, V11 without notes).
3. Press straight down with contact=True, the fingertips (not the grasp point) on the plate's
   middle, commanded a little under its top (L0-L15, V1-V16). Pitch: robot note.
4. Look at the lid after the press and after each right-arm motion, the lift too. Upright: keep
   the left arm exactly there until the ball is in. Shut: measure the plate again and press once
   at its middle (agilex L10 t9, L15 t7; it shut in agilex L0 t3-t6, g1 L0 t24-t31, V1 t20-t30).
5. Right hand above the ball, straight down, fingertips in its lower half, just above the table:
   below the middle of its measured top and the table (an object's on_z; untested as written),
   close, check "holding", lift it clear, straight up. Such closes held 26 of 29, higher ones 11 of
   41 (agilex, g1, g2op L0-L15, V1-V16). Grasp point, yaw: robot note.
6. Dry-run the drop pose: over the can's middle, grasp point a little above its top, the ball clear
   of the rim. Carry in one line above can-top height, clear of the left arm. Opens there fell in 16
   of 17 (V1-V16; 6/6 in L5, L10). Then open and move the hand straight up (BLOCKED else, agilex L5
   t8).

## Verified parameters
- Ball: soft. Two-view measures read it short, its bottom and centre too high: go by its top
  (L0-L15, V1-V16).
- Can: measures read its bottom above the table: go by its top (L0-L15, V1-V16).

## Common failures and fixes
- Where the approach or a press moved the can 2-24 cm, the lid stayed shut or rose partly
  (agilex L0, L10, L15, arx L0, L10, g1 L0, L15, V1, V6, V11); pressing the old spot did
  nothing (g2op L0, L10, L15). Each further press slid it 2-4 cm (arx L10, g1 V1 t34-t42).
- Carry slips cost 7 of 9 runs (agilex V1, V11, V16; arx V6, V11, V16, and V6
  without notes); slips over the can fell in (arx L5 t14, V1 t7, V11 t8). After a slip point at
  the ball anew in a new picture: an old Thing or pixel gave the table (arx L5, g1 L10, agilex V1).

## Final checks
- Before opening: lid upright in the head picture, ball between the fingers in the right-wrist
  picture, grasp point over the can's middle; opening over a half-shut lid lost it (g1 L0, V1).
