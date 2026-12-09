# insert_straw_into_milk_tea_cup
## Task
- The instruction: use the named hand to pick up the straw lying flat on the table and insert it
  through the lid hole of the milk tea cup.
- A press beside the hole meets the lid, stops 1-5 cm short and can push the cup (12 cm over five
  presses in L5). In at the first press 2/12 (L0, V6); each miss cost about 3 motions.
## Flow
1. Point at the straw and the cup in the head picture (words find neither). Measure the lid at a
   lid pixel. The hole is a black dot near the lid's centre (L0-L15, V1-V16; 8/8): zoom the head
   picture on the lid, take the dot with `to_world('head', px, z=<lid top>)`. A point 1.4 cm off
   the dot met the lid five times (V11 t7-t21).
2. Hand pointing down, open, above the straw's middle, fingers across it; asked for yaw 0 it may
   arrive at 180: keep it. Lower the grasp point until the closed fingertips (their reach on the
   task card) would come to about the straw's bottom; close: it reads about the straw's measured
   width, the narrow side of its size (untested as written); lift straight up by more than half the
   straw's measured length, so it clears the table once it hangs down in step 3 (L0-L15, V1-V16;
   16/16).
3. One line to a level hand, `pitch=0, roll=0`: left hand `yaw=-90`, grasp point a little to the
   robot's left of the hole; right hand `yaw=90`, to its right; high enough that the hanging straw's
   lower end clears the lid (left: L0, V1 t5, V11 t6, V11 ns t10, 36-44 steps; right: V6 t7, V16 t6,
   53 steps).
4. In the other hand's wrist picture take the straw's lower end with `to_world`, and two points 5 cm
   apart on it (they agree when it hangs straight). Use that end's offset from the grasp point
   (`robot.state()`): taken at its middle, it hangs about half its measured length down (offset so
   taken: untested as written). Move its lower end just above the hole (L0, L15, V6 t10).
5. One `contact=True` descent taking the lower end well into the cup, the hand staying above the lid
   (L0 t9-t10, V6 t11-t13).
6. Stopped short: up a little; zoom the head picture on the hole and move toward the part of the
   hole left uncovered by about its width; take the hole again from the head picture (the cup
   moves); press (V1 t10-t23, V16 t10-t22, V11 ns t15-t23: in at the third or fourth press; L15
   0/5).
## Verified parameters
- A close clearly under the straw's width slipped out on the lift (L5, L15 earlier runs): reopen, a
  little lower, close.
- Presses that went in reached their target or stopped 1 cm short (L0, V1 t23, V6 t11, V6 ns t17);
  every press that stopped 2 cm or more short was on the lid (V1-V16, L5-L15).
## Common failures and fixes
- Holding the straw level at the pick yaw or at -45 to -60 instead of ∓90: the hand hid the
  lid and the straw hung off vertical; 2 of 5 went in, after 3-4 presses (V6 ns, V16 ns; V1 ns 0/7,
  L5, L10).
- `yaw=-90` had no straight line from the lift pose (L5, L10); L15 went by `roll=180`, then
  `roll=0` (194 steps). In V1, V11 and V11 ns the one line worked (36-38 steps).
- Hole readings from a wrist camera on the lid plane (3.9 mm per pixel) sent the presses 1.5 cm
  the wrong way (V11 t15-t21); a wrist reading of the straw's end within 1 mm of the hole still met
  the lid five times (L15 t10-t20): after a miss, correct by the head picture.
- `pitch=-7` to move the end along the heading: in once (L10 earlier run), 0/3 (L5, L10, L15).
- A grasp or lift with the hand tilted left the straw about 30° off vertical (L5, L15 earlier);
  `path='swing'` near the cup knocked it over (L5 earlier run).
## Final checks
- Before the press: the two wrist points 5 cm apart agree within 3 mm (L0, L15), and the straw's
  lower end is over the black dot in the zoomed head picture (untested).
