# install_bearing_shaft_seat5mm
## Task
- The instruction: use the named hand to assemble the gear onto the central shaft of the gearbox.
## Flow
1. Point at the gear in the head picture (words found it twice, each in one wrist view only).
   The shaft is the post at the disc's centre (V6 had a second post). Axis: `to_world('head',
   ring-centre px, z=<shaft top>)` (L0-L15, V1-V16 sk; 8/8).
2. Pick at `pitch=60` (L0-L15, V; 10/10); `pitch=90` reached the near gears too (V1 ns, V11 ns). A
   gear far on the other side of the body: turn the waist toward it, as far as a dry run of the
   grasp pose needs, back after the lift (V6, V16; 4/4; untested on L). Centre = mean of four rim
   points seen from above in the wrist picture (L5, L10, L15). Its thickness T: to_world on its top
   face and on the table right beside it, in that picture (untested).
3. Grasp point above the gear's top as the task card says for a low object, slightly off its centre
   toward the hand's own side, well inside its rim (the four rim points of step 2; untested as
   written); close; lift until the gear's bottom is above the shaft's top; offset = grasp point
   minus gear centre (L0-L15, V1-V16 sk; 8/8).
4. Over the shaft, same angles: hand = shaft axis + offset, the gear's bottom just above the shaft
   top; then `contact=True` down toward the disc's top + T + the grasp point's gap above the gear's
   top in step 3, where the grasp point would be with the gear seated (L5, L15, V1-V16; 11/11 went
   on the shaft; this goal untested).
5. The hand stops 3.5-7.5 cm above that goal (V; 7/8): open there, lift well clear, and measure at
   once from a wrist above the gear and the disc beside it (V6, V16 ns; untested on L).
6. Read the gear's top and the disc's top beside it twice, from two wrist pictures (or the wrist
   and the head); e = the two readings' difference on the gear plus that on the disc, this
   episode's reading error. Gear top within e of the disc's top + T: seated. Hands away, touch
   nothing more (L5, L10, V16 sk; this tolerance untested as written).
7. Higher than that: caught. Press: closed hand or `grip=0.4`, `pitch=60`, `yaw=0`, grasp point over
   the gear's near rim, nearer the robot than the axis by its radius (step 2's rim points) give or
   take a little, `contact=True` down to just above the step-4 goal; lift; measure; then step 6 (V11
   sk, V1 ns; 2/2; untested on L; rim so placed untested). A press that leaves its top where it was,
   within e, finds it on the disc: seated, whatever T read (T3: one press lowered a caught gear's
   top 2.6 cm; untested as written).
## Verified parameters
- Closes on the gear from the table read about its measured width (L0-L15, V1-V16; 16/16).
- A `pitch=90` hand stops with its palm on the shaft's top when the grasp point is about 5.5 cm
  below it (L5, L15; V1, V11, V16, 7 times).
## Common failures and fixes
- Fingertip presses at `pitch=90` on a caught gear: `Dropped` or no change (V1 sk t15, t18, V16
  ns t19; 0/3); a `pitch=45` press missed it (V11 ns t12-t13; both untested on L).
- Grasping a caught gear again and pushing it down lowered it 0.5-1.5 cm, never fully (L15, V1 sk,
  V6 sk, V16 ns; 0/4).
- Stopped or blocked moves shove the whole gearbox 3.4-8.5 cm (L10 t8, V11 sk, V16 sk, V6 ns
  t22-t23): measure the axis again after one (V11 sk t20, V16 sk t29). Near a seated gear, none.
## Final checks
- After each release the readings of step 6 against the disc's top + T decide; press only a
  caught gear (V1, V6, V11; untested on L).
