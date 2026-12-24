# insert_straw_into_milk_tea_cup
## Task
- The instruction: use the named hand to pick up the straw lying flat on the table and insert it
  through the lid hole of the milk tea cup.
## Flow
1. Point at the straw and the cup in the head picture (words find neither). Measure the lid at a
   lid pixel. The hole is a black dot near the lid's centre (L0-L15, V1-V16; 8/8): zoom the head
   picture on the lid and use to_world on the dot at the measured lid height. Look
   for the slanted cut on the straw. Lead with the point to guide it through the hole
   (T2, T4, T8 6.3n, T3, T7-T9 12-22).
2. Hand pointing down, open, above the straw's middle; zoom its wrist picture on both ends to tell
   which is pointed (T2 t12-t13, T8 t10-t11 6.3n), `to_world` on each. With `roll=0` the end
   toward the hand's heading at the grasp comes up when the hand turns level (11/11: T2-T9 6.3, T2,
   T4, T7-T9 6.3n). So grasp at the heading from the pointed end toward the square end, `roll=0`
   (without it an open hand may arrive half a turn round), the grasp point low enough that the
   closed fingertips (their reach on the task card) come to about the straw's bottom: one line from
   above it (T2 t28, T8 t36 6.3n); dry run first; refused, a few degrees either side (T8 6.3n).
   Close: it reads about the straw's measured width (L0-L15, V1-V16; 16/16).
3. Lift by more than half the straw's measured length, so it clears the table once it hangs down;
   then one line to a level hand, `pitch=0, roll=0`: left hand `yaw=-90`, grasp point a little to
   the robot's left of the hole; right hand `yaw=90`, to its right; high enough that the hanging
   straw's lower end clears the lid (left: L0, V1 t5, V11 t6, V11 ns t10; right: V6 t7, V16 t6;
   T2-T9 6.3). After the turned grasp the level line was refused (T2 t29-t31 6.3n): lift at pitch
   90 while turning the yaw toward the level one, a dry run each, then level at ∓90 or the nearest
   yaw a dry run allows (T2 t33-t42, T8 t44-t48 6.3n: both in at the first press).
4. Use to_world in the other wrist image on the lower end and on two well-separated
   points on the shaft. Compare their horizontal positions to check that the straw
   hangs straight. Read robot.state() and use the current lower end's offset from the
   grasp point to bring the end just above the hole (L0, L15, V6 t10, untested as written).
5. One `contact=True` descent taking the lower end well into the cup, the hand staying above the lid
   (L0 t9-t10, V6 t11-t13; T2-T9 6.3).
6. If it stops, check whether the tip passed through or rests on the lid. If blocked,
   lift clear and measure the hole and tip again. The cup can move. Correct by the
   visible offset before pressing again (V1 t10-t23, V16 t10-t22, V11 ns t15-t23).
## Verified parameters
- A close clearly under the straw's width slipped out on the lift (L5, L15 earlier runs): reopen, a
  little lower, close.
## Common failures and fixes
- Square end down after the level turn: lay the straw back down (pitch 90, low), open, grasp again
  from the other heading (untested). No yaw near the wanted one reachable: grasp at the opposite
  heading and level with `roll=180`, which hangs the heading's end down (T3 6.3n dry runs, mostly
  by swing; untested).
- A wrist view can make the tip look centred even when it hits the lid. Check in the
  zoomed head view after a miss (V11 t15-t21, L15 t10-t20).
- A grasp or lift with the hand tilted left the straw about 30° off vertical (L5, L15 earlier);
  `path='swing'` near the cup knocked it over (L5 earlier run).
## Final checks
- Before pressing check the slant at the lower end from the other wrist, check the
  shaft for tilt and align the tip over the hole in the zoomed head view (L0, L15,
  untested as written).
- Before opening: the straw upright and the fingers clear of the lid; pressed onto the lid with the
  straw leaning, the cup fell over as they opened (T4 t23-t25 6.3): up a little first (untested).
- After opening: the other wrist picture, zoomed, shows the square end above the lid (five 6.3 runs
  reported the straw in without this look, each with the slant on top: T2, T3, T7-T9 6.3).
