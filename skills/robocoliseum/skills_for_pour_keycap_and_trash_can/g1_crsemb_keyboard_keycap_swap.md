# g1_crsemb_keyboard_keycap_swap
- The arm on the holder's side (pitch 90 was refused at every yaw): pitch 30, yaw -90 for the left
  (90 for the right, untested), roll 0, gripper partly open, grasp point at the handle's middle
  (main note, Flow 3) and a little past its measured centre along the fingers, close, lift clear,
  straight: held, reading 0.7-0.9 (L0, V1, L5, V6 r5; probe L0, L5 r5; 6/6). At the measured centre
  it read 1.9 and slipped out on the lift (probe L0, L5 r5; 2/2). With roll left out the start
  pose's -21 stayed and the pitch-30 moves were refused (probe L0, L5 r5).
- Push with the held puller at pitch 30, yaw -90. Measure its claw tips each time, do not assume
  them (untested on G1): with the grasp point above the cap top by about twice the claw tips' drop
  below it (the tips' offset, below; on G2op 6.5-6.9 cm), look with the head and the holding wrist
  (crop and zoom on the puller); to_world on both claw tips (the puller's lowest points, below the
  hand) and on the cap top; with robot.state, the tips' offset from the grasp point. Move the hand
  to put the tips' middle over the cap's middle; contact descent with the tips aimed past the cap's
  foot (its top less its measured height; untested as written); wait at least as many steps as the
  descent took; lift by about twice the tips' drop, turning toward level (untested as written) (on
  G2op tips pushed past the cap's foot popped it: its note). Records: over its middle the deepest
  stop popped it out onto the table (V1 t12, L5 t13 r5); stops well higher moved nothing (L0 t6, V1
  t7, L5 t8, V6 t7 r5), nor deep ones 1.6-2.4 cm off its middle (L0 t10, t14 r5); pushes over it or
  5 mm off it that stopped a little higher left it seated 5/5 (probe L0, L5 r5). An 11-12 cm lift at
  pitch 15 was refused three times; the offered pitch 0 went (V1 t8, V6 t7 r5; probe L5 r5).
- Cap on the table: the other arm, pitch 105, contact descent to its top, close (0.8-0.9), lift a
  little, then a little more: it came up (V1 t19-t20, L5 t33-t35 r5). Pitch 80 over the One cap was
  out of reach, 10 cm off (probe L0, L5 r5).
- Pinching the cap on its post at pitch 105 lifted it 0 of 15 (probe L0, L5 r5; 0/6 earlier):
  descents stopped at or 3 mm below its top, closes of 1.7-2.3 slipped out on the lift.
- Green cap: pitch 105 from a point behind, beside and well above it, then down to about half the
  cap's measured height below its head-measured top: the first close (0.8-0.9) fell out on a lift
  forward and up (probe L0, L5 r5; 4/4). A second grasp from a little above, at its cap-hand wrist
  measure, held 3/3; where that measure failed it fell out again (probe L0, L5 r5). The model's one
  grasp about half its height below a top measured in three views held through the same lift (V1 t25
  r5).
- The line over the post at pitch 105 was refused (a joint would turn over): go there by swing
  (probe L0, L5 r5); a line from the lifted green to above the post went (V1 t26 r5). There the open
  read 0.20 (1.5 cm apart) and a raise kept the cap seated (V1 t27 r5).
- Lifts that changed pitch or yaw dropped a pinched cap (L10 t30, t55, V1 t33; 3/3); swings
  dropped the puller (L0 t21). With the puller held, lifts turning pitch 30 to 15 kept it 3/3,
  to 0 dropped it 2 of 3; lines from pitch 0 back to 15 dropped it 3/3 (probe L0, L5 r5).
