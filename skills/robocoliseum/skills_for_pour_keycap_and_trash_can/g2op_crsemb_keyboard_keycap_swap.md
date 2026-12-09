# g2op_crsemb_keyboard_keycap_swap
- Puller: handle from straight above (pitch 90, yaw -10 to 7), gripper partly open, grasp point at
  the handle's middle (main note, Flow 3), close, lift clear: read 1.0 and held 9 of 10 (L0, V1, L5,
  V6 r5; probe L0, L5 r5); once it fell out on the lift, reading 0.05 (probe L5 r5). Where the line
  to above it was refused, the offered swing (69 steps) went (probe L5 r5).
- Carry it by line at the grasp angles, no turn: held 11 of 14, 7 of 8 on the way to the cap and
  4 of 6 away after a push (L0, V1, L5, V6 r5; probe L0 r5). A regrasp of the puller lying on
  the table lifted it again (L0 t7, L5 t16 r5).
- Push, as the model did (V1 t4-t6, L5 t6-t9, V6 t5-t8 r5): carry until the claw tips are above the
  cap top by about their own drop below the grasp point (the grasp point about twice that drop above
  it); in that hand's wrist picture take both claw tips and the cap top with to_world (tips 6.5-6.9
  cm below the grasp point, 1.7 cm apart); move the hand to put the tips' middle over the cap's
  middle; contact push with the tips aimed past the cap's foot (its top less its measured height;
  the hand that far plus the tips' measured offset; untested as written), wait at least as many
  steps as the push took (its move result), then lift straight by about twice the tips' drop: the
  cap came up with the claws; shorter lifts without the wait left it on its post (untested as
  written).
- That push popped the cap off its post in V1 and V6 (V1 t5-t6, V6 t7 r5). Five pushes at pitch
  90 left it seated in L0 and L5: the model's (L5 t8 r5) and four aimed by one tip spot or by the
  grasp point alone (probe L0 r5). After the push look again: the empty post read below
  the key tops (V1 t8 r5); the cap lay on the keys 2.4-3.8 cm away, its top 0.4-1.5 cm above
  theirs (V1 t8-t14, V6 t9-t15 r5).
- Cap lying on the keys: the other hand, pitch 90, gripper partly open, close at its wrist-measured
  top: 1 of 6 held (0.8, then a 13 cm lift: V6 t19 r5); closes of 0.7-2.7 slipped (V1 t9-t14, V6
  t12-t16 r5). After a slip, sweep it toward the robot off the keyboard (below).
- Cap still on its post: pinches held 1 of 19 (L0 t17, t21, L5 t13-t21 r5; probe L0, L5 r5). The
  one: at the keyboard turn, opened only a little, contact descent (it stopped at the cap top),
  close (0.8), lift clear, after two wider pinches slipped (L5 t21 r5). The 14 in probes, 8 opened
  as little, stopped at its top or on the keys beside it and slipped on the lift.
- Sweep (V1 t16 r5): other gripper closed (grip 0), pitch 90, yaw 90; contact line to just beyond
  the cap and a little above its top, then a contact line toward the robot to a little in front of
  it, ending a little below its top: the cap went off the keyboard's front edge onto the table,
  14-16 cm nearer the robot (V1 t16-t17 r5). A sideways sweep took the seated cap off its post and
  off the keyboard's side, 4.7 cm away; the pick there stopped 8 mm short (L0 t24-t26 r5). Picks
  beside the keyboard failed 13 of 13 earlier (V6, V11).
- Table pick: measure it in the other wrist picture; pitch 90, yaw 0, gripper partly open, contact
  descent to its top (it stopped 0.1-0.2 cm below), close (0.8), lift clear: it came up (V1 t23 r5;
  L15 t15 earlier, then 3 of 6 there). At its grip_yaw 62 one try moved it 3.5 cm and closed on
  nothing, the next closed 1.9 and slipped (V1 t18-t20 r5): measure before each try.
- Key measures from the head came back as one blob of many keys, centre 2-4 cm off;
  its grip_yaw was 0.1-2.8 degrees off the keyboard turn (probe L0, L5 r5; 6/6).
- Green cap: grasp point about half the cap's measured height below its head-measured top held
  through the lift and the carry (probe L0 r5; 1/1); just under its wrist-measured top (which read
  lower than the head's) held to the post (V1 t26, V6 t22 r5). Shallower grasps, just under the head
  top, held 3 of 13 (probe L0, L5 r5). "Dropped" after a green close was right each time (probe L0,
  L5 r5).
- Carries that turned the hand 20-35 degrees held the puller 3/4 (L5, L10, L15 earlier), 43
  dropped it (V6 without notes t9); a pitch change or swing dropped it (L10 t36, V1 t17 earlier).
