# agilex_crsemb_pour_50ml_into_graduated_cylinder
## Flow
- Grasp from straight above (pitch 90), right arm at yaw 90, left arm at yaw -90, fingers across the
  handle's top bar where its ring points put it, at its measured middle (pour note, step 2): a line
  to a few cm above, straight down, close: it read about the bar's measured width and held (probe
  L0, L5 r6; 7/7). A close wider than the bar's measured width (to_world on its two side edges) is
  not on the bar alone (L0 t3, L5 t3, V6 t3 r5): open, go further out along the handle by about
  half the bar's width, close again, until a close reads about the bar's width (this form
  untested).
- Lift a short way straight up (probe L0, L5 r6; 7/7); a higher lift was refused (probe L0 r5).
- Side view: the other wrist about a hand's span from the tube, a little above its mouth, tilted a
  little down, yaw turned toward the tube, by a swing (probe L0, L5 r6; 7/7).
- Make the measured lip (pour note, step 4) the tool point, robot.tool(arm, lip), and move the jug
  from then on with tool=True: the lip goes where asked, the hand turning about it (untested).
  Hands placed instead by the lip's offset read before a pitch change sat a few cm nearer the robot
  at the tip than in earlier test runs on the same scenes (10 of 10), and none of 12 succeeded,
  against 2 of 6 before.
- One line to tilt 45 over the mouth: pitch 45, yaw 0, roll -90 (right arm) or 90 (left); then tilt
  60 at pitch 30 (probe L0, L5 r6; 8/8). The lip (the tool point) a little beyond the mouth's
  measured centre (away from the robot), lower at 60 than at 45, the jug's lowest point above the
  rim in the side picture (probe L0, L5 r6; 8/8; untested as written).
- Tip nearly flat in one line, the jug's lowest point above the mouth by at least the mouth's
  measured width (to_world on its two rim edges in the side picture), never on it: all of the stream
  went in (probe L0, L5 r6; 7/7); lower, the rim sat on the mouth and liquid ran down the outside.
  With the hand lower the tip was refused and a few degrees less went (3/3): dry-run the full tip
  first; refused, raise the hand a little rather than tip less (untested as written). Read back the
  pitch.
- Hold still. The first liquid came about a second after the tip, as a quick wave when the jug lay
  flatter, slower otherwise (probe L0, L5 r6; 3/3).
- Start back a few seconds after the tip (a pour time), in one move to 60: a little more came in
  (probe L0 r6; 4/4). Settled, read the column against the 50 ml level of the pour note for the
  final check only.
- Wait a second or two; to 45; one line to the lift point; above the start; down to the grasp
  height; open; raise the hand at pitch 90 and the grasp yaw: the jug stood within a few mm of its
  start, nothing outside (probe L0, L5 r6; 6/6).
## Common failures and fixes
- Reads are poor here: head-read stops came far too early; in L5 the side picture read the settled
  column low (3/3) and the stream high (probe L0, L5 r6): stop by the pour time.
- The open-hand raise without angles came back half a turn round (L0 r6, two runs; L5 r6) and
  moved the jug several cm (L0 r6, two runs): give pitch 90 and the grasp yaw.
- Swing approaches arrived at the other yaw; then steep tilts at yaw 0 were refused, and long yaw
  turns put the stream beside the tube or dropped the jug (L0, V1, L5, V6 r6; 6 runs): approach by
  a line at the yaw above.
- Long holds at a lower tilt read short and second pours ran out of time (L0, V1, V6 r6; 4 runs):
  one tip, one hold, one return.
- In L5 stepping back a little at a time with waits let more in (probe L5 r6; 3/3).
- At roll 0 the pour left over the handle-side rim and ran over the fingers (L5 t29-t48 r5).
- Lowering at the tip was refused (probe L0 r6); small height changes went (probe L0, L5 r6; 4/4).
- After a BLOCKED or short move by the tube, look: it pushed the tube (L0 t40) and the jug turned
  in the grip without a message (earlier run L15 t38).
