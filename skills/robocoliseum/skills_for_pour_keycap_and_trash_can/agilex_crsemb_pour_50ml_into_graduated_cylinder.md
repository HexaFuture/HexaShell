# agilex_crsemb_pour_50ml_into_graduated_cylinder
## Flow
- Grasp from straight above (pitch 90), right arm at yaw 90, left arm at yaw -90, fingers across the
  handle's top bar where its ring points put it, at its measured middle (pour note, step 2): a line
  to 7.5 cm above (136-138 steps), straight down (33-34), close: read 1.9 and held (probe L0, L5 r6;
  7/7). A close wider than the bar's measured width (to_world on its two side edges) is not on the
  bar alone (5.0-8.0: L0 t3, L5 t3, V6 t3 r5): open, go further out along the handle by about half
  the bar's width, close again, until a close reads about the bar's width (this form untested).
- Lift 8 cm straight up (33-34 steps; probe L0, L5 r6; 7/7); 10 cm above the bar was refused
  (probe L0 r5).
- Side view: the other wrist about 15 cm from the tube, 5 cm above its mouth, pitch 20, yaw -54
  (left wrist) or 55 (right), 120-141 steps by a swing (probe L0, L5 r6; 7/7).
- Make the measured lip (pour note, step 4) the tool point, robot.tool(arm, lip), and move the jug
  from then on with tool=True: the lip goes where asked, the hand turning about it (untested).
  Hands placed instead by the lip's offset read before a pitch change sat 1.3-2.8 cm nearer the
  robot at the tip than in earlier test runs on the same scenes (10 of 10), and none of 12
  succeeded, against 2 of 6 in those earlier runs.
- One line to tilt 45 over the mouth (70-78 steps): pitch 45, yaw 0, roll -90 (right arm) or 90
  (left); then tilt 60 at pitch 30 (41-47) (probe L0, L5 r6; 8/8). The lip (the tool point) a
  little beyond the mouth's measured centre (away from the robot), lower at 60 than at 45, the
  jug's lowest point above the rim in the side picture (probe L0, L5 r6; 8/8; untested as written).
- Tip 87 in one line (56-64 steps) went with the hand 9.1-9.6 cm above the mouth (probe L0, L5
  r6; 4/4) and was refused from 8.3-8.9 cm (3/3), where tip 84 went. The jug's lowest point then
  read 3.0-3.2 cm above the mouth (4.7 once) and all of the stream went in (probe L0, L5 r6;
  7/7). Read back the pitch: it reached 3-5.
- Hold still. The first liquid came 0.9-1.25 s after the tip; at pitch 3-4 a wave of 1.1-1.3 cm of
  column within 0.25 s followed, at pitch 5-7 it ran slower (probe L0, L5 r6; 3/3).
- Start back about 2.5 s after the tip (a pour time), in one move to 60 (39-61 steps): 0.3-0.6 cm
  more came in (probe L0 r6; 4/4). Settled, read the column against the 50 ml level of the pour
  note for the final check only.
- Wait 1.75 s; to 45 (42-44 steps); one line to the lift point (75-81); above the start (25-26);
  down to the grasp height (25-27); open; raise 8 cm at pitch 90 and the grasp yaw (33): the jug
  stood within 3 mm of its start, nothing outside (probe L0, L5 r6; 6/6).
## Common failures and fixes
- Reads are poor here: head-read stops came far too early; in L5 the side picture read the settled
  column 1.2-1.3 cm low (3/3) and the stream 2-3 cm high (probe L0, L5 r6): stop by the pour time.
- The open-hand raise without angles came back half a turn round (202 steps; L0 r6, two runs; L5
  r6) and moved the jug 4.3-6.4 cm (L0 r6, two runs): give pitch 90 and the grasp yaw.
- Swing approaches arrived at the other yaw; then tilts 70-80 at yaw 0 were refused, and yaw turns
  of 78-360 steps put the stream beside the tube or dropped the jug (L0, V1, L5, V6 r6; 6 runs):
  approach by a line at the yaw above.
- Holds of 3.1-4 s, mostly at tilt 80, read short and second pours ran out of time (L0, V1, V6
  r6; 4 runs): one tip, one hold, one return.
- In L5 stepping back through 80 and 72 with waits let 0.5-1.0 cm more in (probe L5 r6; 3/3).
- At roll 0 the pour left over the handle-side rim and ran over the fingers (L5 t29-t48 r5).
- Lowering 2.5 cm at tip 87 was refused (probe L0 r6); height changes of about 1 cm went (probe
  L0, L5 r6; 4/4).
- After a BLOCKED or short move by the tube, look: it pushed the tube (L0 t40) and the jug turned
  in the grip without a message (earlier run L15 t38).
