# wok_flip
## Task
- Use the right hand throughout (V2: with the left hand both failed). Before the flick never tip
  the food out over the rim.
## Flow
1. Before any motion, pair= between the two wrist pictures on the top of the handle's tip and on
   the top of the dark bar's end at the pan; redo a pair that warns (L0, L1 r1-r3; V1, V2 and r3).
2. Use the right hand: hand('right', 'wrap', 1), then 18 cm straight above the grasp point, level
   and pointing across the bar's measured line (pitch 0, roll -90; yaw 90 for a bar pointing at the
   robot), one line (L0-V2 r3; probe L0, L1). Where the line gives more than 90 but not more
   than 92, use 90; above 92, pair both ends again and follow the line. Above 91 the handle slid out
   of the curled fingers before the toss in 3 of 3 runs (the other run of each scene, at 89.0-90.1,
   held); from 88.4 to 90.8 the pan stayed in the hand through the toss 17 of 17 (T0-T9, two runs
   each). On 24 own layouts without the cap it slid out 4 of 4 times above 91, 4 of 19 at 90-91 and
   0 of 25 below 90; with the cap 3 of 48.
3. The grasp point, from the two pairs' tip and top, by the hand model (the wrap's outer fingers
   reach about 4 cm either side of its grasp point along the bar; its grasp point is a 6 cm bar's
   axis, 3 cm in from the palm): along the bar toward the pan, the outer finger 2.5 cm or more in
   from the tip (nearer it slipped: Common failures), the inner one short of the bar's end at the
   pan; height: the palm a few mm over the bar's top where the hand closes (the pairs' line there),
   so the grasp point 3 cm under that top less those few mm.
   Straight down to it, then gripper('right', 'close') (L0-V2 r3, 6/6; probe L0, L1; 11/11 held
   through the toss).
4. Lift in two moves, without grip=: by=(0, 0, 0.04), wait 10 steps; by=(0, 0, 0.08), wait some
   tens of steps. The pan comes up about 17 cm, far side 11-13 degrees up (L0-V2 r3; probe L0, L1).
5. Then down 3 cm turning to roll -75 (the far side down; the pan then tilted 6-7 degrees), wait 20
   steps; keep the arm otherwise where the lift left it (L0-V2 r3, 6/6; probe L0, L1; 10/10 held).
6. The toss, one goto: by=(0, 0, 0.27), roll=-110: 27 cm straight up in 26-27 steps, stopping hard,
   the far side turning up to 36-38 degrees; the rim reached 3.1-3.3 m/s, the food flew 40-60 cm
   over the rim (L0-V2 r3, 6/6; probe L0, L1; 7/7). In the same cell robot.look(): its picture is
   from the toss's end (a look uses no steps).
7. In that picture:
   - the food leaves the pan over its rim (L0-V2 r3, 6/6): call finish next, the pan still in the
     hand; do not wait, move down or flick again first (probe L0, L1; 4/4);
   - the food still in the pan, below its rim (not seen so far): back to Flow 5's pose in one goto,
     by=(0, 0, -0.27), roll=-75 (never to -70 or -65: below), wait 20 steps, Flow 6 once more and
     look again (untested);
   - the pan out of the hand: do not grasp it again (below); call finish.
   (The look: untested as written.)
## Verified parameters
- The handle: a dark round bar; Flow 1's pairs give both its ends (L0, L1 r1-r3; V1, V2 and r3).
## Common failures and fixes
- The outer finger 0.5 cm in from the tip: the pan fell out on the lift (probe L0; 0/2); 1.5 cm in:
  any move down after the lift let it swing onto the stove (probe L0; 3/3 lost); 2-2.5 cm in, the
  palm 0.4-0.5 cm over the bar's top, held (L0-V2 r3; probe L0, L1; 11/11). In test runs (T0-T9,
  two runs each) the outer finger 2.1-2.3 cm in went through the toss 1 of 6 (the handle slipped
  out on the lift or before the flick in T0, T1, T8), 2.4-2.7 cm in 12 of 14; the three shallowest
  grasps, the grasp point only 1.7-1.8 cm under the bar's top, all failed.
- Ending at roll -120 the pan stood 46-48 degrees far side up and the food slid out (probe L0, L1;
  0/2); -90 to -110 and -75 to -105 tossed 1 of 3 (probe L0, L1). Use -75 to -110.
- Slower flicks (rim 1.2-1.6 m/s: roll 65 to 110 with the left hand, V2's moves with the right)
  left the food 6-10 cm above the rim (V2 t9-t11; probe L1; 0/2). Use one fast straight goto.
- Waits and two more flicks after the first (L0, V2 r3; 3/3) threw only the little food still in
  the pan; their turns to roll -65 or -70 let the pan sink to 4-8 cm over the stove, once onto it
  (V2 r3). Finish after a flick whose look shows the food leaving the pan (Flow 7).
- After the lift a move 6 cm forward and 7 cm up turned the pan down in the hand (V1 t7); grip= on
  a move after the close dropped the pan, and a tipped pan was not grasped again (L0, L1 r2; 0/3).
## Final checks
- Before closing: the bar under the palm between the open fingers; after the lift: the pan up off
  the stove, the food in it; head pictures (L1 r2 t6, V1 t3, t5; L0-V2 r3).
- The look after the flick: the food in the air or out of the pan, over its near rim (L0-V2 r3;
  6/6): finish then, without a wait or a second flick; the food still in the pan: Flow 7's second
  toss.
