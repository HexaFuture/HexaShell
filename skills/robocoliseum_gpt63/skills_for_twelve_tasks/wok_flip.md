# wok_flip
## Task
- Toss the food with the pan.
## Flow
1. Before any motion, pair= between the two wrist pictures on the top of the handle's tip and on
   the top of the dark bar's end at the pan; redo a pair that warns (L0, L1 r1-r3; V1, V2 and r3).
2. Use the right hand: hand('right', 'wrap', 1), then straight above the grasp point, level and
   pointing across the bar's measured line (pitch 0, roll -90; yaw 90 for a bar pointing at the
   robot), one line (L0-V2 r3; probe L0, L1). Where the line gives a yaw a little past 90, use 90;
   far past it, pair both ends again and follow the line. Turned past 90 the handle slid out of the
   curled fingers before the toss; at 90 or less it mostly held.
3. Pair the ends of the usable straight section of the handle. The wrap's outer
   fingers span about 4 cm on each side of its grasp point (hand model). Choose a
   grasp where all the fingers fit on that section and clear the pan. As a starting
   point leave about three quarters of one finger reach between the outer finger
   and the free end (T0-T9 12-22). Adjust this margin in either direction to fit the
   measured handle. If clearance is tight, centre the wrap on the usable section.
   If a finger would still cross an end, recheck the view and approach before
   closing (untested).
   Pair the bar's top right at that grasp, since the end-to-end line can run low there
   (T0-T2, T4-T9 6.2). The wrap point is 3 cm from the palm, the radius of the hand
   model's reference bar. Place it that far below the measured top plus a few mm for
   light palm contact. Lower straight down, check that the fingers flank the bar and
   close with gripper('right', 'close') (L0-V2 r3, T0-T9 12-22). If contact stops the
   descent, check the hand before trying deeper (untested).
4. Lift in two moves, without grip=: a small rise, a short wait, then a larger rise. Wait
   until the pan and the food are still in the head picture (enough where the grasp held: T0-T2,
   T4-T9 6.2). The pan comes up, its far side a little up (L0-V2 r3; probe L0, L1). Still sinking or
   turning in the hand even on the small rise, go to Flow 8 before lifting farther (T0, T5
   6.3, untested as written).
5. Then down a little, turning the roll a little toward the far side down (the pan then tilts a few
   degrees), wait till it is still; keep the arm otherwise where the lift left it (L0-V2 r3, 6/6;
   probe L0, L1; 10/10 held).
6. The toss, one goto: straight up by about twice the hand's rise in Flow 4 (its move results), in
   one fast move, the roll turned back through level (-90) and past it by Flow 5's turn plus a third
   (from -75: -110), so the far side turns up; it stops hard, the far side up to 36-38 degrees; the
   rim reached 3.1-3.3 m/s, the food flew 40-60 cm over the rim (L0-V2 r3, 6/6; probe L0, L1; 7/7).
   In the same cell robot.look(): its picture is from the toss's end (a look uses no steps).
7. Watch the food and the pan after the flick (untested as written).
   - If food rose over the rim, hold the pan steady and let the flight finish. Use a short
     robot.wait and look again while the food is airborne. Report what returned, spilled
     or went out of view. The first picture alone shows lift, not the landing (T0-T9 12-22).
   - If nothing rose, the grip is steady and the food is still in the pan, return to Flow 5
     once and repeat the flick after settling (untested).
   - If the pan left the hand, stop tossing and check where it came to rest (T1, T3 6.3).
8. A pan slipping before the toss: set it down unless it rests on the stove, the hand lowered in one
   slow goto to a little above where it closed (slow moves down set slipping pans back on the stove:
   T2 t20, T8 t31 6.3), open the hand on a move up and aside once it rests there (grip=1; T0 t19
   6.3), pair the tip and the bar's end again in the head and left wrist pictures (the pan moved: T0
   t25, T8 t40 6.3), and grasp once more by Flow 2-3, then Flow 4-7 (T3 t12-t21 6.2; T0, T2, T5, T8
   6.3, combined recovery untested). Stop if the pan is inverted, off the stove, empty
   or out of reach for a secure wrap.
## Verified parameters
- The handle: a dark round bar; Flow 1's pairs give both its ends (L0, L1 r1-r3; V1, V2 and r3), a
  pair on its upper edge gives its top at the grasp point (T0, T2, T4, T8 6.3).
## Common failures and fixes
- Shallower, the palm a few mm over the bar's top, the handle slid out of the curled fingers on or
  after the lift 5 of 9 times (T0-T2, T5, T8 6.3; held T4, T6, T7, T9 6.3). The outer finger near
  the tip: the pan fell out on the lift (probe L0; 0/2), or any move down after the lift let it
  swing onto the stove (probe L0; 3/3 lost).
- Turned past level by much more than Flow 5's turn plus a third, the pan stood steep, far side up,
  and the food slid out (probe L0, L1; 0/2); turned too little, the toss threw little (probe L0,
  L1); strokes as long as a dry run allowed, turned farther still, left the food in the pan.
- Slower flicks (rim 1.2-1.6 m/s: the left hand, V2's moves with the right) left the food in the pan
  (V2 t9-t11; probe L1; 0/2). Use one fast straight goto.
- Waits and more flicks after the first threw only the little food left and let the pan sink toward
  the stove, once onto it (L0, V2 r3; 3/3).
- After the lift a move 6 cm forward and 7 cm up turned the pan down in the hand (V1 t7); strokes
  forward and up from a grip beside the bar threw the pan out (T0-T2, T6 6.3n; 0/4). grip= on a move
  after the close dropped the pan, and a tipped pan was not grasped again (L0, L1 r2; 0/3); upside
  down or off the stove, grasped again, it lost the food or the pan (T1, T3 6.3).
## Final checks
- Before closing: the bar under the palm between the open fingers (head picture; L1 r2 t6, V1 t3,
  t5; L0-V2 r3).
- After the lift's wait: the pan as high and as tilted as right after the rise, the food in it
  where it was (head picture), the bar inside the curled fingers (right wrist picture). Lower and
  turned in the hand, the food sliding to one side, or the bar across the wrist picture away from
  the fingers: slipping (T0 t14-t18, T5 t16-t21 6.3), Flow 8; a little settling that stops is not
  (T9 t18-t19 6.3).
- After the flick check the grip and distinguish the initial rise from the landing. If the
  landing is hidden, report it as uncertain (Flow 7, untested).
