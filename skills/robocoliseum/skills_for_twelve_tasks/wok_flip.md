# wok_flip
## Task
- Use the right hand throughout (V2: with the left hand both failed). Before the flick never tip
  the food out over the rim.
## Flow
1. Before any motion, pair= between the two wrist pictures on the top of the handle's tip and on
   the top of the dark bar's end at the pan; redo a pair that warns (L0, L1 r1-r3; V1, V2 and r3).
2. Use the right hand: hand('right', 'wrap', 1), then straight above the grasp point, level and
   pointing across the bar's measured line (pitch 0, roll -90; yaw 90 for a bar pointing at the
   robot), one line (L0-V2 r3; probe L0, L1). Where the line gives a yaw a little past 90, use 90;
   far past it, pair both ends again and follow the line. Turned past 90 the handle slid out of the
   curled fingers before the toss; at 90 or less it mostly held.
3. The grasp point, from the two pairs' tip and top, by the hand model (the wrap's outer fingers
   reach about 4 cm either side of its grasp point along the bar; its grasp point is a 6 cm bar's
   axis, 3 cm in from the palm): along the bar toward the pan, the outer finger in from the tip by
   about half its reach (hand model: the grasp point 6-7 cm from the tip; nearer it slipped: Common
   failures; much deeper untested), the inner one short of the bar's end at the pan; height: the
   palm a few mm over the bar's top where the hand closes (the pairs' line there), so the grasp
   point 3 cm under that top less those few mm. Straight down to it, then gripper('right', 'close')
   (L0-V2 r3, 6/6; probe L0, L1; 11/11 held through the toss).
4. Lift in two moves, without grip=: a small rise, a short wait, then a larger rise; then wait till
   the pan and the food are still in the head picture. The pan comes up, its far side a little up
   (L0-V2 r3; probe L0, L1).
5. Then down a little, turning the roll a little toward the far side down (the pan then tilts a few
   degrees), wait till it is still; keep the arm otherwise where the lift left it (L0-V2 r3, 6/6;
   probe L0, L1; 10/10 held).
6. The toss, one goto: straight up by about twice the hand's rise in Flow 4 (its move results), in
   one fast move, the roll turned back through level (-90) and past it by Flow 5's turn plus a third
   (from -75: -110), so the far side turns up; it stops hard, the far side up to 36-38 degrees; the
   rim reached 3.1-3.3 m/s, the food flew 40-60 cm over the rim (L0-V2 r3, 6/6; probe L0, L1; 7/7).
   In the same cell robot.look(): its picture is from the toss's end (a look uses no steps).
7. In that picture:
   - the food leaves the pan over its rim (L0-V2 r3, 6/6): call finish next, the pan still in the
     hand; do not wait, move down or flick again first (probe L0, L1; 4/4);
   - the food still in the pan, below its rim (not seen so far): back to Flow 5's pose in one goto
     (tipped no further: below), wait till still, Flow 6 once more and look again (untested);
   - the pan out of the hand: do not grasp it again (below); call finish.
   (The look: untested as written.)
## Verified parameters
- The handle: a dark round bar; Flow 1's pairs give both its ends (L0, L1 r1-r3; V1, V2 and r3).
## Common failures and fixes
- The outer finger near the tip: the pan fell out on the lift (probe L0; 0/2), or any move down
  after the lift let it swing onto the stove (probe L0; 3/3 lost); well in, the palm just over the
  bar's top, held (L0-V2 r3; probe L0, L1; 11/11). Shallow grasps, the grasp point too little under
  the bar's top, slipped.
- Turned past level by much more than Flow 5's turn plus a third, the pan stood steep, far side up,
  and the food slid out (probe L0, L1; 0/2); turned too little, the toss threw little (probe L0,
  L1). Strokes as long as a dry run allowed, the roll turned farther still, left the food in the
  pan.
- Slower flicks (rim 1.2-1.6 m/s: the left hand, V2's moves with the right) left the food in the pan
  (V2 t9-t11; probe L1; 0/2). Use one fast straight goto.
- Waits and two more flicks after the first (L0, V2 r3; 3/3) threw only the little food still in the
  pan; their further tipping let the pan sink toward the stove, once onto it (V2 r3). Finish after a
  flick whose look shows the food leaving the pan (Flow 7).
- After the lift a move 6 cm forward and 7 cm up turned the pan down in the hand (V1 t7); grip= on
  a move after the close dropped the pan, and a tipped pan was not grasped again (L0, L1 r2; 0/3).
## Final checks
- Before closing: the bar under the palm between the open fingers; after the lift: the pan up off
  the stove, the food in it; head pictures (L1 r2 t6, V1 t3, t5; L0-V2 r3).
- The look after the flick: the food in the air or out of the pan, over its near rim (L0-V2 r3;
  6/6): finish then, without a wait or a second flick; the food still in the pan: Flow 7's second
  toss.
