# match_and_pick_from_conveyor
## Task
- The instruction: pick up any red box from the conveyor belt, move to the shelf nearest to its
  initial position, and place the same box on the third shelf from the bottom.
## Flow
1. Reply 1, one cell: t0 = time.time(); measure('conveyor belt'): top, middle. Left hand open, pitch
   0, yaw -20, contact=True, 5.5 cm beyond the middle, 6.5 cm above the top, 6 cm left of the
   robot's middle: a fence (probe L0, L5 r13; 24/24). Boxes riding left stop against its right
   side, one behind another. Riding right: mirror (untested).
2. Reply 2 is ONE loop cell; track time from t0. Right hand open, pitch 90, yaw 90, 11 cm nearer
   than the belt's middle, 12 cm right of the robot's middle, 22 cm above the belt top (dry run).
   Every 8 s: wait(1); find 'box' in the head and right wrist pictures, measure each mask, keep
   those lying on the belt: on_z above the belt's top by less than their own measured height (this
   filter untested as written). Red share of a mask: pixels with R > 1.5 G and B > 0.8 G; a box
   with 2 % or more in any of its masks over two looks is red (probe L0, L5 r13; 13 reds 2-26 %, 27
   others 0 %).
3. The spot is this episode's: the centre of the first box that lies in the same place (within
   1.5 cm) in two looks right of the left hand, the head of the queue. Not the left fingers: they
   read as a flat box about 2 mm tall, over half on the robot (probe L0, L5 r13). A red at the spot
   (within 2.5 cm of it), still in two looks: right hand 9 cm above the point 2 cm under its top,
   same yaw; down, contact=True. Stopped over 2.5 cm high: up 4 cm, find 'box' in the right wrist
   picture, measure, over the nearest centre, down again (probe L0 r13; 1 of 3). Close; left hand
   up 12 cm; lift 8 cm (V6 r13; probe L0 r13; reds there held 5 of 7, 6.5-6.9 cm).
4. Not red, or red elsewhere: flush. Left hand up 12 cm, time.sleep(3), back, contact=True; over 8
   mm high (a box under it): up 10 cm, 1.5 s, down again (probe L0, L5 r13; 5 of 6). A box lay at
   the spot 31-83 s later (probe L0, L5 r13; 20/20), after 200 s at times the same one.
5. Carry: left hand up 15 cm; right hand up to 32 cm above the belt top, in to 0.45 m ahead, 0.22 m
   right; then left home (probe L0, L5 r13; 8/8; left home first pushed the right hand, 2/3).
6. drive(forward=-0.30); body(lean=5, height=1.27); head(0, 0); turn 90 three times, each time find
   'shelf' (head), to_world 3 points along each long, thin mask: a board's front edge. Goal: the
   shelf nearest where the red was taken; note its boards' heights (probe L0 r13; 5/5).
7. Turn back the short way. Legs of at most 1.45 m: forward to 0.58 m short of its front, sideways
   to its middle (probe L0 r13; 2 legs; 5/5 at the shelf). After each leg find a board's front edge
   again as in step 6 and drive the next leg by that reading only; none seen (near the shelf the
   head may miss it), or one far off the leg just driven: tip the head down or turn it, look and
   measure again before moving on (untested as written).
8. body(lean=20, height=third board's top + 0.05); right hand pitch 45, yaw 90, 12 cm right of the
   robot's middle (dry runs). The box hangs below the grasp point by h = the grasp point's height
   at the close less the belt's top. Grasp point outside the board's front edge by a little more
   than half the box's measured size along the reach, the box's bottom (grasp point - h) a few cm
   above the board; in till the whole box is over the board (more than half its size past the
   front, deeper if dry runs allow), its bottom still clear; down, contact=True, till the box meets
   the board; open; back 12 cm, up 6 cm (probe L0 r13; 2/2; places from the box untested as
   written).
## Verified parameters
- Pointing down, the right hand reached 0.72 m ahead, not 0.75 m (probe L0, L5 r13); opened to 0.75
  (7.1 cm) instead of fully, it stopped 53-68 mm short (probe L0, L5 r13; 0/4).
## Common failures and fixes
- A fence over the belt's far edge was refused, 9-11 cm beyond reach (V1, V6, L0, L5 r13; 6/6).
- Downs off the spot, at yaw 90 or 180, stopped 35-68 mm short or closed empty (V1, L0, L5 r13;
  probe L0, L5 r13; 0/29): a red 2.7 cm off it lay beside the left forearm and the down stopped
  41 mm short (probe L0 r13); the left hand slid back dragged a red along (probe L5 r13; 2/2).
- Reds at the spot read 2-13 % in single masks under the left arm; at 10 % they were passed by (L0
  t3 r13; probe L0 r13). A box under the fence's fingers rose "holding" but stayed (L0 t36 r13).
- Head turns, 180-degree turns and 1.4-1.5 m blind legs used up the way to the shelf (V6 r13).
## Final checks
- "holding" 6-7.5 cm, red seen before the take; 5.6 cm after a short down slipped out on the carry;
  "closed fully" later: place anyway (probe L0 r13).
