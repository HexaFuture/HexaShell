# match_and_pick_from_conveyor
## Task
- The instruction: pick up any red box from the conveyor belt, move to the shelf nearest to its
  initial position, and place the same box on the third shelf from the bottom.
## Flow
1. Reply 1, one cell: t0 = time.time(); measure('conveyor belt'): top, middle. Left hand open,
   level, turned a little across the belt, contact=True, just beyond the belt's middle, low over its
   top (the fingers below a box's measured height), a little left of the robot's middle: a fence
   (probe L0, L5 r13; 24/24). Boxes riding left stop against its right side, one behind another.
   Riding right: mirror (untested).
2. Reply 2 is ONE loop cell; track time from t0. Right hand open, pitch 90, yaw 90, over the belt's
   near half just right of the fence, well above the boxes (dry run). Every few seconds: find 'box'
   in the head and right wrist pictures, measure each mask, keep those lying on the belt: on_z above
   the belt's top by less than their own measured height (this filter untested as written). Red
   share of a mask: pixels whose red clearly leads their green; a box with such pixels in any of its
   masks over two looks is red; the other boxes showed none (probe L0, L5 r13; 13 reds, 27 others).
3. The spot is this episode's: the centre of the first box that lies in about the same place in two
   looks right of the left hand, the head of the queue. Not the left fingers: they read as a flat
   box about 2 mm tall, over half on the robot (probe L0, L5 r13). A red at the spot, still in two
   looks: right hand above it, same yaw; down, contact=True, toward a grasp point a little under its
   top. Stopped well above that: up a little, find 'box' in the right wrist picture, measure, over
   the nearest centre, down again (probe L0 r13; 1 of 3). Close; left hand up, clear of the boxes;
   lift clear (V6 r13; probe L0 r13; reds there held 5 of 7, 6.5-6.9 cm).
4. Not red, or red elsewhere: flush. Left hand up, clear of the boxes, wait a few seconds while they
   ride on, back, contact=True; stopped high (a box under it): up again, a moment, down again (probe
   L0, L5 r13; 5 of 6). A box lay at the spot 31-83 s later (probe L0, L5 r13; 20/20), after 200 s
   at times the same one.
5. Carry: left hand up; right hand up well above the belt, in close to the body on its right; then
   left home (probe L0, L5 r13; 8/8; left home first pushed the right hand, 2/3).
6. back off a little; stand upright and raised; head(0, 0); turn by quarters to look round, each
   time find 'shelf' (head), to_world 3 points along each long, thin mask: a board's front edge.
   Goal: the shelf nearest where the red was taken; note its boards' heights (probe L0 r13; 5/5).
7. Turn back the short way. In legs no longer than one drive allows: forward to short of its front,
   as near as the placing of step 8 needs (dry run), sideways to its middle (probe L0 r13; 2 legs;
   5/5 at the shelf). After each leg find a board's front edge again as in step 6 and drive the next
   leg by that reading only; none seen (near the shelf the head may miss it), or one far off the leg
   just driven: tip the head down or turn it, look and measure again before moving on (untested as
   written).
8. body leaned a little, at about the third board's height; right hand pitch 45, yaw 90, a little
   right of the robot's middle (dry runs). The box hangs below the grasp point by h = the grasp
   point's height at the close less the belt's top. Grasp point outside the board's front edge by a
   little more than half the box's measured size along the reach, the box's bottom (grasp point - h)
   a few cm above the board; in till the whole box is over the board (more than half its size past
   the front, deeper if dry runs allow), its bottom still clear; down, contact=True, till the box
   meets the board; open; back and up, clear (probe L0 r13; 2/2; places from the box untested as
   written).
## Verified parameters
- Pointing down, the right hand reached 0.72 m ahead, not 0.75 m (probe L0, L5 r13); opened to 0.75
  (7.1 cm) instead of fully, it stopped 53-68 mm short (probe L0, L5 r13; 0/4).
## Common failures and fixes
- A fence over the belt's far edge was refused, 9-11 cm beyond reach (V1, V6, L0, L5 r13; 6/6).
- Downs off the spot, at yaw 90 or 180, stopped 35-68 mm short or closed empty (V1, L0, L5 r13;
  probe L0, L5 r13; 0/29): a red 2.7 cm off it lay beside the left forearm and the down stopped
  41 mm short (probe L0 r13); the left hand slid back dragged a red along (probe L5 r13; 2/2).
- Reds at the spot showed only a small red share in single masks under the left arm, and some were
  passed by (L0 t3 r13; probe L0 r13). A box under the fence's fingers rose "holding" but stayed (L0
  t36 r13).
- Head turns, 180-degree turns and 1.4-1.5 m blind legs used up the way to the shelf (V6 r13).
## Final checks
- "holding" 6-7.5 cm, red seen before the take; 5.6 cm after a short down slipped out on the carry;
  "closed fully" later: place anyway (probe L0 r13).
