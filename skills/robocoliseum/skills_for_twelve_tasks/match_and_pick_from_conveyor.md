# match_and_pick_from_conveyor
## Task
- The instruction: pick up any red box from the conveyor belt, move to the shelf nearest to its
  initial position, and place the same box on the third shelf from the bottom.
## Flow
1. Measure the belt top and direction and identify a red box by its sides in the head
   or wrist view. Use measure and to_world for the centre, footprint and top. Confirm
   that it sits on the belt. Remember the pickup area for the shelf search. Track the
   same box across an actual motion or a short robot.wait with the base fixed. Use the
   displacement per executed simulation step. Do not use thinking time or two looks
   with no intervening steps to estimate speed (T4, T8, T9 12-22 without notes,
   untested as written).
2. With a clear moving red, first try an intercept. Choose whichever hand has a clear
   dry run. Hover above its lane with open pads across the narrower dimension. Remeasure.
   Predict its centre at arrival from its last centre plus displacement per step times
   the dry-run steps to descend. Dry-run the new target and check that the prediction
   still falls between the pads, with room for the fingers and the close. If the base
   moved, the box bumped a neighbour or the prediction is uncertain, measure again or
   use step 4 (T4 t11-t16, T8 t6-t9, T9 t5-t9 12-22 without notes, untested as written).
3. Descend toward the middle of the exposed sides with a near-vertical hand. Keep the
   fingers off the belt and neighbours. Check pad reach at the measured box width
   against the actual hand height. If the pads overlap both sides, close promptly
   and lift. If blocked above the sides, rise, remeasure and re-align before closing.
   An off-centre or shallow close can lose the box (T4 t10, T8 t16, T9 t14 12-22).
4. If a direct pick is unclear, use the free hand as a fence across the lane. Place it
   low enough to block a box, clear of the belt. Check that a red has actually stopped
   against it over a short motion, then take it as in step 3 and clear the fence for
   the lift (T2 t18, T3 t9, T7 t9 12-22). If a different box blocks it, raise the fence
   only until the obstruction clears and look again. If boxes slip under the hand,
   recheck the belt and the fingers, then return to step 1. Avoid repeated waits with
   the same obstruction (T4, T8, T9 12-22, untested as written).
5. Confirm the red box rose with the hand. Lift it above the belt and bring it close
   on the carrying side before moving the other hand home. In steps 6-8 keep the same
   carrying hand and check reach for that side (probe L0, L5 r13, T3, T7 12-22 without
   notes, untested as written).
6. Back off a little; stand upright and raised; head(0, 0); turn by quarters to look round, each
   time find 'shelf' (head), to_world 3 points along each long, thin mask: a board's front edge.
   Goal: the shelf nearest where the red was taken; note its boards' heights (probe L0 r13; 5/5; T7,
   T8 6.2).
7. Turn back the short way. In legs no longer than one drive allows: forward to short of its front,
   as near as the placing of step 8 needs (dry run), sideways to its middle (probe L0 r13; 5/5; T7,
   T8 6.2). After each leg find a board's front edge again as in step 6 and drive the next leg by
   it; none seen, or one far off: tip or turn the head and look again (untested as written).
8. Upright as in step 6 where dry runs reach over the third board, else body() toward its height;
   carrying hand pointing forward and down, angles by dry run (pitch 48-57 placed: T7, T8 6.2). The box
   can shift in the grip. At the placing angles use a side view and to_world to measure
   the current drop h from the grasp point to the bottom. If hidden, use the measured
   box dimensions and the observed grip and orientation. Recheck clearance as the box
   approaches the board (untested).
   Grasp point outside the board's front edge by a little more than half the box's measured size
   along the reach, the box's bottom (grasp point - h) a few cm above the board; in till the whole
   box is over the board (more than half its size past the front), its bottom still clear; down,
   contact=True, till the box meets the board; open; back and up, clear (probe L0 r13; 2/2; T7, T8
   6.2).
## Common failures and fixes
- A fence on top of a box can let others pass under it (T4 t19-t26 6.3). Check its
  actual height, lift to let that box clear and lower it into a visible gap.
- A queue can move the base relative to the belt (T2 t31-t32, T3 t23-t24 6.3).
  Remeasure the belt before reusing a pick or fence position.
- The fence can hide the red sides from one camera (L0 t3 r13). Use the other wrist or
  head to confirm colour and that the same box is still between the pads.
## Final checks
- Compare the close with the current box width and check that the red box rises with
  the hand. A thin close or an empty lift calls for a fresh look (T8 t16, T9 t14 12-22).
- After release check that the same red box rests on the third board from the bottom
  on the shelf nearest its initial position (T2, T3, T7 12-22, untested as written).
