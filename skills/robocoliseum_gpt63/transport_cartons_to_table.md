# transport_cartons_to_table
## Task
- The instruction: place all four parcels on the cart, one in each hand at a time; push the loaded
  cart in front of the sorting tables; yellow parcels on the left tables, white on the right.
## Flow
1. Find the parcels in the head picture; measure each at a head pixel. Raise both hands: pitch 45,
   ahead and a little out, clear above the parcels' tops, path='swing' (V1-V16 sk; probe L0-L15).
2. Per pick drive so the parcel lies ahead on that hand's side, where a dry run of the grasp passes.
   Of grip_yaw and grip_yaw +-90 the left hand takes the one in -90..0, the right the one in 0..90.
   Dry-run the straight move to above the grasp point at pitch 45, else 30; go, then straight down
   till the grasp point is a little below the top, the pads on its upper part; close; lift clear,
   less if refused (probe L0-L15; 66/66 held).
3. To the cart: back straight off till both hands, parcels too, are out from over the shelf (grasp
   points short of its measured front edge); turning with a hand over it caught the shelf and the
   parcel fell (T3 t15 6.3). body(lean=0). From where you now stand find 'cart' in the head picture
   (head yaw up to 44, else turn in place) and measure its deck; plan the drives from this, not from
   earlier pictures (T2 t8 6.3: one drive from the shelf aimed at the stance tilted the cart). Go to
   its long side in legs, clear of its handle end, the base no nearer than in step 4, measuring it
   after each; the last may go forward and end turned to face the deck (T4, T7, T8, T9 6.3; T2, T3
   6.2; 12/12).
4. Face the centre of the long side. With the cart and deck edges measured, dry-run
   the near and far placement paths from the intended lean. If either is out of reach,
   rise clear, adjust the base in a straight line and measure again. Keep clearance for
   the base, arms and parcels (L0-L15, T7, T8 12-22, untested as written).
5. body(lean=65), lowered till the head looks down at the deck; to_world on the deck's middle: its
   top, and on its far and near edges. Place each at pitch 80, yaw 0 (or as held: T4, T7, T8, T9
   6.3; 16/16), its bottom a little above that top (the grasp point above it by the parcel's
   measured height less the grasp depth of step 2, plus a little); a pair side by side, one on each
   half of the deck, centres apart by more than the parcels' measured width; the first pair beyond
   the deck's centre, the second short of it, rows apart by more than the parcels' measured size
   along the reach, all inside the edges. Open only with the hand there; raise it clear; from the
   near places ahead and up, clear of the far pair (probe L0-L15; 67/67). Stand up in two body()
   calls, part way, then up (6/6: T4 t46, T7 t41 6.3; T2 t14, t27, T7 t14, t31 6.2); one call from
   the lean tipped the cart (T8 t57 6.3; L10 t15; 2/4).
6. Second trip: to the shelf by the drives you made (as the replies read them) in reverse, measure
   the parcels again; pick; steps 3-5 (four on the deck: T4, T7, T8, T9 6.3; T2, T3, T7 6.2).
7. Cart: face its handle end, the top bar (to_world) within a dry-run grasp's reach, hands home.
   Grasp the bar each side of its middle, about shoulder-width apart, at pitch 90, yaw -90 left, 90
   right, from above straight down till the grasp point is at about the bar's middle height (its
   seen top less half its measured thickness) (probe L0-L15; 10/12 held; 6/6 T4, T7, T9 6.3, T2, T3,
   T7 6.2). Find 'table' (head yaw up to 44): the sorting tables. Turn the cart toward them about
   its fixed wheels (far end) by small turns, each with the sideways move that keeps the far end in
   place (the turn in radians times the base's distance from the far end), until they lie ahead
   (probe L0-L15; 4/4); push in legs no longer than one drive allows, measuring the tables after
   each, till the cart's front is close to them, midway between the left and right ones (T7 t54-t65
   6.3; T2, T3, T7 6.2). Pushing, replies often read no motion (the cart fills the head picture: T4
   t56, T7 t59, T9 t61-t64 6.3). Hold the bar till there, whatever shifts on the deck: letting go on
   the way to set a parcel right tipped the cart over (T4 t63, T9 t76 6.3).
8. There open, raise the hands, look: the cart often went over, the parcels to the floor (T7 t67
   6.3, T2 t44 6.2; stood T3 t35, T7 t48 6.2). Leave a fallen cart; take each parcel from where it
   lies: the deck from its long side as in step 5 (T7 t49-t54 6.2), the floor in the floor crouch
   (T7 t74-t81 6.3; T2 t50, T3 t41 6.2). Yellows on the left tables, whites on the right, a
   same-colour pair together on one table (T3 t61, T7 t58 6.2): its near edge a short way ahead,
   each placed as on the deck onto its measured top, pitch 65-90 (T7 t89-t117 6.3; T2, T3, T7 6.2;
   4/4 each).
## Common failures and fixes
- A straight approach can be refused at some grasp angles. Check reach before the pick
  and adjust the stance or pitch while clear (V1 t23, V6 t2-t10, V16 t3, probe L0,
  L10, L15, T8 t28-t33 6.3).
- A swing lift with a parcel held dropped it (V1 t26); opening after a refused place dropped them
  off the deck (probe L0, L5). Lift straight; keep holding.
- Turning close to the cart can push or tip it even in place. Check the swept path
  against the current cart edges. Back clear before a large turn (probe L0, L5, L10,
  T2 t8, T3 t35 6.3, untested as written).
- Ways back driven without looking got stuck, lost or in the next aisle (V6 t32, V11, V16 t18).
## Final checks
- Each parcel lies released on the deck before that hand leaves; after each rise and drive the cart
  stands level on its wheels where it was, the deck's corners at the height first measured (V1
  t17-t20; probe L0-L15; T2 t9-t11 6.3: the corners read higher than first measured; it drove on and
  the cart overturned).
- At the tables check each parcel after release. Confirm both yellow parcels rest on
  the left tables and both white ones on the right. Report any still on the cart or
  floor (T7, T8 12-22, untested as written).
