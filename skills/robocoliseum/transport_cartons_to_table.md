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
3. To the cart (untested): back off clear of the shelf, stand up (lean=0); find 'cart' in the head
   picture (head yaw up to 44), else turn in place and look again; tip the head down, measure it at
   a pixel in its deck's middle. Go to its long side in legs, measuring it after each; to turn near
   it, turn pairs: for a way a ahead, b left, drive(a/2, b/2, turn=-90), drive(-b/2, a/2, turn=-90).
4. Stance: the deck's centre straight ahead, its long side facing you, as far off as the middle of
   the placing reach (Verified parameters); else drive sideways, then straight, to that, and measure
   again (L0-L15; 18/18). head(pitch=0).
5. body(lean=65), lowered till the head looks down at the deck; to_world on the deck's middle: its
   top, and on its far and near edges. Place each at pitch 80, yaw 0, its bottom a little above that
   top (the grasp point above it by the parcel's measured height less the grasp depth of step 2,
   plus a little); a pair side by side, one on each half of the deck, centres apart by more than the
   parcels' measured width; the first pair beyond the deck's centre, the second short of it, rows
   apart by more than the parcels' measured size along the reach, all inside the edges. Open only
   with the hand there; raise it clear; from the near places ahead and up, clear of the far pair
   (probe L0-L15; 67/67; places from the measured parcels untested as written).
6. Second trip: raise a low hand, stand part way up; to the shelf by the drives you made (as the
   replies read them) in reverse, measure the parcels again; pick; steps 3-5 (untested).
7. Cart: face its handle end, the top bar (to_world) within a dry-run grasp's reach, hands home.
   Grasp the bar each side of its middle, about shoulder-width apart, at pitch 90, yaw -90 left, 90
   right, from above straight down till the grasp point is at about the bar's middle height (its
   seen top less half its measured thickness) (probe L0-L15; 10/12 held). Find 'table' (head yaw up
   to 44): the sorting tables. Turn the cart toward them about its fixed wheels (far end) by small
   turns, each with the sideways move that keeps the far end in place (the turn in radians times the
   base's distance from the far end), until they lie ahead (probe L0-L15; 4/4); push in legs no
   longer than one drive allows, measuring them each time, till the cart's front is close to them;
   whites right, yellows left (untested).
## Verified parameters
- Lean 65: the head sees 0.63-1.45 m ahead; places 0.86-1.04 m ahead went, 0.76 not (probe L0-L15).
- Costs in steps: hands up 179, a pick 107-238, carry and step 4 643-792, lean and two places
  346-427, back to the next pick 613-703, a second trip 1811-2154 (probe L0-L15).
## Common failures and fixes
- Left yaw +17 to +40, right -10 to -21: no straight line at pitch 45; ten turns lost on retries
  (V1 t23, V6 t2-t10, V16 t3; probe L0, L10, L15). Right +70 to +79 took pitch 30 (probe L0, L10).
- A swing lift with a parcel held dropped it (V1 t26); opening after a refused place dropped them
  off the deck (probe L0, L5). Lift straight; keep holding.
- One drive moving and turning 0.3-0.6 m from the cart pushed it (probe L0, L5, L10; 3/3); a turn
  of 180 in place close to it moved or lost it (probe L0, L10, L15; 3/3). Use turn pairs.
- Ways back driven without looking got stuck, lost or in the next aisle (V6 t32, V11, V16 t18).
- A measure under a raised hand read the hand, 0.47 m up (probe L0-L15; 14/15): move it aside.
## Final checks
- Each parcel lies released on the deck before that hand leaves; after each rise and drive the
  cart stands level on its wheels where it was (V1 t17-t20; probe L0-L15).
