# deliver_tissues

## Task
- Face the tray (the 'plate', two tissue boxes in it), approach, grip it with both arms, lift it a
  little, turn right, line up with the aisle exit, raise the waist and pass through the aisle.

## Flow
1. body(lean=0), hands clear above the tray's top; then measure('plate'); drive forward till a dry
   run of a hand on the tray's near wall passes, and sideways by its offset (probe L0, L5 r13;
   19/19).
2. Fit its rim, not grip_yaw: to_world many head-mask pixels, keep those clearly above on_z and not
   above top; smallest rectangle: long side's angle, middle, size (probe L0, L5 r13; 29/30).
3. Take it as it lies, no squaring turn or slide: drive straight till both hands' places (step 4)
   pass dry runs, fit again (probe L0, L5 r13). Head outline lost: tip the head further down or back
   off a little, look and fit again; place the hands only by a fit from the latest picture
   (untested).
4. Hands on the two long walls: each on its wall's top edge - middle +- half the fitted width across
   the long side, moved in to the middle of the wall there (to_world on its outer and inner edge) -
   then along its wall, opposite ways, toward the same distance ahead, staying in the wall's middle
   half (at most a quarter of the fitted length from the middle); above the wall's measured top as
   the task card says for a low object; BOTH yaws = the long side's angle, pitch 75. Dry-run both;
   while the farther is out of reach, drive forward a little. Open (grip=1), close both (probe L0,
   L5 r13; 4/4; the places on the walls untested as written).
5. lift it a little with goto('both', by=...), as the instruction says, measure: up by that, as thin
   as before (level); drive back a few tenths of a metre; raise the body (lean=0); turn right, as
   the instruction says; tip the head down to the floor ahead (probe L0, L5 r13; 4/4).
6. The aisle: look; to_world down picture columns: floor = points near its height, furniture =
   higher, the held tray left out. Free columns nearest straight ahead (free far ahead) lie between
   the aisle's sides: slide to the middle of their inner edges, drive short legs to a few tenths of
   a metre past the sides' far ends from this first scan, and look before each leg: furniture now
   within the leg ends the drive there (probe L0, L5 r13; out 10/10; the look before each leg:
   untested).
7. Stop there, keep holding, look once and wait: driving on, the tray hit things and fell (V1 t15,
   V6 t14, L0 r13 run 1 t29; probe L5 r13: later scans saw new furniture, drove into a table).

## Verified parameters
- Long walls: closed 3.6-4.3 cm, both held through the lift 4 of 5; 25 cm apart in depth, the near
  hand could not reach. Turned tray's ends: left closed 4.5-4.7 cm, slipped 5/5 (probe L0, L5 r13).

## Common failures and fixes
- grip_yaw was 10-61 degrees off the rim fit in 11 of 33 reads (probe L0, L5 r13): use the fit.
- A slide beside the table met something unseen: the base stopped short and turned 14-21 degrees,
  the reply said "as asked", the tray was knocked or missed (L0 r13 run 2 t5; probe L0 r13 2/2).
- Turning with the body low swept the tray into a chair back: tilted or fell (V1 t12, L0 r13 run 2
  t12, L5 r13 run 2 t14; probe L5 r13). Raised, turns held (V6, L5 r13 run 1; probe 12/13).
- Held-tray drive replies read 41 of 92 motions wrong (probe L0, L5 r13): go by the measured sides.
- Aisle sides measured 0.34-0.52 m apart: the tray was knocked off by leg 1 in 3 of 5; 0.80-1.03 m
  apart, 5/5 held (probe L0, L5 r13). Narrow: back off a little, look again (untested).
- "slipped out", "Dropped" or "closed fully (empty)" while the other hand still held the tray up
  (probe L0, L5 r13; L0 r13 run 2 t9): measure the tray before any regrasp.

## Final checks
- After the lift and at the end: tray higher, as thin as before, held (probe L0, L5 r13).
