# deliver_tissues

## Judging
- Face the tray (the 'plate', two tissue boxes in it), approach, grip it with both arms, lift it a
  little, turn right, line up with the aisle exit, raise the waist and pass through the aisle.

## Flow
1. body(lean=0, height=1.15), hands 10 cm or more above the tray's top; then measure('plate'); drive
   forward by its distance less 0.75 m and sideways by its offset (probe L0, L5 r13; 19/19).
2. Fit its rim, not grip_yaw: to_world ~700 head-mask pixels, keep 1.2 cm or more above on_z and
   not above top; smallest rectangle: long side's angle, middle, size (probe L0, L5 r13; 29/30).
3. Take it as it lies, no squaring turn or slide: drive straight to put the fitted middle 0.70 m
   ahead, fit again; head outline lost: use the earlier fit moved by that drive (probe L0, L5 r13).
4. Hands on the two long walls: middle +- (half the fitted width - 0.5 cm) across the long side,
   each then moved along its wall, opposite ways, up to 8 cm toward the same distance ahead; 1.2 cm
   above the measured top; BOTH yaws = the long side's angle, pitch 75. Dry-run both; while the
   farther is out of reach, drive forward 4 cm. Open (grip=1), close both (probe L0, L5 r13; 4/4).
5. goto('both', by=(0, 0, 0.11)), measure: 11 cm up, as thin as before (level); drive(forward=-0.3);
   body(lean=0, height=1.30); turn right a quarter turn; head(pitch=25) (probe L0, L5 r13; 4/4).
6. The aisle: look; to_world down picture columns every 16 px: floor = points within 12 cm of it,
   furniture = higher, the held tray left out. Free columns nearest straight ahead (nothing within
   2.6 m) lie between the aisle's sides: slide to the middle of their inner edges, drive legs of at
   most 1 m to 0.3 m past the sides' far ends from this first scan (probe L0, L5 r13; out 10/10).
7. Stop there, keep holding, look once and wait: driving on, the tray hit things and fell (V1 t15,
   V6 t14, L0 r13 run 1 t29; probe L5 r13: later scans saw new furniture, drove into a table).

## Verified parameters
- Long walls: closed 3.6-4.3 cm, both held through the lift 4 of 5; 25 cm apart in depth, the near
  hand could not reach. Turned tray's ends: left closed 4.5-4.7 cm, slipped 5/5 (probe L0, L5 r13).

## Common failures and fixes
- grip_yaw was 10-61 degrees off the rim fit in 11 of 33 reads (probe L0, L5 r13): use the fit.
- A slide beside the table met something unseen: the base stopped short and turned 14-21 degrees,
  the reply said "as asked", the tray was knocked or missed (L0 r13 run 2 t5; probe L0 r13 2/2).
- Turning at shoulders 1.15 swept the tray into a chair back: tilted or fell (V1 t12, L0 r13 run 2
  t12, L5 r13 run 2 t14; probe L5 r13). At 1.22-1.30 turns held (V6, L5 r13 run 1; probe 12/13).
- Held-tray drive replies read 41 of 92 motions wrong (probe L0, L5 r13): go by the measured sides.
- Aisle sides measured 0.34-0.52 m apart: the tray was knocked off by leg 1 in 3 of 5; 0.80-1.03 m
  apart, 5/5 held (probe L0, L5 r13). Narrow: back 0.3 m, look again (untested).
- "slipped out", "Dropped" or "closed fully (empty)" while the other hand still held the tray up
  (probe L0, L5 r13; L0 r13 run 2 t9): measure the tray before any regrasp.

## Final checks
- After the lift and at the end: tray higher, as thin as before, held (probe L0, L5 r13).
