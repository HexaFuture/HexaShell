# g2op_crsemb_write_uppercase_letter_with_pen
- Turn the waist a little, right shoulder toward the paper (69/69), then park the left hand at pitch
  30 yaw -90 level with the sheet's centre, to its left and a little above it, so that the whole
  sheet shows in its wrist picture (look, and move it if not): its wrist camera saw the whole sheet
  at 0.88-0.97 mm per pixel (probe L0, V1, L5 r5, r6, r9, r10, r12).
- Pick from above, pitch 90 yaw 0: from well above the grasp point straight down to a few cm below
  the pen's top, above the holder's rim, close (a thin hold, 0.6-0.8 cm), lift clear of the holder,
  straight up (L0, V1, L5, V6 r8 8/8; probe L0, V1, L5 r9 15 of 16; probe L0, L5 r10 4/4; probe L0,
  V1, L5 r12 16/16; T2-T9 6.3 6/6). Once the close came up empty ("closed fully"): open, go back up
  and grasp again (probe L0 r9; untested). Every pen measure had its holder, top about 2 mm low
  (L0, V1, L5, V6 r6, r8).
- Follow shared steps 1-4, then use this note for steps 5-8 and the g2op branch of Final
  checks. Skip the staircase and the separate tip mark. Read ink on the first actual stroke
  (T2-T4, T7-T9 12-22, untested as written).
- After every grasp hover over the sheet. Click the same end of the nib in both wrists and
  use to_world(left_wrist, p, pair=(right_wrist, q)). If a view hides the nib or the pair
  warns, adjust the view and pair again before contact. Set robot.tool('right', xyz) from
  that pair. A single view returned the paper behind the nib (T8 t24 6.3n). A new grasp
  changes the offset (L0, V1, L5, V6 r8).
- Before contact check the grip for slip or a warning and dry-run every planned stroke and
  lift with tool=True. Recheck any changed path (T3, T7, T9 12-22, untested as written).
- Move that point (tool=True, contact=True) pointing straight down, pitch 90 yaw 0 (probe L0, V1,
  L5 r6, r7, r9, r10; T8 6.3n), at the paper's surface height (task note, step 3), from a little
  above the first point straight down, and keep that height to the end (T2, T8, T9 6.3n). Never
  aim lower mid-letter: 3 mm lower drew off the band (V1 run 2 t28-t29 r6; L0 run 3 t9 r11), and
  pressing lower did not help (T2 t39-t54, T3 t64 6.3n).
- Each stroke one goto through its points: its ends and corners, and on a curve points every few
  mm along the band's middle instead of chords, at an even pace (speed=0.06-0.09 in T2, T8, T9
  6.3n; 0.05 in the probes). The O went in 3 gotos with a read after each, a G's curve in one (T8
  t38-t50, T2 t34 6.3n). One point per goto with a look between drew jagged, stepped lines (T2-T9
  6.3).
- Where the next stroke starts away from the last one's end or would go back over it (a T's or
  I's stem from its bar's middle, an A's bar), lift a little, go over its start and straight down,
  in the same goto (T9 t43 6.3n). Going back along drawn ink drew it twice (T3 t45, T9 t37 6.3).
- Seeing the ink: keep the parked wrist's picture from before the first stroke (robot.image); the
  new ink is what has darkened since (T2 t46-t56 6.3n). The right_wrist picture shows the ink just
  behind the nib (T8 t39-t48 6.3n). From the left wrist at home, not parked, 6.3 could not tell its
  ink from the gray band and pressed lower (T3 t52-t64, T7 t46-t55 6.3n).
- The pen moves in its thin hold while it writes: over a letter the needed offset changed by
  0.5-5.2 mm (probe L0, L5 r10). So after each goto, the pen still down, read the new ink's middle
  across the band at several places; where it lies to one side along the whole piece, move every
  later point back by that miss (T8 t41-t49 6.3n). Go by the ink, not by a move's printed miss:
  in T8 6.3n moves printed 2 mm, and shifts under 1 mm kept the O on the band. A new aim after
  every point made the line wavy (T2-T9 6.3; L0 run 3 t12-t16, V1 runs 2-3, V6 runs 1, 3 r11).
- After the letter lift a little, then up and to the robot's right clear of the sheet, and look. A
  stroke lying to one side along its length: retrace it once with the same tool point and angles,
  every point moved by that miss (T2 t55-t56 6.3n). A gap where strokes meet: retrace that stroke
  once from its far end into the gap (T9 t50 6.3n). A retrace in place or pressed lower did not
  help (T2 t39-t54, T3 t64 6.3n); after a new tip reading or over jagged ink it drew a second line
  (T4 t45-t53, T3 t45, T7 t44-t50 6.3). Then finish.
