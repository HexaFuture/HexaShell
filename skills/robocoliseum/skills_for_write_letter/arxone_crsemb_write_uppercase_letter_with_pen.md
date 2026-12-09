# arxone_crsemb_write_uppercase_letter_with_pen
- Before the pick, park the left hand at pitch 20 yaw -60 toward the robot from the sheet's centre,
  to its left and above it, so that the whole sheet shows in its wrist picture (look, and move it if
  not): its wrist camera saw the whole sheet at 0.6-0.75 mm per pixel (L0, V1, L5, V6 r6 8/8; probe
  L0, L5 r6 12/12; probe L0, V1, L5 r9).
- Pick (L0, V1, L5, V6 r6, r8 16/16; probe L0, V1, L5 r9 7/7): hand level, pitch 0 yaw 0, some cm
  behind the grasp point, straight in to a few cm below the pen's top, above the holder's rim,
  close, lift clear of the holder, straight up.
- Grasp point, from this episode's measure: the head's depth picture shows only the pen's near side,
  so the measured centre lies short of the pen's axis along the head camera's view. Move it away from
  the head camera along the level part of its looking direction (robot.camera('head') prints it; it is
  minus the third column of .rotation), by a third of the pen's measured width. Moved so, closes read
  1.0-1.1 cm (L0, V1, L5, V6 r15 8/8, r16 8/8, r17 7/8). Grasped at the measured centre itself,
  1.2-1.3 cm and the pen sat differently (L0, V1, L5, V6 r6); moved along the level line from the
  camera to the pen instead, which also shifts it about 2 mm sideways, 1.2 cm (L0, V1, L5, V6 r14
  8/8).
- Write at pitch 20 yaw 0 (probe L0, L5 r5, r6, r9), the tip's first offset from the grasp point
  measured, then the writing height from ink, the staircase at speed=0.05 (task note, step 7;
  untested). Moves on the paper ended 1.0-2.1 mm below the command (probe L0, V1, L5 r6, r9): the
  staircase, drawn the same way, takes that in; never aim the height back.
- Tip check, a 4 mm tick (5 moves): hover 12 mm over the first point, straight down to the
  writing height, 4 mm along the first stroke, lift straight up 6 cm, look; new offset across and
  along = the tick's middle minus the mean .at of its two moves, the height kept; go back down at
  the first point. It read 0.2-1.1 mm in probes (probe L0, V1, L5 r6, r9) and moved the offset
  1.75-2.5 mm to the robot's left in every model run (L0, V1, L5, V6 r8 8/8). A tick seen 0.3 mm
  long came before a bare A (probe L0 r6).
- Without a check the A succeeded 2/2 in 23 moves and the T 2/2 in 18 when the grasp sat where the
  probes' grasp sat (probe L0, L5 r6); a grasp 1-1.5 mm from it moved the ink 1.0-1.4 mm to one
  side, left gaps, and the A failed (probe L0 r6). Keep the check.
- Each move stopped 0.7-0.8 mm to the robot's left of its target (probe L0, L5 r5, r6): aim each
  later target back by the mean miss so far (probe L0, L5 r6, r9).
- A and T: speed=0.05 in moves of up to 30 mm, 74-90 steps each: the A succeeded 2/2 in 13 motions
  after the pick and the T 2/2 in 11 (probe L0, L5 r9; r7 too). The T's bar and stem as one move
  each left no ink 5-25 mm into both and failed (probe L5 r7).
- B: stem and bars in moves of 18-20 mm, 5 chords of 13-15 mm per bowl, 20 moves, speed=0.07:
  36-49 steps a move; it succeeded in 24 motions after the pick (probe V1 r9 1/1). At 0.05, 44-63
  steps a move, it succeeded too but took far longer (probe V1 r9 2/2).
- B points from this view sat 0.1-0.3 mm off the band's middle (probe V1 r9 3/3); the bowls' ink
  lay near the band in every model run (V1, V6 r8).
- Without speed: 9-11 mm apart, 14-16 steps each; 12-30 mm moves and an 85 mm leg fell short
  (probe L0, L5 r6).
- After a first trace, lowering the tip 1-3 mm drew beside the band (L0 t14-t16, V6
  t12-t14 r6); new tip readings from one picture moved the offset 4-10 cm (L0 t21, V1 t20 r6).
