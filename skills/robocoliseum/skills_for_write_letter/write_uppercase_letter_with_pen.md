# write_uppercase_letter_with_pen
## Task
- The instruction: trace the gray uppercase letter with a pen.
## Flow
1. Park the camera hand (this robot's note) and leave it there; pick and lift the pen (this
   robot's note) (L0, V1, L5, V6 r8; probe L0, V1, L5 r9).
2. Measure the pen: pen-thin, its top within 1-2 mm, is the pen alone (agilex V1, V6, g1 r8); a
   block several times wider, top 2-5 mm low, is the pen with its holder: on g1 measure again
   by words or the Thing itself, on g2op pick anyway (g1, g2op L0, V1, L5, V6 r8 8/8 each).
3. Measure the paper: its centre height is the surface (probe L0, V1, L5 r9; 0.2-1.1 mm above it).
4. Letter from the parked wrist view: click each stroke's ends, follow the middle of the gray
   band, fit straight pieces meeting at the corners; to_world on the plane at the surface height
   (probe L0, L5 r6, r9). B: fit the stem and the three bars as lines, their crossings are the
   corners; take 5-6 points on the middle of each bowl's band (probe V1 r9).
5. On g2op use the g2op note from here through the last lift, including its stroke paths,
   paired nib check and ink corrections. Skip the rest of steps 5-8 and use the g2op branch
   of Final checks. There is no separate test mark on g2op (T2-T4, T7-T9 12-22, untested as written).
   On agilex, arx and g1 plan one continuous path unless the robot note calls for lifts
   (probe L0, L5 r7, r9). For A, go from the left foot
   up to the apex, down the right leg to the bar, along the bar, one move back along it, then the
   rest of the right leg. T: along the bar, one move back to its middle, down the stem. B, nothing
   drawn twice: from the stem's middle up the stem, along the top bar, round the upper bowl to
   where the bowls meet, along the middle bar to the stem, down the stem, along the bottom bar,
   round the lower bowl to where the bowls meet (probe V1 r9; g1 V1 r8). Robot notes may add lifts.
6. Points: every end and corner; straight pieces as this robot's note says. Each bowl is a
   half-ellipse, its ends on the two bars' lines, its depth fitted to the band points; trace it
   as 5 chords at equal angles, the 4 inner points moved outward by half the gap between a
   chord's middle and the half-ellipse, so the chords cross the curve (probe V1 r9).
7. On agilex, arx and g1 measure the tip offset after each grasp at the hover over the
   sheet: to_world on the 3 points farthest down the pen in the parked wrist's picture (and the
   holding wrist's, if it sees the tip); offset = that tip minus the hand's .at (untested as
   written). Where this robot's note says so, the writing height comes from ink instead: on g1 and
   arx that offset's height was 2.3-3.3 mm off the probes' (the tip lower than planned; once 1.1 mm
   the other way), and traces so pressed and left thin, broken ink (g1, arx test runs 12-07). The
   staircase (untested): from 12 mm over its start, one goto through its points, contact=True, at
   the writing angles and speed, along the first stroke, ending 3 mm before its far end: three
   treads of 4 mm, the first with the tip 7 mm above the surface by that offset, each next 0.5 mm
   lower; lift and look as for this robot's tip mark. No tread inked end to end: the same again over
   the same stretch, its first tread 0.5 mm below the last one's; read only the ink new since the
   last look. The writing height, by the same offset, is the highest tread inked end to end, less
   0.5 mm; if the very first tread inked, start again 3 mm higher. With the staircase, keep that
   height to the end: the tip mark and the aiming back move the tip across and along only. Then
   this robot's tip mark, made at the first point from 12 mm above it, then back down at the first
   point (this robot's note) and trace from there (probe L0, V1, L5 r9).
8. On agilex, arx and g1 trace with one goto per point, path='line', contact=True,
   the same angles and height, each target aimed
   back by the mean miss so far; speed= (m/s, the grasp point's pace, one move) on moves along the
   paper as this robot's note says, not down, up or in the air. After the last point lift and
   look as after this robot's tip mark, then finish (untested); never lower the tip again or
   redraw (probe L0, V1, L5 r9; arx L0 r6).
## Verified parameters
- The B in 15-20 moves along the paper, 16-26 motions after the pick: it succeeded 7 of 9 on agilex,
  arx and g1, 1 of 2 on g2op (probe V1 r9).
- The A in 9 moves along the paper and the T in 5, 10-15 motions after the pick: on agilex, arx
  and g1 the A succeeded 6/6 and the T 7 of 8; on g2op 1 of 7 and 2 of 7 (probe L0, L5 r9).
## Common failures and fixes
- The B with the middle bar drawn twice, some with 8-10 mm chords on the bars too, took 32-44
  motions after the pick and failed 5 of 9, the ink 1-1.4 mm off after the tip mark (V1, V6 r8).
- A grasp from the pen-with-holder measure wrote nothing for 30 moves (g1 L0 r6, two runs).
- A misread tip mark put every stroke 1.4-3.5 mm off (probe V1, L5 r9): see this robot's note.
- A dry run said reachable, then the move was refused (g1 L5 t9, t13 r5): check each .at.
## Final checks
- All robots need a secure grip without a warning and a dry run of every planned path
  including any lifts. Check again after a new grasp or a change of aim (probe L0, L5 r6,
  g2op V6 r8, untested as written).
- On g2op check the same nib in both wrists and set the tool point at the hover. Use the
  first real stroke for the ink check. Skip the staircase and tip mark (g2op note).
- On agilex, arx and g1 see the tip mark before tracing and use the height check in the
  robot note (step 7).
