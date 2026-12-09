# clean_the_blackboard

## Task
- The instruction: pick up the eraser, turn around, move in front of the whiteboard and wipe off all
  the marks. L0 ended with one speck left; L5 and L15 spent ~160 motions and still left marks.

## Flow
1. measure('eraser') from the start pose: its top, size and grip_yaw on the desk (L0-L15).
2. Right hand at the pitch a refusal offers, over its middle, fingers across the narrow side, grasp
   point above the measured top as the task card says for a low object; close (about its narrow
   side, holding); lift clear of the desk (L0-L15; 4/4).
3. home, drive(turn=180) (the instruction), stand upright (lean=0), raised toward the writing's
   height. to_world on the board face by the writing: drive till a dry run of the pad on the board
   at the writing's right end passes, the board straight ahead, measuring after each (untested).
   Hand yaw 0, roll 0, tilted until the pad faces the board flat.
4. Map the writing: grid, to_world on its row ends. A stance reaches farther right than left, and
   less low down (L0-L15); dry-run a row's left end (L0 t10, L10).
5. Probe once at a written row: contact=True to a little past where the pad meets the face; where
   the hand stops is the wiping depth (L0-L15 t8-t9; 4/4).
6. A row is 3 motions, each contact=True: to the row's start just off the board at its height, in to
   the wiping depth, one sideways stroke past the row's far end. One row per line of writing mapped
   in step 4, at that line's measured height; a line taller than the eraser's measured long side
   (held long side up) takes rows half that side apart; only where writing is (L10 t11-t22: all
   wiped in 30 motions; L0 t12-t26: most of it in 45; rows so placed untested as written).
7. Once the stance's reach is clean: hand back off the board, drive left only so far that the
   writing left comes within the reach, look with grid, to_world it, wipe it (L0 t19, L5, L10).
8. Leftovers: to_world each mark and run one stroke through it (L10 t23-t24 finished).

## Verified parameters
- The eraser held long side up on the board; measure the writing, its rows and ends (L0-L15).

## Common failures and fixes
- Pressing ~2 cm deeper than the probed depth (L5 t23; L15 t22, t26) or stroking upward with the
  pad on the board (L5 t34, t56; L15 t23) stopped strokes 9-34 cm short, hand twisted 9-31°.
  Move between rows with the pad off the board; downward pressed strokes ran (L15 t51-t61).
- After such stalls the eraser sat tilted in the fingers (right_wrist showed its dark pad edge);
  full strokes wiped almost nothing, the hand tilted further they wiped again (L15 t35-t43; learn1
  L0 t44).
- Writing beyond the reach: L15 spent ~55 motions before driving left (L15 t9-t33); L5
  tried ~20 pitch, yaw and roll poses (~20 refused) for little in ~120 motions, never drove left
  again and ran out of time (L5 t20-t84). Wipe what a stance reaches once, then drive left.
- 'Dropped' and 'closed fully' after the probe were wrong: right_wrist showed it held (L10 t9-t11).
- Re-wiping whole areas for the last specks took ~55 motions and left one (L0 t30-t46).
- Swings and roll changes dropped the eraser to the floor (learn1 L5 t34, L10 t42).
- measure('eraser') from the wrist just above it found nothing (L0 t3; learn1 L0, L10, L15).

## Final checks
- After a stall: right_wrist shows only the eraser's grey back, no dark pad edge (L15 t22-t31).
- Before finish(): the head picture with grid shows no mark anywhere (L0 finished with one left).
