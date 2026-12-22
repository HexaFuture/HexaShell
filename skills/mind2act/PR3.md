# PR3

## Flow (r4: all six used these steps, 19-26 replies)
1. Grip the lying marker from straight above (pitch 90). If the close reads clearly narrower than the marker's measured width, the fingers are not across its widest part: open and grip again before lifting, a little higher rather than lower (r2 m2 t3 kept shifting all episode; r4 m1 t4-t7: a narrow close lifted anyway shifted, a lower regrip shifted again, a higher one read the full width and held to the end; single episode). Lift, turn to pitch 0: it hangs tip down. Keep that angle while you hold it: turning to pitch 90 with the marker in the fingers dropped it (r2 m2 t34).
2. Hold the other arm's wrist camera straight down over the paper, the whole line in view. In `robot.image(cam)` take the line's centre in every pixel column and map each with `robot.to_world(cam, (x, y), z=paper_z)` (h2 t11-t12). Fitted lines put ink off the line (e1 t20 straight, h1 t19 sine).
3. Raise the camera arm and move it to its own side before the marker arm comes near it; plan the marker arm's path for the hanging marker, not only the grasp point (r2 e2 t11: the marker hit the low camera arm and fell off the table; in r4 all six moved it away first and nothing touched).
4. Triangulate the tip from two wrist pictures taken from different poses; keep tip minus grasp point. Draw the planned points, both ends included, on a straight-down picture with `robot.look(cam, marks=[('world', xyz, label), ...])` before any ink (r2 h1 t10, r2 h2 t22).
5. Go through points about 5 mm apart minus that offset, tip 0-2 mm below the paper height (r2 e1, r2 m1), `contact=True, gentle=True`, the whole line in one or two cells. Then look for gaps near the ends and retrace them (r2 h2 t38); r4 e2 t24 retraced the whole line in reverse, a little deeper (single episode).

## Checks
- In the tracing loop, break at the first sign the hold changed:
  `if m.dropped or any('shifted' in n for n in m.notes): break`
  Then lift, lay the marker flat on the table, grip it again from above, triangulate the tip again and go on from where the ink stops. r2 m1 t23-t28 did this. r2 m2 only re-estimated the offset from the ink and drew on with the same loose hold through four shifts (t19-t33): the whole line got ink, with stray ink beside it. Ink cannot be removed.

## Budget
Points 5 mm apart cost about 110 steps per pass (h2); 1.7 mm apart about 500 (e1 t25-t27). Each regrasp after a slip cost 700-1250 steps in round 1 (e2, m1, m2, h1).
