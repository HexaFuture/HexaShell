# put_the_cap_on_the_pen_new
## Task
- The instruction: pick up the pen with the named hand and the cap with the other, align them,
  push the cap fully onto the pen, and place the capped pen back on the table.
- One push took the cap fully on (L0-L15, V1 sk, V11 sk, V16); caps that met the nib off its line
  slid past and fell when let go (L0, L10, V1 ns, V6, V11 ns).
## Flow
1. Measure 'pen' and 'pen cap' by words (cap found 6/8 in V, not in V6): else a head pixel on it
   (L0-L15, V1-V16).
2. Pen: from above a point just behind its measured middle, toward its back end (untested as
   written), `pitch=90`, `yaw=grip_yaw` (then pass the yaw the result gives); grasp point above its
   top so the closed fingertips (their reach on the task card) come to about its bottom; close: it
   reads about the pen's measured width; lift clear (L0-L15, V1-V16; 16/16).
3. Cap: the other arm the same way over its centre; grasp point above its top the same way, head or
   wrist measured; close: it reads about the cap's measured width; lift to the pen hand's height
   (L0-L15, V; 12/12). Set higher than that it closed on nothing (V1-V16 sk; 4/4).
4. `to_world` on the nib tip and the back end in the pen hand's wrist picture, and on the cap's
   open and closed ends in the cap hand's: the two axes (L0-L15, V1-V16).
5. Cap hand on the pen's axis at the pen hand's height, the opening a little beyond the nib; yaw 180
   degrees from the pen hand's when the left holds the pen (L5, L15, V1-V16), equal to it when the
   right does (L0, L10); if refused, `path='swing'` (L0, L10). Measure nib and opening again in the
   cap hand's picture; re-centre (L15 t11, V16 sk t13).
6. One `contact=True` move along the axis toward the pen's back end, about the cap's measured
   length (its open to closed end in step 4; untested as written); on at the first push (L5, L15,
   V1 sk, V11 sk, V16).
7. Look at the pen in its hand's wrist picture: still level (untested)? Open the cap hand; lift it
   clear at the yaw a refusal offers, `home` it. Lower the pen hand until the grasp point is just
   above where it grasped on the table, open, raise it (L0-L15, V11 sk, V16; 9/9).
## Verified parameters
- Closes read about the pen's and the cap's measured widths (L0-L15, V1-V16).
## Common failures and fixes
- A push off the nib's line went past the nib; the cap fell when let go (V1 ns, V6 ns, V11 ns),
  and further pushes while holding never helped (L0, L10; 0/3). Re-centre before the one push.
- The pen tilted in its pinch: 25 degrees before the push (V6 sk; it missed), 35 after it
  (V1 sk t11); once the cap hand let go it hung upright and stood on its end when set down (V1 sk
  t15-t16). Pen not level before opening: set it down level with both hands first (untested).
- A fallen cap stood on its closed end (L0 t14; V1 ns): a sweep of the open hand laid it down on
  the second try (L0 t16-t18); gripped from above it hangs upright.
- Wrist cameras went dark when the hands met: the right (L0-L15; 4/4), the left too (V1 sk t10).
- Once the pen was up, re-measuring the cap returned the held nib (L15 t4) and a head pixel under
  the raised hand gave the hand (L0 t4): measure a pixel in the cap hand's wrist picture (L0, L15).
## Final checks
- Before opening the cap hand: the cap reaches the pen's white body, no dark nib section between
  them (L10; L0 t11 showed one: fell off), and the pen lies level (V1 sk; untested remedy).
- After the last open: the pen lies on the table with the cap on (L5, L10, L15, V11, V16).
