# take_the_scissors
## Task
- Lift them with the hand the task names and keep holding; at once the other hand puts its thumb
  through one ring and its index through the other and opens and closes the blades.
## Flow
1. s = measure('scissors'); one view only: the other hand up 15 cm, measure again; keep s.top. Axis
   = grip_yaw; m = find('head', 'scissors')[0]; the blade end is the end third of m (along the axis)
   with fewer pixels; P = on the axis where that third begins (probe L0, L5 r13; 22/22; P from m's
   third: untested as written).
2. First hand, tweezer setting (middle, ring, pinky = 1): thumb target T, index target I either side
   of the axis at P, as far apart as the open setting's own tips (5.8 cm: hand model); tips 1.5 cm
   under the surface the scissors lie on (about half their measured thickness, s.top less that
   surface; contact stops them on it; a few mm under, the first close lifted nothing): to_world on a
   pixel inside one of their rings (the holes of m, as in step 4), where that surface shows; they
   may lie on a board higher than the table around them; contact stops the tips on it. Pose by the
   rule; dry-run 5 cm above and the pose, T and I both ways, else steep tweezer; 'flat',
   path='line', open. (probe L0, L5 r13; 22/22; a table pixel beside them read 3-4 cm below the
   board, T2, and 5 of 6 test runs did not lift them; from a ring's inside: untested as written)
3. goto(pose, contact=True); closed fingers; goto(arm, by=(0, 0, 0.05)), no wait. This hand then
   stays still and closed to the end. (probe L0, L5 r13; lifted 22/22)
4. Rings, head picture now: holes = parts of ~m.pixels that m encloses (cv2, connectivity=4, 40-3000
   px, off the edge); under two: the other hand up 15 cm, find again (probe L5 r13; 11/11). Centres
   = their centroids. (probe L0, L5 r13; 22/22)
5. Per hole about 20 pixels of m within 5 px of it; z of to_world('head', px) without z on each;
   R = median of all; RX = the lower of the two rings' highest z; rings = to_world('head',
   centroid, z=R). (probe L0, L5 r13; over 11 runs each RX kept within 0.5 cm, R 1.6 cm)
6. At once, the other hand: the setting whose own thread tips lie nearer the rings' measured
   distance apart (hand model: narrow 5.2 cm, wide 7.3 cm); thumb target one ring, index the other;
   tips under RX by the fingers' depth through a ring: to the index finger's middle joint, or to
   where the curled middle, ring and pinky would meet the ring if that is less (hand model, in that
   setting above the index tip: middle joint narrow 4.4, wide 4.8 cm; curled fingers narrow 5.3,
   wide 4.6 cm), so narrow 4.4, wide 4.6 cm (the presses then go on to what they meet; this depth
   untested as written); 8 cm above, down, contact=True, wait(90); twice: by=(0, 0, -0.01),
   contact=True, wait(90); wait(90); B = its 'at' (probe L0, L5 r13; 10/10)
7. goto(arm, B raised 1.3 cm, same angles, path='line'), wait(30); only now the first spread,
   wait(60); half, wait(30); spread, wait(60) (probe L0, L5 r13; opened 9/14: L0 3/7, L5 6/7). Still
   shut: thread setting, the same at B + 0.9, then B + 1.7 cm (probe L0, L5 r13; 0/5).
## Verified parameters
- along, left and up below are the hand's own geometry at the setting's joints (the grasp point from
  the tips' midpoint, the hand model within 1 mm), not the scissors'.
- Rule, right hand: h = heading I to T; yaw = h + dyaw; grasp point = middle of T, I + along on
  h + left to its left, z tips + up. Left: yaw = h - dyaw, roll, left negated. (probe L0, L5 r13)
- Tweezer: pitch 25, roll -102, dyaw 168.5, along 5.1, left 1.6, up 8.9 cm; open thumb [79,-4,-8,-2]
  index [27,15,40,17]; closed thumb [72,2,-6,16] index [37,15,63,-9]. (probe L0 r13)
- Steep tweezer: pitch 32, roll -111.5, dyaw -173, along 5.5, left 4.0, up 8.6 cm; open thumb
  [52,12,0,25] index [1,8,70,-13]; closed thumb [55,18,5,13] index [3,21,80,6]. (probe L5 r13)
- Narrow rings: pitch 25, roll -110, dyaw -147, along 3.0, left 5.3, up 8.7 cm; thread thumb
  [63,9,-8,-3] index [45,6,-12,68]; spread thumb [37,-7,2,-6] index [42,-13,15,5]. (probe L0-L15)
- Wide rings: pitch 34, roll -115, dyaw -161.5, along 4.0, left 4.9, up 8.8 cm; thread thumb [47,10,
  -14,41] index [3,2,44,34]; spread thumb [40,-6,-20,-20] index [30,-15,4,-9]. (probe L0, L5 r13)
## Common failures and fixes
- Rims picked by eye, tips R - 1.7 cm: never threaded (V1 t9, V6 t8 r13); R - 1.2 to R - 2.2 cm
  held 4.5 s with no press: none (probe L0 r13). Flow 4-6.
- Then goto('both', by=(0, 0, 0.08)) dropped them (V6 t11 r13), so did a rise of the holding hand
  (V1 t17 r13); no re-grasp lifted them again (V1 t21-t46, V6 t13-t34 r13). Flow 3.
- First spread at the presses' end: later spreads there or 0.4-1.2 cm up opened 1/8 (probe L0, L5
  r13). A low R, or the higher ring's top: first spread ~1 cm off, none opened (probe L0, L5 r13).
## Final checks
- "Nothing stopped the hand" came on all threading moves, threaded or not (probe L0, L5 r13; 62/62).
