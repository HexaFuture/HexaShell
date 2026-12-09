# insert_building_block
## Task
- The instruction: use the named hand to insert the purple five-pointed star block into the
  matching five-pointed star hole of the shape sorter box. Each retry cost 3-6 motions.
## Flow
1. The star is the purple five-pointed piece: tell it from the others by its shape in the head
   picture (L0-L15, V1-V16; 16/16). Measure its height from a wrist camera above it (the head read
   it higher). Star-shaped ends at its sides: lying on its side (V1-V16); a star-shaped top:
   standing face up (L5, L15).
2. Pick up: `pitch=90`, open, above it. Lying star: in that wrist picture its ridges run between its
   two star-shaped ends; set the yaw so the pads close across the ridges, on its points (V1, V6;
   untested in L). Lower the grasp point to above its top as the task card says for a low object;
   close: it should read about the star's measured size across the pads, or a little less (near 0:
   empty; untested as written); lift clear of the box (L0-L15, V1-V16; 16/16).
3. Lying star: one line to a level hand, `pitch=0, roll=0`, left `yaw=-90`, right `yaw=90`, near
   the hole (V1 t6, V6 t6, V16 t6, L0, L10). In a zoomed head picture a face must be up: pads on
   its points did that (V1, V6; 2/2), pads on its ends left a side up (V6 ns, V11, V16, V16 ns;
   4/4; then lower it onto the box beside the hole, open, grasp again as in 2: V16 t22-t27;
   untested in L).
4. Face up: in one zoomed head picture match its tips to the hole's, turning the yaw by the
   difference (V16 t27: -10°). Its depth under the grasp point: the hand's .at height less to_world
   on the star's lowest edge in that picture. Lower until the star's bottom is at the box top: grasp
   point = box top + that depth (this height untested as written); open; back off and up, clear of
   it. In 3/8 (V16 t27, V6 ns t30, L0); 5 stuck.
5. On the mouth (its whole height over the box top) or standing face up: grasp from above, grasp
   point above its top as the task card says for a low object; lift clear; keep pointing down (V6
   t13-t20, L5, L10, L15):
   a. grasp point over the hole, the star's bottom clear of the box top; in one picture of the
      holding hand's wrist camera take the hole's five tips with `to_world('<arm>_wrist', px, z=<box
      top>)`;
   b. take the star's five tips there too; turn the yaw by the angle difference (72° steps);
   c. lower until the star's bottom is at the box top: grasp point = box top + the star's height as
      it stood (its top less what it stood on, measured before this grasp) + the grasp point's gap
      above its top in this grasp (this height untested as written); check the tips; open; lift. In
      4/5 (V6 t20, L5, L10, L15); an angle from one tip stuck (V11 t28).
## Verified parameters
- Pointing down over the hole, yaws reached: left -45 to -150, right 98 to 180; refused: left -24
  to 60, right 216 (L0-L15, V1, V11).
## Common failures and fixes
- `roll=90` to bring a face up: the lower finger stayed under the star; it stuck or fell off the
  box (V16 t15-t19, V11 t14, V1 ns t16; 0/5; untested in L). Use 3.
- Setting it on the table to turn it cost 10+ motions and the episode (V1 t18-t29, V11 t38;
  untested in L). Doubting which piece is the star lost V11 ns; words found the other (L10).
- `measure` at a star pixel returned the table, far larger than the star (V1 t29, V6 t2, V11 t18;
  untested in L): measure again at its middle or from a wrist camera.
- Tilted releases stayed on the mouth (L5 twice, L0 t41, L10 t28, V16 ns roll -43; 0/5).
## Final checks
- Before opening pointing down, from the tips of 5a-b: the star's centre off the hole's, plus its
  tip radius times the turn still left (radians), under the room the hole leaves (hole tip radius
  minus star tip radius) times the share k of the star's sides: k = the distance from the star's
  centre to the line through a tip and the next inner corner, over its tip radius (sin 18°, 0.31,
  for a regular star). The gap across each side is only that share of the room; a margin taken at
  the tips lets a side cross the hole's edge (untested as written; aligned tips went in: L10, L15,
  V6 t20). Tips off by more than the room stuck (L5, L15).
- After the release, zoom the head picture on the hole: standing on the mouth, its whole height over
  the box top: step 5 (L0 t18, L10 t14, V6 t10); lying on the box: step 3 (V16 t22).
