# keyboard_keycap_swap
## Task
- The instruction: pick up the puller, pull the numpad One keycap off the keyboard, and install
  the green One keycap in its place.
## Flow
1. Measure at head pixels (words found no puller): the puller and the side its holder is on; the
   One key is the one above the numpad's 0; find the green cap in the head picture (L0-L15, V1-V16).
2. Measure the keyboard turn from One to Three and from One to Seven, rotating the
   second direction back a quarter turn before averaging. A single key can give a poor
   direction (probe L0, L5 r5).
3. Puller (angles: config note): holder-side hand, gripper partly open, above the handle top,
   straight down until the grasp point is at the middle of the handle, the solid grip above the
   claws (to_world on its top and its lower end in the head or wrist picture; untested as written),
   close, lift clear: up 16/16 (L0, V1, L5, V6 r5).
4. Only the puller takes the white One cap off its post: the instruction has the puller pull it.
   Never close the fingers on a cap that still sits on its post, not after empty pulls either.
   - Pull: for g1 and g2op follow their own pull and recovery instructions. For agilex and arx
     centre the claws around the cap, lower them to its foot, then pull straight up. Use the
     robot note for the pace.
   - Check from the side with to_world whether the cap moved up with the claws, stayed on its
     post or fell (arx T3 t23, T2 t24, T8 t25 6.3). The holding wrist alone can hide the
     difference. A bare post only shows that the cap left it.
   - Still seated (upright, its top level with its neighbours): keep the puller in the hand, centre
     the claws again and pull again with the tips a few mm lower, down to the cap's foot. The next
     pull lifted it (agilex T9 t42-t44, arx T3 t32-t33 6.3n). If it never comes off, leave it
     and say so in the report.
   - Loose after a pull (tipped, upside down or lying on the keys) and in the way of the post: only
     then may the other hand pick it up by its faces at its measured yaw. Open just wider than the
     cap, descend with contact, close and lift clear (arx T4 t34 6.3, T2 t31-t33, T9 t37-t39 12-22).
5. With the cap held, carry it clear of the keyboard without a turn. Keep it in the claws
   out of the way, or place it gently on a clear patch of table if it was loose and the fingers
   picked it up (probe L0, L5 r5). If it already lies clear, leave it there. Report what the puller
   actually lifted. Check that the post is bare before bringing the green cap over.
6. Green cap: other hand, pitch 90 at the same turn, grasp point at the config note's height (from
   the cap's measure), close (a close wider than the cap's measured width was crooked, held across
   its corners: open and grasp again), lift it clear of the keys, carry over the post at that yaw,
   lower until it rests (probe L0, L5 r5).
7. Let go in steps: gripper opened only slightly past its reading, wait a moment, raise a little,
   then a little more, open fully, raise clear: the cap stayed seated and still (probe L0, L5 r5;
   3/3).
## Verified parameters
- Holds read: handle agilex 2.1-3.2, arx 1.2-2.6, g1 0.7-1.1 (L0, V1, L5, V6 r5), g2op 0.6-0.7
  across its wide faces (T2-T9 6.3n; 1.0 across the narrow ones slipped: config note);
  a loose One cap arx 1.2 (T2 t32, T9 t38 12-22); green agilex 1.3-1.8, arx 1.7-1.9 (config note),
  g1 and g2op 0.8-1.1 (probe r5). Sizes and heights of the handle and caps: measure them in the
  episode.
## Common failures and fixes
- With the green resting on the post, 'open' and slack commands left the reading at the holding
  value (9 of 10) though the result said it let go; a raise after a full open then dragged the cap
  off or tipped it in 3 of 6 (probe L0, L5 r5), in none of 8 runs (L0, V1, L5, V6 r5): Flow 7.
- A green closed wider than its measured width, or turned 90 degrees in the hand on the way, lay
  tipped on the post or fell (V1 t15, V6 t23 r5; probe L0, L5 r5): keep the pick yaw; open and grasp
  it again.
- "Dropped" or "slipped out" after a close or lift was wrong for agilex and arx in 15 of 20, the
  part still held, and right for g1 (14/14) and g2op (13/13) (L0, V1, L5, V6 r5): look in the
  wrist picture before acting on it.
- The puller came up empty and the fingers then pulled the seated cap off (arx T7 t18-t25 6.3):
  not what the instruction asks. Inspect from the side, recheck claw alignment and tip depth, and
  pull again with the puller (Flow 4).
## Final checks
- The white cap left its post in a pull of the puller, not in the fingers.
- After Flow 7 look: cap upright on the post, turned like its neighbours.
- Do not touch it again once it sits right (a regrasp moved it: L5 t22 r5). Old cap and puller
  off the keyboard.
