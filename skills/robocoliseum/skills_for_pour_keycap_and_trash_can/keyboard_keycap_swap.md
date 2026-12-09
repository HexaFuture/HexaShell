# keyboard_keycap_swap
## Task
- The instruction: pick up the puller, pull the numpad One keycap off the keyboard, and install
  the green One keycap in its place.
- Green cap: upright on the empty post, turned like its neighbours, the hand off it (Final checks).
## Flow
1. Measure at head pixels (words found no puller): the puller and the side its holder is on; the
   One key is the one above the numpad's 0; find the green cap in the head picture (L0-L15, V1-V16).
2. Keyboard turn: from the One key's centre to the Three key's (two keys right), and to the
   Seven key's (two up) less 90, averaged: within 0.4 degrees (probe L0, L5 r5; 8/8). A key
   blob's grip_yaw was 0.1-2.8 degrees off in 11 of 13, 6 and 14 in two (probe L0, L5 r5).
3. Puller (angles: config note): holder-side hand, gripper partly open, above the handle top,
   straight down until the grasp point is at the middle of the handle, the solid grip above the
   claws (to_world on its top and its lower end in the head or wrist picture; untested as written),
   close, lift clear: up 16/16 (L0, V1, L5, V6 r5).
4. One cap (agilex, arx; g1 and g2op push it with the puller first; both caps: their notes): other
   hand, pitch 90 at the keyboard turn, gripper opened a little wider than the cap, contact descent
   aimed at the cap's foot, the key bed beside it (to_world on a gap next to the cap; untested as
   written; it stops 3 mm above to 5 mm below the top), close, lift clear, straight, wait a moment;
   still on its post: open and pinch again. With no push it came up within two closes 13/13 (probe
   L0, L5 r5).
5. Set the old cap down on the table off the keyboard and open (probe L0, L5 r5; 12/12).
6. Green cap: other hand, pitch 90 at the same turn, grasp point at the config note's height (from
   the cap's measure), close (a close wider than the cap's measured width was crooked, held across
   its corners: open and grasp again), lift it clear of the keys, carry over the post at that yaw,
   lower until it rests (probe L0, L5 r5).
7. Let go in steps: gripper opened only slightly past its reading, wait a moment, raise a little,
   then a little more, open fully, raise clear: the cap stayed seated and still (probe L0, L5 r5;
   3/3).
## Verified parameters
- Holds read: handle agilex 2.1-3.2, arx 1.2-2.6, g1 0.7-1.1, g2op 0.8-1.0 (L0, V1, L5, V6 r5);
  One cap agilex 1.8-2.3, arx 1.7-1.8; green agilex 1.3-1.8, arx 1.7-1.8, g1 and g2op 0.8-1.1
  (probe r5). Sizes and heights of the handle and caps: measure them in the episode.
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
- g1 L0, V6 and g2op L0 kept pushing and pinching the cap on its post and never lifted it (L0,
  V6 r5): go to the config note's lift at once.
## Final checks
- After Flow 7 look: cap upright on the post, turned like its neighbours.
- Do not touch it again once it sits right (a regrasp moved it: L5 t22 r5). Old cap and puller
  off the keyboard.
