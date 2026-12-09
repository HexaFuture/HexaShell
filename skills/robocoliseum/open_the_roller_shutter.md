# open_the_roller_shutter
## Task
- The instruction: move to the shutter, pick up the key, turn it to unlock, lift the shutter, enter.
## Flow
1. At once, before anything else: measure(('head', (x, y))) on the key's black bow in the head
   picture (V1-V16 sk; 4/4; the word 'key' 0/4); drive straight forward till a crouched grasp of it
   passes a dry run, legs no longer than one drive allows; measure it again after every drive (probe
   L0-L15; 7/10).
2. Then, also when the key looks right and before any other motion, square up: point at two spots
   far apart on the shutter's foot, turn by their line's angle, measure, drive sideways till the key
   is a little left of straight ahead, still in that reach (L0-V6 r5-r8; 16/16, else 0/4).
3. the shallowest crouch whose dry run reaches the key grasp (lean and height from those dry runs,
   starting shallow; a floor crouch is for things on the floor), the lock ahead (measure it): the
   floor reads near 0 (probe L0-L15; 17/18). Read low, measure again rather than back off: from
   farther, pushes stopped (V11 r3).
4. Key within that dry-run reach (probe L15). Left hand on the black bow, not the measured middle
   (the blade; probe L5), pitch 90, yaw along the blade, contact=True to the floor, close: it reads
   near the key's measured width, or a little less (probe L0-L15; 14/14). Lift clear, path='swing',
   then yaw 0 (probe L0-L15; 13/14).
5. Lock (steps 5-7 untested in this form): find the small round silver disc with a level slot in the
   head picture; to_world on the slot. Look with the left wrist: to_world on the held key's tip.
   Bring the tip a little before the face, level with the slot; look again; to_world on the tip and
   on the slot, move by= their difference, till they agree.
6. Light presses (just into the face) there, then a little apart, left and right in turn, out to
   about the blade's measured width each way: aimed at the head reading alone the key went in 0.5-10
   mm off it (V6, L0, L5 r3; probe L5, L15; 8/8) or never turned (V11, V16, L10, L15 r3; 0/5).
7. Push on in small steps, contact=True (stuck: tilt the key slightly about its tip), till a step
   stops short, the bow at the face (V6, L0, L5 r3; probe L5, L15; 6/6). No hand turn.
8. Let go, lift the hand a little, close it. From just above the bow, over its left half, about
   halfway from the seat's grasp point to the bow's left end (to_world on that end; farther out it
   sprang back: V6 r3), move straight down, pitch 90, yaw 90, well below the seat's grasp point,
   contact=True: the key turned to about 90 degrees (V6, L0, L5 r3; probe L5, L15; 5/5; V1, V6, L0
   r7; 3/5); without it, it did not (L5 r7). Then lift at once: runs that stayed at the key and the
   foot used 74-102 motions (L0, V1, L5, V6 r5).
9. the shallowest crouch whose dry run puts both closed hands on the face as low as they reach (from
   the key's crouch lower in small steps; from a floor crouch the presses lagged the command and the
   shutter did not move); close both hands; fingertips tilted up halfway (pitch -45), yaw 0, roll 0,
   each 0.15 m from the robot's middle line (robot posture; wider, about shoulder width, went with
   the lagging presses); to_world on the face and its foot; the grasp point as low on the face as
   dry runs allow, small steps up: from a little before the face to just before it, contact=True
   (probe L0 r5; V1, V6 r7; probe L0, L5 r9; 23/23). Starts higher left it falling (board_wbc).
10. Torso up by height only, the lean held where step 9 put it (both changed at once, the hands slid
    off the face), in a few equal steps, while body(..., dry_run=True) keeps the held hands within
    the press's reach of the face (untested as written); before each, goto('both', by=(d, 0, a
    little up), contact=True), d = a little plus how far body(..., dry_run=True) says the held hands
    go back. Then only goto('both', by=(a little forward, 0, up), contact=True) on and on; refused:
    halve the rise, till the smallest is refused (probe L0, L5 r9; 12/12). No torso raise after
    that: one at the top drew the hands back and the shutter fell (board_wbc).
11. Still pressing, look: it is up when the head picture's top rows no longer show its face, and
    to_world there lands on the floor beyond the face line of step 9 (probe L0, L5 r9; 13/13). Up:
    hands off one at a time, a little back each, then at once drive forward by the face's distance
    from the base and a few tenths of a metre more (L0, V6 r10; 2/2), the hands left where they are.
    Hands lowered or home first: it came down (V1, L5 r10, two runs each; 4/4; probe L0, L5 r9;
    16/16): step 9 again.
## Common failures and fixes
- Turning, tilting or swinging the key held at the lock dropped it (V11, V16, L10, L15 r3; 6 drops).
- Stopped below the top, no smaller rise tried: it fell (L5, V6 r9; 3/3). Not up: step 9 again.
