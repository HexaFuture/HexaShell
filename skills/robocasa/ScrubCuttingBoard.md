# ScrubCuttingBoard

## Judging
- Done when the sponge from the counter has scrubbed (or pressed down on) the cutting board and
  then been released.
- Released, still running: regrasp and scrub again (untested).

## Flow
1. Measure the sponge and the board. The board's long side runs along the heading
   `board.grip_yaw` (1 ep: away from the robot).
2. Grasp: `robot.goto((s.center[0], s.center[1], s.top + 0.11), pitch=90, yaw=s.grip_yaw, roll=0,
   grip='open')`, down to `s.top - 0.004`, close across its short side (~6 cm); lift 10 cm.
   A Grip note that this is near its top: keep it, the sponge held there (10 eps).
3. Over the board, sponge centre ~5 cm in from one end of the long side. Go to pitch 45 there and
   descend until the hand stops on the board ("short of target"): call that height h.
4. Scrub at pitch 45, z = h - 0.009: `goto` strokes along the long side and back, staying on the
   board (legs of 4.4 and 9.9 cm moved freely, 1 ep).
5. `robot.gripper('open')`, then `robot.goto(by=(-0.15, 0, 0.15))`.

## Verified parameters
- Sponge 9 x 5.5 x 1.0-1.3 cm. Grasp point 0.3-0.4 cm below its measured top: 6.0 cm, held (2/2).
  At or above its top: 0.8-1.5 cm "holding", slipped out on the lift (3/3) (1 ep).
- Pitch 45, target 0.9 cm below h: legs of 4.4 cm and 9.9 cm moved freely (1 ep).

## Common failures and fixes
- Pitch 90 with the target 1.3 cm below the stop height: legs stalled after 1-4 cm; pitch 75
  stalled too (1 ep). Stroke at pitch 45.
- Closed fingers pushing from above stuck after 1.5 cm (1 ep).
- A 32 cm lift after release stopped ~21 cm up under the wall cabinet, and `home()` was then
  BLOCKED (1 ep). Pull back toward the robot instead.

## Typical step costs
- Horizon 1200, the shortest in this group. 1 ep (failed): grasp ~85, over the board and down ~90,
  the 4 + 10 cm stroke ~75, release and retreat ~80; the rest went on regrasps and pitch-90 pushes.
- Plan ~350: grasp 90, over the board 90, stroke 80, release 60. Aim to finish by 400.
