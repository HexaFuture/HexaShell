# 3. The `robot` API

Cameras are named 'head', 'left_wrist' and 'right_wrist' ('left' and 'right' work too). Arms are
'left' and 'right'.

Motion - each call is one motion (one reply to the benchmark) and uses steps; it returns when the
motion is done:

| call | what it does | returns |
|---|---|---|
| `robot.goto(arm, xyz, pitch=, yaw=, roll=, grip=, path='auto')` | moves the grasp point to `xyz` with those angles (`path`: 'auto' a straight line, else a joint swing close to it; 'line'; 'swing' any curve); `grip` (the opening of a pinch, tips, clamp or wrap: 'open', 'close' or 0..1) starts as the move starts: open on the approach with it, but let go of a held object with `hand` or `gripper` once there | Move |
| `robot.goto(arm, by=(dx, dy, dz))` | moves relative to where it is (with `xyz` too: relative to `xyz`) | Move |
| `robot.goto(arm, [p1, p2, ...], pitch=, yaw=, roll=)` | one motion through the points (up to 40): to `p1` as above, then a straight line on to each next point, the hand keeping its angles, slowing near each point (a stroke, a wipe, a way round); no `by=` or `grip=`; not executed if any leg cannot be | Move |
| `robot.goto('both', by=(dx, dy, dz))` | both hands together by the same offset, along straight lines, keeping their angles (a load held in both hands); nothing else is given with 'both' | [Move, Move] |
| `robot.goto(..., dry_run=True)` | only checks: reachable or not, path, steps (not whether something is in the way); nothing moves, not a motion | Move |
| `robot.reach(arm, xyz, pitch=, yaw=)` | which angles the arm reaches a point with: per pitch the yaws (at roll 0) and the steepest - the arm alone, not the line there nor what is in the way; nothing moves, not a motion | Reach |
| `robot.goto(..., contact=True)` | for a press, push or pull meant to meet resistance: it raises no `Blocked` | Move |
| `robot.goto(..., speed=0.05)` | the grasp point at most that fast (m/s, 0.01 to 1.2), for an even pace along a stroke, a pour or a slide; a slower move takes more steps (the result gives them) | Move |
| `robot.tool(arm, xyz)` | makes a point on what the hand holds (a pen's tip, a jug's lip, measured now) the hand's tool point; cleared once the hand lets go or loses it; not a motion | text |
| `robot.goto(arm, xyz, ..., tool=True)` | puts the tool point at `xyz` (or moves it `by=`, or through a list of points) along straight lines, the hand at the angles asked turning about it | Move |
| `robot.hand(arm, shape, opening, fingers=)` | sets a hand's shape - 'flat', 'pinch', 'tips', 'clamp', 'wrap' or 'point' -, the opening of a pinch, tips, clamp or wrap (0..1, 1 = fully open; the task card gives the gaps of pinch, tips and clamp at several openings), and single fingers (`fingers={'thumb': 0..1 curl, or its four joint angles in degrees}`); the arm stays, and the grasp point `goto` places becomes the shape's working point (the task card gives each) | Hand |
| `robot.gripper(arm, opening)` | the opening of a pinch, tips, clamp or wrap: 'open', 'close' or 0..1 (as `hand(arm, opening=...)`) | Hand |
| `robot.home(arm='both')` | lifts (if low) and swings back to the start pose; the hands unchanged; with 'both' the waist (where the torso turns) turns back to the start too | Homing |
| `robot.wait(n)` | holds everything still for n steps (n <= 150) | Waited |
| `robot.waist(yaw=)`, `robot.waist(by=)` | where the torso turns (the task card says): turns it to that heading (0 = the start's) or by that much, + to the left; both arms and the head camera turn with it, keeping their joints | text |

Seeing and measuring - not motions, no steps used (a black picture makes them hold one step for a
new one):

| call | what it does | returns |
|---|---|---|
| `robot.look(cams='head', grid=, marks=, masks=, crop=, zoom=, tile=)` | attaches the latest picture(s) - from the end of the last motion - to this call's result (see section 4) | Picture |
| `robot.find(cam, 'red cup')` | outlines every instance the words describe, best first | list of Mask |
| `robot.find(cam, at=(x, y))` | outlines the object under that pixel | list of Mask |
| `robot.find(cam, points=[(x, y), ...], labels=[1, 0, ...])`, `box=(x0, y0, x1, y1)` | outline from several points (1 = on the object, 0 = not on it) or a box | list of Mask |
| `robot.measure(target)` | 3-D position, top, size and grasp angle of one object from the depth pictures; `target` is words, a Mask, `(cam, (x, y))`, a list of Masks of the same object in different cameras, or a Thing measured before | Thing |
| `robot.to_world(cam, (x, y))` | the point seen at a pixel, from the depth picture; `z=` or `pair=(cam2, (x2, y2))` (section 4) | Spot |
| `robot.points(cam, region, step=4)` | the world points of a region of the depth picture in one call: a box (x0, y0, x1, y1), a Mask, a Thing or a bool array; every `step`-th pixel, those without depth and the robot's own left out | Points (.xyz, .px) |
| `robot.to_pixel(xyz, cam)` | where a world point appears in a camera's picture now, or None | (x, y) |

Reading - no steps used:

| call | what it gives |
|---|---|
| `robot.task` | the instruction, the start poses and the benchmark's own description of the task, step by step |
| `robot.state()` | both arms: grasp point, angles, the hand (its shape, opening and what it holds), distance from the start pose. One arm: `robot.state().left` - `.at`, `.angles`, `.hand`, `.holding` and `.unsure` (as a Hand's) |
| `robot.image(cam)` | the latest picture as an RGB numpy array (height, width, 3) |
| `robot.camera(cam)` | a camera's focal length, centre and pose now: `.width`, `.height`, `.focal_px`, `.center_px`, `.position`, `.rotation` (camera to world; it looks along its -z) |
| `robot.things` | every object measured so far (the latest measurement of each) |

Results print as one line or a few, with problems first. Their fields can be used in code:

```
Move left: at (0.550, 0.150, 0.820) pitch 90 yaw 0 roll 0  ±1 mm 0°  14 steps (line)
```
`.ok` (reached, not blocked, nothing slipped out), `.reached`, `.blocked`, `.lag_mm` (how far it
ended behind its command), `.dropped`, `.at`, `.angles`, `.steps`. A pose that cannot be reached
raises `NotExecuted` (`Move left: NOT executed` with the reason and `reachable instead: ...`):
nothing moved, it is not a motion, and the rest of the cell does not run. A move is sent whole and
runs to its end; one that ends 2 cm or more behind its command raises `Blocked`
(`Move left: BLOCKED — at ...`): it is pressing on something - an object, the table, the other arm
or the robot's own body - and keeps pressing until the next motion; the rest of the cell does not
run, so you can look.
A hand's holding fingers closing on the way raise `Dropped`: what the hand held slipped out, or
the fingers of a catch not yet known to hold (a wrap's, or tips' or clamp's closing finger) lost
what they had stopped on. `short of target`: it ended off the target by the distance the line
gives (no error raised). Notes say when something stopped it short (after `contact=True` a push
that met what it pushes on ends so, and keeps pressing on it), when fingers bent against something
while the arm reached its command, and, for a hand that was pressing, whether it still presses.

```
Hand right: pinch, opening 0.00 (it was flat)  24 steps
  holding: the thumb and index stopped on something (pads 2.1 cm apart)
```
`.holding` - True: it holds (a pinch's thumb and index pads stopped on something; a catch of a wrap,
tips or clamp once a lift left its fingers stopped, and tips' or clamp's two fingers still - their
closing finger stops as well on anything else in its way, so compare the gap with what should be
between them); False: the holding fingers closed on nothing or lost what they held, or tips' or
clamp's closing finger stopped with the gap under 0.15 cm (`too near to tell`: a part that thin, or
nothing); None: flat and point (they hold nothing), an open hand, a catch of a wrap, tips or clamp
not yet known to hold (`.unsure` True: lift the hand 2 cm above where it caught; that lift's result
says whether the fingers still stop on it - and, for tips and clamp, whether both kept still: if
they moved, a note says how far, and a lift to 2 cm above where they moved tells) and a pinch, tips
or clamp whose gap something holds wider than it opens (`not a grasp`). Also `.holders` (the fingers
that hold or have caught: of tips and clamp, the closing finger alone), `.touching` (fingers stopped
short of where they were sent), `.shape`, `.opening`, `.gap_m` (a pinch's, tips' or clamp's gap as
read, in m; 0 when the faces meet), `.faces` (tips' and clamp's two faces as read, as
`((name, (x, y, z)), ...)` in the world frame like goto's points; printed
`faces: thumb tip (x, y, z), index tip (x, y, z)` for tips,
`faces: thumb pad (x, y, z), index side (x, y, z)` for clamp), `.at` and `.angles` (the grasp point
now).

```
Home: left home, right home  45 steps
Waited 30 steps (0.50 s)
Waist: yaw 20° from the start's (+20°), 32 steps; the arms turned with it: left grasp point now (...); right grasp point now (...)
```

```
Thing#1 'red block'  center (0.752, -0.049, 0.758)  top 0.778  size 0.048×0.041×0.040  grip_yaw -84°  on z 0.738  3 views (head, left_wrist, right_wrist)
```
`.center` (x, y, z: the middle of what the cameras see of it), `.top` (its highest point), `.size`
(length, width, height), `.grip_yaw` (the yaw that closes down-pointing fingers across its narrow
side - for a square block, across a pair of its faces, and a note says so; None when round: any
yaw), `.on_z` (the height of its lowest visible point - about the surface
it stands on), `.views`, `.masks`. A warning comes first when there is one, notes follow. When the
object is not found it prints `NOT FOUND` with the reason, and `.center` raises NotFound.

```
Mask#7 head 'red block' score 0.91  centroid (412, 233)  box (391, 210)-(433, 258)  1520 px
Spot (0.604, 0.031, 0.731) from head (320, 300) on the depth picture  (~2.1 mm per pixel)
```
When no point can be read at that pixel, a Spot prints `NONE` with the reason, its `.xyz` is None and
unpacking it raises NotFound.
A Spot is a point: `.xyz` (also `spot[0]`, `x, y, z = spot`, or pass the Spot itself as a target),
`.mm_per_px`, `.gap_mm` (with `pair=`).

Errors are Python exceptions with a message saying what to change: `ValueError` (bad or impossible
arguments; nothing happened), `NotExecuted` (a goto that cannot be done; nothing moved), `Blocked`
and `Dropped` (a goto that ran into trouble; the message is the Move), `NotFound`, `RobotError`
(`NotExecuted`, `Blocked` and `Dropped` are ones); the names are defined in the session. Catch them
in code when you have a plan B, or check a doubtful pose first with `dry_run=True`, which reports
instead of raising.
