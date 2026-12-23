# 5. Moving and handling objects

**Program a whole phase in one cell.** Group independent image queries. For repeated work,
define and call a function in the same cell, then reuse or revise it. Branch on motion results
and, when needed, pixels from `robot.image(cam)`. Find points anew after objects move.
If progress stalls or a result needs interpretation, stop the sequence, print the key readings
and use `robot.look()` for any views you need in the next reply.

When using `dry_run`, try the most promising distinct paths first and stop once a feasible
path meets the task constraints.
Use `robot.reach` to narrow the angles if needed. Check clearance separately.
If none works, use the failure details to revise the approach before trying again.

How motions run:
- `goto` moves the grasp point in a straight line when it can (`path='line'` insists on it).
  Otherwise it swings the joints, but only when the grasp point stays within about 3 cm of that
  line and dips at most about 1 cm below its lower end; a wider curve can sweep through objects,
  so that move is not executed and the result says how far off it would go: go via a waypoint
  (each leg a straight line), or pass `path='swing'` to accept the curve. Near objects, use
  straight lines; to cross the table, lift first.
- A pose that cannot be reached is not executed: the result says why and what the arm reaches
  instead (the hand tilted toward the point or from the other side, another yaw that a straight
  line leads to, a point on the way there). Take one of those rather than resending the same
  numbers or trying angles one by one (`robot.reach(arm, xyz)` gives every angle the arm reaches
  a point with in one call), and dry-run it first: it can need a swing of its own. A
  pose the arm misses by at most about 1 cm and 3 degrees is accepted: it goes to the closest pose
  it reaches, and the result says so.
- **Turn a hand in the open.** Both hands start pointing forward with the palms facing each other,
  and most grasps need a hand turned far from there (pointing down is a turn of 150 degrees or
  more). Turn it at a waypoint 15-20 cm clear of everything, then go in on a straight line with
  the same angles: a motion that turns the hand on its way sweeps the fingers through whatever is
  near its end, and can end BLOCKED there. A dry run says whether a pose is reachable, not whether
  the hand's way to it is clear. Change the angles the same way later: back out, turn, come back
  in - not with the fingers among the objects.
- A motion is sent whole and runs to its end; nothing stops it halfway. `BLOCKED` means the arm
  ended pressing on something - an object, the table, the other arm or the robot's own body - and
  keeps pressing until the next motion. Look before going on: something may have been pushed or
  knocked over. To get out, back straight out along the fingers with the same angles: a motion
  that turns the hand while the fingers are among objects drags them along. `Dropped` means the
  holding fingers closed on the way: what the hand held slipped out, or the fingers of a catch not
  yet known to hold (a wrap's, or tips' or clamp's closing finger) lost what they had stopped on -
  look where it went.
- `contact=True` is for a press, push or pull meant to meet resistance: it raises no `Blocked`,
  and the result says whether something stopped the arm (it then keeps pressing on it), whether
  fingers bent against something although the arm reached its command (they press on it - the
  table bends them too), or that nothing did (it presses on nothing, and a light object in its
  way moved along).
- Only one arm moves at a time (except `goto('both', by=...)`); the other holds its pose, and
  fingers stopped on something keep squeezing.
- Motions are brisk and slow down over their last few centimetres; how long one takes depends
  most on how far the hand turns. On this robot a short straight move (10 cm, the angles kept)
  takes about 15-30 steps, a move that also turns the hand far (the first one from the start pose)
  80-135, a swing 40-130, a change of a hand's shape 28-56 (to or from point, tips or clamp the
  most), of its opening alone 28-35, `home` 55-70; the task card gives this scene's steps for a
  few typical motions. Every result prints the steps it used and the
  steps left of the episode's span (section 1). The span is all the task gets, and it is short - on
  some simulators a handful of motions use most of it: plan the fewest motions that do the task
  before the first one; tries, detours, small corrections and long waits use it up.
- `goto(..., grip=...)` sets the opening of a pinch, tips, clamp or wrap in the same motion, from
  the start of the move: open on the approach that way, never while the hand holds what it should
  keep. Close with `gripper()` or `hand()` once there.

The hands:
- The task card gives the six shapes, each shape's grasp point (the point `goto` places) and how
  far the hand reaches past it, the gaps of pinch, tips and clamp at several openings and the wrap's
  bar.
- Set the shape before the approach, with the hand clear of everything: a change of shape moves
  the fingers, and they push what they sweep through (at the start the fingers can already touch
  an object beside them: lift the hand first). It also moves the grasp point by several cm and
  changes the angle readings, while the wrist stays: plan the next `goto` from what the result
  (or `robot.state()`) says. `hand(arm, 'flat')` and `hand(arm, 'point')` take no opening.
- What holds:
  - a pinch holds what its thumb and index pads stop on, no thicker than its widest gap (the task
    card). Its other three fingers hang half curled beside the index finger, away from the thumb,
    and reach past the pads (the task card says where and how far): they meet what lies under or
    beside the pads first, so turn the hand so that they pass outside the object, not over or
    into it;
  - tips and clamp close one finger onto the other, which stays put: tips the index finger onto the
    thumb's fingertip, clamp the thumb onto the side of the bent index finger. What lies between
    them is pushed against the finger that stays put, and the closing finger stops as well on
    anything else in its way - a surface under the fingers, something beside them -, so its catch is
    known to hold only once a lift leaves it stopped and still, neither finger moving on it. Before
    that lift, compare the gap in the result with what should be between them, and look where the
    result's `faces:` puts the two faces (in the world frame, like `goto`'s points). Tips and clamp
    each point their own way, not the wrist's (the task card says which, how far below the grasp
    point the hand reaches, where the arm has little room to lift, and which part of a grasp the
    hand's own wrist camera cannot see);
  - a wrap is a hook: its four fingers curl round what lies across the palm - a bar, a handle, a
    rim - while its thumb lies along the index finger and closes against nothing, so it carries
    only what lies inside its curled fingers. They stop as well on a top or side they come down
    on, so its catch is known to hold only once a lift leaves them stopped. Open, its fingers
    reach far past its grasp point, so a wrap moved along its fingers toward a light object pushes
    it ahead: bring the open hand to the object from the side the palm faces;
  - flat and point hold nothing: they push, press, tilt and lift from below. Two flat palms carry
    a box pressed between them (the task card says how).
- After a close, the Hand line says what the holding fingers did: `holding` (they stopped on
  something), `caught, not yet known to hold` (a wrap's fingers, or tips' or clamp's closing finger,
  stopped on something: lift the hand 2 cm above where it caught, and that result says whether they
  still stop on it - for tips and clamp, also whether both fingers kept still: if either moved, a
  note says how far, the catch is still not known to hold, and a lift to 2 cm above where the
  fingers moved tells), `not a grasp` (a pinch's, tips' or clamp's gap held wider than it opens: the
  fingers are not round it), `too near to tell` (tips' or clamp's closing finger stopped with the
  gap under 0.15 cm: a part that thin, or nothing - look) or `empty` (it holds nothing: the fingers
  closed on nothing, or lost what they held). Compare the gap with the object's size, and confirm
  with a picture after the lift before carrying (tips and clamp: the head picture or the other
  hand's wrist picture - the task card says what their own wrist camera does not see). A pinch
  counts only its thumb and index: what the curled fingers alone hold reads as empty. Holding
  fingers that close further on what they hold get a note; `Dropped` comes when they close on
  nothing.
  Where the result says "touching or holding cannot be told here", only the pictures tell: look at
  the wrist picture after the close and after the lift (for tips and clamp, the head picture or the
  other hand's wrist picture: the task card says what their own wrist camera does not see).
- Letting go: `robot.gripper(arm, 'open')` opens a pinch, tips, clamp or wrap fully (as a change of
  shape without an opening does); `robot.hand(arm, 'flat')` straightens every finger.

Picking something up - choose the grasp by the size of the part to hold, five equal ways:
- a pinch, for a part thinner than the pinch's widest gap (the task card);
- tips, fingertip to fingertip, for a small or thin part up to what passes between its open
  fingers (the task card): it reaches nearer a surface under the hand than a pinch;
- clamp, the thumb onto the side of the index finger, for a thin edge or wall up to what passes
  between its open fingers;
- a wrap, for a bar or a handle;
- two flat palms pressed toward each other, for anything wider: each palm sent a little into it
  with `contact=True` (the result says whether it presses), then `robot.goto('both', by=...)` to
  lift and carry it; each hand's result says whether it still presses (one that no longer does has
  let go), and check that it stays level and held.

With one hand:
1. Find it in the head picture and work out its point (section 4: its pixel with `z=` at the
   height of the part you will hold, or with `pair=` and the same point in a wrist picture), and
   from its outline the yaw that closes the fingers across its narrow side. Set the shape and go
   to about 10 cm from it, on the side you will grasp from, with the hand open; look with that
   wrist camera and work out the point again from there (the wrist pixel with the head's, `pair=`,
   or with the height, `z=`). If the new point differs from the first by more than about 1 cm, aim
   at the new one: light objects slide or tip at the first touch, and a miss pushes them away.
2. Go in on a straight line until the holding fingers are round the part to hold. Pointing down,
   a pinch's pads stay as high above the surface under the hand as its curled fingers reach past
   them (the task card): from above it takes the top of something taller than that - a rim, a
   handle, an edge that stands up -, not something lying flat. Tips and clamp get nearer (the task
   card says how near).
3. Close there and check the Hand line.
4. Lift straight up 8-10 cm and confirm with a picture that the object came up (for a catch not yet
   known to hold - a wrap's, tips' or clamp's - first lift the hand 2 cm above where it caught: that
   result says whether it holds; if it says that tips' or clamp's fingers moved, look, then lift
   the hand to 2 cm above where they moved before carrying). Carrying it on at that height keeps it
   up.

Other grasps:
- Something lying flat and too low for a pinch from above: tips gets nearer the surface (the task
  card says how near); else take a part of it that stands up, or press it between two flat palms.
  Sliding it until an edge overhangs the table's edge takes several pushes, each of which can turn
  it or push it out of reach: try it only when nothing else takes it, with that edge of the table
  within reach, and look after each push.
- Long things: near the middle or by a handle, across the long side (its outline shows which way).
- Farther than a hand pointing down reaches: tilt the hand toward it - `pitch` 45-60, `yaw` its
  heading from that arm's shoulder (section 2). Ask `dry_run=True` when unsure. A hand that has
  crossed the robot's middle is refused low poses there: take things on each side with that side's
  hand.

Putting down:
- Carry high enough to clear everything on the way: lift, move across, then descend.
- Lower in a straight line until the object's bottom is about 1 cm above the surface it goes on,
  open the hand, then lift straight up before moving sideways. Dropping from higher makes things
  bounce, roll or tip over; pressing it down drags it out of place.
- Onto or into another object (a plate, a box, a basket, a shelf, a stack): over its centre,
  worked out from close by just before. A held object hangs where the fingers hold it, so place by
  the object, not by the hand: if you held it off-centre, shift the target by the same amount.
- Stacking: aim at the lower object's centre - where you released it, if you placed it yourself
  (finding a stack again can merge the outlines).
- After letting go, keep the hand clear of the object, so that the benchmark sees it resting where
  it goes; lifting the hand away is fine. A box carried between two palms: lower it until it rests,
  then move the palms apart.

Pushing, pulling, pressing, tilting, turning:
- Push with a fist (`hand(arm, 'wrap', 0)`) or a flat palm, its lowest point 1-2 cm above the
  surface, in a straight line, `contact=True`; check after each push. Push the whole way in one
  motion when you can see that the path is clear, in two or three when the object might turn.
  Pushing higher tips objects over.
- Doors, drawers and lids: grip the handle (a wrap or a pinch) or push on the flat part with the
  palm, and move along the way it opens - straight out for a drawer; for a door, along its arc
  about the hinge, in short straight legs, with `contact=True`. Look at the handle again after
  each leg.
- Press (buttons and the like): the point shape, its fingertip above the centre, straight down
  until it is 1-2 cm below where it touches the top, then straight back up at least 3 cm.
- Tilting something that stands (out of a row, onto its side): press or pull at its top edge with
  the point shape's fingertip. Past its balance it keeps going: put the other hand (a fist or a
  flat palm) where it would go before you tilt it, and never leave it leaning on nothing.
- To turn a held object, change yaw (or roll) with the arm high above everything; to pour, hold
  the container above the target and tilt it with `roll` (or `pitch`) in a few steps, then turn it
  back. `dry_run=True` shows whether a turn is possible before you commit.
- A tool in the hand (a pen, a scraper, a spoon, a jug's lip): measure the point that does the work
  once it is in the hand and make it the tool point (`robot.tool`), then move that point
  (`tool=True`; the hand turns about it, so a jug tilts about its lip): a stroke or a wipe through
  several points is one `goto` with a list of points, at an even pace with `speed=`.

The two arms:
- Each arm reaches its own side best. In the middle, try the arm best placed for the whole move.
  An instruction that names the arm to use means that arm.
- Keep the arm that is not working clear of the other arm's path, the camera views you need and
  the objects: lifted and toward its own side is enough. It can also hold still as a stop or a
  support - a flat palm or a fist where a tipping or sliding object would go.
- A hand-over: one arm holds the object still and high in the middle; the other grips a free part
  of it; the first then opens and backs away along its pointing direction.
