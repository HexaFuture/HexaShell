# 4. Seeing and measuring

Every camera gives a colour picture; there is no depth camera. Depth comes from matching the left
and right pictures (stereo): a surface point both of them see, with texture to match by, gets its
distance, and the wrist camera's depth is those points where it sees them too. An outline's pixels,
with their depth, are points on the surface the cameras see, so a measurement needs no guessing of
heights - but only the surfaces the left and right cameras both see are measured.

A good order of work:
1. **Look.** `robot.look('all', tile=True)` puts the three cameras side by side in one picture.
   `robot.look('left', grid=True)` draws a pixel grid. To read a pixel you will point at, enlarge
   the region around it: `robot.look('left', crop=(x0, y0, x1, y1), zoom=3)`; the labels on an
   enlarged picture are still full-picture pixels, so pass what you read as it is.
2. **Find.** `robot.find('left', 'red mug')` returns every instance, best first. The words find by
   appearance: "left", "second" or "nearest" do not pick an instance - choose among the masks by
   their centroids, or point at the one you mean: `robot.find('left', at=(412, 233))`. Points
   (`labels` 1 on it, 0 not on it) or a `box` separate touching things. A name that finds nothing
   or something else may be one `find` does not know: say what it looks like instead
   (`'brown oval food'`, `'clear plastic box'`) or point at it. Check outlines with
   `robot.look('left', masks=[m1, m2])` before acting on them.
3. **Measure.** `robot.measure('red mug')` outlines it in every camera that sees it and merges
   their points; `robot.measure(mask)` (or `('left', (x, y))`) starts from one outline and finds
   the same object in the other cameras. Words measure the best match and list the other matches
   with their positions: measure the one you mean by a Mask or a pixel.
4. **Measure again from close by** when it matters: before a grasp, and whenever the Thing says it
   was seen by one camera only. Seen from one side, the far half of an object is hidden, so its
   centre comes out toward the camera by up to half its depth and its footprint is too short. Bring
   the wrist camera 25-35 cm above it, pointing down (or in front of it, pointing at it), and
   `robot.measure(thing)`: the wrist view gives a cleaner outline and its top, but its depth is only
   what the left and right cameras measured, so a part they do not see (its far side, or one the arm
   now hides from them) stays unmeasured and the centre stays where they put it. Take the far edge
   with `pair=` in two pictures that both show it (moving the arm aside or `robot.home()` first when
   it hides the object from the left and right cameras), or judge it from the footprint.
5. **Check before committing** a motion near objects and fixtures: draw the target -
   `robot.look('wrist', marks=[('world', xyz, 'target')])` - or ask `robot.to_pixel(xyz, cam)`.

Fixtures (doors, handles, drawers, knobs, buttons, the counter) are measured the same way: name the
part (`'fridge door handle'`, `'stove knob'`) or point at it. `robot.to_world(cam, (x, y))` gives
the surface point at a pixel from the depth picture, where the pixel has a reading (a textured
surface both the left and right cameras see); handles, door edges, plain counters and cabinet
interiors often have none - there, triangulate the point with `pair=` (below).

Good to know:
- Everything reads the CURRENT pictures. After anything moved, positions from before are stale:
  `robot.measure(thing)` measures the object again near where it was.
- The left and right cameras ride on the base: after a drive they show the scene from the new
  place, and what was in view may be out of it. Positions stay in the start frame, so a Thing
  measured before the drive keeps its coordinates as long as nothing moved it.
- The robot's own pixels are left out of measurements. An object behind or under the arm is
  partly hidden, and hidden from either the left or the right camera it has no depth there: lift
  the arm or move it aside (or `robot.home()`) before measuring there. A held object measures
  badly; work out where it is from the gripper.
- Stereo finds no depth on plain surfaces without texture (a white plate's middle, a plain door),
  on shiny or see-through ones, on small things a metre or more off, on level surfaces high up
  (shelves and appliance tops above about 1 m), and where only one of the left and right cameras
  sees (past the edge of the other's view). Outlines then measure from the points that have depth
  (the notes say when these are few or cover only part of the outline); for a single spot use
  `pair=` (or `z=` on a level surface of known height, below).
- Below the counter (cabinet doors, drawer fronts, their handles and knobs) and on rows of identical
  doors or drawers, stereo readings are often wrong: a match one door over puts them 1-3 m too far,
  and the two cameras agree on it. Below the counter most such readings fall under the floor and are
  dropped; on rows of upper cabinet doors they stay, often a metre or more too far, with no warning.
  In both places take any point you reach for with `pair=`, picking the same point in both pictures
  by what is next to it.
- Read the ⚠ and notes of every Thing before using it: few depth points, one view, other matches.
- See-through things (clear plastic boxes and lids, glass) have no depth of their own: their outline
  gets no readings, or those of what lies behind or under them, so they measure flat, at the height
  of the surface they stand on, and the Thing warns of it. Judge their walls and rim from the colour
  pictures: `robot.to_world(cam, (x, y), pair=(cam2, (x2, y2)))` triangulates a corner seen by two
  cameras.
- A mask is the best match for the words, not proof of identity: a low score, an odd place or a
  size that does not fit means it found something else. Kitchens hold many look-alike things
  (several cabinets, doors, drawers, bowls): check with `robot.look(cam, masks=[...])` that the
  outline is the one the instruction means.
- `robot.to_world(cam, (x, y))`: `mm per pixel` is how far a one-pixel slip moves the point; near
  an edge the depth may belong to what lies behind. With `z=0.95` it is where the pixel's ray
  meets the plane z = 0.95 (use it when you know the height). With `pair=(cam2, (x2, y2))` - the
  same point seen in a second camera - it triangulates and reports how far apart the two rays pass:
  more than about 5 mm means the two pixels are not the same point.
- `robot.image(cam)` gives the raw picture and `robot.depth(cam)` the estimated depth (NaN where
  there is none) for your own analysis (colours, cv2, depth edges).
