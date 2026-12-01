- "Dropped" or "closed fully" after a close or a lift was often wrong, the part still in the
  fingers: more than 30 times in V (keycap agilex, arx, g1; scrape agilex, arx; hang agilex, arx,
  g2op; pour agilex, arx, g2op; trash agilex; V1-V16, and L0-L15 alike). It was right in write
  agilex V6 and V16, whose runs then carried an empty hand, and after hang carries (agilex L0-L15,
  V1, V16, arx L5 r4), and twice at a branch the cup had gone onto it (hang arx L10, g1 V6 r4). Look
  in that wrist's picture first.
- A push with a held tool ran to its target and never stopped on contact (keycap, all four robots,
  V1-V16: 87/87). The tool moved in the hand instead, and no result said so: the puller slid up
  through the fingers (keycap g2op V1 t7, V16 t9), a pen turned 14-33 degrees (write g1 V6), slid
  1.7-3.2 cm (write agilex V1, V11) or leaned 4-7 cm (write g2op V11, V16) while results read
  "±1 mm" (write arx V16). Aim the tool's tip where it should end, not past it, and find the tip
  in a picture again after each push (keycap agilex V1 t9, arx V1 t10, g2op V6 t6).
- measure() got tops right to about 1 cm, bottoms and heights not: objects standing on the table
  read their bottoms 1.2-3.7 cm above it, heights 1-4 cm short (against tops and the table read
  by to_world) and centres 1-2 cm high (pour, trash V1-V16, all four robots; 112 ball and 36
  can measures), and small parts and handles seen from the head 1-5 cm too tall (keycap, hang
  V1-V16). Go by the measured top (on a flat sheet, its centre height: write V1-V16), and take
  the table's height from a pixel on the bare table (scrape agilex V1-V16).
- A close that read well above that robot's holds on the part had it crooked, hooked on one
  finger or by its edge: "Dropped", a turn, a slip or a fall followed (pour agilex, arx L0-L15,
  V1-V16, 15 of 17; hang agilex V1-V11, arx V1, V11; scrape agilex V1, V6). Open, grasp again.
- A part pinched by a thin bar, a handle or one end swings about the line between the pads and
  hangs below the hand: a jug hung upright as the hand turned about that line (pour g1, g2op
  L0-L15), a scraper picked at pitch 60-65 hung 5-7 cm low, at pitch 90 it stayed level (scrape
  g2op V1, V6, L15; 7/7), a mug held by its handle was knocked off at the tree's height (hang arx
  V6, V16 without notes), and a tilted jug moved sideways pushed the tube into a lean (pour agilex
  V1 t36). Find the held part in a wrist picture after the lift and keep its lowest point clear.
- Right after a BLOCKED move or a stop on contact the fingers often did not move: an open read
  0.00-0.41 and the same again in place (hang arx V1-V16, 4/4, g2op L0, L15; write agilex L5, L15,
  V11 without notes; once it went to 0.92 in place: hang g2op L10 r4 t9), a close printed the full
  open gap as "(holding)" (hang agilex L15 t23-t31, arx V11 t20-t22). Compare the reading with the
  card's gaps and look before moving on; the fingers moved again after the hand had moved (write
  agilex L5, L15; hang arx L5-L15, V11).
- Words found most of these objects rarely or never (all robots, V1-V16, L0-L15 alike): bone and
  apple core 0/8 in scrape, ball 2/32 and pedal 0/5 in trash, 'cup rack' or 'cup tree' 0/10 in
  hang, puller 0/16 in keycap, jug and cylinder 0/7 in pour. A pixel on the object in the head
  picture measured it every time (all six tasks, V1-V16).
- After an object was swept, slipped or knocked away, measuring its old Thing returned the table
  (scrape arx L0 t16, g1 L0 t21; trash arx L5, L15, V11 t12, agilex V1 t18, g2op L0, V1 without
  notes). A result about as large as the table is the table: point at the object anew in a new
  picture.
- Measures at a pixel next to a gripper came back 10-27 cm long (keycap arx L0 t3, L10 t3, g2op
  L5 t3; trash agilex V6 t15, V11 t4, arx V1 t3, g2op V11 t4), and a wrist measure of a 1.7 cm
  cap 8.9 x 3.7 x 15.7 cm, 2.7 cm off (keycap arx L5 t18): compare a measured size with the
  part's first one, and measure before the hand comes close.
- One line or swing from the start pose to a low point passed through what stood in between: it
  pushed a can 3-24 cm (trash g2op L0, L10, L15, arx L0, g1 V1, V6, V11 without notes), knocked a
  standing handle over (keycap agilex L10 t3, L15 t4) and ran through the pen (write agilex V1-V16
  t3). Go up over it first, then stop above the target before going down.
- Pictures from look() reach you only after the whole cell has run: cells that looked, then homed
  and waited could not see the cup already down (hang arx V1 t19, V6 t11, V11 t12, L0 t11, L10
  t9). Look in a cell of its own before a motion that depends on what the picture shows.
- A pose beyond pitch 90 may print in its other form, 180 - pitch with yaw and roll turned 180, in
  results and state() (hang g1 L5 t10, L10 t11, g2op V16 t29; pour g2op L10, L15; scrape g1 V1
  t16, g2op V1 t14, agilex V1 t13): keep commanding the form you used.
- Free-arm looks ended many runs short of steps (scrape agilex V1: 582 steps of looks, arx V11:
  220; keycap L0-L15: 9 failed lifts after 22-39 motions; hang agilex L10): measure from the
  start pictures, and move the free arm only where no camera shows what you need, as for an item
  too near the robot for the head picture (scrape agilex V6, V16).
