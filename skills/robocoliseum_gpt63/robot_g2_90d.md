- Gripper words misled: "Dropped", "slipped out" or "closed fully (empty)" with the part still held,
  often by a rim or fingertips (coin L5 t10-t11, V11 t6, V16 t7; bearing L0 t4-t5; charging V11 t10;
  tissues L0-L15 7/8; plates L0, L15; trash L0, L10; blackboard L10 t9), and "holding" with nothing
  or an edge between the pads: 0.3 cm on a coin, 1-7 cm on a flat plate, 0.9 cm on a box (coin L15
  t26-t28; plates L5-L15, r1 L0-L15; conveyor L15 t9). Check the wrist picture.
- An open hand asked for a yaw without `roll` often arrived with its fingers half a turn round, the
  same grasp (coin 4/4, pen 8/8, straw 3/4, phone 12/12, building block 4/4; ethernet V6: yaw 35
  arrived as -145; conveyor L0 t2, t17, L10 t15): pass the yaw the result gives from then on, and
  keep in mind which end of a long part now lies toward the heading. Passing the old yaw, roll 0,
  turned the wrist round on the next move: 134 steps where about 20 would do (straw L5 t4).
- A partly open hand (`grip=0.35`) pointing down at `thing.grip_yaw` was refused, and the yaws
  offered closed along other lines; yaw ± 180, the same closing line, was reachable (coin L0-L15;
  4/4): ask for it. Fully open the fingers span about 9 cm and closed on the walls of a narrow
  opening (coin 3/3); at `grip=0.2`-`0.25` they went in (coin V16; 2/2).
- `pitch=90` (pointing straight down) reaches less far from the body than a tilted hand: over
  farther objects it was NOT reachable (a far gear 4/4, near ones reached: bearing V1, V11; the
  phone in its holder 4/4; a box lid 2/4; an eraser far out on a desk, blackboard L0-L15; a
  bin's middle, trash L5-L15; a high table top, cartons r1 L15), nor 0.72 m or more ahead over
  the conveyor (conveyor L0-L15), and over a far box it got only about 9 cm above its top (coin L0
  t8-t9). A tilted hand, pitch 45-75, reached those (blackboard, trash, cartons; a far red box,
  conveyor L0). Where pitch 90 reached, keep it: over boxes tilted hands stopped short or
  held nothing (conveyor L5-L15, V1-V16 r3; 0/9).
- A waist turn of about 20 degrees toward the object made pitch 90 reachable (phone L0, L10, V1-V16;
  7/7). A turn of -15 did not help the left hand over a box beyond the body's middle; a point 10 cm
  nearer at the same angles, then a line, reached it (coin V16 t9-t16). Else take a pose the dry run
  or the refusal offers, except with a held part fixed in place: the right hand to an object on the
  robot's left reached at pitch 60 with yaw 60-90, not yaw 0-30 (bearing L5, L15); a key held in its
  lock dropped in the offered yaw-90 pose (shutter V16 r3). A turn of -19 before the pick left a
  plug out of the left hand's reach (ethernet probe L0 r5).
- A waist turn swings both arms and whatever a hand holds with it: a held plug was swung into the
  router (insert_ethernet_cable L10). Lift a held object clear before turning. A turn of
  29-39 degrees toward a part far on the other side let the far hand take it at pitch 60, and
  turning back carried it (bearing V6, V16; 4/4); in L5 and L15 such reaches ended 8 cm short.
  Holding something fixed it does not: on a door lever the hand slipped off within 1-3 turns, or
  stayed on while the reply listed the hands as turned with the waist (door L0-L15; 7 tries).
- Waist turns took 86 steps at 19 degrees, 92 at 23, 100 at 29, 112 at 39, each way (bearing V6,
  V16; phone V1, V16; ethernet V6, V16). Swings with a held part took 46-158 steps (ethernet V6 t12,
  V16 t17; charging L0 t22, L10 t19): a dry run gives the number of steps before moving.
- Pointing down, the palm sits about 5.5 cm above the grasp point: lowered over a post, the hand
  stopped with its palm on the post's top at that depth (bearing L5, L15, V1, V11, V16; 7 times).
- The pads swing forward as the hand closes. At the actual pitch check the leading pad
  against the held plug in the wrist image before approaching the panel (ethernet L5 r5
  t12-t20). On a long reach compare robot.state() with the requested pose while clear of
  contact. Correct only a visible miss of the held front, then check again. A blocked
  hand can also tip down (ethernet probe L0 r5, T2 t38 6.3, untested as written).
- When the hands came close together a wrist camera went dark: the right in pen cap 4/4, the left
  too in V1 t10; zoomed head pictures showed only the arms there, and the move result did not tell
  (pen cap L0-L15): neither wrist is sure to show the fit.
- A straight lift right after a close was often refused: low over the table (charging L0 t14, L10
  t15, L15 t11, t13; ethernet V11 t8), at a table's edge (cartons L0 t7, t15, L10 t22).
  `path='swing'` with the same angles lifted the part (charging L0 t17, 62 steps), so did a small
  yaw change (ethernet V11 t9) or yaw 0 or a point nearer the body (cartons L0 t10, L10 t24). The
  offered yaw change kept the part at 30 degrees (charging L10 t16), lost it at 60 (L15 t14); the
  offered pitch change, 63 to 50, dropped a parcel (cartons L0 t15-t16). At pitch=25 an 8 cm
  straight lift right after a close went 8/8 (ethernet L5 r5 t6, t23; probe L0, L5 r5).
- Right after a low release, 10 cm back and 10 cm up from a level hand was refused, and 5 cm each
  went (building block L0 t16-t17, L10 t12-t13; 2/2). A refused move stops the rest of that python
  call: wait before the back-off, or dry-run it.
- From a lift pose one line reached a level hand at yaw -90 (left) or yaw 90 (right) 15 of 16 times,
  also holding the phone (building block V1, V6, V16; straw V1-V16; charging V1-V16); the other one
  went by a swing (building block V11 t8). In straw L5 and L10 it had no line: roll 180, then roll 0
  reached it (straw L15, 194 steps). Turning a lifted hand level to yaw 0 or 180 there was refused
  (straw V11 t6; building block V11, L0, L10).
- Turning `pitch` from 90 to 0 turns a held part about the pads' closing line: choose that line at
  the grasp so that the face you need comes up (building block V1-V16; 6/6).
- A `roll=90` hold puts the lower finger under the part: releases over an opening stuck on it
  (building block V1, V11, V16; 0/5).
- A held part moved in the grip unreported: a thin part pinched across the pads at `pitch=90` tilted
  25-35 degrees in a push or a pitch change (pen cap V1, V6); stalled contact moves shifted or
  turned an eraser (blackboard L15 t21-t31; r1 L0, L10, L15); a key held by its bow stayed held
  through 21 pushes (shutter L5-L15). Check the wrist picture after a stall, before letting go.
- A result "±6 mm" means the hand reached the pose only to within that much: the grasp, and so the
  held part, sits that far off the commanded point (phone L5 t10-t11).
- Moving the other hand aside to use its wrist camera as a side view cost 69-89 steps and was
  refused once (ethernet V1, V11, V16).
- Twice the arm stopped following after a pre-pose: moves said BLOCKED or short with nothing
  moved, a waist turn read short, the gripper read open 1.00 after a close and "holding ~9.0 cm"
  with fingers that never moved (ethernet L0 r5 t5-t12, V6 r5 t6-t11); nothing tried moved it
  again. "holding" also stayed on with the plug fallen to the table (ethernet probe L0 r5):
  check the wrist picture.
- goto('both', by=...) moved both hands together, about 15 steps per 4 cm, and was refused when
  either arm could not reach; it asked the angles of the last command or body(), not those a load
  tipped the hands to (asked -38 at -41 to -52, 4 to 16 degrees off; L5 r9); refused near the top
  of a shutter lift, 4, 2 or 1 cm still went (probe L0, L5 r9; 16 of 18 lifts); tipped by a load,
  both would not back off, one hand at a time 5 cm back went (shutter probe L0 r5; 21 moves).
- Closed hands pressed on a wall: fingertips down (pitch 45) tipped to 72 under the load and slid,
  fingertips up (pitch -45) drifted to -31, came back to -43 and held (shutter probe L0 r5); lifting
  a shutter they tipped on: from a grasp point 4 cm above the lowest -43..-48 after the torso and
  -60..-66 at the top (8/8), from the lowest, pressed 2 cm again after the first torso step,
  -27..-29 and -30..-35 (probe L0, L5 r9; 7/7). Aimed 1.2-1.5 cm past the head-measured face they
  stopped with the grasp point 3.1-3.9 cm before it (shutter probe L0 r5).
- A press pose that passed its dry run from the start pose was refused from an approach 3.5 cm
  back, and 4 cm higher it went (shutter probe L0 r5): dry-run it again from the approach.
- Pressed hands re-aimed with absolute targets stopped 4.2-4.5 cm short (L5, V6 r9); a re-seat to
  pitch -45, 3.5 cm deeper, was refused: "reachable instead: pitch -30 at the same point" (probe L5
  r9). Move pressed hands with by= only.
- Pushing a shutter up, 4 cm rises flipped the hands to pitch +24..+28 or tipped them to -78 and
  lost it (probe L0, L5 r9; 0/4); 8 cm rises, smaller only at the top, took it up (18/18).
