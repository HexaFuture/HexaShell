"""The robots' motions behind the robot calls in Season II: the arms that move (``protocol.Robot.arms``: both, on
every robot), their grippers and the G2's waist turn.  Each robot motion is one chunk of rows: one reply to the
benchmark, one dispatch (:mod:`.budget`).

Frames: the world of the robot calls is ``base_link`` (x forward, y left, z up; it moves only when the chassis
does: ``drive``, on the WBC board).  An arm is solved in its ``arm_base_link`` (:mod:`.kinematics`), which the waist
carries (the G2's turn, the G1's lift and pitch); where it is comes with every observation.

Rows: one row is one step.  The simulator plays a chunk one row per step: it sets the row's JOINT_ABS targets
as they are (no smoothing) and reads the state, each served at a physics step, so a row lasts about
``ROW_SUBSTEPS`` physics steps of simulated time (8.3 ms at 240 Hz, 16.7 ms at 120 Hz), not 1/30 s.  After the
last row it waits up to a second of wall time for the arms to arrive before it sends the next request - where
physics runs slowly (liquid; a busy GPU: a few steps a second) the arms are still on the way then; the grippers
are not waited for, and physics goes on while the model thinks.  A joint follows its target with the lag of its
drive (``Build.tau_s``) and no faster than its velocity limit, so a motion's rows are paced within what the
joints follow - none faster than ``PACE_SHARE`` of its limit, the grasp point at most ``HAND_M_S``
(``NEAR_M_S`` in the last ``NEAR_END_M`` of a move, where it may meet something), the hand's turn at most
``TURN_DEG_S``, ramping up and down over ``RAMP_S`` at the ends - and each row's targets run ahead of the path
by the drive's lag, so that the joints end each row where the path is; the path's end is held ``END_ROWS``
rows more.  A motion runs to its end - nothing stops it halfway - and is judged from the request after its
chunk: reached; blocked (the grasp point ended ``LAG_M`` or more behind its command: it is pressing on
something, and keeps pressing until the next motion); dropped (what the gripper held slipped out: the fingers
closed ``DROP_GAP_M`` further; a five-finger hand's: :mod:`.dexterous`).

- ``goto``: a straight line of the grasp point (waypoints every ``STEP_M`` and ``STEP_DEG``, each solved from
  the one before with its spare freedom leaning toward the joints that reach the target; a joint jumping more
  than ``JUMP_RAD`` between two waypoints gets waypoints between them, up to ``SPLITS`` halvings, and still
  jumping it breaks the line; the turn is spread evenly, else in the line's first or second half,
  ``SCHEDULES``) or a swing of the joints (all joints in proportion).  'auto' is the line, else a swing that
  keeps the grasp point within ``SWING_OFF_M`` of it and at most ``SWING_DIP_M`` below its lower end.  An
  open, empty gripper with roll left out may arrive with its fingers half a turn round (the same grasp): when
  the asked way has no line, or pointing at least ``FLIP_PITCH`` down when that saves ``FLIP_SAVE_ROWS`` and
  ``FLIP_SAVE_SHARE`` of the rows; the result's note says so, and after a steep one a closed gripper keeps that
  heading (``ALIAS_DEG``).  ``speed`` (m/s, ``SPEED_MIN_M_S`` up to ``HAND_M_S``) caps the grasp point's pace
  for that one move, the slow end included (the write task's pen strokes; only its skill tells it); a
  capped move of more than ``SPEED_MAX_ROWS`` rows is refused.
- ``gripper``: the hand's command for an opening (:class:`.kinematics.Hand`), ``GRIP_S`` of rows for a full
  stroke (less for part of one, at least ``GRIP_MIN_S``).  A close that ends with the pads ``HOLD_GAP_M`` or
  more apart holds something (under ``THIN_HOLD_M`` with a note: maybe only the fingertips on its top).
- ``hand`` (five-finger hands: the dexmanip board's Wuji, :mod:`.dexterous`): a hand's shape and opening, which
  set the arm's grasp point (the shape's working point); ``gripper`` and ``goto(grip=)`` set the opening of a
  pinch, tips, clamp or wrap, and no approach arrives half a turn round (the hand is not symmetric).  A relative
  move (``by=``) of an arm left pressing by a contact motion starts from where it was sent, not where it stopped,
  so it presses on while what stopped it stays there (a box squeezed between the palms is lifted with
  ``goto('both', by=...)``); its result says from the readings whether it still presses, and how far it moved of
  the offset asked.  A contact motion that ends at its command says which fingers it bent, if any.  What a hand
  holds, and a catch not yet known to hold (a wrap's, tips' or clamp's), are judged after every motion
  (:mod:`.dexterous`).
- ``home``: lift a low hand, then swing the arms to their start joints (both: the waist too, and on the WBC
  board the body's posture), in one chunk; the head stays as it is.
- ``wait``: hold everything for n rows.
- ``waist``: turn the G2's torso about the vertical (the arms turn with it), then hold ``WAIST_SETTLE_S`` of
  rows (the simulator does not wait for the waist; the G2_crsB build's slower one: ``SLOW_WAIST_SETTLE_S`` plus
  ``SLOW_WAIST_SETTLE_S_PER_RAD`` a radian).
- ``drive`` (a robot whose chassis drives: the WBC board): one pose target for the base - forward, left (m) and
  a turn, from where it stands - in every row of one chunk, paced by ``DRIVE_M_S`` and ``DRIVE_RAD_S`` (see
  there); the arms, grippers and waist hold.  The simulator reports the chassis as zero at every request, so the
  base's move is read from the head pictures before and after the drive (:mod:`.odometry`): the result gives
  what was asked and what the pictures read (or that they cannot tell: after a large turn, or without a depth
  picture from before), a note when the base hardly moved or ended away from where it was sent, and a hand
  pushed off its pose on the way.
- ``body`` (the WBC board's G2: :mod:`.body`): the torso's lean and the shoulders' height, on its three pitch
  joints (the waist's turn and roll kept), paced by ``BODY_RAD_S``, then ``BODY_SETTLE_S`` held; refused when an
  arm, held as it is, would come within ``FLOOR_CLEAR_M`` of the floor on the way.  The simulator waits for a
  free-base robot's whole body after a chunk, so the posture is read when it has arrived.
- ``head`` (the same robot): turn and tip the head on the torso, paced by ``HEAD_RAD_S``; its camera moves with it.

The other arm, the grippers and the waist hold what was last sent; an arm that does not move (none in Season
II) holds its start.
"""

from __future__ import annotations

import dataclasses

import math

import numpy as np

from ...errors import Refused
from ...geometry import angle_between, homogeneous, invert, rot_z, slerp, wrap_deg
from ...robot import results as R
from ..pose import rotation_of, shown_angles, shown_near, turn_deg
from . import body as body_model
from . import dexterous as D
from . import kinematics
from . import odometry
from . import wuji
from . import protocol as P
from .link import NATIVE, EpisodeLink, copy_row

# -- planning ------------------------------------------------------------------------------------------
#: line waypoints: at most this far (m) and this much turn (degrees) apart
STEP_M = 0.01
STEP_DEG = 4.0
#: no joint moves more than this (rad) between two waypoints of a line: a bigger jump is halved (the
#: waypoint between solved) up to SPLITS times, and a line that still jumps is no line (the wrist would flip)
JUMP_RAD = 0.25
SPLITS = 3
#: how the hand's turn is spread along a line (the grasp point always moves evenly along it): with
#: the move, in its first half, in its second half - tried in this order
SCHEDULES = ("even", "turn_first", "turn_last")
#: path='auto' swings the joints only when no line leads there and the grasp point then stays this
#: close (m) to the straight line and dips at most SWING_DIP_M below its lower end
SWING_OFF_M = 0.03
SWING_DIP_M = 0.01
#: a swing's waypoints (for its pace and the check above): at most this far apart in every joint (rad)
SWING_SAMPLE_RAD = 0.05
#: the fingers may arrive half a turn round (the same grasp for an open gripper; roll left out):
#: pointing at least this steeply, whichever way is shorter; less steeply, only when the asked way has
#: no line (the wrist camera then sees upside down, which misleads)
FLIP_PITCH = 85.0
#: ... and there, the turned way is taken when its chunk is shorter by at least both of these
FLIP_SAVE_ROWS = 15
FLIP_SAVE_SHARE = 0.25
#: results print a hand pointing at least this steeply with its heading as the yaw (roll 0)
FOLD_PITCH = 80.0
#: after such a turned approach, a closed gripper asked for the yaw first asked (within this) keeps the
#: fingers' heading: the turn would take what it holds half a turn round
ALIAS_DEG = 20.0
#: a refused pose's suggestions: a tilted hand (at least this pitch) that does not reach is offered the yaw
#: half a turn round (tilted from the other side, the open fingers' line seen from above the same); a hand
#: pointing down that reaches its pose but has no straight line there is offered the nearest of these yaw
#: offsets that has one, at most LINE_ALTERNATIVES of them
OTHER_SIDE_PITCH = 20.0
LINE_ALTERNATIVE_YAWS = (30.0, -30.0, 60.0, -60.0, 90.0, -90.0, 120.0, -120.0, 180.0)
LINE_ALTERNATIVES = 2
#: a two-hand move refused for a hand's line (native runtimes): how far both lines lead together is found by
#: halving the offset this many times, and offered when it is at least BOTH_LEAST_M
BOTH_HALVINGS = 5
BOTH_LEAST_M = 0.01
#: robot.reach (without it, g1 episodes spent a third of their time on dry runs used as a scanner of which angles
#: reach a point, 43-51% of them refused): the angles tried at the point, each a quick solve from the joints now, the
#: last command and the start, nothing sent - the pitches REACH_PITCHES (or the one given); pointing steeply
#: (FOLD_PITCH or more) the fingers' heading every REACH_YAW_STEP degrees over half a turn (a gripper is the same
#: half a turn round; a five-finger hand every REACH_HAND_YAW_STEP over the whole turn), tilted the heading from
#: the arm's base to the point and REACH_HEADING_OFFSETS round it
REACH_PITCHES = (90.0, 75.0, 60.0, 45.0, 30.0, 15.0, 0.0)
REACH_YAW_STEP = 15.0
REACH_HAND_YAW_STEP = 30.0
REACH_HEADING_OFFSETS = (-60.0, -30.0, 0.0, 30.0, 60.0)
#: each angle is solved from the joints now and the start, then from the joints of each neighbouring angle
#: reached (a quick solve from three fixed seeds missed one angle in five that its neighbours reach), this many
#: iterations a start
REACH_ITERATIONS = 100
#: ... a try given up once this many iterations in a row came no nearer (kinematics.STALL_GAIN_M)
REACH_STALL = 12
#: a row of robot.reach with nothing reached from the joints now, the start or a neighbour: random starts
#: (RANDOM_SEEDS of them) at up to REACH_ANCHORS of its cells, and at the cells beside a reached one, REACH_ANCHOR_TRIES
#: tries in all (8 points per arm and robot, every cell checked by the full solve: g1 1 of 336 cells missed,
#: g2_omnipicker, agilex and arx none; 2.5-6 s a call on a loaded machine, 120 tries: g1 10 missed)
REACH_ANCHORS = 5
REACH_ANCHOR_TRIES = 240
#: robot.tool: a tool point at most this far (m) from the grasp point (a pen, a jug, a scraper: 6-12 cm)
TOOL_MAX_M = 0.40
#: random IK seeds tried when the joints now, the last command and the start do not reach a pose (the same
#: seeds every time, so that a dry run and the move after it plan alike, and in every episode: they do not
#: follow the case or the episode's number)
RANDOM_SEEDS = 12
#: a move asked right after its dry run, with the arm's joints within this (rad) of where they were and the
#: waist where it was, follows the dry run's plan
DRY_KEEP_RAD = 0.01

# -- pace -----------------------------------------------------------------------------------------------
#: a row's simulated time: ROW_SUBSTEPS physics steps (genie_sim 3.6 pi_env.step serves the row's targets and
#: the state read each at a physics step; measured: 8.3-9.4 ms at 240 Hz, 16.7 ms at 120 Hz, 33 ms at
#: 60 Hz); PHYSICS_HZ when the configuration gives no rate
ROW_SUBSTEPS = 2
PHYSICS_HZ = 120
#: a stage's step limit counts rows (one action row is one step; the wait for the arm after a chunk is not
#: counted), so motions go briskly, within what the drives follow: each joint at most PACE_SHARE of its
#: velocity limit (at its fastest, the start of a row), the grasp point HAND_M_S (NEAR_M_S in the last
#: NEAR_END_M), the hand's turn TURN_DEG_S (per simulated second: at 120 Hz 2 cm, 6 mm and 6 degrees a row);
#: the pace ramps up and down over RAMP_S at the ends
PACE_SHARE = 0.7
HAND_M_S = 1.2
NEAR_M_S = 0.36
NEAR_END_M = 0.03
#: goto(arm, [points]): the most points one motion goes through (strokes, a wipe, a way round)
PATH_POINTS_MAX = 40
TURN_DEG_S = 360.0
#: goto(speed=): the grasp point's top speed for one move (m/s), from SPEED_MIN_M_S up to HAND_M_S (it caps
#: NEAR_M_S too); a move it stretches past SPEED_MAX_ROWS rows is refused rather than sent (a stage's steps are
#: rows)
SPEED_MIN_M_S = 0.01
SPEED_MAX_ROWS = 1200
RAMP_S = 0.1
#: the default ramp of profile(), in rows (RAMP_S at PHYSICS_HZ)
RAMP_ROWS = RAMP_S * PHYSICS_HZ / ROW_SUBSTEPS
END_ROWS = 2
#: the share of the drives' lag the targets run ahead by (RobotDriver._lead)
LEAD_GAIN = 1.0

# -- judging --------------------------------------------------------------------------------------------
#: blocked: the grasp point this far (m) behind its command after the chunk
LAG_M = 0.02
#: a contact push (no Blocked) that ends this far (m) behind its command met something: it says so (of the moves
#: that raised nothing in the learning runs, contact pushes included, 85% ended within 3 mm of their command and
#: 94% within 8 mm; pushes stopped by a socket ended 11-21 mm behind and read as plain "short of target")
CONTACT_STOP_M = 0.008
#: five-finger hands: an opening this wide is the hand open (an empty hand there is open, not a missed close)
OPEN_HAND = D.OPEN_HAND
#: a move within these of its target reached it
REACHED_MM = 10.0
REACHED_DEG = 3.0
#: a pose the arm misses by at most these is accepted: it goes to the closest pose it reaches (noted)
NEAR_MM = REACHED_MM
NEAR_DEG = REACHED_DEG

# -- the gripper, waiting, the waist, home ----------------------------------------------------------------
#: simulated seconds of a full stroke of the gripper (open to closed takes about 35 rows at 120 Hz on both G2
#: grippers: 40 rows there), and of the shortest
GRIP_S = 2.0 / 3.0
GRIP_MIN_S = 1.0 / 6.0
#: a close that ends with the pads at least this far apart (m) holds something
HOLD_GAP_M = 0.003
#: a hold with the pads less than this far apart (m) gets a note: something thin, or the fingertips came down on
#: top of the object instead of around it (the ctek90d read about 3 mm on a phone's top, and the lift left the
#: phone on the table)
THIN_HOLD_M = 0.006
#: (no note for a wide hold that barely closed: the ctek90d read 7.3 cm on a can measured 6.3 cm that it held,
#: lifted and carried, and 7.6 cm on a 3 cm plug that it did not hold; only the object's size tells them apart)
#: holding: the pads closing this much further (m) gets a note (what it holds moved in the fingers, or they settled
#: on it) and becomes the new reading to compare with; it is Dropped only once the pads read nearly together
#: (DROP_EMPTY_M: the hand holds nothing).  Closing DROP_GAP_M further used to be Dropped: in a full test run 145 of
#: the 622 Dropped of the grippers were on pads that stayed apart and still held (30 % of those whose
#: outcome the records tell), and after one false Dropped a real loss went unsaid
DROP_GAP_M = 0.004
#: the pads this close together (m) or closer: empty (the Agilex reads 0.3-1 mm on thin things it holds)
DROP_EMPTY_M = {"agilex_gripper": 0.0005}
DROP_EMPTY_DEFAULT_M = 0.001
#: a close's chunk: the stroke's time and this long more (simulated s), for the pads to stop on what they meet before
#: they are read (in a test run, closes shorter than 40 rows at 120 Hz closed 4 mm or more further by the next request
#: 43-45 % of the time, full-stroke closes 16 %)
GRIP_SETTLE_S = 0.25
#: a close whose pads read less than GRIP_UNMOVED_M from where they were, from at least GRIP_WIDE_M apart, was read
#: before they moved (the ARX's and Agilex's readings come late: 10-19 % of their closes in a test run, the
#: next chunk had them closed): held GRIP_SETTLE_S more (one dispatch) and read again
GRIP_UNMOVED_M = 0.001
GRIP_WIDE_M = 0.008
#: an open whose pads read at least this much wider (m) than they held let go
GRIP_OPENED_M = 0.005
WAIT_MAX = 150
#: the task card's typical motions (RobotDriver.typical_steps): a 10 cm straight move (the first of these offsets
#: with a line from the start pose, m), a turn of the waist and of the head and a lean of the torso (deg), a drive
#: (m) and a turn of the base (deg)
TYPICAL_LINES = ((0.0, 0.0, 0.10), (0.0, 0.0, -0.10), (0.10, 0.0, 0.0))
TYPICAL_TURN_DEG = 20.0
TYPICAL_DRIVE_M = 0.3
TYPICAL_BASE_TURN_DEG = 45.0
#: the waist: its yaw joint (body joint 5, about the vertical), how fast it turns (rad per simulated second:
#: 0.04 a row at 120 Hz), the most (deg), the simulated seconds held after a turn (20 rows at 120 Hz)
WAIST_YAW = 4
WAIST_RAD_S = 2.4
WAIST_LIMIT_DEG = 170.0
WAIST_SETTLE_S = 1.0 / 3.0
#: the G2_crsB build's waist (finemanip, WBC; the Wuji build has the same body) follows its command slowly: 35
#: rows after a 20-degree turn was sent it read 60-72 % of the way, 1.3-1.5 s after the start 97-100 % (35
#: degrees: 99 % at 1.7 s); the G2 omnipicker's read 99 % after 37 rows.  These robots hold this long after a turn (s), plus
#: this much per radian turned
SLOW_WAIST_ROBOTS = ("g2_90d", "g2_wuji")
SLOW_WAIST_SETTLE_S = 0.9
SLOW_WAIST_SETTLE_S_PER_RAD = 0.8
#: home lifts a hand first when it is this much (m) below its start height
HOME_LIFT_M = 0.05
#: the chassis (the WBC board's robot).  The simulator's chassis servo takes a chunk's rows as DRIVE_ROW_S each,
#: whatever a row's physics time, and steers the base to the chunk's pose target by then (at most 1 m/s and 1.57
#: rad/s); after the chunk it holds that target and waits for the base to stop before its next request.  A drive's
#: rows pace it at DRIVE_M_S and DRIVE_RAD_S of that time (at least DRIVE_MIN_S): in a probe (G2,
#: open_the_door) 0.3 m forward and 0.2 m left in 60 rows each ended 1 mm off, +30 and -30 degrees in 60 rows
#: 0.2 degrees off; 0.6 m in 30 rows ran the right hand into the door frame.  In a later probe (deliver_tissues
#: and transport_cartons, nothing held) drives of 0.3 and 0.6 m at 0.15, 0.30 and 0.45 m/s and turns of 45
#: degrees at 30, 60 and 90 degrees/s ended as near as the head pictures read them at every pace (within 2 cm and
#: 3.5 degrees), the hands riding along within 2 mm at 0.15 and 0.30 and swaying 3-9 mm on the turns at 0.45.  A
#: drive goes at DRIVE_M_S and DRIVE_RAD_S, or at DRIVE_HELD_M_S and DRIVE_HELD_RAD_S while a gripper holds
#: something (not probed faster).  One drive goes at most DRIVE_MAX_M and DRIVE_MAX_DEG; a hand that
#: ends DRIVE_PUSHED_M or more off its commanded pose met something on the way
DRIVE_ROW_S = 1.0 / 30.0
DRIVE_M_S = 0.30
DRIVE_RAD_S = math.radians(60.0)
DRIVE_HELD_M_S = 0.15
DRIVE_HELD_RAD_S = math.radians(30.0)
DRIVE_MIN_S = 1.0
DRIVE_MAX_M = 1.5
DRIVE_MAX_DEG = 180.0
#: a drive whose move, as the head pictures give it (:mod:`.odometry`), ends this far (m, and per metre asked) or
#: this many degrees (and per degree asked) from what was asked gets a note; one that moved less than
#: DRIVE_STILL_M and DRIVE_STILL_DEG did not move; the move read stands for the asked one in what perception
#: knows (the world's shift) when at least DRIVE_TRUST matched points agree with it
DRIVE_OFF_M, DRIVE_OFF_PER_M = 0.08, 0.2
DRIVE_OFF_DEG, DRIVE_OFF_PER_DEG = 6.0, 0.2
DRIVE_STILL_M, DRIVE_STILL_DEG = 0.03, 2.0
DRIVE_TRUST = 25
DRIVE_PUSHED_M = 0.02
#: the simulator's chassis servo steers to a chunk's pose target the shorter way round, its heading error taken in
#: (-180, 180] degrees each tick (geniesim pi_env), so a half turn has no shorter way.  In our WBC runs, 23
#: of the 196 drives asked to turn 180 degrees read 0-74 degrees round (15 at open_the_door, 7 of them with a hand
#: pushed 37-190 mm; 8 at the conveyor, 6 holding a box).  In later probes all 31 half turns sent as one
#: chunk (24 with nothing held, 4 holding a box, 3 holding the tissues tray) went round in full, so a drive stays one
#: chunk: two halves cost a dispatch and about 8 s a half turn for a gain not shown
#: the body (robot.body / robot.head: the WBC board's G2_crsB, whose base is free).  Its pitch joints go at most
#: 1.21 rad/s (URDF); in a probe (pick_up_trash) ramps of 0.27-0.77 rad/s to leans of 19-71
#: degrees (shoulders 0.58-1.25 m high) ended within 0.01 rad by the next request and held still, a 71-degree
#: lean for 120 rows too; in a later one (the drive's above) a 30-degree lean at 0.6, 0.9 and 1.2 rad/s ended
#: as near its command at each pace (0.8 degrees), the hands lagging the torso 6-14 mm at its end at 0.6 and 0.9,
#: 17-20 mm at 1.2.  A posture moves the pitch joints at BODY_RAD_S (BODY_HELD_RAD_S while a gripper holds
#: something, not probed faster), then holds BODY_SETTLE_S; leans are
#: asked within BODY_LEAN_DEG (the probe's range, rounded); a posture that reads more than BODY_OFF_RAD off its
#: command after the move gets a note.  The floor is FLOOR_Z in base_link (the wheels' axles 0.03 m up, 0.07 m
#: in radius); an arm's points (its joints from the third on, the grasp point, the fingertips) keep FLOOR_CLEAR_M
#: above it while the body moves, unless one starts lower (then it may not go lower).  The head turns (+-0.781
#: rad) and tips down (-0.018..0.523 rad) at HEAD_RAD_S (its joints: 2.5 rad/s), then holds HEAD_SETTLE_S
BODY_ROBOTS = ("g2_90d",)
BODY_RAD_S = 0.9
BODY_HELD_RAD_S = 0.6
BODY_SETTLE_S = 0.2
BODY_LEAN_DEG = (0.0, 75.0)
BODY_OFF_RAD = 0.03
FLOOR_Z = -0.04
FLOOR_CLEAR_M = 0.03
HEAD_RAD_S = 1.0
HEAD_SETTLE_S = 0.15
HEAD_YAW_DEG = 44.0
HEAD_PITCH_DEG = (0.0, 29.0)


def check_arm(arm, arms=kinematics.ARMS) -> str:
    """``arm`` when it is one of the arms that move (``arms``)."""
    if arm in arms:
        return arm
    if len(arms) == 1:
        if arm in kinematics.ARMS or arm == "both":
            other = next(a for a in kinematics.ARMS if a != arms[0])
            raise Refused(f"this robot moves only its {arms[0]} arm (the {other} one stays as it is): "
                          f"use arm='{arms[0]}'")
        raise Refused(f"arm must be '{arms[0]}' (the only arm that moves), not {arm!r}")
    raise Refused(f"arm must be 'left' or 'right' (or 'both' where a call allows it), not {arm!r}")


def opening_of(value) -> float:
    words = {"open": 1.0, "close": 0.0, "closed": 0.0}
    if isinstance(value, str):
        if value.lower() not in words:
            raise Refused("an opening is 'open', 'close' or a number 0..1")
        return words[value.lower()]
    try:
        g = float(value)
    except (TypeError, ValueError):
        raise Refused("an opening is 'open', 'close' or a number 0..1") from None
    if not (0.0 <= g <= 1.0):
        raise Refused("an opening is 'open', 'close' or a number 0..1")
    return g


def points_of(value) -> list[np.ndarray] | None:
    """goto's ``xyz`` as a list of points (two to PATH_POINTS_MAX world points); None: one point (or none)."""
    if value is None or isinstance(value, np.ndarray) and value.ndim < 2:
        return None
    if not isinstance(value, np.ndarray) and not (isinstance(value, (list, tuple)) and value
                                                  and isinstance(value[0], (list, tuple, np.ndarray))):
        return None
    pts = []
    for v in value:
        try:
            p = np.asarray(v, float).reshape(-1)
        except (TypeError, ValueError):
            p = np.zeros(0)
        if p.size != 3 or not np.all(np.isfinite(p)):
            raise Refused("goto(arm, [points]): each point is three numbers (x, y, z) in metres")
        pts.append(p)
    if len(pts) > PATH_POINTS_MAX:
        raise Refused(f"goto(arm, [points]) takes at most {PATH_POINTS_MAX} points")
    return pts if len(pts) > 1 else None


def vector_of(value, name: str = "by") -> np.ndarray:
    try:
        v = np.asarray(value, float).reshape(-1)
    except (TypeError, ValueError):
        raise Refused(f"{name} is three numbers (dx, dy, dz) in metres") from None
    if v.size != 3 or not np.all(np.isfinite(v)):
        raise Refused(f"{name} is three numbers (dx, dy, dz) in metres")
    return v


def top_speed(value) -> float | None:
    """goto(speed=): None, or the grasp point's top speed in m/s, SPEED_MIN_M_S..HAND_M_S."""
    if value is None:
        return None
    text = f"speed is the grasp point's top speed in m/s, from {SPEED_MIN_M_S:g} to {HAND_M_S:g}"
    if isinstance(value, (bool, str)):
        raise Refused(text)
    try:
        v = float(value)
    except (TypeError, ValueError):
        raise Refused(text) from None
    if not math.isfinite(v) or not SPEED_MIN_M_S <= v <= HAND_M_S:
        raise Refused(text)
    return v


def check_slow_rows(rows: int, top: float) -> None:
    """A move goto(speed=top) stretches past SPEED_MAX_ROWS rows (the steps a call reports) is refused."""
    if rows > SPEED_MAX_ROWS:
        raise Refused(f"at most {top:g} m/s that move would take {rows} steps, more than {SPEED_MAX_ROWS}: "
                      f"split it into shorter moves, or go faster")


def _xyz(p) -> str:
    return "(" + ", ".join(f"{float(v):.3f}" for v in p) + ")"


def _tup(p, nd: int = 4) -> tuple:
    return tuple(round(float(v), nd) for v in p)


def _miss(sol) -> float:
    return sol.pos_err_m + 0.01 * sol.rot_err_deg


def _tidy(angles) -> tuple[float, float, float]:
    """Angles that would print as -180 print as 180."""
    return tuple(float(v) + 360.0 if -180.5 < float(v) <= -179.5 else float(v) for v in angles)


def _share(schedule: str, t: float) -> float:
    """How much of the turn is done at ``t`` (0..1) of the way along a line."""
    if schedule == "turn_first":
        return min(1.0, 2.0 * t)
    if schedule == "turn_last":
        return max(0.0, 2.0 * t - 1.0)
    return t


def half_turn(angles) -> tuple[float, float, float]:
    """The same hand with its fingers half a turn round about the way they point:
    Rz(y) Ry(p) Rx(r + 180) = Rz(y + 180) Ry(180 - p) Rx(r) - pointing steeply, written with the yaw
    turned (as results print it), otherwise with the roll."""
    p, y, r = (float(v) for v in angles)
    if abs(p) >= FOLD_PITCH:
        return (round(wrap_deg(180.0 - p), 2), round(wrap_deg(y + 180.0), 2), r)
    return (p, y, round(wrap_deg(r + 180.0), 2))


def profile(costs, ramp: float = RAMP_ROWS) -> list[tuple[int, float]]:
    """The rows of a path of segments that would take ``costs`` rows each at full pace, the pace ramping up and
    down over ``ramp`` rows at the ends: per row, (segment index, share of that segment done)."""
    c = np.asarray(costs, float).reshape(-1)
    total = float(c.sum())
    if total <= 1e-9:
        return []
    if total >= ramp:
        duration = total + ramp

        def done(t: float) -> float:
            if t < ramp:
                return t * t / (2.0 * ramp)
            if t > duration - ramp:
                return total - (duration - t) ** 2 / (2.0 * ramp)
            return ramp / 2.0 + (t - ramp)
    else:
        duration = 2.0 * math.sqrt(total * ramp)

        def done(t: float) -> float:
            if t <= duration / 2.0:
                return t * t / (2.0 * ramp)
            return total - (duration - t) ** 2 / (2.0 * ramp)

    n = max(1, math.ceil(duration - 1e-9))
    cum = np.concatenate([[0.0], np.cumsum(c)])
    out = []
    for k in range(1, n + 1):
        s = min(total, max(0.0, done(duration * k / n)))
        i = min(max(int(np.searchsorted(cum, s, side="right")) - 1, 0), len(c) - 1)
        frac = 1.0 if c[i] <= 1e-12 else min(1.0, max(0.0, (s - cum[i]) / c[i]))
        out.append((i, frac))
    out[-1] = (len(c) - 1, 1.0)
    return out


def rows_of_time(seconds: float, row_s: float) -> int:
    """Rows that last at least ``seconds`` of simulated time."""
    return max(1, math.ceil(seconds / row_s - 1e-9))


def grip_rows(hand: kinematics.Hand, before: float, after: float, row_s: float = ROW_SUBSTEPS / PHYSICS_HZ) -> int:
    """Rows (of ``row_s`` each) for the gripper to go from one command to another."""
    stroke = abs(float(after) - float(before)) / abs(hand.open_value - hand.closed_value)
    return max(rows_of_time(GRIP_MIN_S, row_s), rows_of_time(GRIP_S * min(stroke, 1.0), row_s))


@dataclasses.dataclass
class GripperStatus(R.ArmStatus):
    """robot.state() of an arm with a two-finger gripper: as R.ArmStatus, with the gap between the pads as read when it
    is closed (without it, "closed fully (empty, or something thin)" could be said of pads still 3 cm and more apart
    after a Dropped that was not one)."""

    gap_m: float | None = None

    def __repr__(self) -> str:
        text = super().__repr__()
        if self.goal <= 0.05 and self.gap_m is not None:
            text = text.replace("  (", f" (pads ~{100 * self.gap_m:.1f} cm apart)  (", 1)
        return text

    __str__ = __repr__


def _runs(grid: list[float], ok: list[float]) -> str:
    """The yaws of ``ok`` (a subset of ``grid``, in its order) as runs of neighbours on the grid: '-45 to 30, 75'."""
    out, run = [], []
    for y in grid:
        if y in ok:
            run.append(y)
            continue
        if run:
            out.append(run)
        run = []
    if run:
        out.append(run)
    return ", ".join(f"{r[0]:.0f}" if len(r) == 1 else f"{r[0]:.0f} to {r[-1]:.0f}" for r in out)


@dataclasses.dataclass
class Reach:
    """robot.reach's answer: the angles an arm reaches a point with (a quick check of each, nothing moved).
    ``rows``: per pitch tried, (pitch, the yaws tried, those reached); ``.reaches``: every (pitch, yaw, roll)
    reached; ``.steepest``: the reached one pointing most steeply down (its yaw nearest the one asked, else
    nearest 0 pointing down and the point's heading tilted), or None."""

    arm: str
    xyz: tuple
    dist_m: float
    span_m: float
    heading: float
    roll: float | None
    rows: list = dataclasses.field(default_factory=list)
    beyond_m: float = 0.0
    toward: tuple | None = None
    hand: bool = False
    roll_now: float = 0.0
    asked_yaw: float | None = None

    @property
    def reaches(self) -> list[tuple[float, float, float]]:
        return [(p, y, self._roll_at(p)) for p, _, ok in self.rows for y in ok]

    @property
    def ok(self) -> bool:
        return bool(self.reaches)

    def _roll_at(self, pitch: float) -> float:
        return 0.0 if self.roll is None else self.roll

    @property
    def steepest(self) -> tuple[float, float, float] | None:
        for p, _, ok in sorted(self.rows, key=lambda r: -abs(r[0])):
            if ok:
                want = self.asked_yaw if self.asked_yaw is not None else (0.0 if abs(p) >= FOLD_PITCH else self.heading)
                y = min(ok, key=lambda v: abs(wrap_deg(v - want)))
                return (p, y, self._roll_at(p))
        return None

    def __repr__(self) -> str:
        head = (f"Reach {self.arm} {_xyz(self.xyz)}: {100 * self.dist_m:.0f} cm from the shoulder (the arm reaches "
                f"{100 * self.span_m:.0f} cm)")
        if self.beyond_m > 0:
            return (f"{head}: it lies {100 * self.beyond_m:.0f} cm beyond the arm's reach, at no angle; the farthest "
                    f"it reaches toward it is about {_xyz(self.toward)}")
        roll = "roll 0" if self.roll is None else f"roll {self.roll:.0f}"
        lines = [f"{head}; the point's heading from the arm's base {self.heading:.0f}°. The angles it reaches that "
                 f"point with ({roll}; a quick check, nothing moved):"]
        for p, grid, ok in self.rows:
            steep = abs(p) >= FOLD_PITCH
            name = f"pitch {p:.0f}" + (" (pointing down)" if steep and abs(p) >= 89.5 else "")
            what = "the fingers' yaw" if steep else "yaw"
            lines.append(f"  {name}: {what} {_runs(grid, ok)}" if ok else f"  {name}: none")
        if any(abs(p) >= FOLD_PITCH and ok for p, _, ok in self.rows) and not self.hand:
            lines.append("  pointing down, an open gripper at yaw + 180 is the same grasp")
        tilted = any(abs(p) < FOLD_PITCH and ok for p, _, ok in self.rows)
        if self.roll is None and abs(self.roll_now) >= 5.0 and tilted:
            lines.append(f"  tilted, these are at roll 0: pass roll=0 too (left out, goto keeps the roll last asked, "
                         f"{self.roll_now:.0f})")
        best = self.steepest
        lines.append("  steepest: " + ("none" if best is None else
                                       f"pitch {best[0]:.0f} yaw {best[1]:.0f} roll {best[2]:.0f}")
                     + "; whether a straight line leads there from where the hand is, and what is in the way, are not "
                       "checked: goto(..., dry_run=True) checks the line")
        return "\n".join(lines)

    __str__ = __repr__


class RobotDriver:
    """Moves a robot (``protocol.ROBOTS`` key; its arms that move: ``protocol.Robot.arms``) through an
    :class:`~.link.EpisodeLink`.  ``on_frame(frame, rows)``: after every chunk.  ``physics_hz``: the scene's
    physics rate (the configuration's; None: PHYSICS_HZ), which sets a row's simulated time.  ``mobile``: the
    chassis drives (the WBC board)."""

    def __init__(self, link: EpisodeLink, *, log=None, on_frame=None, seed: int = 0, physics_hz: int | None = None,
                 mobile: bool = False):
        self.link = link
        self.mobile = bool(mobile)
        #: drives so far, the last one's pose of the base in the frame it started from (4x4), and the rows sent
        #: when it ended (the pictures before then were taken from elsewhere)
        self.drives = 0
        self.moved_by: np.ndarray | None = None
        self.drive_end = 0
        self.robot = link.robot
        #: the benchmark's physics runtime; on the native ones (dexmanip on libuipc, Newton, MuJoCo) the robot's body
        #: is fixed: libuipc ignores a waist target, Newton takes only its start value, MuJoCo makes any an invalid
        #: episode (link.pack never sends one there)
        self.runtime = getattr(link, "runtime", "isaac")
        self.fixed_body = self.runtime in NATIVE
        #: whether a pinch's pads, read, tell that something holds them apart: not on the native runtimes, whose finger
        #: drives lag (an empty close reads its pads 1.0-1.2 cm apart on libuipc and Newton, against 0.0-0.04 cm
        #: in our model and on Isaac)
        self.gap_tells = self.runtime not in NATIVE
        #: whether the hands' readings tell touching and holding at all: not on libuipc (the cloth tasks), whose hand
        #: model has no cloth and whose soft drives lag, so the readings come from the lag alone ("holding" on
        #: air, 20 of 20 hanger closes, 9 of 9 bag wraps), nor on Newton (the wok: 15 of 15 closes
        #: read "empty", the one that lifted the pan too, and a pinch opened in the air read "holding", 2 of 2: the
        #: finger errors were the same at every close); there the hand's results say that it cannot be told
        self.hands_feel = self.runtime not in ("libuipc", "newton")
        #: whether a two-hand move refused for a hand's line also says which hand could go alone and how far both
        #: could go together, on every runtime (on the native ones three such refusals in two fold episodes were
        #: each followed by one hand moved alone; on Isaac 23 of 42 next two-hand moves were refused again)
        self.both_tells_which = True
        #: the arms that move, and whether the torso turns (the G2's waist)
        self.arms = tuple(P.ROBOTS[self.robot].arms)
        self.turns_waist = P.ROBOTS[self.robot].waist > WAIST_YAW and not self.fixed_body
        # per arm (a five-finger hand's shape changes its arm's grasp point: _set_shape)
        self.models = dict(kinematics.arm_models(self.robot))
        self.hand_model = self.models[self.arms[0]].hand
        self.dexterous = bool(self.hand_model.dexterous)
        #: a row's simulated time (s), the ramp in rows, and per arm each joint's most per row (rad) and the
        #: lead of its targets (see _lead)
        self.physics_hz = int(physics_hz or PHYSICS_HZ)
        self.row_s = ROW_SUBSTEPS / self.physics_hz
        self.ramp_rows = RAMP_S / self.row_s
        self.row_cap: dict[str, np.ndarray] = {}
        self.lead: dict[str, float] = {}
        for arm, m in self.models.items():
            a = math.exp(-self.row_s / m.tau_s)
            # within a row a joint is fastest at its start, (target - q) / tau = (its step in the row) / (tau (1 - a))
            self.row_cap[arm] = PACE_SHARE * m.velocity * m.tau_s * (1.0 - a)
            self.lead[arm] = LEAD_GAIN * a / (1.0 - a)
        first = link.first
        self.frame = link.latest()
        self.log = log or (lambda event: None)
        self.on_frame = on_frame or (lambda frame, rows: None)
        self.seed = int(seed)
        #: the last successful dry run of each arm's goto: its question, the joints then and its plan
        self._dry: dict[str, dict] = {}
        self.start_q = {arm: first.arm_joints(arm) for arm in self.arms}
        self.start_end = {arm: first.end_link(arm) for arm in self.arms}
        self.start_pose = {arm: self.grasp_of(first, arm) for arm in self.arms}
        self.start_angles = {arm: shown_angles(self.models[arm].tool_rotation(self.start_pose[arm][:3, :3]))
                             for arm in self.arms}
        self.start_grippers = {arm: 1.0 if self.dexterous else round(self.hand_model.opening(first.gripper(arm)), 3)
                               for arm in self.arms}
        #: the angles goto keeps when some are left out: the last asked for
        self.asked = dict(self.start_angles)
        self.grip_goal = {arm: self.start_grippers[arm] for arm in self.arms}
        #: whether each gripper holds something: True after a close that stopped on it, False after one that
        #: closed fully or lost it, None after an open (and at the start: unknown)
        self._holding: dict[str, bool | None] = {arm: None for arm in self.arms}
        #: per arm, the tool point robot.tool set (an offset in the grasp point's frame), while the hand holds
        self.tools: dict[str, np.ndarray] = {}
        self.held_gap: dict[str, float | None] = {arm: None for arm in self.arms}
        #: closes that caught something, per arm (a five-finger hand's: holds made at once or confirmed); the
        #: perception hears of each of a gripper's (``takes``)
        self.catches = {arm: 0 for arm in self.arms}
        #: five-finger hands: per arm, the parts the perception was told to take up (``takes``, which the host
        #: watches): a hold made at once, and a catch not yet known to hold at its first check with the hand raised
        #: where its fingers still stop, whether that check confirms it or (tips' or clamp's) withholds it - when the
        #: perception took a catch up before the withholding; its later confirmation takes up nothing more,
        #: nor does the same shape closed again on it (``HandState.taken_up``) (were it taken up only at the
        #: confirmation, a part measured again while withheld, or set down before a confirmation, would be left 11-12 cm
        #: from where the hand let go)
        self.taken = {arm: 0 for arm in self.arms}
        #: per arm, after an approach whose fingers arrived half a turn round pointing steeply: (the yaw
        #: asked, the yaw it has), until the gripper opens again (see ALIAS_DEG)
        self.alias: dict[str, tuple[float, float] | None] = {arm: None for arm in self.arms}
        #: five-finger hands: each one's shape and hold (dexterous.HandState)
        self.hands = {arm: D.HandState(target=first.effector(arm)) for arm in self.arms} if self.dexterous else {}
        #: five-finger hands: per arm, how far (m) a contact motion left its grasp point behind its command (0: it
        #: is not pressing); a relative move starts from the command then (see goto)
        self.pressing = {arm: 0.0 for arm in self.arms}
        #: five-finger hands: per arm, the notes the last motion's hold check left for its result (a hold that
        #: tightened, a catch that held at the lift, or whose fingers had moved by then)
        self.news: dict[str, list[str]] = {arm: [] for arm in self.arms}
        #: five-finger hands: per arm, what the last motion lost: ('held', holders) or ('caught', holders) (a
        #: wrap's, tips' or clamp's catch not yet known to hold)
        self.lost: dict[str, tuple[str, tuple]] = {}
        #: rows and chunks sent by the robot calls in this episode
        self.rows = 0
        self.chunks = 0
        #: whether every chunk asks for the depth pictures (and so the calibration) in the next request
        self.motion_depth = True

    # -- reading -----------------------------------------------------------------------------------
    def grasp_of(self, frame, arm: str) -> np.ndarray:
        """The grasp point's pose (end link orientation) in base_link, as read."""
        return frame.end_link(arm) @ self.models[arm].grasp_offset

    def grasp_pose(self, arm: str) -> np.ndarray:
        return self.grasp_of(self.frame, arm)

    def holding(self, arm: str) -> bool | None:
        return self._holding[arm]

    def holds_something(self) -> bool:
        """Whether a hand holds something now (the drive's and the body's slower paces)."""
        return any(self._holding[a] is True for a in self.arms)

    def _held_points(self, frame) -> list:
        """The grasp points (base_link, as ``frame`` reads them) of the hands that hold something: what they hold
        rides with the base, and the head pictures' reading of a drive leaves it out."""
        out = []
        for a in self.arms:
            if self._holding[a] is True:
                try:
                    out.append(self.grasp_of(frame, a)[:3, 3].copy())
                except Exception:  # noqa: BLE001 - a frame without the arm's readings: nothing to leave out
                    pass
        return out

    def catch_pose(self, arm: str) -> np.ndarray:
        """Where the grasp point was when the hand caught what it holds: for a five-finger hand's catch known to
        hold only once a lift left its fingers stopped (a wrap's; tips' or clamp's, stopped and still), the pose at
        the catch, not after that lift (the perception, told of the hold after the lift, would look for the part at
        the lifted hand and so take it lower than it is, or find nothing) - also while the perception carries a catch
        not yet known to hold (:meth:`carrying`); else the grasp point as read now."""
        st = self.hands.get(arm)
        if st is not None and st.caught_pose is not None and self.carrying(arm):
            return st.caught_pose.copy()
        return self.grasp_pose(arm)

    def carrying(self, arm: str) -> bool:
        """Whether the perception carries what this hand caught: it holds, or (a five-finger hand) its catch not yet
        known to hold was taken up at its first check with the hand raised and withheld since, or closed again in its
        shape (:attr:`taken`, ``HandState.taken_up``)."""
        if self._holding[arm] is True:
            return True
        st = self.hands.get(arm)
        return st is not None and st.unsure and st.taken_up

    def takes(self, arm: str) -> int:
        """How many parts the perception was told to take up with this hand: :attr:`taken` of a five-finger hand, a
        gripper's catches (each close that caught something)."""
        return self.taken[arm] if self.dexterous else self.catches[arm]

    def squeezing(self, arm: str) -> bool:
        """Whether the hand is closed (a gripper's goal closed; a five-finger hand holding - or carrying a catch the
        perception took up, :meth:`carrying`, as a hold: an opening a little wider that still stops on it lets
        nothing go -, or a pinch or wrap closed fully)."""
        if not self.dexterous:
            return self.grip_goal[arm] <= 0.05
        st = self.hands[arm]
        return self.carrying(arm) or (st.opening is not None and st.opening <= 0.05)

    def opening_read(self, reading: float) -> float:
        return round(self.hand_model.opening(reading), 3)

    def home_offset(self, arm: str) -> tuple[float, float]:
        now, start = self.grasp_pose(arm), self.start_pose[arm]
        return (round(float(np.linalg.norm(now[:3, 3] - start[:3, 3])), 4),
                round(turn_deg(now[:3, :3], start[:3, :3]), 1))

    def angles_now(self, arm: str, asked=None) -> tuple[float, float, float]:
        rot = self.models[arm].tool_rotation(self.grasp_pose(arm)[:3, :3])
        return _tidy(shown_near(rot, asked) if asked is not None else shown_angles(rot))

    def refresh(self) -> None:
        """Read the latest request."""
        self.frame = self.link.latest()

    # -- sending -----------------------------------------------------------------------------------
    def _row(self, **arms) -> dict:
        row = copy_row(self.link.command)
        for arm, q in arms.items():
            row[arm] = np.asarray(q, float).reshape(self.models[arm].n)
        return row

    def _grip_value(self, opening: float) -> np.ndarray:
        return np.array([self.hand_model.command(opening)], float)

    def _grip_chunk_rows(self, before: float, after: float, close: bool) -> int:
        """Rows of a gripper's chunk from one command to another: the stroke's time, and GRIP_SETTLE_S more for a
        close (its result is read from the request after it)."""
        n = grip_rows(self.hand_model, before, after, self.row_s)
        return n + rows_of_time(GRIP_SETTLE_S, self.row_s) if close else n

    def _send(self, rows: list[dict], *, need_depth: bool | None = None):
        """One chunk (one dispatch); the frame after it.  The event of the motion it was sent for, and those of the
        hold checks after it (dropped, caught_holds), carry ``sent``: :attr:`rows` after it, which the host's record
        of the frame (states.jsonl) carries as well - the key that pairs them (the grasp ledger, batch.py ``grasps``;
        older records are paired by the chunks' lengths)."""
        need = self.motion_depth if need_depth is None else bool(need_depth)
        if need_depth is None and getattr(self.link, "depth_slow", False):
            need = False  # online, requests with depth came slowly: the perception holds for depth when it needs it
        for notes in self.news.values():
            notes.clear()
        self.lost.clear()
        frame = self.link.act(rows, need)
        self.frame = frame
        self._dry.clear()
        self.rows += len(rows)
        self.chunks += 1
        self.on_frame(frame, rows)
        return frame

    def hold(self, rows: int = 1, *, need_depth: bool = True):
        """Rows that hold everything (one dispatch)."""
        return self._send([self._row() for _ in range(max(1, int(rows)))], need_depth=need_depth)

    def hold_for_depth(self):
        return self.hold(1, need_depth=True)

    # -- pacing ------------------------------------------------------------------------------------
    def _costs(self, paths: dict[str, list[np.ndarray]], *, slow_end: bool = True, waist=None,
               top_m_s: float | None = None, stops=()) -> np.ndarray:
        """Rows each segment of these joint paths (equal lengths) takes at full pace (``top_m_s``: the grasp
        point at most that fast, goto(speed=)); ``stops``: indices of path points it slows down toward as toward
        its end (goto through several points)."""
        k = len(next(iter(paths.values()))) - 1
        costs = np.zeros(max(k, 0))
        hand_m_s, near_m_s = HAND_M_S, NEAR_M_S
        if top_m_s is not None:
            hand_m_s, near_m_s = min(HAND_M_S, top_m_s), min(NEAR_M_S, top_m_s)
        hand_row, near_row, turn_row = hand_m_s * self.row_s, near_m_s * self.row_s, TURN_DEG_S * self.row_s
        ends = sorted({int(s) for s in stops if 0 < int(s) < k} | {k})
        for arm, path in paths.items():
            model = self.models[arm]
            cap = self.row_cap[arm]
            poses = [model.grasp_pose(q) for q in path]
            for i in range(k):
                dq = float(np.max(np.abs(path[i + 1] - path[i]) / cap))
                end = poses[next(e for e in ends if e >= i + 1)][:3, 3]
                near = slow_end and float(np.linalg.norm(poses[i + 1][:3, 3] - end)) < NEAR_END_M
                dp = float(np.linalg.norm(poses[i + 1][:3, 3] - poses[i][:3, 3])) / (near_row if near else hand_row)
                dr = math.degrees(angle_between(poses[i][:3, :3], poses[i + 1][:3, :3])) / turn_row
                costs[i] = max(costs[i], dq, dp, dr)
        if waist is not None:
            speed = np.full(len(waist[0]), WAIST_RAD_S)
            if len(speed) > WAIST_YAW:
                # the G2's pitch joints (the WBC body's lean and height)
                speed[:3] = BODY_HELD_RAD_S if self.holds_something() else BODY_RAD_S
            for i in range(k):
                step = np.abs(np.asarray(waist[i + 1], float) - np.asarray(waist[i], float)) / (speed * self.row_s)
                costs[i] = max(costs[i], float(np.max(step)))
        return costs

    def _timed(self, paths: dict[str, list[np.ndarray]], *, slow_end: bool = True, waist=None,
               top_m_s: float | None = None, stops=()) -> list[dict]:
        """The paths (joint waypoints from the joints now, equal lengths; ``waist``: the waist's, or None) as
        paced rows: per row {arm: joints, 'waist': values or absent}."""
        costs = self._costs(paths, slow_end=slow_end, waist=waist, top_m_s=top_m_s, stops=stops)
        out = []
        for i, f in profile(costs, ramp=self.ramp_rows):
            row = {arm: path[i] + f * (path[i + 1] - path[i]) for arm, path in paths.items()}
            if waist is not None:
                row["waist"] = waist[i] + f * (waist[i + 1] - waist[i])
            out.append(row)
        return out

    def _lead(self, arm: str, path: list[np.ndarray], prev=None) -> list[np.ndarray]:
        """The targets of the rows that bring an arm's joints along ``path`` (one point per row, from the joints
        now).  A joint follows its target like dq/dt = (target - q) / tau, and a row holds its target for
        ``row_s``, so the target that takes a joint from q[k-1] to q[k] in a row is q[k] + L (q[k] - q[k-1]),
        L = a / (1 - a), a = exp(-row_s / tau) (``LEAD_GAIN`` of that); within the joint's range."""
        m = self.models[arm]
        lo, hi = m.lower - kinematics.LIMIT_MARGIN, m.upper + kinematics.LIMIT_MARGIN
        lead = self.lead[arm]
        prev = np.asarray(self.frame.arm_joints(arm) if prev is None else prev, float)
        out = []
        for q in path:
            q = np.asarray(q, float)
            out.append(np.clip(q + lead * (q - prev), lo, hi))
            prev = q
        return out

    def _chunk(self, timed: list[dict], *, grip: dict | None = None, end_rows: int = END_ROWS,
               start: dict | None = None) -> list[dict]:
        """Full rows of a timed plan (the arms not in it hold): the arms' targets lead their paths (``_lead``; from
        ``start[arm]`` instead of the joints read, for an arm that is pressing), and the paths' ends are held
        ``end_rows`` more (at least one: the last row sent is where they end).  ``grip``: per arm a value for every
        row, or a list of one per row (the last one kept)."""
        start = start or {}
        led = {arm: self._lead(arm, [t[arm] for t in timed], start.get(arm)) for arm in kinematics.ARMS
               if timed and arm in timed[0]}
        rows = []
        for k, t in enumerate(timed):
            row = self._row(**{arm: q[k] for arm, q in led.items()})
            if "waist" in t:
                row["waist"] = np.asarray(t["waist"], float)
            for arm, value in (grip or {}).items():
                row["grip"][arm] = value[min(k, len(value) - 1)] if isinstance(value, list) else value
            rows.append(row)
        if rows:
            end = copy_row(rows[-1])
            for arm in led:
                end[arm] = np.asarray(timed[-1][arm], float).reshape(self.models[arm].n)
            rows += [copy_row(end) for _ in range(max(1, end_rows))]
        return rows

    @staticmethod
    def _pad(path: list[np.ndarray], n: int) -> list[np.ndarray]:
        return path + [path[-1]] * (n - len(path))

    # -- solving -----------------------------------------------------------------------------------
    def _random_seeds(self, arm: str, n: int) -> list[np.ndarray]:
        m = self.models[arm]
        rng = np.random.default_rng([self.seed, kinematics.ARMS.index(arm)])
        return [rng.uniform(m.lower, m.upper) for _ in range(n)]

    def _solve(self, arm: str, goal_ab: np.ndarray, q_now: np.ndarray, *, quick: bool = False) -> kinematics.Solution:
        model = self.models[arm]
        seeds = [q_now, self.link.command[arm], self.start_q[arm]]
        if model.beyond_reach(goal_ab[:3, 3]):
            return model.solve(goal_ab, q_now, iterations=60)  # how near it gets, for the message
        sol = model.ik(goal_ab, seeds, iterations=120 if quick else 200)
        if sol.reached or quick:
            return sol
        more = model.ik(goal_ab, [q_now] + self._random_seeds(arm, RANDOM_SEEDS))
        return more if more.reached or _miss(more) < _miss(sol) else sol

    def _line(self, arm: str, cur: np.ndarray, target: np.ndarray, q0: np.ndarray, arm_base: np.ndarray, *,
              q_goal: np.ndarray | None = None, schedule: str = "even", tool: np.ndarray | None = None):
        """Joint waypoints (after ``q0``) along the straight line of the grasp point from ``cur`` to ``target``
        (base_link), the turn spread by ``schedule``; each waypoint is solved from the one before, its spare
        freedom leaning toward the joints that reach the target (``q_goal``).  ``tool``: the straight line is that
        of the tool point (this offset in the grasp point's frame), the hand turning about it.  None: no such
        line."""
        model = self.models[arm]
        inv = invert(arm_base)
        p0, p1 = cur[:3, 3], target[:3, 3]
        r0, r1 = cur[:3, :3], target[:3, :3]
        if tool is not None:
            p0, p1 = p0 + r0 @ tool, p1 + r1 @ tool
        dist = float(np.linalg.norm(p1 - p0))
        ang = math.degrees(angle_between(r0, r1))
        if dist < 0.001 and ang < 0.5:
            return []
        if schedule != "even" and (ang < 2 * STEP_DEG or dist < 2 * STEP_M):
            return None  # about the even line: nothing new to try
        n = max(1, math.ceil(dist / STEP_M), math.ceil((ang if schedule == "even" else 2.0 * ang) / STEP_DEG))
        q = np.asarray(q0, float)
        lean = None if q_goal is None else np.asarray(q_goal, float) - q
        prev, rest_prev = cur, (None if lean is None else q.copy())
        out: list[np.ndarray] = []
        for i in range(1, n + 1):
            t = i / n
            s = _share(schedule, t)
            rot = slerp(r0, r1, s)
            at = p0 + t * (p1 - p0)
            pose = homogeneous(rot, at if tool is None else at - rot @ tool)
            rest = None if lean is None else np.asarray(q0, float) + s * lean
            sol = model.solve(inv @ pose, q, iterations=100, rest=rest)
            if not sol.reached:
                sol = model.solve(inv @ pose, q, iterations=300, rest=rest)
                if not sol.reached:
                    return None
            piece = self._split(model, inv, prev, q, pose, sol.q, rest_prev, rest, SPLITS)
            if piece is None:
                return None
            out += piece
            q, prev, rest_prev = sol.q, pose, rest
        return out

    def _split(self, model, inv, pa, qa, pb, qb, ra, rb, depth: int):
        """The joints from ``qa`` (at pose ``pa``) to ``qb`` (at ``pb``), with waypoints between them
        while a joint jumps more than JUMP_RAD; None when it still jumps after ``depth`` halvings."""
        if float(np.max(np.abs(qb - qa))) <= JUMP_RAD:
            return [qb]
        if depth <= 0:
            return None
        mid = homogeneous(slerp(pa[:3, :3], pb[:3, :3], 0.5), 0.5 * (pa[:3, 3] + pb[:3, 3]))
        rm = None if ra is None or rb is None else 0.5 * (ra + rb)
        sol = model.solve(inv @ mid, qa, iterations=150, rest=rm)
        if not sol.reached:
            return None
        first = self._split(model, inv, pa, qa, mid, sol.q, ra, rm, depth - 1)
        if first is None:
            return None
        second = self._split(model, inv, mid, sol.q, pb, qb, rm, rb, depth - 1)
        return None if second is None else first + second

    @staticmethod
    def _swing(q0: np.ndarray, q1: np.ndarray) -> list[np.ndarray]:
        """Joint waypoints (after ``q0``) of a swing: every joint in proportion."""
        dq = np.asarray(q1, float) - np.asarray(q0, float)
        big = float(np.max(np.abs(dq)))
        if big < 1e-4:
            return []
        n = max(1, math.ceil(big / SWING_SAMPLE_RAD))
        return [np.asarray(q0, float) + dq * (i / n) for i in range(1, n + 1)]

    def _off_line(self, arm: str, plan, p0: np.ndarray, p1: np.ndarray, arm_base: np.ndarray) -> tuple[float, float]:
        """How far (m) the grasp point leaves the straight line from p0 to p1 along a plan, and how far it
        dips below the line's lower end."""
        model = self.models[arm]
        d = p1 - p0
        dd = float(d @ d)
        low = min(float(p0[2]), float(p1[2]))
        off = dip = 0.0
        for q in plan:
            p = (arm_base @ model.grasp_pose(q))[:3, 3]
            t = 0.0 if dd < 1e-12 else min(max(float((p - p0) @ d) / dd, 0.0), 1.0)
            off = max(off, float(np.linalg.norm(p - (p0 + t * d))))
            dip = max(dip, low - float(p[2]))
        return off, dip

    def _rows_of(self, arm: str, q_now, plan) -> int:
        return len(profile(self._costs({arm: [q_now] + list(plan)}), ramp=self.ramp_rows)) + END_ROWS if plan else 0

    def _plan(self, arm, cur, options, q_now, path, arm_base, *, shortest: bool, tool=None):
        """The motion to the first of ``options`` ((label, angles, target, solution), each reachable, the
        asked one first) that has one: (joint waypoints or None, 'line' / 'swing', notes, the option).
        ``shortest``: a later option whose chunk is clearly shorter (FLIP_SAVE_*) wins over the first.
        ``tool``: lines are the tool point's (``_line``)."""
        if path in ("auto", "line"):
            found = []
            for opt in options:
                for schedule in SCHEDULES:
                    line = self._line(arm, cur, opt[2], q_now, arm_base, q_goal=opt[3].q, schedule=schedule,
                                      tool=tool)
                    if line is not None:
                        found.append((line, opt))
                        break
                if found and not shortest:
                    break
            if found:
                line, opt = found[0]
                rows = self._rows_of(arm, q_now, line)
                for other, o in found[1:]:
                    save = rows - self._rows_of(arm, q_now, other)
                    if save >= FLIP_SAVE_ROWS and save >= FLIP_SAVE_SHARE * rows:
                        line, opt = other, o
                return line, "line", [], opt
            if path == "line":
                return None, "line", ["no straight line of the grasp point leads there from here (a joint would "
                                      "have to turn over on the way); path='swing' swings the joints instead"], None
        if path == "swing":
            opt = options[0]
            return self._swing(q_now, opt[3].q), "swing", [], opt
        worst = None
        for opt in options:
            swing = self._swing(q_now, opt[3].q)
            off, dip = self._off_line(arm, swing, cur[:3, 3], opt[2][:3, 3], arm_base)
            if off <= SWING_OFF_M and dip <= SWING_DIP_M:
                return swing, "swing", [f"no straight line from here: the joints swung (the grasp point left the line "
                                        f"by up to {100 * off:.0f} cm)"], opt
            if worst is None:
                worst = (off, dip)
        off, dip = worst
        below = f", {100 * dip:.0f} cm below its lower end" if dip > SWING_DIP_M else ""
        return None, "swing", [f"no straight line leads there from here, and a swing of the joints would take the "
                               f"grasp point up to {100 * off:.0f} cm off it{below}: path='swing' allows that, or go "
                               "by a point in between (a higher one, or these angles first where the hand is)"], None

    def _legs(self, arm, plan, q_now, first, angles, points, tool, arm_base):
        """goto(arm, [p1, p2, ...]) after its first leg (``plan``, to the pose ``first``): a straight line on to each
        next point at the same ``angles`` (of the tool point, offset ``tool``, when given).  (the whole plan, the
        indices in [q_now] + plan where it reaches each point before the last, the last pose), or why not."""
        model = self.models[arm]
        inv = invert(arm_base)
        rot = model.end_rotation(rotation_of(*angles))
        out = list(plan)
        q, prev = (out[-1] if out else np.asarray(q_now, float)), first
        stops = []
        for k, pt in enumerate(points, start=2):
            stops.append(len(out))
            goal = homogeneous(rot, pt if tool is None else pt - rot @ tool)
            sol = self._solve(arm, inv @ goal, q)
            if not sol.reached:
                return (f"point {k} {_xyz(pt)}: the {arm} arm cannot reach it with the hand at these angles "
                        f"(robot.reach('{arm}', xyz) lists the angles it reaches a point with); nothing was sent")
            line = self._line(arm, prev, goal, q, arm_base, q_goal=sol.q, tool=tool)
            if line is None:
                return (f"no straight line from point {k - 1} to point {k} {_xyz(pt)} with the hand at these angles "
                        "(a joint would reach its limit on the way); nothing was sent")
            out += line
            q, prev = (line[-1] if line else q), goal
        return out, stops, prev

    def _alternatives(self, arm, cur, p, angles, q_now, arm_base) -> list[str]:
        inv = invert(arm_base)
        model = self.models[arm]
        out = []
        far = model.beyond_reach((inv @ np.r_[p, 1.0])[:3])

        def reaches(a) -> bool:
            goal = homogeneous(model.end_rotation(rotation_of(*a)), p)
            return self._solve(arm, inv @ goal, q_now, quick=True).reached

        if not far and abs(angles[0]) >= FOLD_PITCH:
            # pointing down: the fingers a quarter turn round, or tilted toward the point (the yaw its heading
            # from the arm's base, the roll that keeps the fingers' line seen from above within 45°)
            quarter = (angles[0], round(wrap_deg(angles[1] + 90.0)), 0.0)
            if reaches(quarter):
                out.append(f"yaw {quarter[1]:.0f} at the same point (the fingers a quarter turn round)")
            o = arm_base[:3, 3]
            heading = float(round(math.degrees(math.atan2(p[1] - o[1], p[0] - o[0]))))
            off = (angles[1] - heading + 90.0) % 180.0 - 90.0
            roll = 0.0 if abs(off) <= 45.0 else 90.0
            for pitch in (75.0, 60.0, 45.0):
                if reaches((pitch, heading, roll)):
                    out.append(f"pitch {pitch:.0f} yaw {heading:.0f} roll {roll:.0f} at the same point (tilted "
                               "toward it; seen from above the fingers close along about the same line)")
                    break
        else:
            if not far and abs(angles[0]) >= OTHER_SIDE_PITCH and not self.dexterous:
                # tilted the other way round: seen from above the (open, symmetric) fingers close along the same
                # line
                other = (angles[0], round(wrap_deg(angles[1] + 180.0)), angles[2])
                goal = homogeneous(model.end_rotation(rotation_of(*other)), p)
                if self._solve(arm, inv @ goal, q_now).reached:
                    out.append(f"yaw {other[1]:.0f} at the same point and pitch (tilted from the other side; seen "
                               "from above the fingers close along the same line)")
            for dp in () if far else (15.0, -15.0, 30.0, -30.0):
                a = (angles[0] + dp, angles[1], angles[2])
                if reaches(a):
                    out.append(f"pitch {a[0]:.0f} at the same point")
                    if len(out) >= 3:
                        break
        rot = model.end_rotation(rotation_of(*angles))
        p0 = cur[:3, 3]
        lo, hi = 0.0, 1.0
        if self._solve(arm, inv @ homogeneous(rot, p0), q_now, quick=True).reached:
            for _ in range(5):
                mid = 0.5 * (lo + hi)
                if self._solve(arm, inv @ homogeneous(rot, p0 + mid * (p - p0)), q_now, quick=True).reached:
                    lo = mid
                else:
                    hi = mid
            if lo > 0.05:
                q = p0 + lo * (p - p0)
                out.append(f"{_xyz(q)} with these angles ({100 * (1 - lo) * float(np.linalg.norm(p - p0)):.0f} cm "
                           "short, on the way there)")
        return out

    def _line_alternatives(self, arm, cur, p, angles, q_now, arm_base) -> list[str]:
        """Pointing down at a pose the arm reaches but no straight line leads to: other yaws at the same point
        that one does lead to, the nearest to the yaw asked first (at most ``LINE_ALTERNATIVES``)."""
        if abs(angles[0]) < FOLD_PITCH:
            return []
        inv = invert(arm_base)
        model = self.models[arm]
        out = []
        # a held part: the wrist turning on the way can shake it out (a 60-degree turn lost a plug, 30 kept it)
        held = self._holding[arm] is True
        holder = "hand" if self.dexterous else "gripper"
        for d in LINE_ALTERNATIVE_YAWS:
            a = (angles[0], round(wrap_deg(angles[1] + d)), angles[2])
            goal = homogeneous(model.end_rotation(rotation_of(*a)), p)
            sol = self._solve(arm, inv @ goal, q_now, quick=True)
            if sol.reached and self._line(arm, cur, goal, q_now, arm_base, q_goal=sol.q) is not None:
                if held:
                    turn = turn_deg(model.tool_rotation(cur[:3, :3]), rotation_of(*a))
                    out.append(f"yaw {a[1]:.0f} at the same point (a straight line leads there; the hand turns "
                               f"{turn:.0f}° on the way, which can shake out what the {holder} holds)")
                else:
                    out.append(f"yaw {a[1]:.0f} at the same point (a straight line leads there)")
                if len(out) >= LINE_ALTERNATIVES:
                    break
        return out

    def _other_ways(self, arm, cur, p, angles, q_now, arm_base) -> list[str]:
        """A pose the arm reaches but no straight line leads to from here: the ways there that worked most often
        after such refusals (148 of them: the hand's present angles straight to the point 68, home first 44;
        the words offered a higher point in between or the angles turned first where the hand is, 5-6 each), each
        offered only when a straight line does lead there so."""
        model = self.models[arm]
        inv = invert(arm_base)
        out = []
        now = self.angles_now(arm, angles)
        if turn_deg(model.tool_rotation(cur[:3, :3]), rotation_of(*angles)) > 5.0:
            goal = homogeneous(cur[:3, :3], p)
            sol = self._solve(arm, inv @ goal, q_now, quick=True)
            if self._line(arm, cur, goal, q_now, arm_base, q_goal=sol.q if sol.reached else None) is not None:
                out.append(f"pitch {now[0]:.0f} yaw {now[1]:.0f} roll {now[2]:.0f} at the same point (the angles the "
                           "hand has now: a straight line leads there)")
        q0 = np.asarray(self.start_q[arm], float)
        if float(np.max(np.abs(q0 - q_now))) > 0.05:
            home = arm_base @ model.grasp_pose(q0)
            goal = homogeneous(model.end_rotation(rotation_of(*angles)), p)
            sol = self._solve(arm, inv @ goal, q0, quick=True)
            if self._line(arm, home, goal, q0, arm_base, q_goal=sol.q if sol.reached else None) is not None:
                held = self._holding[arm] is True
                out.append(f"home('{arm}') first: from the start pose a straight line leads to these angles there"
                           + (" (the hand turns on the way home, which can shake out what it holds)" if held else ""))
        return out

    def reach(self, arm, xyz, *, pitch=None, yaw=None, roll=None) -> Reach:
        """The angles ``arm`` reaches the world point ``xyz`` with (REACH_*): per pitch (``pitch`` given: that one),
        the yaws (``yaw`` given: that one) at roll 0 (or ``roll``).  Nothing is sent; not a motion."""
        arm = check_arm(arm, self.arms)
        p = vector_of(xyz, "xyz")
        frame = self.frame
        model = self.models[arm]
        inv = invert(frame.arm_base)
        p_ab = (inv @ np.r_[p, 1.0])[:3]
        q_now = frame.arm_joints(arm)
        o = frame.arm_base[:3, 3]
        heading = float(round(math.degrees(math.atan2(p[1] - o[1], p[0] - o[0]))))
        dist = float(np.linalg.norm(p_ab - model.shoulder))
        out = Reach(arm=arm, xyz=_tup(p, 3), dist_m=dist, span_m=float(model.reach), heading=heading,
                    roll=None if roll is None else float(roll), hand=self.dexterous,
                    roll_now=float(self.asked[arm][2]), asked_yaw=None if yaw is None else float(yaw))
        if model.beyond_reach(p_ab):
            toward = model.shoulder + (p_ab - model.shoulder) * (model.reach / max(dist, 1e-9))
            out.beyond_m = dist - float(model.reach)
            out.toward = _tup((frame.arm_base @ np.r_[toward, 1.0])[:3], 3)
            return out
        pitches = REACH_PITCHES if pitch is None else (float(pitch),)
        r_given = 0.0 if roll is None else float(roll)
        grids = []
        for pt in pitches:
            if yaw is not None:
                grids.append([float(yaw)])
            elif abs(pt) >= FOLD_PITCH:
                step = REACH_HAND_YAW_STEP if self.dexterous else REACH_YAW_STEP
                span = 360.0 if self.dexterous else 180.0
                grids.append([-span / 2 + k * step for k in range(int(round(span / step)))])
            else:
                grids.append([wrap_deg(heading + d) for d in REACH_HEADING_OFFSETS])
        goals = {(i, j): inv @ homogeneous(model.end_rotation(rotation_of(pt, y, r_given)), p)
                 for i, pt in enumerate(pitches) for j, y in enumerate(grids[i])}
        found: dict[tuple[int, int], np.ndarray] = {}
        tried: dict[tuple[int, int], list] = {k: [] for k in goals}

        def neighbours(i, j):
            """The cells next to (i, j): the yaws beside it in its row, the nearest yaw in the rows above and
            below (pitch and yaw change little between them, so one's joints are a good start for the other)."""
            out_ = [(i, j - 1), (i, j + 1)]
            for k in (i - 1, i + 1):
                if 0 <= k < len(grids):
                    y = grids[i][j]
                    out_.append((k, min(range(len(grids[k])), key=lambda m: abs(wrap_deg(grids[k][m] - y)))))
            return [c for c in out_ if c in goals]

        def attempt(cell, seeds) -> None:
            seeds = [s for s in seeds if not any(s is t for t in tried[cell])]
            if not seeds:
                return
            tried[cell] += seeds
            sol = model.ik(goals[cell], seeds, iterations=REACH_ITERATIONS, stall=REACH_STALL)
            if sol.reached and model.within(sol.q):
                found[cell] = sol.q

        def flood() -> None:
            """From every newly reached cell to its neighbours, until nothing new is reached."""
            changed = True
            while changed:
                changed = False
                for cell in goals:
                    if cell in found:
                        continue
                    before = len(found)
                    attempt(cell, [found[c] for c in neighbours(*cell) if c in found])
                    changed |= len(found) > before

        starts = [q_now, self.start_q[arm]]
        for cell in goals:  # each from the joints now and the start, and a neighbour's joints when one is known
            attempt(cell, [found[c] for c in neighbours(*cell) if c in found][:1] + starts)
        flood()
        # a cell may need joints far from all of those (the elbow or the wrist the other way round): random starts,
        # one round per seed over a row with nothing reached (its middle REACH_ANCHORS cells) and the cells beside
        # one reached, the flood again after each cell reached, REACH_ANCHOR_TRIES tries in all (a point no angle
        # reaches costs no more)
        def empty(i) -> bool:
            return not any((i, j) in found for j in range(len(grids[i])))

        def wanted() -> list[tuple[int, int]]:
            out_ = []
            for i in range(len(grids)):
                if empty(i):
                    mid = (len(grids[i]) - 1) / 2
                    out_ += [(i, j) for j in sorted(range(len(grids[i])), key=lambda m: abs(m - mid))[:REACH_ANCHORS]]
                else:
                    out_ += [(i, j) for j in range(len(grids[i])) if (i, j) not in found
                             and ((i, j - 1) in found or (i, j + 1) in found)]
            return out_

        tries = REACH_ANCHOR_TRIES
        cells = wanted()
        rand = self._random_seeds(arm, RANDOM_SEEDS) if cells else []
        for s in rand:
            for cell in cells:
                if tries <= 0:
                    break
                if cell in found or (empty(cell[0]) is False and not any(
                        (cell[0], cell[1] + d) in found for d in (-1, 1))):
                    continue  # reached meanwhile, or its row was and it is not beside a reached cell
                tries -= 1
                attempt(cell, [s])
                if cell in found:
                    flood()
            cells = wanted()
            if not cells or tries <= 0:
                break
        for i, pt in enumerate(pitches):
            out.rows.append((pt, grids[i], [y for j, y in enumerate(grids[i]) if (i, j) in found]))
        self.log({"kind": "reach", "arm": arm, "xyz": _tup(p), "rows": [[r[0], r[2]] for r in out.rows]})
        return out

    def _lag(self, arm: str, frame, q_cmd) -> float:
        model = self.models[arm]
        a = model.grasp_pose(frame.arm_joints(arm))[:3, 3]
        b = model.grasp_pose(q_cmd)[:3, 3]
        return float(np.linalg.norm(a - b))

    # -- the gripper's state ---------------------------------------------------------------------------
    def _shared_load(self, arms) -> bool:
        """Whether a motion of these arms moves both five-finger hands while they share a load: each holds something
        or has a catch not yet known to hold (without it, goto('both'), home of both and the waist would skip the check
        of the finger that stays put whatever the other hand held).  Asked before the motion
        is sent, for its hold checks' ``together`` (:meth:`_slipped`)."""
        return (self.dexterous and len(self.arms) > 1 and len(tuple(arms)) > 1
                and all(self._holding[a] is True or self.hands[a].unsure for a in self.arms))

    def _slipped(self, arm: str, frame, *, together: bool = False) -> bool:
        """After a motion: whether what the hand held is gone (Dropped).  A gripper's pads that closed DROP_GAP_M or
        more further but stay apart get a note (``news``) and the new gap to compare with; only pads that read nearly
        together (DROP_EMPTY_M) are Dropped.  ``together``: the motion moved both five-finger hands at once while
        they share a load (:meth:`_shared_load` - goto('both'), home of both, the waist; see
        :meth:`_hand_slipped`).  A drive and the body pass True: they run on grippers only, where it changes
        nothing."""
        if self.dexterous:
            return self._hand_slipped(arm, frame, together=together)
        if self._holding[arm] is not True or self.held_gap[arm] is None:
            return False
        gap = self.hand_model.gap_m(frame.gripper(arm))
        held = self.held_gap[arm]
        if gap <= DROP_EMPTY_M.get(self.hand_model.name, DROP_EMPTY_DEFAULT_M):
            self.log({"kind": "dropped", "arm": arm, "reading": round(frame.gripper(arm), 4),
                      "gap_mm": round(1000 * gap, 1), "held_gap_mm": round(1000 * held, 1), "sent": self.rows})
            self._holding[arm] = False
            self.held_gap[arm] = None
            return True
        if gap < held - DROP_GAP_M:
            self.news[arm].append(f"the pads closed {1000 * (held - gap):.0f} mm further (now ~{100 * gap:.1f} cm apart): "
                                  "still holding, but what it holds may have moved in the fingers")
            self.log({"kind": "tightened", "arm": arm, "reading": round(frame.gripper(arm), 4),
                      "gap_mm": round(1000 * gap, 1), "held_gap_mm": round(1000 * held, 1), "sent": self.rows})
            self.held_gap[arm] = gap
        return False

    def _closed(self, arm: str, reading: float) -> bool:
        """After a close: whether the fingers stopped apart (they hold something)."""
        gap = self.hand_model.gap_m(reading)
        holding = gap >= HOLD_GAP_M
        if holding and self._holding[arm] is not True:
            self.catches[arm] += 1
        self._holding[arm] = holding
        self.held_gap[arm] = gap if holding else None
        return holding

    # -- the five-finger hands' state (dexmanip) -------------------------------------------------------
    def _hand_slipped(self, arm: str, frame, *, together: bool = False) -> bool:
        """After a motion: whether a five-finger hand lost what it held, or a catch not yet known to hold (a wrap's,
        or tips' or clamp's closing finger's) what its fingers had stopped on (both are Dropped; ``lost`` says
        which).  A hold whose fingers only closed further stands, with a note; a catch whose fingers still stop once
        the hand is ``CAUGHT_LIFT_M`` above where it caught holds from then on, with a note (:mod:`.dexterous`) -
        tips' or clamp's only with their two fingers still as well: where the closing finger tightened, or (unless
        both hands moved together sharing a load, ``together``: :meth:`_shared_load`) closed ``LIFT_CLOSER_RAD``
        further or the one that stays put moved ``LIFT_STAY_RAD`` since the catch's readings, it is still not known to
        hold, a note gives the readings, and only a further lift confirms it: a check that finds the hand
        ``CAUGHT_LIFT_M`` above where it was then (``lift_z``) with the fingers still since its readings
        (``lift_from``; such lifts, confirming at once, had said "the hand holds it" before most of the drops after a
        confirmation, and any later check, a wait among them, would confirm it without a word).  What it is lost by
        still counts from the catch's readings (``held``; a tightened finger's, as before).  The first check that
        finds a catch raised with its fingers still stopping tells the perception to take it up (:attr:`taken`),
        whether it confirms or withholds it."""
        st = self.hands[arm]
        if st.held is None or not (self._holding[arm] is True or st.unsure):
            return False
        reading = frame.effector(arm)
        sh = wuji.SHAPES[st.shape]
        if D.still_holds(sh, arm, st, reading):
            tight = D.tightened(st, reading)
            # the lift counts from where it caught, not from the lowest the hand went since: a stop on a surface,
            # pressed down and lifted back, still stops there (counted from the lowest, such a press and lift would
            # read as a hold, and the host carried a part); the texts say so.  Once a
            # lift found the fingers moved, from where they moved (lift_z): a further lift
            z = float(self.grasp_of(frame, arm)[2, 3])
            base = st.lift_z if st.moved_on_lift and st.lift_z is not None else st.caught_z
            raised = st.unsure and z >= base + D.CAUGHT_LIFT_M
            if raised and not st.taken_up:
                # the first check with the hand raised and the fingers still stopping: the perception takes the part
                # up from where it caught (catch_pose), whether this check confirms the catch or withholds it - as it
                # did before the withholding; not again for a catch it took up
                # already, closed again in its shape since (HandState.taken_up)
                st.taken_up = True
                self.taken[arm] += 1
            if raised and sh.closer:
                # tips' or clamp's catch: confirmed only with both fingers still since the catch's readings - the
                # closing finger not tightened, nor (unless both hands move together sharing a load, where the finger
                # that stays put moves with the load) closed LIFT_CLOSER_RAD further, nor the one that stays put moved
                # LIFT_STAY_RAD (D.lift_moved)
                moved = {} if together else D.lift_moved(sh, st, reading)
                if tight and sh.closer not in moved:
                    moved[sh.closer] = tight[sh.closer]
                if moved:
                    # the next check counts the lift from here (lift_z) and the fingers from these readings
                    # (lift_from); the drop rule keeps the catch's (a finger that tightened: these, as below), so a
                    # creep over several lifts lets go as it does in one (two creeps of 0.064 rad
                    # ended in "the hand holds it" otherwise)
                    if tight:
                        st.held = reading.copy()
                    st.lift_from, st.lift_z, st.moved_on_lift = reading.copy(), z, True
                    self.news[arm].append(D.moved_words(st.shape, moved))
                    self.log({"kind": "caught_moved", "arm": arm, "hand": st.shape, "holders": list(st.holders),
                              "moved": {f: round(v, 3) for f, v in moved.items()}, "together": together,
                              "sent": self.rows})
                    return False
            if tight:
                # tips' and clamp's hold is their closing finger alone (one finger: "it"); the others' as before
                if sh.closer:
                    what = "what it stopped on" if st.unsure else "what it holds"
                else:
                    what = "what they stopped on" if st.unsure else "what they hold"
                self.news[arm].append(f"the {D._and(tight)} closed up to {math.degrees(max(tight.values())):.0f}° "
                                      f"further on {what}, still stopped on it: it may have shifted in the hand - "
                                      "look before relying on it")
                st.held = reading.copy()
            if raised:
                st.unsure, st.caught_z, st.moved_on_lift, st.lift_from, st.lift_z = False, None, False, None, None
                st.taken_up = False  # carried as a hold from here
                self._holding[arm] = True
                self.catches[arm] += 1
                self.held_gap[arm] = float(D.gap_of(sh, arm, reading, st.fingers)) if sh.gaps else None
                self.news[arm].append(f"the {D._and(st.holders)} still {D._verb(st.holders, 'stops', 'stop')} on what "
                                      f"{D._verb(st.holders, 'it', 'they')} caught now that the hand is raised: the "
                                      "hand holds it")
                # together: whether this check read only a tightened closing finger (both hands sharing a load), as
                # caught_moved's says it - the grasp ledger's split (batch.py grasps: confirmed_both_hands, lift_read)
                self.log({"kind": "caught_holds", "arm": arm, "hand": st.shape, "holders": list(st.holders),
                          "together": together, "sent": self.rows})
            return False
        self.log({"kind": "dropped", "arm": arm, "hand": st.shape, "holders": list(st.holders),
                  "caught": st.unsure, "reading": [round(float(v), 3) for v in reading], "sent": self.rows})
        self.lost[arm] = ("caught" if st.unsure else "held", st.holders)
        self._holding[arm] = False
        st.holders, st.held, st.unsure, st.caught_z, st.caught_pose = (), None, False, None, None
        st.moved_on_lift, st.lift_from, st.lift_z, st.taken_up = False, None, None, False
        st.touching = D.stopped(st.target, reading)  # not the fingers that stopped before it was lost
        self.held_gap[arm] = None
        return True

    def _lost_note(self, arm: str, when: str) -> str:
        """A five-finger hand's note on what a motion lost (``when``: 'on the way', 'meanwhile')."""
        how, holders = self.lost.get(arm, ("held", ()))
        if how == "caught":
            return (f"the {D._and(holders)} of the {arm} hand closed {when}: what {D._verb(holders, 'it', 'they')} had "
                    "stopped on stayed behind or slipped away - the hand holds nothing")
        return f"what the {arm} hand held slipped out {when}"

    def _take_news(self, arm: str) -> list[str]:
        notes = list(self.news.get(arm, ()))
        if arm in self.news:
            self.news[arm].clear()
        return notes

    def _others_news(self, arms) -> list[str]:
        """The hold checks' notes of these hands, each named (for a result that is not their own)."""
        return [f"the {a} hand: {n}" for a in arms for n in self._take_news(a)]

    def _gripper_news(self) -> list[str]:
        """The grippers' hold notes after a wait, a drive, a body or a head motion (a five-finger hand's are not
        told there)."""
        return [] if self.dexterous else self._others_news(self.arms)

    def _drop_notes(self, arms) -> list[str]:
        """What a motion of several arms lost (home, waist): a gripper's note as before, a five-finger hand's
        per hand (``lost``)."""
        if not self.dexterous:
            return ["what a gripper held slipped out on the way"]
        return [self._lost_note(a, "on the way") for a in arms if a in self.lost]

    def _bent(self, arm: str, first, frame) -> dict[str, float]:
        """Five-finger hands: the fingers a motion of the arm bent (a joint's distance to its target grew by more
        than TOUCH_RAD from ``first``, the request before it), and how much (rad); none where the readings cannot
        tell (``hands_feel``)."""
        st = self.hands.get(arm)
        if first is None or st is None or st.target is None or not self.hands_feel:
            return {}
        t = np.asarray(st.target, float).reshape(20)
        grew = np.abs(t - frame.effector(arm)) - np.abs(t - first.effector(arm))
        out = {}
        for f in wuji.FINGERS:
            g = float(np.max(grew[wuji.FIRST[f]:wuji.FIRST[f] + 4]))
            if g > D.TOUCH_RAD:
                out[f] = g
        return out

    @staticmethod
    def _bent_words(bent: dict[str, float]) -> str:
        return (f"the {D._and(bent)} bent up to {math.degrees(max(bent.values())):.0f}° away from where they were "
                "sent: they press on something (it may be the table)")

    def _moved_words(self, arm: str, first, frame, asked) -> str:
        """How far the grasp point moved, as read, along a relative move's offset asked (``asked``)."""
        d = np.asarray(asked, float).reshape(3)
        n = float(np.linalg.norm(d))
        moved = self.grasp_of(frame, arm)[:3, 3] - self.grasp_of(first, arm)[:3, 3]
        return f"the grasp point moved {100 * float(moved @ d) / n:.1f} cm along the {100 * n:.1f} cm asked"

    def _judge(self, arm: str, frame, *, same_shape: bool = True) -> None:
        """After a five-finger hand's motion: which fingers stopped on something, and whether it holds (neither, where
        the readings cannot tell: ``hands_feel``).  It holds nothing opened fully (else an open command could print
        "holding" with fingers stopped short of open), nor a pinch, tips or clamp whose gap something holds wider
        than it opens (``apart_m``, the fingers set on their own where they are);
        a catch of a wrap, tips or clamp is not yet known to hold (``unsure``: see :mod:`.dexterous`) unless the
        same shape held already (``same_shape``: the motion kept the shape)."""
        st = self.hands[arm]
        reading = frame.effector(arm)
        held_before = same_shape and self._holding[arm] is True
        # a catch the perception took up, closed again in its shape: if it still catches, the part stays taken up, as
        # a hold closed again in its shape stays held (HandState.taken_up)
        kept = same_shape and st.unsure and st.taken_up
        st.unsure, st.caught_z, st.caught_pose, st.apart_m, st.opened = False, None, None, None, False
        st.moved_on_lift, st.lift_from, st.lift_z, st.taken_up = False, None, None, False
        if not self.hands_feel:
            st.touching, st.holders, st.held = (), (), None
            self._holding[arm] = None
            self.held_gap[arm] = None
            return
        st.touching = D.stopped(st.target, reading)
        sh = wuji.SHAPES[st.shape]
        holding, holders = D.holds(sh, arm, st.touching, reading, st.fingers)
        gap = float(D.gap_of(sh, arm, reading, st.fingers)) if sh.gaps else None
        if holding and st.opening is not None and st.opening >= OPEN_HAND:
            holding, holders = None, ()
        elif (holding and gap is not None and self.gap_tells
              and gap > D.widest_gap_m(sh, arm, st.fingers) + D.APART_M):
            holding, holders = None, ()
            st.apart_m = gap
        elif holding and not held_before and self._unsure_catch(arm, sh, frame):
            st.caught_pose = self.grasp_of(frame, arm).copy()
            st.unsure, st.caught_z, st.taken_up = True, float(st.caught_pose[2, 3]), kept
            st.holders, st.held = holders, reading.copy()
            self._holding[arm] = None
            self.held_gap[arm] = None
            return
        if holding and self._holding[arm] is not True:
            self.catches[arm] += 1
            self.taken[arm] += 1  # a hold made at once: the perception takes it up now (catch_pose: as read now)
        self._holding[arm] = holding
        st.holders = holders
        st.held = reading.copy() if holding else None
        self.held_gap[arm] = gap if holding and sh.gaps else None

    def _opened(self, arm: str, opening: float | None, was: float | None) -> bool:
        """After a judged motion of a five-finger hand that set ``opening`` (from ``was``; None: a change of shape):
        whether it opened (fully, or wider than it was).  An opened hand that holds nothing is open, not a close that
        missed: it holds nothing (``holding`` None, as an opened gripper's), and robot.state() says so as its result
        did, and so does that opening sent again (otherwise, after a close on nothing, an opening of 0.5 read "open" in
        its result, "empty" and holding False in robot.state(), and "empty" sent again)."""
        st = self.hands[arm]
        opened = opening is not None and (opening >= OPEN_HAND or (was is not None and opening > was + 1e-3))
        if opened and self._holding[arm] is False:
            self._holding[arm] = None
        st.opened = opened and self._holding[arm] is None and not st.unsure and st.apart_m is None
        return opened

    def _opened_in_place(self, arm: str, opening: float | None, was: float | None) -> bool:
        """An opening that moved nothing (hand()'s "already so": the fingers it drives set on their own, or the
        opening the hand has sent again; goto's grip= alike): opened as after a motion (:meth:`_opened`), or the
        open hand it already was - never less open than it read.  robot.state() says so as the result does (otherwise,
        after such an open the result read "open", holding None, while robot.state() kept holding False; after
        goto(grip=1) too)."""
        st = self.hands[arm]
        opened = opening is not None and (opening >= OPEN_HAND or st.opened
                                          or (was is not None and opening > was + 1e-3))
        if opened:
            if self._holding[arm] is False:
                self._holding[arm] = None
            st.opened = self._holding[arm] is None and not st.unsure and st.apart_m is None
        return opened

    def _unsure_catch(self, arm: str, sh: wuji.Shape, frame) -> bool:
        """Whether a new catch is not yet known to hold (:mod:`.dexterous`'s Contact): tips' and clamp's always (the
        closing finger stops as well on anything else in its way, and the finger that stays put tells nothing: it
        reads stopped as well when it rests on the surface its fingertip reaches below the grasp point); a wrap's but
        with the palm facing up or the thumb, set on its own, stopped too."""
        st = self.hands[arm]
        if sh.closer:
            return True
        return (sh.name == "wrap" and not ("thumb" in st.fingers and "thumb" in st.touching)
                and not D.palm_up(arm, frame.end_link(arm)))

    def _set_shape(self, arm: str, name: str) -> None:
        """A five-finger hand takes another shape: its arm's grasp point and tool frame become that shape's (the
        angles last asked carried over into the new frame)."""
        old = self.models[arm]
        new = kinematics.arm_models(self.robot, name)[arm]
        end_rot = old.end_rotation(rotation_of(*self.asked[arm]))
        self.models[arm] = new
        self.start_pose[arm] = self.start_end[arm] @ new.grasp_offset
        self.start_angles[arm] = shown_angles(new.tool_rotation(self.start_pose[arm][:3, :3]))
        self.asked[arm] = _tidy(shown_near(new.tool_rotation(end_rot), self.asked[arm]))
        self.alias[arm] = None
        self._dry.pop(arm, None)

    def _hand_target(self, arm: str, *, opening: float | None) -> np.ndarray:
        st = self.hands[arm]
        return D.targets(arm, wuji.SHAPES[st.shape], opening, st.fingers)

    def _check_opening(self, arm: str) -> None:
        st = self.hands[arm]
        if wuji.SHAPES[st.shape].fixed:
            raise Refused(f"the {arm} hand is {st.shape}, which has no opening: an opening (gripper, goto's grip=) "
                          f"belongs to pinch, tips, clamp and wrap - hand('{arm}', 'pinch') or one of the others first")

    def _grip_asked(self, arm: str, g: float) -> None:
        if g > 0.05 and self.grip_goal[arm] <= 0.05:
            self.alias[arm] = None  # it lets go: a later approach starts afresh
        self.grip_goal[arm] = g
        if g > 0.05 and self._holding[arm] is not None:
            self._holding[arm] = None
            self.held_gap[arm] = None

    # -- the tool point (a pen tip, a jug's lip or a scraper's edge 6-12 cm from the grasp point; 22-23 of 24 pour
    # episodes wrote their own turns about it) ----------------------------------------------------------------
    def _tool_of(self, arm: str) -> np.ndarray | None:
        """The arm's tool point (an offset in its grasp point's frame) while the hand holds what it was set on;
        cleared once the hand lets go or loses it."""
        off = self.tools.get(arm)
        if off is not None and self._holding[arm] is not True:
            del self.tools[arm]
            return None
        return off

    def tool(self, arm, xyz=None, *, clear=False) -> str:
        """Set ``arm``'s tool point at the world point ``xyz`` (on what the hand holds, measured now): it keeps to the
        hand, and goto(..., tool=True) places it.  No point: where it is now; ``clear``: forget it."""
        arm = check_arm(arm, self.arms)
        if clear:
            self.tools.pop(arm, None)
            return f"Tool {arm}: none (cleared)"
        g = self.grasp_pose(arm)
        if xyz is None:
            off = self._tool_of(arm)
            if off is None:
                return (f"Tool {arm}: none - robot.tool('{arm}', xyz) sets one on what the hand holds, at a point "
                        "measured now")
            return f"Tool {arm}: at {_xyz(g[:3, 3] + g[:3, :3] @ off)} now"
        if self._holding[arm] is not True:
            raise Refused(f"robot.tool: the {arm} hand holds nothing now - a tool point is a point on what it holds "
                          "(a pen's tip, a jug's lip, a scraper's edge), measured with it in the hand")
        p = vector_of(xyz, "xyz")
        d = p - g[:3, 3]
        if float(np.linalg.norm(d)) > TOOL_MAX_M:
            raise Refused(f"robot.tool: that point is {100 * float(np.linalg.norm(d)):.0f} cm from the {arm} grasp "
                          f"point, more than {100 * TOOL_MAX_M:.0f}: a tool point is on what the hand holds")
        self.tools[arm] = g[:3, :3].T @ d
        axes = self.models[arm].tool_rotation(g[:3, :3]).T @ d
        self.log({"kind": "tool", "arm": arm, "xyz": _tup(p), "off": _tup(self.tools[arm])})
        return (f"Tool {arm}: {_xyz(p)} is the {arm} hand's tool point now - {100 * axes[0]:.1f} cm ahead of the grasp "
                f"point along the way the fingers point, {100 * axes[1]:.1f} cm along the line they close on, "
                f"{100 * axes[2]:.1f} cm across both. goto('{arm}', xyz, ..., tool=True) puts it at xyz (by=: moves "
                "it), its straight line, the hand at the angles asked turning about it; it is cleared once the hand "
                "lets go or loses what it holds")

    # -- goto --------------------------------------------------------------------------------------
    def goto(self, arm, xyz=None, *, by=None, pitch=None, yaw=None, roll=None, grip=None, path="auto",
             dry_run=False, contact=False, speed=None, tool=False):
        if path not in ("auto", "line", "swing"):
            raise Refused("path is 'auto', 'line' or 'swing'")
        top = top_speed(speed)
        later = points_of(xyz)  # goto(arm, [p1, p2, ...]): through the points, p1 as xyz, the others after
        if later is not None:
            if arm == "both":
                raise Refused("goto('both', ...) takes one point (or by=), not a list")
            if by is not None or grip is not None:
                raise Refused("goto(arm, [points]) takes no by= or grip=: give the points themselves, and open or "
                              "close before or after")
            xyz, later = later[0], later[1:]
        if arm == "both" and len(self.arms) > 1:
            if tool:
                raise Refused("goto('both', ...) takes no tool=: a tool point is one hand's")
            return self._goto_both(xyz, by=by, pitch=pitch, yaw=yaw, roll=roll, grip=grip, path=path,
                                   dry_run=dry_run, contact=contact, speed=top)
        arm = check_arm(arm, self.arms)
        frame = first = self.frame
        model = self.models[arm]
        # a five-finger hand's arm left pressing by a contact motion: a relative move starts from its command
        press = self.pressing[arm] if (self.dexterous and by is not None and xyz is None) else 0.0
        q_now = np.asarray(self.link.command[arm], float) if press else frame.arm_joints(arm)
        cur = frame.arm_base @ model.grasp_pose(q_now) if press else self.grasp_of(frame, arm)
        asked = list(self.asked[arm])
        for i, v in enumerate((pitch, yaw, roll)):
            if v is not None:
                asked[i] = float(v)
        if yaw is not None and roll is None and abs(asked[0]) >= FOLD_PITCH:
            asked[2] = 0.0  # pointing steeply, the yaw asked is the fingers' heading
        angles = tuple(asked)
        off = None
        if tool:
            off = self._tool_of(arm)
            if off is None:
                raise Refused(f"goto(..., tool=True): the {arm} hand has no tool point (robot.tool('{arm}', xyz) sets "
                              "one on what the hand holds; it is cleared once the hand lets go or loses it)")
            if grip is not None:
                raise Refused("goto(..., tool=True) takes no grip=: the tool point is on what the hand holds")
        p = cur[:3, 3].copy() if xyz is None else np.asarray(xyz, float).reshape(3)
        if off is not None and xyz is None:
            p = cur[:3, 3] + cur[:3, :3] @ off  # the tool point now
        if by is not None:
            p = p + vector_of(by)
        g_open = None if grip is None else opening_of(grip)
        if g_open is not None and self.dexterous:
            self._check_opening(arm)
        open_after = self.grip_goal[arm] if grip is None else g_open
        notes: list[str] = []
        if g_open is not None and self.dexterous:
            st = self.hands[arm]
            closer = wuji.SHAPES[st.shape].closer
            if closer and closer in st.fingers:
                # as hand()'s note (grip= would say nothing of it)
                notes.append(f"the {closer} is set on its own (fingers=), so grip= does not move it: set it with "
                             "hand()'s fingers= (a change of shape drops that setting)")
        # a closed gripper whose fingers arrived half a turn from the yaw asked keeps their heading when
        # asked for that yaw again (see ALIAS_DEG)
        alias = self.alias[arm]
        if (alias is not None and yaw is not None and roll is None and open_after <= 0.05
                and abs(angles[0]) >= FLIP_PITCH and abs(wrap_deg(float(yaw) - alias[0])) <= ALIAS_DEG):
            kept = float(yaw)
            angles = (angles[0], round(wrap_deg(alias[1] + kept - alias[0]), 2), angles[2])
            notes.append(f"kept the fingers' heading, yaw {angles[1]:.0f}: yaw {kept:.0f} names the same grasp half "
                         "a turn round, and turning there would take what it holds half a turn round (with roll "
                         "given too, it turns)")
        at_now, ang_now = _tup(cur[:3, 3]), self.angles_now(arm, angles)
        tool_at = None
        if off is not None:
            # the grasp point that puts the tool point there with the hand at these angles
            tool_at = p.copy()
            p = tool_at - model.end_rotation(rotation_of(*angles)) @ off
            notes.append(f"tool point: to {_xyz(tool_at)}, the grasp point to {_xyz(p)}")

        def refused(why, alternatives=()):
            return R.Move(arm=arm, reached=False, moved=False, target=_tup(p), target_angles=angles, at=at_now,
                          angles=ang_now, dry_run=bool(dry_run), notes=notes + list(why),
                          alternatives=list(alternatives))

        # the same grasp with the fingers half a turn round, for an open, empty gripper with roll left out (not a
        # five-finger hand: it is not the same the other way round)
        choices = [("", angles)]
        if (not self.dexterous and roll is None and open_after >= 0.9 and self._holding[arm] is not True
                and off is None):
            choices.append(("half a turn", half_turn(angles)))
        question = (tuple(np.round(p, 4)), tuple(np.round(angles, 2)), [c[1] for c in choices], path,
                    None if off is None else tuple(np.round(off, 4)))
        kept = self._dry.get(arm)
        if (kept is not None and kept["question"] == question
                and float(np.max(np.abs(q_now - kept["q"]))) <= DRY_KEEP_RAD
                and np.allclose(frame.arm_base, kept["arm_base"], atol=1e-4)):
            plan, how, option = kept["plan"], kept["how"], kept["option"]
            notes += kept["notes"]
        else:
            inv = invert(frame.arm_base)
            p_ab = (inv @ np.r_[p, 1.0])[:3]
            far = model.beyond_reach(p_ab)
            options, near, found = [], None, []
            for label, a in choices:
                goal = homogeneous(model.end_rotation(rotation_of(*a)), p)
                sol = self._solve(arm, inv @ goal, q_now)
                if sol.reached:
                    options.append((label, a, goal, sol))
                elif near is None or _miss(sol) < _miss(near[3]):
                    near = (label, a, goal, sol)
            if not options and near is not None and not far and 1000 * near[3].pos_err_m <= NEAR_MM \
                    and near[3].rot_err_deg <= NEAR_DEG:
                label, a, _, sol = near
                closest = frame.arm_base @ model.grasp_pose(sol.q)
                options.append((label, a, closest, kinematics.Solution(q=sol.q, reached=True, pos_err_m=0.0,
                                                               rot_err_deg=0.0)))
                found.append(f"the arm reaches that pose only to within {1000 * sol.pos_err_m:.0f} mm / "
                             f"{sol.rot_err_deg:.0f}°, so the closest pose it reaches is the target")
            if not options:
                if far:
                    dist = float(np.linalg.norm(p_ab - model.shoulder))
                    edge = model.shoulder + (p_ab - model.shoulder) * (model.reach / dist)
                    toward = frame.arm_base @ np.r_[edge, 1.0]
                    why = (f"the {arm} arm cannot reach that point: it lies {100 * (dist - model.reach):.0f} cm beyond "
                           f"the arm's reach (the farthest it reaches toward it is about {_xyz(toward[:3])})")
                else:
                    # the pose itself, not only how far off: the next try can start from it
                    best = frame.arm_base @ model.grasp_pose(near[3].q)
                    b = _tidy(shown_near(model.tool_rotation(best[:3, :3]), angles))
                    why = (f"the {arm} arm cannot reach that pose (at best {1000 * near[3].pos_err_m:.0f} mm / "
                           f"{near[3].rot_err_deg:.0f}° off: {_xyz(best[:3, 3])} pitch {b[0]:.0f} yaw {b[1]:.0f} roll "
                           f"{b[2]:.0f}); robot.reach('{arm}', xyz) lists the angles it reaches a point with")
                return refused([why], [] if off is not None else
                               self._alternatives(arm, cur, p, angles, q_now, frame.arm_base))
            plan, how, more, option = self._plan(arm, cur, options, q_now, path, frame.arm_base,
                                                 shortest=abs(angles[0]) >= FLIP_PITCH, tool=off)
            found += more
            notes += found
            if plan is not None and dry_run:
                self._dry[arm] = {"question": question, "q": q_now.copy(), "arm_base": frame.arm_base.copy(),
                                  "plan": plan, "how": how, "option": option, "notes": found}
        if plan is None:
            if off is not None:
                return refused([])
            return refused([], self._line_alternatives(arm, cur, p, angles, q_now, frame.arm_base)
                           + self._other_ways(arm, cur, p, angles, q_now, frame.arm_base))
        label, used, target, _ = option
        stops: list[int] = []
        if later:
            legs = self._legs(arm, plan, q_now, target, used, later, off, frame.arm_base)
            if isinstance(legs, str):
                return refused([legs])
            plan, stops, target = legs
            p = target[:3, 3].copy()
            if off is not None:
                tool_at = later[-1].copy()
            notes.append(f"through {1 + len(later)} points in one motion, slowing near each")
        heading = _tidy(shown_near(rotation_of(*used), used))[1]
        if label:
            if abs(angles[0]) >= FOLD_PITCH:
                notes.append(f"the fingers arrive half a turn round, at yaw {heading:.0f} (the same grasp for an open "
                             f"gripper), so the {arm}_wrist picture is upside down from before: pass yaw={heading:.0f} "
                             f"from now on - once the gripper closes, yaw={angles[1]:.0f} is taken as "
                             f"yaw={heading:.0f} (with roll given too, it turns the wrist half a turn)")
            else:
                notes.append(f"the fingers arrive half a turn round, at roll {used[2]:.0f} (the same grasp for an open "
                             f"gripper; with roll {angles[2]:.0f} no path leads there), so the {arm}_wrist picture is "
                             f"upside down from before; roll {used[2]:.0f} is kept for the next moves")
        timed = self._timed({arm: [q_now] + plan}, top_m_s=top, stops=stops) if plan else []
        if top is not None and timed:
            notes.append(f"the grasp point's pace was capped at {top:g} m/s")
        if not timed and g_open is None:
            # already there: nothing to send
            return R.Move(arm=arm, reached=True, moved=not dry_run, target=_tup(p), target_angles=used, at=at_now,
                          angles=ang_now, steps=0, path=how, dry_run=bool(dry_run), notes=notes + ["already there"])
        hand_to = None
        if g_open is None:
            grip_value = None
        elif self.dexterous:
            # the fingers' rows from the motion's start; the arm holds its end while they need longer
            hand_to = self._hand_target(arm, opening=g_open)
            grip_value = D.path(self.link.command["grip"][arm], hand_to, self.row_s)
            if len(timed) + END_ROWS < len(grip_value):
                timed = timed + [{arm: timed[-1][arm] if timed else q_now}] * (len(grip_value) - END_ROWS - len(timed))
        else:
            grip_value = self._grip_value(g_open)
            before = float(self.link.command["grip"][arm][0])
            need = self._grip_chunk_rows(before, float(grip_value[0]), g_open <= 0.05)
            if not timed:
                timed = [{arm: q_now}] * need
            elif g_open <= 0.05 and len(timed) + END_ROWS < need:
                # a close on the way is judged at the end: the arm holds its end until the pads can have stopped
                timed = timed + [{arm: timed[-1][arm]}] * (need - END_ROWS - len(timed))
        # a five-finger hand sent the opening it has (its fingers' targets the same) moves as without grip=: what it
        # holds or caught is judged as on any motion (judged anew, a catch not yet known to hold would start over where
        # the lift meant to confirm it ended, and the result say nothing); a close that moves
        # nothing (the fingers it drives set on their own) is still judged as a close, as hand()'s is
        was_to = self.hands[arm].target if hand_to is not None else None
        was_open = self.hands[arm].opening if hand_to is not None else None
        same_grip = (was_to is not None and float(np.max(np.abs(
            np.asarray(hand_to, float).reshape(20) - np.asarray(was_to, float).reshape(20)))) < 1e-4
            and not (was_open is not None and g_open < was_open - 1e-3))
        rows = self._chunk(timed, grip=None if grip_value is None else {arm: grip_value},
                           start={arm: q_now} if press else None)
        if top is not None:
            check_slow_rows(len(rows), top)
        if dry_run:
            return R.Move(arm=arm, reached=True, moved=False, target=_tup(p), target_angles=used, at=at_now,
                          angles=ang_now, steps=len(rows), path=how, dry_run=True, notes=notes)
        if g_open is not None and self.dexterous:
            st = self.hands[arm]
            st.opening, st.target = g_open, hand_to
            self.grip_goal[arm] = g_open
        elif g_open is not None:
            self._grip_asked(arm, g_open)
        if label and abs(angles[0]) >= FOLD_PITCH:
            self.alias[arm] = (float(angles[1]), float(heading))
        elif not label and open_after >= 0.9:
            self.alias[arm] = None
        angles = used
        self.asked[arm] = angles
        start = self.rows
        q_end = plan[-1] if plan else q_now
        frame = self._send(rows)
        lag = self._lag(arm, frame, q_end)
        # a five-finger hand that changed its opening on the way is judged anew (an opening lets go on purpose)
        anew = g_open is not None and self.dexterous and not same_grip
        dropped = False if anew else self._slipped(arm, frame)
        blocked = not contact and lag - press > LAG_M
        if anew:
            self._judge(arm, frame)
            self._opened(arm, g_open, was_open)
        elif g_open is not None and self.dexterous and not dropped:
            # the opening the hand has, or an open that moves nothing in it (the fingers it drives set on their
            # own): open as hand()'s "already so" is (robot.state() would keep holding False after
            # goto(grip=1)); a hold lost on the way stays lost
            self._opened_in_place(arm, g_open, was_open)
        elif g_open is not None and not self.dexterous and g_open <= 0.05:
            self._closed(arm, frame.gripper(arm))
        if self.dexterous:
            self.pressing[arm] = lag if (contact or press) and lag > CONTACT_STOP_M else 0.0
        move = self._move_result(arm, frame, p, angles, start, how, notes, blocked=blocked, dropped=dropped,
                                 lag=lag, contact=contact, aim=target, press=press,
                                 first=first if g_open is None or same_grip else None,
                                 asked=vector_of(by) if press else None)
        if off is not None:
            g = self.grasp_of(frame, arm)
            now_t = g[:3, 3] + g[:3, :3] @ off
            miss_mm = 1000 * float(np.linalg.norm(now_t - tool_at))
            move.notes.append(f"the tool point is at {_xyz(now_t)}, {miss_mm:.0f} "
                              "mm from its target")
        event = {"kind": "goto", "arm": arm, "target": _tup(p), "angles": angles, "path": how, "steps": move.steps,
                 "err_mm": move.err_mm, "lag_mm": move.lag_mm, "halt": move.halt, "sent": self.rows,
                 **({} if off is None else {"tool": _tup(tool_at), "tool_off": _tup(off)}),
                 **({"points": 1 + len(later)} if later else {})}
        if g_open is not None:
            # the grip asked and what the hand holds after it; a five-finger hand judged anew as hand()'s event gives
            # it (without it a close made by goto(grip=) leaves no verdict in the events, and the grasp ledger, batch.py
            # grasps, cannot count it - 108 of the 567 gripper closes in a test run, by the cells' calls)
            event.update(grip=g_open, holding=self._holding[arm])
            if self.dexterous:
                event["judged"] = anew
            if anew:
                st = self.hands[arm]
                sh = wuji.SHAPES[st.shape]
                reading = frame.effector(arm)
                raw = float(D.gap_of(sh, arm, reading, st.fingers)) if sh.gaps else None
                event.update(shape=st.shape, fingers=sorted(st.fingers), unsure=st.unsure, touching=list(st.touching),
                             apart_mm=None if st.apart_m is None else round(1000 * st.apart_m, 1),
                             gap_mm=None if raw is None else round(1000 * raw, 1),
                             error=[round(float(v), 3) for v in reading - st.target])
        self.log(event)
        return move

    def _move_result(self, arm, frame, p, angles, start, how, notes, *, blocked, dropped, lag, contact,
                     aim=None, press: float = 0.0, first=None, asked=None) -> R.Move:
        """The errors are from the pose asked; reached is judged at the pose the plan went to (``aim``: the
        closest pose the arm reaches, when it reaches the one asked only nearly), within the press it kept
        (``press``, m: a relative move of a pressing arm, sent from its command).  Five-finger hands: a pressing
        arm's result says from its lag whether it still presses, and how far it moved along the offset ``asked``;
        a contact motion that ends at its command, which fingers it bent (from ``first``, the request before)."""
        now = self.grasp_of(frame, arm)
        target_rot = rotation_of(*angles)
        err_mm = 1000.0 * float(np.linalg.norm(now[:3, 3] - p))
        err_deg = turn_deg(self.models[arm].tool_rotation(now[:3, :3]), target_rot)
        slack = 1000.0 * press
        if aim is None:
            reached = err_mm <= REACHED_MM + slack and err_deg <= REACHED_DEG
        else:
            reached = (1000.0 * float(np.linalg.norm(now[:3, 3] - aim[:3, 3])) <= REACHED_MM + slack
                       and turn_deg(now[:3, :3], aim[:3, :3]) <= REACHED_DEG)
        notes = list(notes)
        halt = "Dropped" if dropped else "Blocked" if blocked else ""
        if dropped:
            notes.insert(0, self._lost_note(arm, "on the way") if self.dexterous
                         else "what the gripper held slipped out on the way (the pads read closed)")
        notes += self._take_news(arm)
        bent = (self._bent(arm, first, frame) if self.dexterous and (contact or press) and not dropped
                and lag <= CONTACT_STOP_M else {})
        if press:
            # "keeps pressing" only from the readings: said whatever they were, 4 of 4 boxes squeezed and lifted so
            # had stayed on the table, the hands back at their commands
            sent = f"it moved from where it was sent, {slack:.0f} mm past where it had stopped"
            if blocked:
                notes.append(sent)
            elif lag > CONTACT_STOP_M:
                notes.append(f"{sent}, and still presses: it ended {1000 * lag:.0f} mm behind its command")
            elif bent:
                notes.append(f"{sent}, and the arm ended at its command (it presses on nothing), but "
                             + self._bent_words(bent))
            else:
                notes.append(f"{sent}, and ended at its command: it no longer presses on anything (what it pressed "
                             "on gave way, slipped out or stayed behind)")
            if asked is not None and first is not None and float(np.linalg.norm(asked)) > 0:
                notes.append(self._moved_words(arm, first, frame, asked))
        if blocked:
            notes.append(f"the grasp point ended {1000 * lag:.0f} mm short of its command: something is in the way, "
                         "and the arm keeps pressing on it until the next motion")
        elif contact and lag > CONTACT_STOP_M and not press:
            notes.append(f"the grasp point ended {1000 * lag:.0f} mm behind its command: something stopped it, and "
                         "the arm keeps pressing on it until the next motion")
        elif contact and self.dexterous and not press and not dropped:
            if bent:
                # (a lid held between two index fingers: the fingers bent 0.15-0.33 rad, and the result said the
                # hand pressed on nothing)
                notes.append("contact=True: nothing stopped the arm (it is at its command), but "
                             + self._bent_words(bent))
            else:
                # (pick_up_a_package: palms sent "a little into" a box that ended at their targets were not
                # pressing on it, and nothing said so)
                notes.append("contact=True, but nothing stopped the hand: it is at its command and presses on "
                             "nothing (what was in its way, if anything, moved along)")
        return R.Move(arm=arm, reached=reached, moved=True, target=_tup(p),
                      target_angles=angles, at=_tup(now[:3, 3]), angles=self.angles_now(arm, angles),
                      err_mm=round(err_mm, 1), err_deg=round(err_deg, 1), steps=self.rows - start, path=how,
                      blocked=blocked, dropped=dropped, lag_mm=round(1000 * lag, 1), skipped=0, halt=halt,
                      notes=notes)

    def _goto_both(self, xyz, *, by, pitch, yaw, roll, grip, path, dry_run, contact, speed=None):
        if xyz is not None or by is None or any(v is not None for v in (pitch, yaw, roll)) or grip is not None:
            raise Refused("goto('both', by=(dx, dy, dz)): both hands move together by the same offset along a straight "
                          "line, keeping their angles; nothing else is given with 'both'")
        if path == "swing":
            raise Refused("goto('both', ...) moves along a straight line only")
        d = vector_of(by)
        frame = first = self.frame
        plans, targets, curs = {}, {}, {}
        inv = invert(frame.arm_base)
        # five-finger hands left pressing (a box squeezed between them) move from their commands: they keep pressing
        press = {arm: self.pressing[arm] if self.dexterous else 0.0 for arm in self.arms}
        q_now = {arm: np.asarray(self.link.command[arm], float) if press[arm] else frame.arm_joints(arm)
                 for arm in self.arms}
        for arm in self.arms:
            cur = frame.arm_base @ self.models[arm].grasp_pose(q_now[arm]) if press[arm] else self.grasp_of(frame, arm)
            target = cur.copy()
            target[:3, 3] = cur[:3, 3] + d
            curs[arm], targets[arm] = cur, target
            sol = self._solve(arm, inv @ target, q_now[arm], quick=True)
            plans[arm] = self._line(arm, cur, target, q_now[arm], frame.arm_base,
                                    q_goal=sol.q if sol.reached else None)
        angles = {arm: self.angles_now(arm, self.asked[arm]) for arm in self.arms}
        bad = [arm for arm in self.arms if plans[arm] is None]
        rows: list[dict] = []
        if not bad:
            n = max(len(plans[a]) for a in self.arms)
            paths = {a: self._pad([q_now[a]] + plans[a], n + 1) for a in self.arms}
            timed = self._timed(paths, top_m_s=speed) if n else []
            rows = self._chunk(timed, start={a: q_now[a] for a in self.arms if press[a]}) if n else []
            if speed is not None:
                check_slow_rows(len(rows), speed)
        if bad or dry_run:
            told = self._both_refused(bad, curs, q_now, frame.arm_base, d, contact) if bad and self.both_tells_which \
                else {}
            out = []
            for arm in self.arms:
                ok = plans[arm] is not None
                notes = [] if ok else [f"the {arm} hand cannot move along that straight line from here"]
                notes += told.get(arm, [])
                out.append(R.Move(arm=arm, reached=ok and not bad, moved=False, target=_tup(targets[arm][:3, 3]),
                                  target_angles=angles[arm], at=_tup(curs[arm][:3, 3]), angles=angles[arm],
                                  steps=len(rows), path="line", dry_run=bool(dry_run), notes=notes))
            return out
        start = self.rows
        # asked before the motion: whether the two hands share a load as they move
        shared = self._shared_load(self.arms)
        if rows:
            frame = self._send(rows)
        out = []
        for arm in self.arms:
            q_end = plans[arm][-1] if plans[arm] else q_now[arm]
            lag = self._lag(arm, frame, q_end)
            dropped = self._slipped(arm, frame, together=shared)
            m = self._move_result(arm, frame, targets[arm][:3, 3], self.asked[arm], start, "line", [],
                                  blocked=not contact and lag - press[arm] > LAG_M, dropped=dropped, lag=lag,
                                  contact=contact, press=press[arm], first=first, asked=d)
            if self.dexterous:
                self.pressing[arm] = lag if (contact or press[arm]) and lag > CONTACT_STOP_M else 0.0
            out.append(m)
        self.log({"kind": "goto", "arm": "both", "by": _tup(d), "steps": self.rows - start,
                  "halt": [m.halt for m in out], "sent": self.rows})
        return out

    def _both_refused(self, bad, curs, q_now, arm_base, d, contact) -> dict[str, list[str]]:
        """The notes of a two-hand move by ``d`` refused because the lines of the hands in ``bad`` fail (native
        runtimes): each other hand's line is free, so it can go alone; and, on the last hand refused, how far both
        lines lead together (an offset checked as offered, in whole mm toward zero)."""
        inv = invert(arm_base)
        extra = ", contact=True" if contact else ""

        def together(v) -> bool:
            for arm in sorted(self.arms, key=lambda a: a not in bad):  # the refused hands first: they fail first
                target = curs[arm].copy()
                target[:3, 3] = curs[arm][:3, 3] + v
                sol = self._solve(arm, inv @ target, q_now[arm], quick=True)
                if self._line(arm, curs[arm], target, q_now[arm], arm_base,
                              q_goal=sol.q if sol.reached else None) is None:
                    return False
            return True

        lo, hi = 0.0, 1.0
        for _ in range(BOTH_HALVINGS):
            mid = 0.5 * (lo + hi)
            if together(mid * d):
                lo = mid
            else:
                hi = mid
        told = {arm: [(f"the {arm} hand's own line is free: goto('{arm}', by={_xyz(d)}{extra}) moves it alone "
                       "('both' moves both hands or neither)")] for arm in self.arms if arm not in bad}
        offer = np.trunc(lo * d * 1000.0) / 1000.0 + 0.0  # + 0.0: no "-0.000"
        dist, share = float(np.linalg.norm(d)), float(np.linalg.norm(offer))
        if share >= BOTH_LEAST_M and together(offer):
            last = (f"together both hands can go {100 * share:.0f} of the {100 * dist:.0f} cm: "
                    f"goto('both', by={_xyz(offer)}{extra})")
        else:
            last = f"together both hands cannot go even {100 * BOTH_LEAST_M:.0f} cm of the way"
        told.setdefault(bad[-1], []).append(last)
        return told

    # -- gripper -----------------------------------------------------------------------------------
    def gripper(self, arm, opening):
        arm = check_arm(arm, self.arms)
        if self.dexterous:
            self._check_opening(arm)
            return self.hand(arm, opening=opening)
        g = opening_of(opening)
        value = self._grip_value(g)
        was_holding = self._holding[arm]
        held_before = self.held_gap[arm]
        before = float(self.link.command["grip"][arm][0])
        gap_before = self.hand_model.gap_m(self.frame.gripper(arm))
        close = g <= 0.05
        self._grip_asked(arm, g)
        start = self.rows
        n = self._grip_chunk_rows(before, float(value[0]), close)
        rows = [self._row() for _ in range(n)]
        for row in rows:
            row["grip"][arm] = value
        frame = self._send(rows)
        r = frame.gripper(arm)
        if close and gap_before >= GRIP_WIDE_M and abs(self.hand_model.gap_m(r) - gap_before) < GRIP_UNMOVED_M:
            # read before the pads moved (the reading came late): hold a little and read again (one dispatch more)
            self.log({"kind": "grip_reread", "arm": arm, "reading": round(r, 4), "gap_before_mm": round(1000 * gap_before, 1),
                      "sent": self.rows})
            frame = self.hold(rows_of_time(GRIP_SETTLE_S, self.row_s), need_depth=None)
            r = frame.gripper(arm)
        notes = []
        if close:
            holding = self._closed(arm, r)
            gap = self.hand_model.gap_m(r)
            if holding and gap < THIN_HOLD_M:
                notes.append(f"only ~{100 * gap:.1f} cm between the pads: something thin, or the fingertips came "
                             "down on top of it instead of around it - look at the wrist picture before lifting")
        else:
            holding = None
            gap = self.hand_model.gap_m(r)
            if was_holding and held_before is not None and gap < held_before + GRIP_OPENED_M:
                notes.append(f"the pads are only ~{100 * gap:.1f} cm apart so far (they held ~{100 * held_before:.1f} cm): "
                             "what it held may still be between them")
            elif was_holding:
                notes.append("let go of what it held")
        grip = R.Grip(arm=arm, opening=self.opening_read(r), width_m=round(self.hand_model.gap_m(r), 4), holding=holding,
                      steps=self.rows - start, goal=g, notes=notes)
        self.log({"kind": "gripper", "arm": arm, "goal": g, "reading": round(r, 4), "holding": holding,
                  "steps": grip.steps, "sent": self.rows})
        return grip

    # -- a five-finger hand ------------------------------------------------------------------------------
    def hand(self, arm, shape=None, opening=None, *, fingers=None, dry_run=False) -> D.Hand:
        """A five-finger hand's shape (:mod:`.wuji`: 'flat', 'pinch', 'tips', 'clamp', 'wrap', 'point'; None: as it
        is), its opening (a pinch's, tips', clamp's or wrap's, 0..1; None: as it was, open on a change of shape) and
        fingers set on their own
        ({finger: a curl 0..1 or four joint angles in degrees}; a change of shape drops them), in one motion
        (:mod:`.dexterous`).  The arm stays; its grasp point becomes the new shape's working point."""
        if not self.dexterous:
            raise Refused("this robot's hands are two-finger grippers: gripper(arm, opening) opens and closes them")
        arm = check_arm(arm, self.arms)
        if shape is None and opening is None and fingers is None:
            raise Refused("hand(arm, shape, opening, fingers=...): give a shape ('flat', 'pinch', 'tips', 'clamp', "
                          "'wrap' or 'point'), an opening (0..1: of a pinch, tips, clamp or wrap) or fingers")
        st = self.hands[arm]
        name = st.shape if shape is None else D.shape_name(shape)
        sh = wuji.SHAPES[name]
        notes = []
        if opening is not None and sh.fixed:
            if shape is None:
                raise Refused(f"a {name} hand has no opening (it is one pose): 'pinch', 'tips', 'clamp' and 'wrap' "
                              "open and close")
            # the shape asked is clear: take it, without the opening (raising here would leave the rest
            # of that reply's code unrun)
            notes.append(f"a {name} hand has no opening (it is one pose): the opening was left out")
            opening = None
        changed = name != st.shape
        opened_from = None if changed else st.opening
        if sh.fixed:
            g = None
        elif opening is not None:
            g = opening_of(opening)
        else:
            g = 1.0 if changed or st.opening is None else st.opening
        own = {} if changed else dict(st.fingers)
        if fingers is not None:
            own.update(D.finger_targets(fingers, arm))
        target = D.targets(arm, sh, g, own)
        before = np.asarray(self.link.command["grip"][arm], float)
        model = kinematics.arm_models(self.robot, name)[arm] if changed else self.models[arm]
        if opening is not None and sh.closer and sh.closer in own:
            # the closer set on its own keeps its setting: say so (else the result would read "closed without
            # stopping on anything")
            notes.append(f"the {sh.closer} is set on its own (fingers=), so the opening does not move it: set it with "
                         "fingers= (a change of shape drops that setting)")
        if dry_run or (not changed and float(np.max(np.abs(target - before))) < 1e-4):
            pose = self.frame.end_link(arm) @ model.grasp_offset
            angles = _tidy(shown_angles(model.tool_rotation(pose[:3, :3])))
            seq = D.path(before, target, self.row_s)
            gap, faces, apart, widest = None, (), None, None
            holding, opened = self._holding[arm], False
            if not dry_run:
                notes.append("already so: nothing was sent")
                # what was asked stands (robot.state() would keep the opening before), and the
                # result reads the hand as it is, as after a motion (its gap and faces were missing)
                closes = g is not None and st.opening is not None and g < st.opening - 1e-3
                was_open = st.opening
                st.opening = g
                self.grip_goal[arm] = 1.0 if g is None else g
                if closes:
                    # a close that moves nothing (the fingers it drives set on their own) is judged as a close: what
                    # they stopped on (an open hand whose set closer pressed on something, closed so, would read only
                    # "touching" - no verdict)
                    self._judge(arm, self.frame)
                    holding = self._holding[arm]
                reading = self.frame.effector(arm)
                if sh.gaps and self.hands_feel:
                    # as read, unrounded (below 0 read as 0): the lines and the near-stop verdict come from it, as
                    # robot.state()'s do (rounded, they disagreed at 1.45-1.5 mm, and .gap_m read 0.0015 there,
                    # under "too near to tell")
                    gap = max(0.0, float(D.gap_of(sh, arm, reading, own)))
                if self.hands_feel:
                    faces = D.contacts(sh, arm, reading, self.frame.end_link(arm))
                if st.apart_m is not None:
                    # unrounded, as robot.state() prints it (rounded twice, it printed 5.5 cm where robot.state()
                    # printed 5.6)
                    apart, widest = st.apart_m, round(D.widest_gap_m(sh, arm, own), 4)
                # an open sent again: open, as the first one read (not "empty: ... closed without stopping on
                # anything", for an opening less than full sent again too); an open
                # that moves nothing (the fingers it drives set on their own) opens as a moving one does, in
                # robot.state() too (not holding False)
                opened = self._opened_in_place(arm, g, was_open)
                holding = self._holding[arm]
            return D.Hand(arm=arm, shape=name, opening=g, steps=len(seq) if dry_run else 0,
                          was=st.shape if changed else "", fingers=tuple(own), touching=st.touching,
                          holding=holding, holders=st.holders, gap_m=gap, at=_tup(pose[:3, 3]),
                          angles=angles, dry_run=bool(dry_run), notes=notes, opened=opened,
                          untold=not self.hands_feel, unsure=bool(st.unsure and not dry_run), apart_m=apart,
                          faces=faces, widest_m=widest, moved_on_lift=bool(st.unsure and st.moved_on_lift),
                          lift_z=st.lift_z)
        seq = D.path(before, target, self.row_s)
        rows = [self._row() for _ in seq]
        for row, q in zip(rows, seq):
            row["grip"][arm] = q
        start = self.rows
        was = st.shape
        st.shape, st.opening, st.fingers, st.target = name, g, own, target
        self.grip_goal[arm] = 1.0 if g is None else g
        if changed:
            self._set_shape(arm, name)
        frame = self._send(rows)
        others = [a for a in self.arms if a != arm]
        dropped = [a for a in others if self._slipped(a, frame)]
        self._judge(arm, frame, same_shape=not changed)
        pose = self.grasp_pose(arm)
        if changed:
            notes.append(f"the grasp point is now {D.WORKING[name]} (goto places that point, and its pitch, yaw "
                         f"and roll are this shape's); the wrist did not move")
        if dropped:
            notes.insert(0, self._lost_note(dropped[0], "meanwhile"))
        notes += self._others_news(others)
        # opened (fully, or wider than it was): an empty hand is open, not a close that missed (a change to an open
        # pinch printed "closed without stopping on anything" otherwise), in robot.state() too
        opened = self._opened(arm, g, opened_from)
        reading = frame.effector(arm)
        holding = self._holding[arm]
        # the gap as read (tips' and clamp's signed: below 0 with the closing finger past the other's face - the
        # log keeps that; the result says 0, as its line does), unrounded: the lines and the near-stop verdict come
        # from it, as robot.state()'s do (rounded, they disagreed at 1.45-1.5 mm, and .gap_m read 0.0015 there,
        # under "too near to tell"); the faces only where the readings tell what the fingers meet (they come from
        # the same readings)
        raw = float(D.gap_of(sh, arm, reading, own)) if sh.gaps else None
        faces = D.contacts(sh, arm, reading, frame.end_link(arm)) if self.hands_feel else ()
        # unrounded, as robot.state() prints it (rounded twice, it read 5.5 cm where robot.state() said 5.6)
        apart = st.apart_m
        # where the readings cannot tell what the fingers meet, the gap made of them tells nothing either (the
        # log keeps it)
        result = D.Hand(arm=arm, shape=name, opening=g, steps=self.rows - start, was=was if changed else "",
                        fingers=tuple(own), touching=st.touching, holding=holding, holders=st.holders,
                        gap_m=None if raw is None or not self.hands_feel else max(0.0, raw), at=_tup(pose[:3, 3]),
                        angles=self.angles_now(arm, self.asked[arm]), notes=notes,
                        halt="Dropped" if dropped else "", opened=opened, untold=not self.hands_feel,
                        unsure=st.unsure, apart_m=apart, faces=faces,
                        widest_m=None if apart is None else round(D.widest_gap_m(sh, arm, own), 4))
        self.log({"kind": "hand", "arm": arm, "shape": name, "was": was, "opening": g, "fingers": sorted(own),
                  "steps": result.steps, "touching": list(st.touching), "holding": self._holding[arm],
                  "unsure": st.unsure, "apart_mm": None if st.apart_m is None else round(1000 * st.apart_m, 1),
                  "gap_mm": None if raw is None else round(1000 * raw, 1), "faces": [list(xyz) for _, xyz in faces],
                  "error": [round(float(v), 3) for v in reading - target], "sent": self.rows})
        return result

    # -- home --------------------------------------------------------------------------------------
    def home(self, arm="both") -> R.Homing:
        arms = self.arms if arm == "both" else (check_arm(arm, self.arms),)
        start = self.rows
        notes = []
        frame = self.frame
        q_now = {a: frame.arm_joints(a) for a in arms}
        # first: lift the hands that are low, along straight lines
        lifts = {}
        for a in arms:
            cur = self.grasp_of(frame, a)
            if cur[2, 3] < self.start_pose[a][2, 3] - HOME_LIFT_M:
                up = cur.copy()
                up[2, 3] += HOME_LIFT_M
                plan = self._line(a, cur, up, q_now[a], frame.arm_base)
                if plan is None:
                    notes.append(f"the {a} hand could not lift straight up first")
                else:
                    lifts[a] = plan
        timed: list[dict] = []
        q_mid = dict(q_now)
        if lifts:
            n = max(len(p) for p in lifts.values())
            paths = {a: self._pad([q_now[a]] + lifts.get(a, []), n + 1) for a in arms}
            timed += self._timed(paths, slow_end=False)
            q_mid = {a: paths[a][-1] for a in arms}
        # then: swing back to the start joints (both arms: the waist too)
        swings = {a: self._swing(q_mid[a], self.start_q[a]) for a in arms}
        waist_path = None
        w, w0 = frame.waist, self.link.first.waist
        if arm == "both" and not self.fixed_body and w is not None and w0 is not None and len(w) > WAIST_YAW:
            w_from = np.asarray(self.link.command["waist"] if self.link.command.get("waist") is not None else w, float)
            w_to = np.asarray(w0, float)
            if float(np.max(np.abs(w_to - w_from))) >= 1e-3:
                waist_path = (w_from, w_to)
        n = max([len(s) for s in swings.values()] + [0])
        if waist_path is not None:
            n = max(n, math.ceil(float(np.max(np.abs(waist_path[1] - waist_path[0]))) / SWING_SAMPLE_RAD))
        if n:
            paths = {a: self._pad([q_mid[a]] + swings[a], n + 1) if swings[a] else [q_mid[a]] * (n + 1)
                     for a in arms}
            if any(swings[a] for a in arms):
                # the arms in proportion (the shorter one stretched over the same rows)
                for a in arms:
                    if swings[a]:
                        paths[a] = [q_mid[a] + (self.start_q[a] - q_mid[a]) * (i / n) for i in range(n + 1)]
            waist = None
            if waist_path is not None:
                waist = [waist_path[0] + (waist_path[1] - waist_path[0]) * (i / n) for i in range(n + 1)]
            timed += self._timed(paths, slow_end=False, waist=waist)
        dropped = False
        if timed:
            hint = ("home('both') raises the torso with the arms" if arm != "both"
                    else "lift the hand first (goto with by=), or raise the torso (body)")
            self._floor_check("home", [t.get("waist") for t in timed], {a: [t[a] for t in timed] for a in arms},
                              hint=hint)
            rows = self._chunk(timed)
            if waist_path is not None:
                turn = float(waist_path[1][WAIST_YAW] - waist_path[0][WAIST_YAW])
                settle = self._waist_settle_rows(turn)
                if float(np.max(np.abs(waist_path[1][:3] - waist_path[0][:3]))) >= 1e-3:
                    settle = max(settle, rows_of_time(BODY_SETTLE_S, self.row_s))  # the body's posture changed
                rows += [copy_row(rows[-1]) for _ in range(settle)]
            shared = self._shared_load(arms)  # before the motion
            frame = self._send(rows)
            for a in arms:
                dropped |= self._slipped(a, frame, together=shared)
        for a in arms:
            self.asked[a] = self.angles_now(a, self.start_angles[a])
            self.pressing[a] = 0.0
        out = {}
        for a in arms:
            dist, turn = self.home_offset(a)
            out[a] = (round(1000 * dist, 1), turn)
        if dropped:
            notes[:0] = self._drop_notes(arms)
        notes += self._others_news(arms)
        self.log({"kind": "home", "arms": list(arms), "steps": self.rows - start, "off": out, "sent": self.rows})
        return R.Homing(arms=out, steps=self.rows - start, notes=notes, dropped=dropped)

    # -- wait --------------------------------------------------------------------------------------
    def wait(self, n: int) -> int:
        if isinstance(n, bool) or not isinstance(n, (int, np.integer)) or not 1 <= n <= WAIT_MAX:
            raise Refused(f"wait(n): n is a whole number of steps, 1..{WAIT_MAX}")
        n = int(n)
        frame = self._send([self._row() for _ in range(n)])
        for a in self.arms:
            if self._slipped(a, frame) and not self.dexterous:
                self.news[a].insert(0, "what the gripper held slipped out (the pads read closed)")
        # its event, as every motion's (without one, a hold lost in a wait is put down to the next motion)
        self.log({"kind": "wait", "steps": n, "sent": self.rows})
        return n

    def wait_notes(self) -> list[str]:
        """What the last wait saw happen to what the grippers hold (each with its arm)."""
        return self._gripper_news()

    # -- waist -------------------------------------------------------------------------------------
    def waist(self, yaw=None, *, by=None) -> str:
        if self.fixed_body:
            raise Refused("the torso does not turn in this task: there is no waist to move")
        if not self.turns_waist:
            raise Refused("this robot's torso does not turn: there is no waist to move")
        w = self.frame.waist
        if w is None or len(w) <= WAIST_YAW:
            raise Refused("the waist's readings are not available in this episode")
        if (yaw is None) == (by is None):
            raise Refused("waist(yaw=degrees) turns the torso to that heading (0 = the start's), waist(by=degrees) "
                          "turns it by that much; positive turns left")
        try:
            value = float(yaw if yaw is not None else by)
        except (TypeError, ValueError):
            raise Refused("waist: the angle is a number of degrees") from None
        if not math.isfinite(value):
            raise Refused("waist: the angle is a number of degrees")
        base = np.asarray(self.link.command["waist"] if self.link.command.get("waist") is not None else w, float).copy()
        now = float(w[WAIST_YAW])
        start_yaw = float(self.link.first.waist[WAIST_YAW]) if self.link.first.waist is not None else 0.0
        goal = start_yaw + math.radians(value) if yaw is not None else now + math.radians(value)
        lim = math.radians(WAIST_LIMIT_DEG)
        clipped = abs(goal) > lim
        goal = max(-lim, min(lim, goal))
        start = self.rows
        dropped = False
        if abs(goal - now) > 1e-4:
            to = base.copy()
            to[WAIST_YAW] = goal
            frm = base.copy()
            frm[WAIST_YAW] = now
            costs = [abs(goal - now) / (WAIST_RAD_S * self.row_s)]
            rows = []
            for _, f in profile(costs, ramp=self.ramp_rows):
                row = self._row()
                row["waist"] = frm + f * (to - frm)
                rows.append(row)
            rows += [copy_row(rows[-1]) for _ in range(self._waist_settle_rows(goal - now))]
            shared = self._shared_load(self.arms)  # before the motion
            frame = self._send(rows)
            for a in self.arms:
                dropped |= self._slipped(a, frame, together=shared)
        for a in self.arms:  # the hands turned with the torso: keep the angles they have now
            self.asked[a] = self.angles_now(a)
        got = self._waist_yaw(goal)
        hands = "; ".join(f"{a} grasp point now {_xyz(self.grasp_pose(a)[:3, 3])}" for a in self.arms)
        text = (f"Waist: yaw {math.degrees(got - start_yaw):.0f}° from the start's ({math.degrees(got - now):+.0f}°), "
                f"{self.rows - start} steps; the arms turned with it: {hands}")
        if clipped:
            text += f"\n  note: the waist turns at most {WAIST_LIMIT_DEG:.0f}° either way"
        if abs(goal - got) > math.radians(2.0):
            text += (f"\n  note: the waist reads {math.degrees(abs(goal - got)):.0f}° short of the heading asked: "
                     "something may be in the way of an arm or the torso, or it is still turning (then the arms "
                     "move on with it) - look before a precise move")
        if dropped:
            text += "".join(f"\n  note: {n}" for n in self._drop_notes(self.arms))
        text += "".join(f"\n  note: {n}" for n in self._others_news(self.arms))
        self.log({"kind": "waist", "goal_rad": round(goal, 4), "read_rad": round(got, 4), "steps": self.rows - start,
                  "sent": self.rows})
        return text

    def _waist_settle_rows(self, turn_rad: float) -> int:
        """The rows held after a waist turn of ``turn_rad`` was sent, for the waist to get there."""
        s = WAIST_SETTLE_S
        if self.robot in SLOW_WAIST_ROBOTS:
            s = SLOW_WAIST_SETTLE_S + SLOW_WAIST_SETTLE_S_PER_RAD * abs(float(turn_rad))
        return rows_of_time(s, self.row_s)

    def _waist_yaw(self, default: float) -> float:
        w = self.frame.waist
        return float(w[WAIST_YAW]) if w is not None and len(w) > WAIST_YAW else default

    # -- the chassis -------------------------------------------------------------------------------
    @staticmethod
    def _drive_seconds(dist: float, turn_rad: float, held: bool) -> float:
        """A drive's time (s of the chassis servo's rows): at the paces with something held or without."""
        m_s, rad_s = (DRIVE_HELD_M_S, DRIVE_HELD_RAD_S) if held else (DRIVE_M_S, DRIVE_RAD_S)
        return max(dist / m_s, abs(turn_rad) / rad_s, DRIVE_MIN_S)

    def _body_rows(self, move_rad: float, held: bool) -> int:
        """The rows of a posture change whose pitch joints turn at most ``move_rad``, its settle included."""
        pace = BODY_HELD_RAD_S if held else BODY_RAD_S
        return len(profile([move_rad / (pace * self.row_s)], ramp=self.ramp_rows)) \
            + rows_of_time(BODY_SETTLE_S, self.row_s)

    def drive(self, forward=0.0, left=0.0, turn=0.0) -> str:
        if not self.mobile:
            raise Refused("this robot's base does not drive in this task: there is no chassis to move")
        asked = {}
        for name, value in (("forward", forward), ("left", left), ("turn", turn)):
            try:
                v = float(value)
            except (TypeError, ValueError):
                v = math.nan
            if isinstance(value, bool) or not math.isfinite(v):
                raise Refused(f"drive: {name} is a number of {'degrees' if name == 'turn' else 'metres'}")
            asked[name] = v
        dist, turn_deg = math.hypot(asked["forward"], asked["left"]), asked["turn"]
        if dist > DRIVE_MAX_M + 1e-9 or abs(turn_deg) > DRIVE_MAX_DEG + 1e-9:
            raise Refused(f"drive: at most {DRIVE_MAX_M:g} m and {DRIVE_MAX_DEG:g} degrees in one call - drive a "
                          "longer way in parts and look in between")
        if dist < 0.001 and abs(turn_deg) < 0.1:
            raise Refused("drive(forward=m, left=m, turn=degrees): nothing to drive")
        turn_rad = math.radians(turn_deg)
        target = np.array([asked["forward"], asked["left"], turn_rad], float)
        held = self.holds_something()
        start = self.rows
        before = self.frame
        held_before = self._held_points(before)
        rows = []
        for _ in range(rows_of_time(self._drive_seconds(dist, turn_rad, held), DRIVE_ROW_S)):
            row = self._row()
            row["wheels"] = target.copy()
            rows.append(row)
        frame = self._send(rows)
        dropped = [a for a in self.arms if self._slipped(a, frame, together=True)]
        pushed = {a: self._lag(a, frame, self.link.command[a]) for a in self.arms}
        pushed = {a: m for a, m in pushed.items() if m >= DRIVE_PUSHED_M}
        sent = (asked["forward"], asked["left"], turn_deg)  # (forward m, left m, turn degrees) from where it stood
        odo: dict = {}
        try:
            seen = odometry.base_move(before, frame, info=odo, held=(held_before, self._held_points(frame)))
        except Exception as exc:  # noqa: BLE001 - a drive never fails for want of an estimate
            seen = None
            odo["error"] = f"{type(exc).__name__}: {exc}"[:300]
        if seen is not None:
            why = odometry.implausible(sent, seen)
            if why is not None:  # a reading the base cannot have made: a match of like-looking things
                odo["set_aside"] = [round(seen.forward, 4), round(seen.left, 4), round(seen.turn_deg, 2), seen.agree,
                                    seen.matched]
                odo["why"] = why
                seen = None
        self.drives += 1
        odometry.dump(before, frame, self.drives, odo)
        self.moved_by = homogeneous(rot_z(math.radians(sent[2])), (sent[0], sent[1], 0.0))
        if seen is not None and seen.agree >= DRIVE_TRUST:
            self.moved_by = homogeneous(rot_z(math.radians(seen.turn_deg)), (seen.forward, seen.left, 0.0))
        self.drive_end = self.rows
        asked_text = f"forward {asked['forward']:.2f} m, left {asked['left']:.2f} m, turned {turn_deg:+.0f}°"
        if seen is None:
            got = (f"Drove: {asked_text} (as asked: the head pictures before and after could not tell where the "
                   "base got to - look)")
        else:
            got = f"Drove: asked {asked_text}; the head pictures before and after read {seen.text()}"
        text = (f"{got}, {self.rows - start} steps. The world of the robot calls moved with the base (x forward, "
                "y left from where it stands now): points, Spots and Things from before the drive are stale - "
                "look, find and measure again before reaching")
        if seen is not None:
            off_m = math.hypot(seen.forward - sent[0], seen.left - sent[1])
            off_deg = abs(wrap_deg(seen.turn_deg - sent[2]))
            if math.hypot(seen.forward, seen.left) < DRIVE_STILL_M and abs(seen.turn_deg) < DRIVE_STILL_DEG:
                text += ("\n  note: the base hardly moved: something holds it (a wall or furniture against it, a hand "
                         "pressing on something) - look, and free it before driving again")
            elif (off_m > DRIVE_OFF_M + DRIVE_OFF_PER_M * math.hypot(sent[0], sent[1])
                  or off_deg > DRIVE_OFF_DEG + DRIVE_OFF_PER_DEG * abs(sent[2])):
                text += (f"\n  note: the base ended {off_m:.2f} m and {off_deg:.0f}° from where it was sent: it met "
                         "something or turned on the way - look before going on")
        for arm, miss in pushed.items():
            text += (f"\n  note: the {arm} hand was pushed {100 * miss:.1f} cm off its pose: it met something on the "
                     "way, and the base may have stopped short or turned - look before going on")
        for arm in dropped:
            text += f"\n  note: what the {arm} gripper held slipped out on the way"
        text += "".join(f"\n  note: {n}" for n in self._gripper_news())
        self.log({"kind": "drive", "asked": [round(float(v), 4) for v in target], "steps": self.rows - start,
                  "pushed_mm": {a: round(1000 * m, 1) for a, m in pushed.items()}, "dropped": dropped,
                  "seen": None if seen is None else [round(seen.forward, 4), round(seen.left, 4),
                                                     round(seen.turn_deg, 2), seen.agree, seen.matched],
                  "odometry": odo, "sent": self.rows})
        return text

    # -- the body and the head (the WBC board's G2) ----------------------------------------------------
    def _body_joints(self) -> np.ndarray:
        """The body's five joints as read (refused for a robot without robot.body)."""
        if not (self.mobile and self.robot in BODY_ROBOTS):
            raise Refused("this robot's torso keeps its posture in this task: there is no body to move")
        w = self.frame.waist
        if w is None or len(w) < 5:
            raise Refused("the body's readings are not available in this episode")
        return np.asarray(w, float)[:5].copy()

    def _arm_points(self, arm: str, q) -> np.ndarray:
        """An arm's points that may meet the floor, in arm_base_link: its joints from the third on, the grasp
        point and the fingertips."""
        m = self.models[arm]
        fr = m.frames(q)
        end = fr[-1] @ m.end
        if self.dexterous:  # the fingertips and the palm as last sent
            q_hand = self.hands[arm].target
            hand = [(end @ np.r_[v, 1.0])[:3] for v in wuji.points(arm, q_hand).values()]
            return np.array([f[:3, 3] for f in fr[2:]] + [(fr[-1] @ m.tool)[:3, 3]] + hand)
        tip = end[:3, 3] + end[:3, :3] @ (np.asarray(m.hand.approach_in_end, float) * m.hand.tip_reach)
        return np.array([f[:3, 3] for f in fr[2:]] + [(fr[-1] @ m.tool)[:3, 3], tip])

    def _lowest(self, body_q, arm_q: dict) -> tuple[float, str]:
        """The lowest of the arms' points (base_link z) with these body joints and arm joints, and its arm."""
        ab = body_model.arm_base(body_q)
        low, who = math.inf, ""
        for arm, q in arm_q.items():
            z = float(np.min(self._arm_points(arm, q) @ ab[2, :3] + ab[2, 3]))
            if z < low:
                low, who = z, arm
        return low, who

    def _floor_check(self, what: str, body_path, arm_paths: dict, *, hint: str) -> None:
        """Refuse a motion (``what``) whose arms would come within FLOOR_CLEAR_M of the floor on the way, or lower
        than they start where they start lower (the WBC body).  ``body_path``: the body's joints per row (None:
        as they are); ``arm_paths``: per arm its joints per row (the last one held after its end)."""
        if not (self.mobile and self.robot in BODY_ROBOTS):
            return
        w = self.frame.waist
        if w is None or len(w) < 5:
            return
        now = np.asarray(w, float)[:5]
        body_path = list(body_path or [None])
        n = max([len(body_path)] + [len(p) for p in arm_paths.values()])

        def at(k):
            qb = body_path[min(k, len(body_path) - 1)]
            qb = now if qb is None else np.asarray(qb, float)[:5]
            return self._lowest(qb, {a: p[min(k, len(p) - 1)] for a, p in arm_paths.items()})

        start, _ = at(0)
        limit = min(FLOOR_Z + FLOOR_CLEAR_M, start - 0.01)
        for k in range(n):
            z, arm = at(k)
            if z < limit:
                raise Refused(f"{what}: on the way the {arm} arm would come down to z {z:.2f}, "
                              f"{100 * (z - FLOOR_Z):.0f} cm above the floor (z {FLOOR_Z:.2f}): {hint}")

    def _head_view(self, frame) -> str:
        """Where the head camera looks (from its calibration), or ''."""
        calib = (getattr(frame, "calib", None) or {}).get("head")
        if calib is None:
            return ""
        pos, axis = calib.pose[:3, 3], calib.pose[:3, 2]
        down = math.degrees(math.asin(max(-1.0, min(1.0, -float(axis[2])))))
        if down >= 0.5:
            text = f"looks about {down:.0f}° down"
        else:
            text = f"looks about {-down:.0f}° up"
        if axis[0] < -0.05:
            text += " and back toward the base"
        if axis[2] < -0.05:
            t = (FLOOR_Z - float(pos[2])) / float(axis[2])
            spot = pos + t * axis
            text += f", the middle of its picture on the floor at about ({spot[0]:.2f}, {spot[1]:.2f})"
        return text

    def posture_text(self) -> str:
        """The body's posture and the head's as read (robot.body() without a posture)."""
        w = self._body_joints()
        now = body_model.posture(w)
        text = (f"Body: torso leaning {round(math.degrees(now.lean))}° forward, shoulders at z {now.shoulder_z:.2f}, "
                f"{now.shoulder_x:.2f} m ahead of the base's centre")
        h = self.frame.head
        if h is not None and len(h) >= 3:
            text += (f"; head turned {round(math.degrees(float(h[body_model.HEAD_TURN]))):+d}°, tipped "
                     f"{round(math.degrees(float(h[body_model.HEAD_TIP])))}° down")
        view = self._head_view(self.frame)
        if view:
            text += f"; the head camera {view}"
        return text

    def _no_posture(self, lean_deg: float, z: float, ref: np.ndarray, asked: dict) -> str:
        parts = []
        hs = body_model.heights(math.radians(lean_deg), ref)
        if hs is not None:
            parts.append(f"at a {lean_deg:.0f}° lean the shoulders go from z {hs[0]:.2f} to {hs[1]:.2f}")
        if "height" in asked:
            lo, hi = BODY_LEAN_DEG
            ls = body_model.leans(z, ref, lo, hi)
            if ls is not None:
                parts.append(f"with the shoulders at z {z:.2f} the torso leans {math.degrees(ls[0]):.0f} to "
                             f"{math.degrees(ls[1]):.0f}°")
            else:
                parts.append(f"the shoulders reach z {z:.2f} at no lean from {lo:.0f} to {hi:.0f}°")
        return f"body: no posture leans {lean_deg:.0f}° with the shoulders at z {z:.2f}: " + "; ".join(parts)

    def body(self, lean=None, height=None, *, dry_run=False) -> str:
        w = self._body_joints()
        if lean is None and height is None:
            if dry_run:
                raise Refused("body(lean=degrees, height=m, dry_run=True): name the posture to try")
            return self.posture_text()
        asked = {}
        for name, value in (("lean", lean), ("height", height)):
            if value is None:
                continue
            try:
                v = float(value)
            except (TypeError, ValueError):
                v = math.nan
            if isinstance(value, bool) or not math.isfinite(v):
                raise Refused(f"body: {name} is a number of {'degrees' if name == 'lean' else 'metres (z)'}")
            asked[name] = v
        now = body_model.posture(w)
        lean_deg = asked.get("lean", math.degrees(now.lean))
        lo, hi = BODY_LEAN_DEG
        if not lo - 1e-9 <= lean_deg <= hi + 1e-9:
            raise Refused(f"body: the torso leans {lo:.0f} to {hi:.0f} degrees forward (now "
                          f"{math.degrees(now.lean):.0f})")
        z = asked.get("height", now.shoulder_z)
        command = self.link.command.get("waist")
        base = np.asarray(command if command is not None else w, float).copy()
        ref = np.r_[w[:3], base[3:5]]
        q = body_model.solve(math.radians(lean_deg), z, ref)
        if q is None:
            raise Refused(self._no_posture(lean_deg, z, ref, asked))
        frm, to = base.copy(), base.copy()
        frm[:3], to[:3] = w[:3], q[:3]
        move = float(np.max(np.abs(to[:3] - frm[:3])))
        pace = BODY_HELD_RAD_S if self.holds_something() else BODY_RAD_S
        path = [frm + f * (to - frm) for _, f in profile([move / (pace * self.row_s)], ramp=self.ramp_rows)]
        held = {a: [np.asarray(self.link.command[a], float)] for a in self.arms}
        self._floor_check("body", path, held, hint="lift the hand first (goto with by=), or lean less or keep the "
                                                   "shoulders higher")
        settle = rows_of_time(BODY_SETTLE_S, self.row_s)
        if dry_run:
            ab = body_model.arm_base(to)
            ends = "; ".join(f"{a} grasp point {_xyz((ab @ self.models[a].grasp_pose(held[a][0]))[:3, 3])}"
                             for a in self.arms)
            return (f"Body (dry run, nothing moved): torso leaning {lean_deg:.0f}° forward, shoulders at z {z:.2f}, in "
                    f"{len(path) + settle} steps; the arms, held as they are, would end at: {ends}")
        if move < 1e-4:
            return self.posture_text()
        rows = []
        for qb in path:
            row = self._row()
            row["waist"] = qb
            rows.append(row)
        rows += [copy_row(rows[-1]) for _ in range(settle)]
        start = self.rows
        frame = self._send(rows)
        dropped = [a for a in self.arms if self._slipped(a, frame, together=True)]
        pushed = {a: self._lag(a, frame, self.link.command[a]) for a in self.arms}
        pushed = {a: m for a, m in pushed.items() if m >= DRIVE_PUSHED_M}
        for a in self.arms:  # the hands tipped with the torso: keep the angles they have now
            self.asked[a] = self.angles_now(a)
        got_q = np.asarray(frame.waist, float)[:5] if frame.waist is not None and len(frame.waist) >= 5 else to[:5]
        got = body_model.posture(got_q)
        hands = "; ".join(f"{a} grasp point now {_xyz(self.grasp_pose(a)[:3, 3])}" for a in self.arms)
        text = (f"Body: torso leaning {round(math.degrees(got.lean))}° forward, shoulders at z {got.shoulder_z:.2f} "
                f"(asked {lean_deg:.0f}°, z {z:.2f}), {self.rows - start} steps; the arms moved with it: {hands}")
        view = self._head_view(frame)
        if view:
            text += f"\n  the head camera {view}"
        off = float(np.max(np.abs(got_q[:3] - to[:3])))
        if off > BODY_OFF_RAD:
            text += (f"\n  note: a body joint reads {math.degrees(off):.0f}° off the posture asked: something may hold a "
                     "hand or the torso, or it is still moving - look before a precise move")
        for arm, miss in pushed.items():
            text += (f"\n  note: the {arm} hand was pushed {100 * miss:.1f} cm off its pose: it met something on the "
                     "way - look before going on")
        for arm in dropped:
            text += f"\n  note: what the {arm} gripper held slipped out on the way"
        text += "".join(f"\n  note: {n}" for n in self._gripper_news())
        self.log({"kind": "body", "asked": [round(lean_deg, 2), round(z, 4)], "goal": [round(float(v), 4) for v in to[:3]],
                  "read": [round(float(v), 4) for v in got_q[:3]], "steps": self.rows - start,
                  "pushed_mm": {a: round(1000 * m, 1) for a, m in pushed.items()}, "dropped": dropped,
                  "sent": self.rows})
        return text

    def head(self, yaw=None, pitch=None) -> str:
        if not (self.mobile and self.robot in BODY_ROBOTS):
            raise Refused("this robot's head keeps its pose in this task: there is no head to move")
        h = self.frame.head
        if h is None or len(h) < 3:
            raise Refused("the head's readings are not available in this episode")
        lo, hi = HEAD_PITCH_DEG
        if yaw is None and pitch is None:
            raise Refused(f"head(yaw=degrees, pitch=degrees): yaw turns the head left (+) or right (-) on the torso, up "
                          f"to {HEAD_YAW_DEG:.0f}°; pitch tips it down from the torso's line, {lo:.0f} to {hi:.0f}°")
        h = np.asarray(h, float)[:3]
        command = self.link.command.get("head")
        to = np.asarray(command if command is not None else h, float)[:3].copy()
        notes = []
        for name, value, j, (a, b) in (("yaw", yaw, body_model.HEAD_TURN, (-HEAD_YAW_DEG, HEAD_YAW_DEG)),
                                       ("pitch", pitch, body_model.HEAD_TIP, (lo, hi))):
            if value is None:
                continue
            try:
                v = float(value)
            except (TypeError, ValueError):
                v = math.nan
            if isinstance(value, bool) or not math.isfinite(v):
                raise Refused(f"head: {name} is a number of degrees")
            if not a <= v <= b:
                notes.append(f"the head's {name} goes from {a:.0f} to {b:.0f}°: {v:.0f}° became "
                             f"{min(b, max(a, v)):.0f}°")
                v = min(b, max(a, v))
            to[j] = math.radians(v)
        frm = h.copy()
        move = float(np.max(np.abs(to - frm)))
        start = self.rows
        frame = self.frame
        if move >= 1e-4:
            rows = []
            for _, f in profile([move / (HEAD_RAD_S * self.row_s)], ramp=self.ramp_rows):
                row = self._row()
                row["head"] = frm + f * (to - frm)
                rows.append(row)
            rows += [copy_row(rows[-1]) for _ in range(rows_of_time(HEAD_SETTLE_S, self.row_s))]
            frame = self._send(rows)
            for a in self.arms:
                if self._slipped(a, frame):
                    notes.append(f"what the {a} gripper held slipped out meanwhile")
            notes += self._gripper_news()
        got = np.asarray(frame.head, float)[:3] if frame.head is not None and len(frame.head) >= 3 else to
        text = (f"Head: turned {round(math.degrees(float(got[body_model.HEAD_TURN]))):+d}°, tipped "
                f"{round(math.degrees(float(got[body_model.HEAD_TIP])))}° down on the torso, {self.rows - start} steps")
        view = self._head_view(frame)
        if view:
            text += f"; its camera {view}"
        if float(np.max(np.abs(got - to))) > math.radians(3.0):
            notes.append("the head reads more than 3° off the pose asked - look before relying on it")
        for note in notes:
            text += f"\n  note: {note}"
        self.log({"kind": "head", "goal": [round(float(v), 4) for v in to], "read": [round(float(v), 4) for v in got],
                  "steps": self.rows - start, "sent": self.rows})
        return text

    # -- status --------------------------------------------------------------------------------------
    def arm_status(self, arm: str) -> R.ArmStatus:
        pose = self.grasp_pose(arm)
        dist, turn = self.home_offset(arm)
        if self.dexterous:
            st = self.hands[arm]
            sh = wuji.SHAPES[st.shape]
            reading = self.frame.effector(arm)
            gap = float(D.gap_of(sh, arm, reading, st.fingers)) if sh.gaps else None
            faces = D.contacts(sh, arm, reading, self.frame.end_link(arm)) if self.hands_feel else ()
            return D.HandStatus(arm=arm, at=_tup(pose[:3, 3]), angles=self.angles_now(arm),
                                gripper=1.0 if st.opening is None else float(st.opening),
                                goal=float(self.grip_goal[arm]), holding=self._holding[arm],
                                joints=_tup(self.frame.arm_joints(arm)), home_dist_m=dist, home_turn_deg=turn,
                                hand=D.state_words(st, self._holding[arm], gap, untold=not self.hands_feel,
                                                   faces=faces), unsure=st.unsure)
        return GripperStatus(arm=arm, at=_tup(pose[:3, 3]), angles=self.angles_now(arm),
                             gripper=self.opening_read(self.frame.gripper(arm)), goal=float(self.grip_goal[arm]),
                             holding=self._holding[arm], joints=_tup(self.frame.arm_joints(arm)),
                             home_dist_m=dist, home_turn_deg=turn,
                             gap_m=round(self.hand_model.gap_m(self.frame.gripper(arm)), 4))

    def start_info(self) -> dict:
        return {arm: (_tup(self.start_pose[arm][:3, 3], 3), self.start_angles[arm]) for arm in self.arms}

    def typical_steps(self) -> dict[str, int]:
        """The steps of a few typical motions in this scene, for the task card (fixed numbers in the prompt would be
        those of one robot at 120 Hz; at 240 Hz and on the slow waists the real ones are two to three times
        them), worked out as the motions themselves work them out, nothing sent: 'line' a 10 cm straight move of
        the first arm from its start pose (up, else down or forward), 'close' and 'open' a two-finger gripper's
        full stroke, 'waist' a 20-degree turn, 'drive' 0.3 m and 'turn' 45 degrees of the base, 'lean' the torso
        20 degrees further ('drive_held', 'turn_held', 'lean_held': the same with something held, at the slower
        paces), 'head' a 20-degree turn of the head.  A motion this robot or scene lacks, or a line
        the start pose has none of, is left out.  (A reach from the start pose to point down depends on the robot
        too much to name one: agilex and g1 do not point straight down near their start.)"""
        out: dict[str, int] = {}
        arm = self.arms[0]
        kept = dict(self._dry)
        try:
            for by in TYPICAL_LINES:
                try:
                    m = self.goto(arm, by=by, path="line", dry_run=True)
                except Exception:  # noqa: BLE001 - a card line, not worth the episode
                    continue
                if m.reached and m.steps:
                    out["line"] = int(m.steps)
                    break
        finally:
            self._dry.clear()
            self._dry.update(kept)
        if not self.dexterous:
            closed, opened = self.hand_model.command(0.0), self.hand_model.command(1.0)
            out["close"] = self._grip_chunk_rows(opened, closed, True)
            out["open"] = self._grip_chunk_rows(closed, opened, False)
        turn = math.radians(TYPICAL_TURN_DEG)
        if self.turns_waist and not self.fixed_body:
            out["waist"] = len(profile([turn / (WAIST_RAD_S * self.row_s)], ramp=self.ramp_rows)) \
                + self._waist_settle_rows(turn)
        if self.mobile:
            for held, tag in ((False, ""), (True, "_held")):
                out["drive" + tag] = rows_of_time(self._drive_seconds(TYPICAL_DRIVE_M, 0.0, held), DRIVE_ROW_S)
                out["turn" + tag] = rows_of_time(
                    self._drive_seconds(0.0, math.radians(TYPICAL_BASE_TURN_DEG), held), DRIVE_ROW_S)
            if self.robot in BODY_ROBOTS:
                try:
                    w = self._body_joints()
                    now = body_model.posture(w)
                    lean = math.radians(min(math.degrees(now.lean) + TYPICAL_TURN_DEG, BODY_LEAN_DEG[1]))
                    span = body_model.heights(lean, w)  # the shoulders as high as they were, or the nearest
                    q = None if span is None else body_model.solve(lean, min(max(now.shoulder_z, span[0]), span[1]), w)
                except Refused:
                    q = None
                if q is not None:
                    move = float(np.max(np.abs(np.asarray(q, float)[:3] - w[:3])))
                    out["lean"] = self._body_rows(move, False)
                    out["lean_held"] = self._body_rows(move, True)
                out["head"] = len(profile([turn / (HEAD_RAD_S * self.row_s)], ramp=self.ramp_rows)) \
                    + rows_of_time(HEAD_SETTLE_S, self.row_s)
        return out


__all__ = ["RobotDriver", "check_arm", "opening_of", "profile", "vector_of"]
