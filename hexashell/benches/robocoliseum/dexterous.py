"""The five-finger hands of the robot calls (dexmanip: the G2's Wuji hands, :mod:`.wuji`): their shapes, how a
hand motion is paced, and what the readings after it say (touching, holding, lost).

A hand is in one of the shapes of :mod:`.wuji` (it starts flat).  ``robot.hand(arm, shape, opening, fingers=)``
moves its 20 joints there; ``gripper(arm, opening)`` and ``goto(grip=)`` set the opening of a pinch, tips, clamp
or wrap.

- Pace: the joint targets move along a straight line (all joints in proportion) at up to ``HAND_RAD_S`` for the
  joint that moves most (at least ``HAND_MIN_S``), then ``HAND_SETTLE_S`` of rows hold the end: the simulator
  waits for the arms after a chunk, never for the hands, and the drives' lag (0.1 s) is spent in that hold.
- Contact: after a hand motion, a finger whose reading stays more than ``TOUCH_RAD`` from its target in some joint
  was stopped by something (and squeezes it: the drives are stiff, their torque capped).  A pinch holds when the
  thumb and the index finger both stopped with their pads ``HOLD_GAP_M`` or more apart.  Tips and clamp
  close one finger onto the other, which stays put: they catch when the closing one (``Shape.closer``) stopped with
  the gap ``CLOSER_HOLD_GAP_M`` or more (the other is not driven toward anything and need not read stopped); nearer
  than that the readings cannot tell a part that thin from none (``_near_stop``: not held, and said so).  Their
  results give the gap and where both faces are (``contacts``).  None of the three holds with the gap ``APART_M``
  wider than the shape opens at all, the fingers set on their own where they are: something holds the fingers
  apart, which is not a grasp (``apart_m``).  A wrap catches when at least ``WRAP_HOLDERS`` of its four fingers
  stopped.  A catch of a wrap, tips or clamp is not yet known to hold (``unsure``): a wrap's thumb lies along the
  index finger and closes against nothing, so its fingers stop as well on a top they come down on as round what
  lies inside their curl (such catches had dropped at the lift), and the closing finger of tips or clamp stops
  as well on anything else in its way - a surface under the fingertips, something beside them or on its back (read
  as held, such stops had the perception carry the nearest object along, and the lift said that what it held
  slipped out).  A catch holds once a motion leaves the hand ``CAUGHT_LIFT_M`` above where it
  caught with its fingers still stopped, and is lost when they close (a wrap holds at once with its palm facing up,
  or where its thumb, set on its own, stopped too; the same shape closed again on what it holds keeps holding).
  The lift counts from where it caught, not from the lowest the hand went since: a stop on a surface, pressed down
  and lifted back, stops there still; the texts ask for the lift so.  Tips' and clamp's catch holds only with its
  two fingers still as well (of 93 catches the lift confirmed, 37 dropped later, after a result that said "the hand
  holds it"): where the closing finger had tightened (``tightened``), or - unless both hands moved together while they
  share a load, each holding something or with a catch - had closed ``LIFT_CLOSER_RAD`` further or the one that
  stays put had moved ``LIFT_STAY_RAD`` in a joint since the readings at the catch (``lift_moved``), the check says
  how much and keeps it not yet known to hold; only a further lift confirms it then: a check that finds the hand
  ``CAUGHT_LIFT_M`` above where it was at that check (``lift_z``; the texts ask for 2 cm) and the fingers still
  since its readings (``lift_from``) - a wait, a carry at that height or the other hand's motion does not (if any
  later check confirmed it, a wait would, without a word).  What it is lost by (Lost, below) still counts from the
  catch (counted from such a lift, a closing finger that crept toward its target over two lifts would be confirmed
  where the same close in one lift lets go).  A wrap's catch is confirmed as before
  (the records have too few wrap catches to tell).  Flat and point hold nothing (they push,
  press, lift on the palm).  A hand opened (fully, or wider than it was) that holds nothing is open: it holds nothing
  (``holding`` None) and its status says no "empty".
- Lost: a holding finger that reached its target, or came within ``LET_GO_RAD`` of it and ``SLIP_RAD`` or more
  nearer than when it caught, lets go; a hold whose fingers no longer stand (``still_holds``) is lost (the
  motion reports Dropped).  Fingers that closed ``SLIP_RAD`` further but still stop well short of their targets
  only tightened on what they hold (``tightened``: a note, not Dropped, which had been reported with the fingers
  still 0.3-1.6 rad from their targets).
- The arm's grasp point is the shape's working point (:class:`.wuji.Shape`), so a change of shape moves it while
  the wrist stays: the driver's arm model changes with the shape (``kinematics.arm_models(robot, shape)``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ...errors import Refused
from ...robot import results as R
from ...robot.results import _deg, _xyz
from . import wuji

#: the pace of the joint that moves most (rad/s), the shortest hand motion and the hold after it (s)
HAND_RAD_S = 3.0
HAND_MIN_S = 1.0 / 6.0
HAND_SETTLE_S = 0.3
#: a joint this far (rad) from its target after a hand motion was stopped by something
TOUCH_RAD = 0.06
#: a holding finger this much (rad) nearer its target than when it caught has closed further on what it holds
SLIP_RAD = 0.1
#: ... and come this near (rad) its target as well, it has let go (the drives' lag can leave a finger that let go
#: a little short of its target when the readings come)
LET_GO_RAD = 0.2
#: a tips' or clamp's catch not yet known to hold, at the check that finds the hand raised enough to confirm it
#: (CAUGHT_LIFT_M): its closing finger this much (rad) nearer its target than at the catch, or a joint of the finger
#: that stays put this much (rad) off its reading at the catch - the fingers did not keep still on what they caught -,
#: and it is still not known to hold (:func:`lift_moved`).  Chosen after looking at the records, so in-sample (the
#: closing finger's about half SLIP_RAD, the other's TOUCH_RAD): of the catches a lift of their hand alone confirmed
#: in two batches of dexmanip runs (the hand code then as now), 35 of the 37 dropped later had moved so on that lift
#: and 2 of the 49 that held (tightened alone: 10 and 1); in two batches not looked at (a learning and validation
#: batch, and the replay of a stack_bowls retest), 12 of 17 and 2 of 14.  Not where both hands move together
#: while they share a load (each holds something or has a catch: RobotDriver._shared_load), where the finger that
#: stays put moves with the load: 7 such confirmations, all held, 5 of them moved so (one episode, two clamps on one
#: bowl).  A motion of both hands with one of them empty is checked as a lift of the other alone (goto('both'), home
#: of both and the waist too: the check is not skipped whatever the other hand holds)
LIFT_CLOSER_RAD = 0.05
LIFT_STAY_RAD = 0.06
#: a pinch's gap at least this much (m) when its pads stop: something between them
HOLD_GAP_M = 0.003
#: tips' and clamp's closing finger stopped at least this much (m) short of the other one's face: something between
#: them (their closed targets lie 4 mm past that face, and the fingers do not collide with each other, so the finger
#: stops short of it only on something).  Nearer than this the readings cannot tell a part that thin from none: a
#: finger still catching up with its target reads as stopped there too (under a first-order lag, an empty close
#: reads as held from a largest-joint error of 0.099 rad in tips and 0.081 in clamp with this margin, 0.073 and
#: 0.060 without it), so such a stop is said as it is and not taken as a hold
CLOSER_HOLD_GAP_M = 0.0015
#: a pinch's, tips' or clamp's gap this much (m) wider than at opening 1, the widest it opens: something holds the
#: fingers apart
APART_M = 0.005
#: tips' or clamp's two faces this far (m) or less off facing each other along the closing direction still face each
#: other (:func:`gap_of`, with a finger set on its own): at the shapes' own joints the closing face lies up to 7.3 mm
#: (tips) and 4.1 mm (clamp) off it over the opening, 3.6 mm and less near closing (both hands)
FACING_M = 0.008
#: a wrap catches with at least this many of its four fingers stopped on something
WRAP_HOLDERS = 2
#: a catch of a wrap, tips or clamp holds once a motion leaves the hand this much (m) above where it caught with its
#: fingers still stopped (the texts ask for 2 cm above there: ``LIFT_ASKED_M``)
CAUGHT_LIFT_M = 0.01
#: the lift above where a catch was made that the texts ask for, to learn whether it holds (m)
LIFT_ASKED_M = 0.02
#: a palm facing up at least this much (the cosine of its normal with the vertical) carries what it catches
PALM_UP = 0.5
#: an opening this wide is the hand open: an empty hand there is open, not a missed close (the driver's results; the
#: status lines say no "empty" there, after a change of shape as well; so is one opened wider than it was,
#: ``HandState.opened``)
OPEN_HAND = 0.999
#: what each shape's working point (the grasp point while in it) is, for the results
WORKING = {"flat": "the middle of the palm", "pinch": "where the pads meet",
           "tips": "between the fingertips, the middle of their widest opening",
           "clamp": "between the thumb's pad and the index finger's side, the middle of their widest opening",
           "wrap": "the middle of the curled fingers", "point": "the index fingertip"}
#: what the results call a tips' and a clamp's two faces
CONTACT_NAMES = {"tips": {"thumb": "thumb tip", "index": "index tip"},
                 "clamp": {"thumb": "thumb pad", "index": "index side"}}


def shape_name(value) -> str:
    try:
        return wuji.shape_of(value).name
    except ValueError as exc:
        raise Refused(str(exc)) from None


def finger_targets(fingers, side: str) -> dict[str, np.ndarray]:
    """{finger: its four joint targets on this side} from ``fingers=`` ({finger: curl 0..1 or four degrees})."""
    if not isinstance(fingers, dict) or not fingers:
        raise Refused("fingers is a dict {finger: a curl 0..1, or its four joint angles in degrees}, the fingers being "
                      + ", ".join(wuji.FINGERS))
    out = {}
    for f, v in fingers.items():
        try:
            out[str(f)] = wuji.finger_joints(str(f), v, side)
        except ValueError as exc:
            raise Refused(str(exc)) from None
    return out


@dataclass
class HandState:
    """What a hand was last sent, and what holds."""

    shape: str = wuji.START_SHAPE
    opening: float | None = None  # a pinch's, tips', clamp's or wrap's: 0 closed .. 1 open
    fingers: dict = field(default_factory=dict)  # fingers set on their own: this side's joints (rad)
    target: np.ndarray | None = None  # the 20 joint targets last sent
    touching: tuple = ()  # fingers stopped short of their targets after the last hand motion
    holders: tuple = ()  # the fingers that hold (while it holds, or while a catch is unsure)
    held: np.ndarray | None = None  # the readings when it caught (and since a note on them: a hold that tightened) -
    # what it is lost by (still_holds)
    unsure: bool = False  # a catch of a wrap, tips or clamp not yet known to hold (see the module's Contact)
    caught_z: float | None = None  # the grasp point's height when the unsure catch was made
    # a tips' or clamp's unsure catch whose fingers had moved when a check found the hand raised enough to confirm it
    # (lift_moved): the status says so in place of the lift it asks for
    moved_on_lift: bool = False
    # ... and the readings at that check, which the next one's lift_moved compares with (held stays what it is lost
    # by: a closing finger that creeps toward its target over several lifts lets go as it does in one)
    lift_from: np.ndarray | None = None
    # ... and the grasp point's height at that check (as caught_z): only a further lift confirms the catch, the hand
    # CAUGHT_LIFT_M above it (else a wait, the other hand's hand() or a carry at that height would confirm it, a wait
    # without a word)
    lift_z: float | None = None
    # an unsure catch the perception took up (RobotDriver.taken: at its first check with the hand raised and the
    # fingers still stopping) and carries while it is withheld (RobotDriver.carrying).  The same shape closed again on
    # it - tighter, or a little wider with the closing finger still stopping - is judged as a new catch and keeps it:
    # the part stays taken up, as a hold closed again in its shape stays held (judged as a new catch alone, it let
    # the perception let go of a part still in the hand, and the part set down 10 cm aside was left where the hand
    # had closed again)
    taken_up: bool = False
    # the grasp pose (base_link) where the catch was made, kept once a lift showed it holds - or, tips' or clamp's,
    # found its fingers moved (RobotDriver.taken) - (the perception takes up what it caught there, not where the lift
    # left the hand), until the hand is judged again or loses it
    caught_pose: np.ndarray | None = None
    apart_m: float | None = None  # a pinch's, tips' or clamp's gap held wider than it opens (not a grasp), as read
    # the last hand motion opened it (fully, or wider than it was) and it holds nothing: open, not a close that
    # missed (holding None; that opening sent again reads open too)
    opened: bool = False


def targets(side: str, shape: wuji.Shape, opening: float | None, fingers: dict) -> np.ndarray:
    """The 20 joint targets of a shape at an opening (None: open), the fingers set on their own replaced."""
    q = np.array(shape.joints(side, 1.0 if opening is None else opening), float)
    for f, v in fingers.items():
        i = wuji.FIRST[f]
        q[i:i + 4] = v
    return wuji.clamp(q)


def path(before, after, row_s: float) -> list[np.ndarray]:
    """Per row, the joint targets from ``before`` to ``after``: a straight line at HAND_RAD_S (at least
    HAND_MIN_S), then HAND_SETTLE_S of the end."""
    a = np.asarray(before, float).reshape(20)
    b = np.asarray(after, float).reshape(20)
    span = float(np.max(np.abs(b - a)))
    n = max(1, math.ceil(HAND_MIN_S / row_s - 1e-9), math.ceil(span / (HAND_RAD_S * row_s) - 1e-9))
    settle = max(1, math.ceil(HAND_SETTLE_S / row_s - 1e-9))
    return [a + (b - a) * (k / n) for k in range(1, n + 1)] + [b.copy() for _ in range(settle)]


def stopped(target, reading) -> tuple[str, ...]:
    """The fingers with a joint more than TOUCH_RAD from its target."""
    err = np.abs(np.asarray(target, float).reshape(20) - np.asarray(reading, float).reshape(20))
    return tuple(f for f in wuji.FINGERS if float(np.max(err[wuji.FIRST[f]:wuji.FIRST[f] + 4])) > TOUCH_RAD)


def gap_of(shape: wuji.Shape, side: str, q, fingers=()) -> float | None:
    """A pinch's, tips' or clamp's gap (m) at the joints q (None: a shape without one): :meth:`.wuji.Shape.gap`, but
    where one of tips' or clamp's two fingers is set on its own (``fingers``: the fingers set so) the faces need not
    face each other along the shape's closing direction: within FACING_M of it the gap is as the shape's (signed,
    along it), further off the distance between the two faces (along that direction alone, a clamp's index set
    straight read the thumb 0.0 cm from its side, 3.9 cm away, and a closer set on its own printed its gap a
    centimetre less than its faces' distance; the distance alone read faces that met 2-4 mm off each other, as at
    the shapes' own joints, as that far apart)."""
    if shape.closer and set(shape.holders) & set(fingers):
        along, off = wuji.face_offsets(shape, side, q)
        return along if off <= FACING_M else math.hypot(along, off)
    return shape.gap(side, q)


def holds(shape: wuji.Shape, side: str, touching, reading, fingers=()) -> tuple[bool | None, tuple]:
    """(whether the hand holds something - None for a shape that holds nothing -, the fingers that hold it: tips' and
    clamp's, the closing one alone - the other is not driven toward anything, and where it reads stopped it touches
    something, such as the surface under it); ``fingers``: those set on their own (:func:`gap_of`).  Tips' and
    clamp's catch is not yet known to hold (the module's Contact): the driver says so."""
    if not shape.holders:
        return None, ()
    holders = tuple(f for f in shape.holders if f in touching)
    if shape.closer:
        ok = shape.closer in touching and gap_of(shape, side, reading, fingers) >= CLOSER_HOLD_GAP_M
        holders = (shape.closer,)
    elif shape.name == "pinch":
        ok = len(holders) == 2 and wuji.pinch_gap(side, reading) >= HOLD_GAP_M
    else:
        ok = len(holders) >= WRAP_HOLDERS
    return (True, holders) if ok else (False, ())


def _closing(state: HandState, reading) -> dict[str, tuple[float, float]]:
    """Per holding finger: (how much nearer its target it is than when it caught, how far from it it is), rad."""
    t = np.asarray(state.target, float).reshape(20)
    h = np.asarray(state.held, float).reshape(20)
    r = np.asarray(reading, float).reshape(20)
    out = {}
    for f in state.holders:
        s = slice(wuji.FIRST[f], wuji.FIRST[f] + 4)
        out[f] = (float(np.max(np.abs(t[s] - h[s]) - np.abs(t[s] - r[s]))), float(np.max(np.abs(t[s] - r[s]))))
    return out


def still_holds(shape: wuji.Shape, side: str, state: HandState, reading) -> bool:
    """Whether a hold stands: enough of its fingers still stopped (none at its target, nor within LET_GO_RAD of it
    and SLIP_RAD nearer than when it caught), and a pinch's, tips' or clamp's gap still open (tips' and clamp's: their
    closing finger still stopped)."""
    still = [f for f, (nearer, left) in _closing(state, reading).items()
             if left > TOUCH_RAD and not (left <= LET_GO_RAD and nearer >= SLIP_RAD)]
    if shape.closer:
        return shape.closer in still and gap_of(shape, side, reading, state.fingers) >= CLOSER_HOLD_GAP_M
    if shape.name == "pinch":
        return len(still) == 2 and wuji.pinch_gap(side, reading) >= HOLD_GAP_M
    return len(still) >= WRAP_HOLDERS


def tightened(state: HandState, reading) -> dict[str, float]:
    """The holding fingers that closed SLIP_RAD or more further on what they hold since it caught, and how much
    (rad), while they still stand (:func:`still_holds`)."""
    return {f: nearer for f, (nearer, left) in _closing(state, reading).items()
            if nearer >= SLIP_RAD and left > LET_GO_RAD}


def finger_changes(shape: wuji.Shape, target, before, after) -> tuple[float, float]:
    """A tips' or clamp's two fingers from the readings ``before`` to ``after`` (rad; ``target``: the joint targets
    sent): how much nearer its target the closing finger came (its joint that came nearest; below 0: it opened), and
    how much the one that stays put moved in a joint (its largest change: + back toward where it was sent, - further
    from it).  :func:`lift_moved`'s readings, and the grasp ledger's (batch.py ``grasps``)."""
    t = np.asarray(target, float).reshape(20)
    h = np.asarray(before, float).reshape(20)
    r = np.asarray(after, float).reshape(20)
    s = slice(wuji.FIRST[shape.closer], wuji.FIRST[shape.closer] + 4)
    nearer = float(np.max(np.abs(t[s] - h[s]) - np.abs(t[s] - r[s])))
    stays = _stays(shape)
    s = slice(wuji.FIRST[stays], wuji.FIRST[stays] + 4)
    k = int(np.argmax(np.abs(r[s] - h[s])))
    moved = float(abs(r[s][k] - h[s][k]))
    return nearer, (moved if abs(t[s][k] - r[s][k]) < abs(t[s][k] - h[s][k]) else -moved)


def lift_moved(shape: wuji.Shape, state: HandState, reading) -> dict[str, float]:
    """A tips' or clamp's two fingers that did not keep still since the readings at the catch (``state.held``; since
    a lift that found them moved, the readings then: ``state.lift_from``), and how much (rad): the closing finger
    closed LIFT_CLOSER_RAD or more further toward its target (+), the one that stays put moved LIFT_STAY_RAD or more
    in a joint (its largest change: + back toward where it was sent, - further from it; :func:`finger_changes`).
    Empty for the other shapes (a wrap's catch is not checked so: nothing in the records tells how)."""
    if not shape.closer or state.held is None or state.target is None:
        return {}
    nearer, moved = finger_changes(shape, state.target, state.held if state.lift_from is None else state.lift_from,
                                   reading)
    out = {}
    if nearer >= LIFT_CLOSER_RAD:
        out[shape.closer] = nearer
    if abs(moved) >= LIFT_STAY_RAD:
        out[_stays(shape)] = moved
    return out


def palm_up(side: str, end_rotation) -> bool:
    """Whether the palm faces up (PALM_UP): what it catches rests on it."""
    normal = np.asarray(end_rotation, float)[:3, :3] @ np.array([0.0, -1.0 if side == "right" else 1.0, 0.0])
    return float(normal[2]) >= PALM_UP


def _and(names) -> str:
    names = list(names)
    if len(names) <= 1:
        return "".join(names)
    return ", ".join(names[:-1]) + " and " + names[-1]


#: a hand's result where its readings cannot tell what the fingers meet (libuipc's cloth tasks: its hand model has no
#: cloth and its soft drives lag, so the fingers' readings come from the lag alone; Newton's wok: the readings were
#: the same at every close, held or not)
UNTOLD = ("touching or holding cannot be told here: the fingers' readings do not show what they meet in this task, "
          "so judge a grasp from a picture")


def _cm(gap_m: float) -> str:
    """A gap in cm, one decimal, below 0 read as 0 (``max(0.0, -0.0)`` is 0.0; ``max(-0.0, 0.0)`` printed '-0.0')."""
    return f"{100 * max(0.0, float(gap_m)):.1f}"


def gap_words(shape: str, gap_m: float) -> str:
    """A pinch's, tips' or clamp's gap in words (tips' and clamp's below 0 - the closing finger past the other's face,
    as their closed targets are - read as 0)."""
    if shape == "tips":
        return f"fingertips {_cm(gap_m)} cm apart"
    if shape == "clamp":
        return f"thumb {_cm(gap_m)} cm from the index finger's side"
    return f"pads {_cm(gap_m)} cm apart"


def stopped_words(shape: str, gap_m: float) -> str:
    """Where a tips' or clamp's closing finger stopped, in words (below 0 read as 0, as in :func:`gap_words`)."""
    if shape == "tips":
        return f"the index stopped with the fingertips {_cm(gap_m)} cm apart"
    return f"the thumb stopped {_cm(gap_m)} cm from the index finger's side"


def contacts(shape: wuji.Shape, side: str, reading, end_link) -> tuple:
    """A tips' or clamp's two faces as the readings place them, in base_link - the world frame of goto's points
    (``end_link``: the end link's pose there): ((name, xyz), ...); () for the other shapes."""
    t = np.asarray(end_link, float)
    return tuple((CONTACT_NAMES[shape.name][f], tuple(round(float(v), 4) for v in (t @ np.r_[p, 1.0])[:3]))
                 for f, p in shape.contact_points(side, reading).items())


def contact_words(faces) -> str:
    return ", ".join(f"{name} {_xyz(xyz)}" for name, xyz in faces)


def state_words(state: HandState, holding: bool | None, gap_m: float | None = None, *, untold: bool = False,
                faces: tuple = ()) -> str:
    """A hand's state in a few words (the status lines); ``untold``: the readings cannot tell touching or holding
    (:data:`UNTOLD`; nor where the faces are then: they come from the same readings); ``faces``: a tips' or clamp's
    two faces (:func:`contacts`)."""
    out = state.shape if state.opening is None else f"{state.shape}, opening {state.opening:.2f}"
    if state.fingers:
        out += f" ({_and(state.fingers)} set on {_verb(state.fingers, 'its', 'their')} own)"
    if untold:
        return out + ", touching or holding cannot be told here"
    tail = f"; faces: {contact_words(faces)}" if faces else ""
    told: tuple = ()
    if holding:
        out += f", holding (the {_and(state.holders)} stopped on it"
        out += f", {gap_words(state.shape, gap_m)})" if gap_m is not None else ")"
        told = state.holders
    elif state.unsure:
        gap = f" ({gap_words(state.shape, gap_m)})" if gap_m is not None and wuji.SHAPES[state.shape].gaps else ""
        # the lift counts from where it caught: the height to lift the grasp point to, as read there ("lift 2 cm"
        # alone read as from where the hand is, after it had moved down); after a lift that found the fingers moved,
        # from where they moved (from the catch, it asked for the height the hand was already at)
        if state.moved_on_lift:
            ask = moved_ask(state.lift_z)
        else:
            to = "" if state.caught_z is None else f" to z {state.caught_z + LIFT_ASKED_M:.3f},"
            ask = f"lift the grasp point{to} {100 * LIFT_ASKED_M:.0f} cm above where it caught, and look"
        out += f", caught something with the {_and(state.holders)}{gap}, not yet known to hold it ({ask})"
        told = state.holders
    elif state.apart_m is not None:
        if wuji.SHAPES[state.shape].closer:
            out += f", not a grasp ({stopped_words(state.shape, state.apart_m)}: something holds them apart)"
        else:
            out += (f", not a grasp (the thumb and index stopped with their pads {100 * state.apart_m:.1f} cm apart: "
                    "something holds them apart)")
        told = ("thumb", "index")
    elif holding is False and _near_stop(state.shape, state.touching, gap_m):
        out += f", too near to tell ({stopped_words(state.shape, gap_m)}: a part that thin between them, or nothing)"
        told = (wuji.SHAPES[state.shape].closer,)
    elif holding is False and (state.opening is None or state.opening < OPEN_HAND):
        out += ", empty"
    others = [f for f in state.touching if f not in told]
    if others:
        out += f", the {_and(others)} touching something"
    return out + tail


def widest_gap_m(shape: wuji.Shape, side: str, fingers: dict | None = None) -> float:
    """A pinch's, tips' or clamp's gap at opening 1, the widest it opens (m), the fingers set on their own
    (``fingers``: {finger: its joints}) where they are (tips' thumb set on its own opens it to 8.8 cm: otherwise a
    stop at 6 cm read as held wider than tips opens)."""
    own = dict(fingers or {})
    return float(gap_of(shape, side, targets(side, shape, 1.0, own), own))


def widest_pinch_m(side: str) -> float:
    """The pinch's gap at opening 1, the widest it opens (m)."""
    return widest_gap_m(wuji.PINCH, side)


def _verb(names, one: str, more: str) -> str:
    return one if len(tuple(names)) == 1 else more


def caught_words(holders, shape: str = "wrap", gap_m: float | None = None) -> str:
    """A catch not yet known to hold (``HandState.unsure``): a wrap's, or tips' or clamp's closing finger's
    (``gap_m``: their gap as read).  The lift asked for counts from where it caught."""
    sh = wuji.SHAPES[shape]
    lift = f"{100 * LIFT_ASKED_M:.0f} cm"
    if sh.closer:
        gap = "" if gap_m is None else f" ({gap_words(shape, gap_m)})"
        between = "the fingertips" if shape == "tips" else "the thumb and the index finger's side"
        return (f"the {sh.closer} stopped on something{gap} - on what lies between {between}, or on anything else in "
                f"its way (a surface under the fingers, something beside them): in {shape} the {_stays(sh)} stays put "
                f"(it is not driven toward the {sh.closer}), so the close alone cannot tell which. Compare the gap "
                f"with what should be between them; lift the hand {lift} above where it caught and look before "
                f"carrying it (the result of that lift says whether the {sh.closer} still stops on it and both "
                "fingers kept still)")
    return (f"the {_and(holders)} stopped on something - round it, or only on its top or side: a wrap's thumb lies "
            "along the index finger and closes against nothing, so a wrap carries only what lies inside its curled "
            f"fingers. Lift the hand {lift} above where it caught and look before carrying it (the result of that "
            "lift says whether they still stop on it)")


def moved_ask(lift_z: float | None) -> str:
    """What a tips' or clamp's catch whose fingers had moved by the lift that would have confirmed it
    (``HandState.moved_on_lift``) asks for, in place of the first lift: a further lift, LIFT_ASKED_M above where the
    fingers moved (``lift_z``: the grasp point's height then, ``HandState.lift_z``; a check that finds the hand
    CAUGHT_LIFT_M above it tells).  The hand is below that height while it asks: a check that finds it CAUGHT_LIFT_M
    above ``lift_z`` confirms the catch, withholds it again from a new ``lift_z`` or drops it."""
    at = "" if lift_z is None else f" (z {lift_z + LIFT_ASKED_M:.3f})"
    return (f"its fingers moved as the hand was raised: look, then lift it further, the grasp point "
            f"{100 * LIFT_ASKED_M:.0f} cm or more above where the fingers moved{at}")


def moved_words(shape: str, moved: dict[str, float]) -> str:
    """A tips' or clamp's catch whose fingers had moved when a check found the hand raised enough to confirm it
    (``moved``: :func:`lift_moved`, or the closing finger's :func:`tightened`): the readings, and that it is not yet
    known to hold - nothing about what the part did, which the readings do not tell."""
    sh = wuji.SHAPES[shape]
    stays = _stays(sh)
    said = []
    if stays in moved:
        way = "back toward" if moved[stays] > 0 else "further from"
        said.append(f"the {stays}, which stays put, has moved {math.degrees(abs(moved[stays])):.0f}° {way} where it "
                    "was sent")
    if sh.closer in moved:
        said.append(f"the {sh.closer} has closed {math.degrees(moved[sh.closer]):.0f}° further on what it caught")
    # only a further lift tells, counted from here (HandState.lift_z), as the status asks it ("a further lift" alone
    # read as any, and a smaller one, a wait or a carry says nothing)
    return (f"the hand is raised, but {_and(said)}: not yet known to hold it - look before carrying it; the result "
            f"of a lift to {100 * LIFT_ASKED_M:.0f} cm above where the fingers moved says whether it holds")


def apart_words(side: str, gap_m: float, shape: str = "pinch", widest_m: float | None = None, own=()) -> str:
    """A pinch, tips or clamp whose gap is held wider than it opens (``HandState.apart_m``; ``widest_m``: the widest
    it opens with its fingers set on their own, :func:`widest_gap_m`; ``own``: the fingers set so - the words say
    which of the two set it: a pinch's 1.7 cm, its thumb set, read as a pinch's otherwise)."""
    own = [f for f in own if f in wuji.SHAPES[shape].holders]
    so = f" with the {_and(own)} set on {_verb(own, 'its', 'their')} own" if own else ""
    if shape != "pinch":
        widest = 100 * (widest_gap_m(wuji.SHAPES[shape], side) if widest_m is None else widest_m)
        return (f"{stopped_words(shape, gap_m)}, wider than {shape} opens ({widest:.1f} cm{so}): something holds "
                "the fingers apart - they are not round it")
    widest = 100 * (widest_pinch_m(side) if widest_m is None else widest_m)
    return (f"the thumb and index stopped with their pads {100 * gap_m:.1f} cm apart, wider than a pinch opens "
            f"({widest:.1f} cm{so}): something holds the fingers apart - they are not round it")


def _near_stop(shape: str, touching, gap_m: float | None) -> bool:
    """A tips' or clamp's closing finger stopped (touching) less than CLOSER_HOLD_GAP_M short of the other face,
    as read now (``gap_m``, unrounded as :func:`holds` takes it): a part that thin or none, the readings cannot tell
    (not :func:`holds`).  Not where it stopped farther off - after a hold slipped, say (else 'too near' was said at
    3-9 mm; judged on the gap rounded to 0.1 mm, hand() at 1.45-1.5 mm said 'empty' where robot.state() said 'too
    near to tell')."""
    closer = wuji.SHAPES[shape].closer
    return bool(closer) and closer in touching and gap_m is not None and gap_m < CLOSER_HOLD_GAP_M


def _stays(shape: wuji.Shape) -> str:
    """The one of a tips' or clamp's two fingers that stays put."""
    return next(f for f in shape.holders if f != shape.closer)


@dataclass
class Hand:
    """What robot.hand() did (and gripper() on a five-finger hand)."""

    arm: str
    shape: str
    opening: float | None
    steps: int = 0
    was: str = ""  # the shape before, when it changed
    fingers: tuple = ()  # the fingers set on their own
    touching: tuple = ()
    holding: bool | None = None
    holders: tuple = ()
    # a pinch's, tips' or clamp's gap as read, unrounded (below 0 read as 0): the lines and the near-stop verdict come
    # from it, as robot.state()'s do (rounded to 0.1 mm, it read 0.0015 under "too near to tell", with the unrounded
    # one a field of its own)
    gap_m: float | None = None
    at: tuple | None = None  # the grasp point after (base_link)
    angles: tuple | None = None
    dry_run: bool = False
    notes: list[str] = field(default_factory=list)
    halt: str = ""  # 'Dropped': the other hand lost what it held on the way
    opened: bool = False  # the motion opened the hand (fully, or wider than it was): nothing held is "open"
    steps_left: int | None = None  # the native runtimes: the steps left of the episode's span (as the shared results)
    untold: bool = False  # the readings cannot tell touching or holding (libuipc: UNTOLD in place of those lines)
    unsure: bool = False  # a catch of a wrap, tips or clamp not yet known to hold (holding None): HandState.unsure
    # a pinch's, tips' or clamp's gap held wider than it opens (holding None): not a grasp; as read, unrounded, as
    # robot.state() prints it
    apart_m: float | None = None
    faces: tuple = ()  # a tips' or clamp's two faces as read, base_link (:func:`contacts`); none where untold
    widest_m: float | None = None  # with apart_m: the widest it opens, the fingers set on their own where they are
    # with unsure: its fingers had moved by the lift that would have confirmed it (HandState.moved_on_lift; the same
    # close sent again - "already so" - says what robot.state() says, a further lift, not the first),
    # and the grasp point's height where they moved (HandState.lift_z), which that lift counts from
    moved_on_lift: bool = False
    lift_z: float | None = None

    def __repr__(self) -> str:
        what = self.shape if self.opening is None else f"{self.shape}, opening {self.opening:.2f}"
        if self.fingers:
            what += f" ({_and(self.fingers)} set on {_verb(self.fingers, 'its', 'their')} own)"
        if self.was:
            what += f" (it was {self.was})"
        head = f"Hand {self.arm}: {what}"
        left = "" if self.steps_left is None else f"  [{self.steps_left} steps left]"
        lines = [f"{head}  (dry run: nothing moved, it would take {self.steps} steps)" if self.dry_run
                 else f"{head}  {self.steps} steps{left}"]
        if not self.dry_run and self.untold:
            lines.append(f"  {UNTOLD}")
        elif not self.dry_run:
            sh = wuji.SHAPES[self.shape]
            read = self.gap_m
            gap = "" if read is None else f" ({gap_words(self.shape, read)})"
            told: tuple = ()
            if self.holding:
                lines.append(f"  holding: the {_and(self.holders)} stopped on something{gap}")
                if sh.closer:
                    lines[-1] += (f" - in {self.shape} the {_stays(sh)} stays put and the {sh.closer} stops as well on "
                                  "anything else in its way: if the gap is about the size of the part you meant to "
                                  "take, that is the grasp")
                told = self.holders
            elif self.unsure and self.moved_on_lift:
                lines.append(f"  caught, not yet known to hold: the {_and(self.holders)} stopped on something{gap}; "
                             f"{moved_ask(self.lift_z)}")
                told = self.holders
            elif self.unsure:
                lines.append(f"  caught, not yet known to hold: {caught_words(self.holders, self.shape, read)}")
                told = self.holders
            elif self.apart_m is not None:
                lines.append(f"  not a grasp: "
                             f"{apart_words(self.arm, self.apart_m, self.shape, self.widest_m, self.fingers)}")
                told = ("thumb", "index")
            elif self.holding is False and _near_stop(self.shape, self.touching, read):
                lines.append(f"  too near to tell: {stopped_words(self.shape, read)} - a part that thin between "
                             "them, or nothing (a finger still catching up with its target reads so too): look before "
                             "relying on it")
                told = (sh.closer,)
            elif self.holding is False and sh.closer and sh.closer in self.fingers:
                # the closer set on its own: the opening does not move it (a note says so) - it did not close
                lines.append(f"  empty: the {sh.closer}, set on its own, has not stopped on anything{gap}")
            elif self.holding is False and sh.closer and sh.closer in self.touching:
                # it stopped on something, but holds nothing (it let go of what it held): the touching line says so
                lines.append(f"  empty: it holds nothing{gap}")
            elif self.holding is False:
                lines.append(f"  empty: the {sh.closer or _and(sh.holders)} closed without stopping on anything{gap}")
            elif self.opened and set(sh.holders) & set(self.touching):
                # one of them set on its own presses on something (the touching line says so): not "nothing between"
                lines.append(f"  open{gap}")
            elif self.opened:
                lines.append(f"  open: nothing between the {_and(sh.holders)}{gap}")
            others = [f for f in self.touching if f not in told]
            if others:
                was, press = _verb(others, "it was", "they were"), _verb(others, "it presses", "they press")
                lines.append(f"  touching: the {_and(others)} stopped short of where {was} sent (something is in the "
                             f"way, and {press} on it)")
        if self.at is not None:
            p, y, r = self.angles
            # a dry run moved nothing: where the grasp point would be (not "now")
            moved = (" would be" if self.dry_run else " now") if self.was else ""
            lines.append(f"  grasp point{moved} {_xyz(self.at)} pitch {_deg(p)} yaw {_deg(y)} roll {_deg(r)} "
                         f"({WORKING[self.shape]})")
        if self.faces and not self.dry_run and not self.untold:
            lines.append(f"  faces: {contact_words(self.faces)}")
        lines += [f"  note: {n}" for n in self.notes]
        return "\n".join(lines)

    __str__ = __repr__


@dataclass(repr=False)
class HandStatus(R.ArmStatus):
    """An arm's state with its five-finger hand's (``hand``: :func:`state_words`; ``unsure``: a catch not yet known
    to hold, as a Hand's)."""

    hand: str = ""
    unsure: bool = False

    def __repr__(self) -> str:
        p, y, r = self.angles
        home = "home" if self.home_dist_m < 0.01 and self.home_turn_deg < 3 else \
            f"{100 * self.home_dist_m:.0f} cm / {self.home_turn_deg:.0f}° from home"
        return (f"{self.arm}: {self.point} {_xyz(self.at)} pitch {_deg(p)} yaw {_deg(y)} roll {_deg(r)}  "
                f"hand {self.hand}  ({home})")

    __str__ = __repr__


# -- the task card --------------------------------------------------------------------------------------------
#: the fingers' thickness (m, about) for the reach past a grasp point
_FINGER_R = 0.010
#: the openings the card gives a pinch's gap of
CARD_OPENINGS = (1.0, 0.8, 0.6, 0.4, 0.2)


#: a pinch's three fingers that hang half curled out of the pads' way
CURLED = ("middle", "ring", "pinky")


def _ahead_cm(shape: wuji.Shape, opening: float, fingers=wuji.FINGERS) -> float:
    """How far (cm) the hand (those fingers) reaches past the shape's working point along the way it points (right
    hand)."""
    tcp = shape.point("right")
    approach = shape.tool_in_end("right")[:, 0]
    q = shape.joints("right", opening)
    fr = wuji.finger_frames("right", q)
    pts = [fr[f][k][:3, 3] for f in fingers for k in (0, 2, 3, 4)]
    return 100.0 * (max(float((p - tcp) @ approach) for p in pts) + _FINGER_R)


def _beside_cm(shape: wuji.Shape, fingers) -> float:
    """How far (cm) those fingers reach from the working point along the line the pinch's pads close on, past the
    index pad's side (right hand, opening 1)."""
    tcp = shape.point("right")
    along = shape.tool_in_end("right")[:, 1]
    fr = wuji.finger_frames("right", shape.joints("right", 1.0))
    pts = [fr[f][k][:3, 3] for f in fingers for k in (0, 2, 3, 4)]
    return 100.0 * (max(float((p - tcp) @ along) for p in pts) + _FINGER_R)


def card_lines() -> list[str]:
    """The task card's lines on the five-finger hands (every number from the hand's model, :mod:`.wuji`)."""
    pinch, tips, clamp, wrap, flat = (wuji.SHAPES[n] for n in ("pinch", "tips", "clamp", "wrap", "flat"))

    def gaps(sh: wuji.Shape) -> str:
        return ", ".join(f"{g:g} -> {100 * max(0.0, float(sh.gap('right', sh.joints('right', g)))):.1f} cm"
                         for g in CARD_OPENINGS)

    def free(by_opening: dict) -> str:
        return ", ".join(f"{g:g} -> {100 * by_opening[g]:.1f} cm" for g in CARD_OPENINGS)

    widest = 100 * widest_pinch_m("right")
    curled = _ahead_cm(pinch, 1.0, CURLED)
    reach = wuji.TIPS_REACH_M
    stays = {name: 100 * m for name, m in wuji.STAYS_FROM_POINT_M.items()}
    tilt = {sh.name: math.degrees(math.acos(float(sh.tool_in_end("right")[2, 0]))) for sh in (tips, clamp)}
    # the right palm's normal (as palm_up's) in the tool frame: pointing straight down at yaw 0, the tool's x is down,
    # its y left (the robot's middle), its z forward
    palm = {sh.name: sh.tool_in_end("right").T @ np.array([0.0, -1.0, 0.0]) for sh in (pinch, tips, clamp)}
    clamp_up = math.degrees(math.asin(-float(palm["clamp"][0])))
    # tips' palm, off straight down, toward the outer side (the thumb's, below) or the robot's middle (its own tilt,
    # not clamp's)
    tips_off = math.degrees(math.acos(float(palm["tips"][0])))
    tips_toward = "thumb's" if float(palm["tips"][1]) < 0 else "index finger's"
    pinch_turn = math.degrees(math.atan2(float(palm["pinch"][2]), float(palm["pinch"][1])))
    turn = wuji.TIPS_TURN_DEG
    hidden = tuple(100 * m for m in wuji.CLAMP_HIDDEN_M)
    return [
        "- Hands (robot.hand(arm, shape, opening)): each hand takes one of six shapes - 'flat' (every finger "
        "straight, the thumb beside the index: how both start), 'pinch' (the thumb's pad against the index finger's, "
        f"the other three half curled; the gap between the pads at an opening g: {gaps(pinch)}, so nothing thicker "
        f"than about {widest:.1f} cm fits between them), 'tips' (the thumb's fingertip against the index finger's, the "
        f"other three curled into the palm; the gap between the fingertips at an opening g: {gaps(tips)}; the "
        "fingers' bodies bulge in past the fingertips' faces, so what passes between them is less: "
        f"{free(wuji.TIPS_FREE_M)}), 'clamp' (the "
        "thumb's pad against the side of the index finger, which is bent at its knuckle and straight past it, the "
        "other three curled into the palm; the gap between the thumb's pad and the index finger's side at an opening "
        f"g: {gaps(clamp)}; what passes between them: {free(wuji.CLAMP_FREE_M)}), 'wrap' (a hook: the four "
        "fingers curl toward the palm round a bar lying across it, while the thumb lies along the index finger and "
        f"closes against nothing; opening 1 fits a bar about {100 * (wrap.open_gap_m or 0.0):.0f} cm thick, 0 is a "
        "fist) and 'point' (the index finger straight, the others curled). gripper(arm, opening) and goto's grip= "
        "set the opening of a pinch, tips, clamp or wrap.",
        "- Grasp point (the point goto places) - each shape's own, so a change of shape moves it while the wrist "
        f"stays: flat, the middle of the palm ({100 * flat.point('right')[2]:.1f} cm beyond the wrist's end link; "
        f"the fingertips reach {_ahead_cm(flat, 1.0):.0f} cm past it); pinch, where the pads meet (the hand reaches "
        f"{_ahead_cm(pinch, 1.0):.1f} cm past it); tips and clamp, the middle of their widest opening (more on tips "
        "and clamp below); wrap, "
        f"the middle of the curled fingers (they reach {_ahead_cm(wrap, 1.0):.1f} cm past it open, "
        f"{_ahead_cm(wrap, 0.0):.1f} cm closed); point, the index fingertip (nothing else of the hand within 8 cm "
        "behind it).",
        "- A pinch's three curled fingers hang on the index finger's side of the pads, away from the thumb (up to "
        f"{_beside_cm(pinch, CURLED):.1f} cm from where the pads meet, along the line they close on), and reach "
        f"{curled:.1f} cm past where the pads meet in the way the hand points: pointing down, they meet a flat "
        f"surface while that point is still about {curled:.1f} cm above it.",
        "- Tips and clamp close one finger onto the other, which stays put: in tips the index closes onto the thumb's "
        "fingertip, in clamp the thumb onto the index finger's side. What lies between them ends up against the one "
        f"that stays put, whose near side is {stays['tips']:.1f} cm from the grasp point along the closing line in "
        f"tips, {stays['clamp']:.1f} cm in clamp: an object centred on the grasp point is pushed sideways by that "
        "distance minus half its width, so to take it where it lies, set the grasp point that much toward the closing "
        "finger. Tips and clamp each point their own way, not the wrist's. "
        f"Tips points {tilt['tips']:.0f}° off the wrist, toward the "
        f"palm: pointing down, its palm faces down, tilted {tips_off:.0f}° toward the {tips_toward} side, and the "
        f"wrist points {90 - tilt['tips']:.0f}° below level along the closing line - toward the robot's middle at yaw "
        "0, forward at yaw -90 on the right hand and 90 on the left (the index then ahead of the thumb). At that "
        "forward heading the forearm comes in from behind, nearly level, so near the robot the arm has little room to "
        "lift: before going in, dry-run the top of the lift at the grasp's angles (for an 8 cm lift: goto(arm, xyz, "
        "pitch=p, yaw=y, roll=r, by=(0, 0, 0.08), dry_run=True), with xyz the grasp point and p, y, r the grasp's "
        f"angles); if it is refused, turn the heading toward yaw 0 by {turn:.0f}° or more (yaw {turn - 90:.0f} to 0 "
        f"on the right hand, {90 - turn:.0f} to 0 on the left; the nearer the grasp point is to the robot's middle and "
        "body, the further to turn) and dry-run again. At yaw 0 the arm may not reach far out to the side. Clamp "
        f"points {tilt['clamp']:.0f}° off the wrist: pointing down, its palm faces forward, tilted {clamp_up:.0f}° up, "
        f"and the wrist points {90 - tilt['clamp']:.0f}° below level, forward at yaw 0. Pointing down, tips' thumb "
        f"fingertip reaches {100 * reach['thumb']:.1f} cm below the grasp point and its index fingertip "
        f"{100 * reach['index_open']:.1f} cm open, down to {100 * reach['index_most']:.1f} cm while it closes (it "
        f"curls under); clamp's bent index finger reaches {100 * wuji.CLAMP_REACH_M:.1f} cm below it; nothing else of "
        "the hand reaches lower. So from a surface they can take only what stands, where they close on it, at least "
        f"as high as the hand reaches below the grasp point (about {100 * max(reach.values()):.1f} cm for tips, "
        f"{100 * wuji.CLAMP_REACH_M:.1f} cm for clamp), unless the hand comes in tilted. A tips or clamp hand's own "
        "wrist camera does not show its grasp: in tips its thumb and curled fingers hide what lies between the "
        f"fingertips (what hangs some {100 * wuji.TIPS_SEEN_BELOW_M:.0f} cm or more below the grasp point shows once "
        f"the hand is lifted), in clamp they hide most of a part less than about {hidden[0]:g}-{hidden[1]:g} cm thick "
        "and, closed, what lies below its fingers. Check such a grasp in the head picture or the other hand's wrist "
        "picture.",
        "- Angles: each shape has its own pitch, yaw and roll. Pointing straight down at yaw 0 and roll 0, every "
        "shape closes along y (left-right): the palms of flat, wrap and point face the robot's middle, a pinch's "
        f"turned {pinch_turn:.0f}° from it toward forward, the thumb of a pinch, tips or clamp is on the outer side, "
        "a wrap's bar lies along x. At the start both hands point forward, their palms facing each other.",
        "- Holding: fingers stopped by something squeeze it and keep squeezing until changed; a pinch holds what its "
        "thumb and index pads stop on; tips' and clamp's closing finger stops alike on what lies between the two and "
        "on anything else in its way (a surface under the fingers, something beside them), and a wrap's fingers on "
        "what lies inside their curl and on a top or side they come down on, so their catch is known to hold only "
        f"once a lift to {100 * LIFT_ASKED_M:.0f} cm above where they caught leaves them stopped - in tips and clamp, "
        "stopped and still: neither of the two fingers moving on it (if either moved, a lift to "
        f"{100 * LIFT_ASKED_M:.0f} cm above where the fingers moved tells; with both hands holding something and "
        "moving together, only the closing finger closing further counts; tips' and clamp's results give the gap and "
        "where the two faces are); flat "
        "and point hold nothing (they push, press and lift from below). Between two palms a box is carried by pressing "
        "both on its sides (goto with contact=True, a little into it) and then moving them together with "
        "goto('both', by=...), which starts from where they were sent and so presses on while the box stays between "
        "them (each hand's result says whether it still presses).",
    ]


__all__ = ["Hand", "HandState", "HandStatus", "apart_words", "caught_words", "card_lines", "contact_words",
           "contacts", "finger_changes", "finger_targets", "gap_of", "gap_words", "holds", "lift_moved", "moved_ask",
           "moved_words", "palm_up", "path", "shape_name", "state_words", "still_holds", "stopped", "stopped_words",
           "targets", "tightened", "widest_gap_m", "widest_pinch_m"]
