"""The Wuji hands of the G2_crsB_wuji (the dexmanip board): five fingers of four joints each, every joint driven
on its own (no coupling), from the robot's URDF (genie_sim 3.6.0 ``app/robot_cfg/G2_crsB_wuji``, read as data).

Wire: per hand 20 values, thumb, index, middle, ring, pinky, each joint 1..4, in radians: the joints' absolute
position targets, passed through unchanged (no offset, scale, mirror or limit on the way) and played as they are
in every row.  The readings come back in the same order.  The drives are stiff (a joint follows its target with
about 0.1 s of lag) and their torque is capped at 10 N m: a finger stopped by something squeezes it with that
much and stays short of its target.  The fingers do not collide with each other or the palm.

Joints (the right hand in its end link's axes: the fingers along +z, the thumb on the +x side, the palm facing
-y; the end link is ``arm_r_end_link``, the one the arm's kinematics end at):

- index to pinky: joint 1 bends the finger at the knuckle toward the palm (+), joint 2 spreads it (+ toward the
  thumb on the right hand, - on the left), joints 3 and 4 bend its middle and last joints (+ curls);
- thumb: joint 1 swings it across in front of the palm, joint 2 moves it off the palm (- out and down, + back
  toward the palm's plane), joints 3 and 4 bend it.

Mirror: the left hand at joints q is the right hand at q' with every point's y (end link) negated, q' being q with
the four fingers' joint 2 negated (the URDF chains agree to 0.02 mm at the pads).  The grasp shapes below are the
right hand's; the left's follow by that rule.

Shapes (:data:`SHAPES`): each a working point (the arm's grasp point while the hand is in that shape), the way it
points (the end link's z but for tips and clamp), the line it closes along, and its joints open (opening 1) and
closed (0); the joints in between are linear in the opening (the pinch's gap is then 3.0 cm times the opening,
within 1 mm):

- ``flat``: every finger straight, the thumb beside the index (its joint 1 at its lower limit); the working point
  is the middle of the palm's face (it pushes and holds with it);
- ``pinch``: the thumb's pad against the index finger's pad (the two pads' faces 48 degrees apart, each 24 off
  the line they close along), the other three fingers half curled out of the way; the working point is where the
  pads meet, 1.15 cm in front of the palm's face;
- ``wrap``: the four fingers curl around a bar lying across the palm (along the end link's x), the thumb along
  the index finger's side; opening 1 fits a bar about 10 cm thick, 0 is a fist (bars of 3 cm and thicker are
  held in between); the working point is a 6 cm bar's axis;
- ``point``: the index finger straight, the other fingers curled (the thumb tucked over them); the working point
  is the index fingertip;
- ``tips`` (designed from the URDF chains and the fingertip meshes' palmar profile alone, no scene): the
  thumb's and the index finger's distal pads (:data:`TIP_PATCH`) close on each other while the other three are in
  the fist.  This thumb meets the index fingertip only with the index curled toward the palm, so the fingertips
  point out of the palm's side: the approach (:data:`TIPS_APPROACH`) is 64 degrees off the end link's z, toward
  the palm, and along it every other part of the hand stays at least 1.4 cm behind the leading fingertip (behind
  the index fingertip only 0.9 cm at opening 1, where the thumb's leads; the pinch's half-curled fingers reach
  2.2 cm past its fingertips along its approach).  The thumb stays put - its targets are the same at every
  opening, and its drives hold it there (a part pushing it back meets a joint limit only at its joint 4, 0.03 rad
  on: about 0.8 mm at the pad) - and the index closes onto it along :data:`TIPS_LINE`: the
  gap (:func:`tips_gap`, signed) is 4.9 cm open, within 2 mm of linear in the opening, and the closed target 4 mm
  past the thumb's pad, so that a thin part stops the index well short of it; the working point is the middle of
  the widest gap, the fingertips reaching 0.4-2.0 cm past it along the approach (:data:`TIPS_REACH_M`: the thumb's
  0.9, the index's 0.4 open, up to 2.0 while it closes).  The finger bodies bulge in past the two faces: what
  passes between the open fingers is narrower than the gap (:data:`TIPS_FREE_M`);
- ``clamp`` (designed the same way): a lateral pinch - the thumb's distal pad closes on the side of the index
  finger's first phalanx (:data:`CLAMP_FACE`; the index bent 60 degrees at the knuckle and straight past it, the
  other three in the fist); the thumb cannot be brought face to face with the four fingers' palmar faces anywhere
  in its range.  The index stays put (its targets are the same at every opening; its drives hold it, its spread
  joint at 0, mid-range) and the thumb closes onto it along the side's normal: the gap (:func:`clamp_gap`, signed)
  is 4.0 cm open, the closed target 4 mm past the side; the working point is the middle of the widest gap, and
  the approach (:data:`CLAMP_APPROACH`) leans 35 degrees off the end link's z.  What passes between the open
  fingers is narrower than the gap (:data:`CLAMP_FREE_M`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ...geometry import homogeneous, rpy

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
SIDES = ("left", "right")
#: the index of each finger's first joint among a hand's 20
FIRST = {f: 4 * i for i, f in enumerate(FINGERS)}
#: the four fingers' spreading joints (joint 2), negated by the mirror
SPREAD = (5, 9, 13, 17)

# -- the URDF chains (m, rad): hand base in the end link, then per finger joints 1..4 (origin xyz, rpy in the frame
# before; every axis y except the left thumb's joint 2, -y) and the pad link on link 4 -------------------------------
_BASE = {"left": ((0.0, 0.0, 0.0341), (0.0, 0.0, math.pi / 2)),
         "right": ((0.0, 0.0, 0.0341), (0.0, 0.0, -math.pi / 2))}
_CHAINS = {
    "left": {
        "thumb": (((0.0084399, -0.020587, 0.028893), (1.328, -0.37161, 0.7307)),
                  ((-0.0047549, 0.0058191, 0.014132), (0.57428, -0.23677, -1.8034)),
                  ((0.00026671, 0.0009915, 0.034666), (-0.049049, 0.017311, 1.9085)),
                  ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.00105, 0.0002, 0.0313)),
        "index": (((-0.0058701, -0.029434, 0.091917), (0.11071, -0.071139, 0.21822)),
                  ((0.0022, 0.0, 0.004000006), (0.0, 0.0, 1.570796)),
                  ((0.0, 0.004749999, 0.04361769), (0.0, 0.0, -1.570528)),
                  ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.0010521, 0.0002108692, 0.0267)),
        "middle": (((-0.01046, -0.0074615, 0.089544), (5.0894e-05, -0.087266, -0.00058387)),
                   ((0.0022, 0.0, 0.004000006), (0.0, 0.0, 1.570796)),
                   ((0.0, 0.004749999, 0.04361769), (0.0, 0.0, -1.570528)),
                   ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                   (-0.0010504, 0.0002026723, 0.0267)),
        "ring": (((-0.0076649, 0.013712, 0.084429), (-0.090375, -0.083436, -0.047127)),
                 ((0.0022, 0.0, 0.004000005), (0.0, 0.0, 1.570796)),
                 ((0.0, 0.004749999, 0.04361769), (0.0, 0.0, -1.570528)),
                 ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                 (-0.001049983, 0.0002025572, 0.0267)),
        "pinky": (((-0.002268651, 0.03400111, 0.07428134), (-0.1924837, -0.09251723, -0.1576728)),
                  ((0.002200001, 0.0, 0.004000005), (0.0, 0.0, 1.570796)),
                  ((0.0, 0.00475, 0.04361769), (0.0, 0.0, -1.570528)),
                  ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.001050407, 0.0002010472, 0.0267)),
    },
    "right": {
        "thumb": (((0.0084399, 0.020587, 0.028893), (-1.328, -0.37161, -0.7307)),
                  ((-0.0047549, -0.0058191, 0.014132), (0.57428, 0.23677, -1.3382)),
                  ((-0.000266705, 0.0009915016, 0.03466562), (0.04904945, 0.01731124, 1.233052)),
                  ((0.0, 0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.00105, -0.0002, 0.0313)),
        "index": (((-0.0058701, 0.029434, 0.091917), (-0.11071, -0.071139, -0.21822)),
                  ((0.0022, 0.0, 0.004000006), (0.0, 0.0, 1.570796)),
                  ((0.0, 0.004750282, 0.04361766), (0.0, 0.0, -1.571065)),
                  ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.00105, 0.0002, 0.0267)),
        "middle": (((-0.01046, 0.0074615, 0.089544), (-5.0886e-05, -0.087266, 0.00058387)),
                   ((0.0022, 0.0, 0.004000006), (0.0, 0.0, 1.570796)),
                   ((0.0, 0.00475, 0.04361769), (0.0, 0.0, -1.571065)),
                   ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                   (-0.001049087, 0.0002010395, 0.0267)),
        "ring": (((-0.0076649, -0.013712, 0.084429), (0.090375, -0.083436, 0.047127)),
                 ((0.002200001, 0.0, 0.004000005), (0.0, 0.0, 1.570796)),
                 ((0.0, 0.004749999, 0.04361769), (0.0, 0.0, -1.571065)),
                 ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                 (-0.00105961, 0.0001904508, 0.0267)),
        "pinky": (((-0.002268651, -0.03400111, 0.07428134), (0.1924837, -0.09251723, 0.1576728)),
                  ((0.002200001, 0.0, 0.004000005), (0.0, 0.0, 1.570796)),
                  ((0.0, 0.004749999, 0.04361769), (0.0, 0.0, -1.571065)),
                  ((0.0, -0.0002, 0.0295), (0.0, 0.0, 0.0)),
                  (-0.001044639, 0.0002113095, 0.0267)),
    },
}
#: the joints' ranges (rad), the same on both hands (joint 2 of the four fingers is symmetric)
LIMITS = np.array([
    (0.0475, 1.6033), (-0.1387, 0.9324), (-0.4642, 1.5623), (-0.4699, 1.5568),
    (-0.1585, 1.5604), (-0.37, 0.37), (-0.4777, 1.5485), (-0.4683, 1.5753),
    (-0.1644, 1.5516), (-0.37, 0.37), (-0.4739, 1.5512), (-0.4684, 1.5745),
    (-0.1554, 1.5585), (-0.37, 0.37), (-0.4765, 1.5487), (-0.4777, 1.5634),
    (-0.1626, 1.5585), (-0.37, 0.37), (-0.4768, 1.5490), (-0.4683, 1.5735),
])
#: targets are kept this far (rad) inside the ranges
LIMIT_MARGIN = 0.005
#: the palmar face of each finger's last link (centre, outward normal) in that link's frame (m), from its mesh
_PATCH = {"thumb": ((0.01185, 0.0, 0.012), (0.998, 0.0, -0.059)),
          "index": ((0.00907, 0.0, 0.010), (0.965, 0.0, 0.262)),
          "middle": ((0.00907, 0.0, 0.010), (0.965, 0.0, 0.262)),
          "ring": ((0.00902, 0.0, 0.010), (0.965, 0.0, 0.262)),
          "pinky": ((0.00967, 0.0, 0.010), (0.997, 0.0, 0.083))}
#: the middle of the palm's face in the end link (m; the right hand: the palm faces -y) and the left's
PALM = {"right": (0.0, -0.0252, 0.0791), "left": (0.0, 0.0233, 0.0791)}
#: the distal part of the thumb's and the index finger's pads (centre, outward normal) in their last link's frame
#: (m): where the fingertips meet in the tips shape; from the fingertip meshes' palmar midline (index z 18 mm of
#: its 25.7, thumb z 25 of its 33.7; the normal from the profile's slope there)
TIP_PATCH = {"thumb": ((0.0084, 0.0, 0.0250), (0.894, 0.0, 0.447)),
             "index": ((0.0059, 0.0, 0.0180), (0.887, 0.0, 0.461))}
#: the side of the index finger's first phalanx (link 2) that faces the thumb: centre, outward normal in its frame
#: (m), 35 mm along it (the mesh's extreme x there, the mesh symmetric in x): where the clamp's thumb closes; the
#: left's link 2 has its x the other way round (toward the middle finger), so its thumb side is at -x
CLAMP_FACE = {"right": ((0.00928, 0.0, 0.035), (1.0, 0.0, 0.0)), "left": ((-0.00928, 0.0, 0.035), (-1.0, 0.0, 0.0))}

_ORIGINS = {side: {f: [homogeneous(rpy(*r), xyz) for xyz, r in chain[:4]] + [homogeneous(np.eye(3), chain[4])]
                   for f, chain in fingers.items()}
            for side, fingers in _CHAINS.items()}
_BASES = {side: homogeneous(rpy(*r), xyz) for side, (xyz, r) in _BASE.items()}


def _turn_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    m = np.eye(4)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    return m


def mirror_q(q) -> np.ndarray:
    """The other hand's joints for the mirrored pose (the four fingers' joint 2 negated)."""
    out = np.array(q, float).reshape(20)
    out[list(SPREAD)] *= -1.0
    return out


def clamp(q) -> np.ndarray:
    """Joint targets within the ranges (less LIMIT_MARGIN)."""
    return np.clip(np.asarray(q, float).reshape(20), LIMITS[:, 0] + LIMIT_MARGIN, LIMITS[:, 1] - LIMIT_MARGIN)


def finger_frames(side: str, q) -> dict[str, list[np.ndarray]]:
    """Per finger, its frames in the end link: after each of joints 1..4 turned, then its pad (the fingertip)."""
    q = np.asarray(q, float).reshape(20)
    out = {}
    for i, f in enumerate(FINGERS):
        t = _BASES[side]
        frames = []
        for k in range(4):
            angle = q[4 * i + k]
            if side == "left" and f == "thumb" and k == 1:
                angle = -angle  # the left thumb's joint 2 turns about -y
            t = t @ _ORIGINS[side][f][k] @ _turn_y(angle)
            frames.append(t)
        frames.append(t @ _ORIGINS[side][f][4])
        out[f] = frames
    return out


def points(side: str, q) -> dict[str, np.ndarray]:
    """End-link points (m): each finger's pad (fingertip), the index finger's last link (the benchmark's
    'gripper' point of a hand), the palm's middle."""
    fr = finger_frames(side, q)
    out = {f: fr[f][4][:3, 3].copy() for f in FINGERS}
    out["index_link4"] = fr["index"][3][:3, 3].copy()
    out["palm"] = np.array(PALM[side], float)
    return out


def patch(side: str, q, finger: str) -> tuple[np.ndarray, np.ndarray]:
    """A finger's palmar pad face (centre, outward normal) in the end link."""
    t = finger_frames(side, q)[finger][3]
    c, n = _PATCH[finger]
    return (t @ np.r_[c, 1.0])[:3], t[:3, :3] @ np.asarray(n, float)


def pinch_gap(side: str, q) -> float:
    """The distance (m) between the thumb's and the index finger's pad faces."""
    a, _ = patch(side, q, "thumb")
    b, _ = patch(side, q, "index")
    return float(np.linalg.norm(a - b))


def _mirrored(v, side: str) -> np.ndarray:
    v = np.asarray(v, float)
    return v * np.array([1.0, -1.0, 1.0]) if side == "left" else v


def tip_patch(side: str, q, finger: str) -> tuple[np.ndarray, np.ndarray]:
    """The thumb's or the index finger's distal pad (:data:`TIP_PATCH`: centre, outward normal) in the end link."""
    t = finger_frames(side, q)[finger][3]
    c, n = TIP_PATCH[finger]
    return (t @ np.r_[c, 1.0])[:3], t[:3, :3] @ np.asarray(n, float)


def tips_gap(side: str, q) -> float:
    """The tips' gap (m): from the thumb's distal pad to the index finger's, along :data:`TIPS_LINE` (negative: the
    index's pad past the thumb's, as the closed target is)."""
    a, _ = tip_patch(side, q, "thumb")
    b, _ = tip_patch(side, q, "index")
    return float((b - a) @ _mirrored(TIPS_LINE, side))


def clamp_face(side: str, q) -> tuple[np.ndarray, np.ndarray]:
    """The side of the index finger's first phalanx that the clamp's thumb closes on (:data:`CLAMP_FACE`: centre,
    outward normal) in the end link."""
    t = finger_frames(side, q)["index"][1]
    c, n = CLAMP_FACE[side]
    return (t @ np.r_[c, 1.0])[:3], t[:3, :3] @ np.asarray(n, float)


def clamp_gap(side: str, q) -> float:
    """The clamp's gap (m): from that side of the index finger to the thumb's distal pad, along the side's normal
    (negative: the thumb's pad past it, as the closed target is)."""
    c, n = clamp_face(side, q)
    a, _ = tip_patch(side, q, "thumb")
    return float((a - c) @ n)


def face_offsets(shape: Shape, side: str, q) -> tuple[float, float]:
    """Tips' or clamp's closing face from the face it closes on (m): along the closing direction (signed, as
    :meth:`Shape.gap`) and across it (how far the two faces are off facing each other along that line)."""
    if shape.name == "tips":
        a, _ = tip_patch(side, q, "thumb")
        b, _ = tip_patch(side, q, "index")
        d, n = b - a, _mirrored(TIPS_LINE, side)
    else:
        c, n = clamp_face(side, q)
        a, _ = tip_patch(side, q, "thumb")
        d = a - c
    n = np.asarray(n, float) / float(np.linalg.norm(n))
    along = float(d @ n)
    return along, float(np.linalg.norm(d - along * n))


def skeleton(side: str, q) -> list[tuple[np.ndarray, np.ndarray]]:
    """Line segments (end link, m) along each finger, from its first joint to its fingertip: for masks."""
    fr = finger_frames(side, q)
    segs = []
    for f in FINGERS:
        pts = [fr[f][0][:3, 3]] + [fr[f][k][:3, 3] for k in (2, 3)] + [fr[f][4][:3, 3]]
        segs += [(pts[k], pts[k + 1]) for k in range(len(pts) - 1)]
    return segs


# -- shapes ---------------------------------------------------------------------------------------------
def _q(**fingers) -> tuple:
    q = np.zeros(20)
    for f, v in fingers.items():
        q[FIRST[f]:FIRST[f] + 4] = v
    return tuple(float(x) for x in q)


FIST = (1.45, 0.0, 1.40, 1.00)
HALF_FIST = tuple(0.5 * v for v in FIST)
#: the thumb tucked over the curled fingers (the benchmark's own fist, ``ARITHMETIC_STATES``, right hand)
THUMB_TUCKED = (1.4696, 0.2615, 1.2836, 1.4121)
#: the thumb along the index finger's side (the wrap's: the cylinder grasps of 6-10 cm)
THUMB_ALONG = (0.0475, 0.9324, 1.34, -0.29)


@dataclass(frozen=True)
class Shape:
    """A grasp shape of the right hand: its joints open (opening 1) and closed (0); its working point and the line
    it closes along (end link, m; the left's mirrored); the fingers that hold in it (those whose contact counts as
    a grasp); the gap at opening 1 (m, None: no gap to speak of); the way it points (the end link's z but where
    the fingertips meet off it); the finger that does the closing where the other stays put (tips: the index,
    clamp: the thumb; '' where both close)."""

    name: str
    open_q: tuple
    closed_q: tuple
    point_mm: tuple
    closes_along: tuple
    holders: tuple = ()
    open_gap_m: float | None = None
    approach: tuple = (0.0, 0.0, 1.0)
    closer: str = ""

    @property
    def fixed(self) -> bool:
        return self.open_q == self.closed_q

    @property
    def gaps(self) -> bool:
        """Whether the shape closes two faces on each other (pinch, tips, clamp), so that it has a gap (:meth:`gap`)."""
        return self.name in ("pinch", "tips", "clamp")

    def gap(self, side: str, q) -> float | None:
        """The gap (m) between the faces the shape closes on each other, as the joints q put them (None: none)."""
        if self.name == "pinch":
            return pinch_gap(side, q)
        if self.name == "tips":
            return tips_gap(side, q)
        if self.name == "clamp":
            return clamp_gap(side, q)
        return None

    def contact_points(self, side: str, q) -> dict[str, np.ndarray]:
        """The faces that close on each other (end link, m), for the results: tips, the thumb's and the index
        finger's distal pads; clamp, the thumb's distal pad and the side of the index it closes on."""
        if self.name == "tips":
            return {"thumb": tip_patch(side, q, "thumb")[0], "index": tip_patch(side, q, "index")[0]}
        if self.name == "clamp":
            return {"thumb": tip_patch(side, q, "thumb")[0], "index": clamp_face(side, q)[0]}
        return {}

    def joints(self, side: str, opening: float) -> np.ndarray:
        g = min(max(float(opening), 0.0), 1.0)
        q = np.asarray(self.closed_q, float) + g * (np.asarray(self.open_q, float) - np.asarray(self.closed_q, float))
        q = clamp(q)
        return mirror_q(q) if side == "left" else q

    def point(self, side: str) -> np.ndarray:
        p = np.asarray(self.point_mm, float) / 1000.0
        return p * np.array([1.0, -1.0, 1.0]) if side == "left" else p

    def tool_in_end(self, side: str) -> np.ndarray:
        """The tool frame (columns: the approach - the end link's z but for tips and clamp -, the closing line's part
        across it, their cross product) in the end link's axes; the left's is the right's mirrored with its y turned
        round, so that both hands share the meaning of pitch, yaw and roll (as the ctek90d's do)."""
        x = np.asarray(self.approach, float)
        x = x / np.linalg.norm(x)
        c = np.asarray(self.closes_along, float)
        y = c - np.dot(c, x) * x
        y /= np.linalg.norm(y)
        m = np.column_stack([x, y, np.cross(x, y)])
        if side == "left":
            m = np.diag([1.0, -1.0, 1.0]) @ m @ np.diag([1.0, -1.0, 1.0])
        return m


#: the palm's normal (right hand), the line flat, wrap and point "close" along
_PALM_NORMAL = (0.0, -1.0, 0.0)
FLAT = Shape("flat", _q(thumb=(0.0475, 0.0, 0.0, 0.0)), _q(thumb=(0.0475, 0.0, 0.0, 0.0)),
             (0.0, -25.2, 79.1), _PALM_NORMAL)
#: the pulp pinch (thumb pad to index pad): the gap 30.2 mm x opening; the pads' line thumb -> index
PINCH = Shape("pinch",
              _q(thumb=(0.3102, 0.9324, 0.8627, -0.2223), index=(1.2026, -0.3043, 0.8936, 1.1558), middle=HALF_FIST,
                 ring=HALF_FIST, pinky=HALF_FIST),
              _q(thumb=(0.6307, 0.6590, 1.0817, -0.2779), index=(1.0102, -0.2170, 1.3631, 1.3443), middle=HALF_FIST,
                 ring=HALF_FIST, pinky=HALF_FIST),
              (12.0, -36.7, 132.5), (-0.665, -0.640, -0.385), ("thumb", "index"), 0.030)
#: the fingers at half (about a 10 cm bar) to a full fist; the thumb along the index finger
WRAP = Shape("wrap",
             _q(thumb=THUMB_ALONG, index=HALF_FIST, middle=HALF_FIST, ring=HALF_FIST, pinky=HALF_FIST),
             _q(thumb=THUMB_ALONG, index=FIST, middle=FIST, ring=FIST, pinky=FIST),
             (0.0, -52.6, 94.1), _PALM_NORMAL, ("index", "middle", "ring", "pinky"), 0.10)
POINT = Shape("point", _q(thumb=THUMB_TUCKED, middle=FIST, ring=FIST, pinky=FIST),
              _q(thumb=THUMB_TUCKED, middle=FIST, ring=FIST, pinky=FIST), (42.9, 21.6, 227.3), _PALM_NORMAL)
#: the fingertip pinch: the thumb stays at its joints, the index closes onto it; the closing line from the
#: thumb's distal pad to the index's at opening 1 (end link, right hand), the approach square to it with the most
#: room behind the fingertips over the whole opening (the study's numbers: the gap -4.0 mm closed .. 49.2 mm open,
#: within 1.6 mm of linear; the index pad within 7.3 mm of the line; every other part of the hand 14.7 mm or more
#: behind the leading fingertip along the approach - 9.3 mm behind the index fingertip at opening 1, where the
#: thumb's leads)
TIPS_THUMB = (1.5733, 0.5654, -0.0596, -0.4399)
TIPS_LINE = (-0.0751, 0.4398, 0.8950)
TIPS_APPROACH = (0.0468, -0.8949, 0.4437)
TIPS = Shape("tips",
             _q(thumb=TIPS_THUMB, index=(0.0352, -0.3000, 0.5696, 0.2426), middle=FIST, ring=FIST, pinky=FIST),
             _q(thumb=TIPS_THUMB, index=(0.2817, -0.2192, 1.3725, 0.5005), middle=FIST, ring=FIST, pinky=FIST),
             (11.4, -28.7, 184.2), TIPS_LINE, ("thumb", "index"), 0.049, TIPS_APPROACH, "index")
#: the lateral pinch: the index, bent 60 degrees at the knuckle and straight past it, stays put; the thumb
#: closes on its side (CLAMP_FACE) along that side's normal (the study's numbers: the gap -4.0 mm closed .. 39.8 mm
#: open, the thumb's pad within 4.1 mm of the line and 22-48 degrees off facing the side)
CLAMP_INDEX = (1.0472, 0.0, 0.0, 0.0)
CLAMP_APPROACH = (0.2166, 0.5387, 0.8142)
CLAMP = Shape("clamp",
              _q(thumb=(0.5516, 0.3572, -0.3027, 0.7589), index=CLAMP_INDEX, middle=FIST, ring=FIST, pinky=FIST),
              _q(thumb=(0.9903, 0.6569, -0.4592, 1.3213), index=CLAMP_INDEX, middle=FIST, ring=FIST, pinky=FIST),
              (52.3, -33.8, 142.7), (-0.9686, 0.2228, 0.1102), ("thumb", "index"), 0.040, CLAMP_APPROACH, "thumb")
#: how far (m) the hand reaches past the tips' and the clamp's working point along their approach, from the same study
#: over the meshes (the skeleton with a 1 cm finger, as the card takes it for the other shapes, overstates the tips'
#: fingertips by 0.6-0.8 cm): tips, the thumb's fingertip (it stays put) and the index's open, at its most while it
#: closes (about opening 0.3: it curls under) and closed - nothing else of the hand comes within 1.4 cm of the leading
#: fingertip; clamp, its lead at every opening (the bent index finger's first phalanx; the fingertips 1.2-1.6 cm)
TIPS_REACH_M = {"thumb": 0.0092, "index_open": 0.0037, "index_most": 0.0196, "index_closed": 0.0158}
CLAMP_REACH_M = 0.0159
#: what passes between the tips' and the clamp's open fingers (m) at the card's openings: the free length along the
#: closing line, through the two faces' midpoint, of a rod 1 cm thick round it (the finger bodies - the open index
#: and the thumb's last links - bulge in past the faces, so it is less than the gap); and at opening 1 how far from
#: the working point, along that line, the finger that stays put begins (tips: the thumb, its face's centre 2.46 cm
#: off; clamp: the index's side, 1.99 cm): what lies between them ends there.  From the hands' collision meshes (both
#: hands within 0.1 mm, the smaller kept)
TIPS_FREE_M = {1.0: 0.0429, 0.8: 0.0319, 0.6: 0.0230, 0.4: 0.0137, 0.2: 0.0033}
CLAMP_FREE_M = {1.0: 0.0362, 0.8: 0.0271, 0.6: 0.0192, 0.4: 0.0113, 0.2: 0.0031}
STAYS_FROM_POINT_M = {"tips": 0.0227, "clamp": 0.0198}
#: tips pointing down at its forward heading (yaw -90 on the right hand, 90 on the left) has the forearm come in from
#: behind, nearly level, and near the robot the arm has little room left to lift: the least turn (degrees) toward yaw
#: 0 the card advises there.  From the robot alone (the driver's own planner
#: on the tests' fake link, the right hand and the left at the start posture mirrored): tips pointing down, the arm
#: moved to grasp points 25-55 cm ahead of the shoulders, 5-35 cm out from the robot's middle and 25 or 40 cm below
#: the shoulders, the torso leaning 0-45 degrees (body.solve, within the joints' limits; the lean changes little, the
#: arm's first joint takes it up), then the lift that follows dry-run.  Where the forward heading lifts less than
#: 8 cm (78 of 192 cells, 48 of them beyond its reach), some heading from 45 to 0 lifts 8 cm in all 78 (45 alone in
#: 55, 60 alone in 42); the nearer the middle and the shoulders, the further the turn it needs (to 15-0 there), and
#: yaw 0 does not reach 12 of them, far out to the side.  No scene, height or position goes into the text (the test
#: test_tips_pointing_down_lifts_more_turned_toward_yaw_0 keeps three of these cells).  The card has that dry run made
#: before going in (turning at the grasp pose is turning among the objects): from the start posture,
#: goto with the grasp point, by=(0, 0, 0.08) and dry_run=True answers as the lift from the grasp in 170 of the 178
#: cells the arm reaches (the right hand, upright, headings 90 to 0 by 15); where it refuses the forward heading (12 of
#: the 32 points), some heading from 45 to 0 passes in all 12 (45 in 7), and at the first that passes, turning from 45
#: on toward 0, the lift from the grasp passes too
TIPS_TURN_DEG = 45
#: how far (m) below tips' grasp point a held part must hang for that hand's own wrist camera to see it: a 1 cm ball
#: along the approach is hidden at 0-2 cm, 12-25% seen at 5 cm, whole at 10 cm (every opening, both hands: a
#: z-buffer over the camera mount, its pinhole view and the collision meshes)
TIPS_SEEN_BELOW_M = 0.10
#: the size (m) of a part held in clamp under which that hand's own wrist camera sees less than half of it, by the
#: same z-buffer: 2.3-2.6 cm for a ball between the faces (0% at 1 cm, 28-43% at 2 cm, 65-68% at 3 cm), 2.9-3.0 cm
#: for a disc (12-26% at 2 cm, 48-57% at 3 cm); and closed, the clamp hides what lies below its fingers
CLAMP_HIDDEN_M = (0.025, 0.030)
SHAPES = {s.name: s for s in (FLAT, PINCH, WRAP, POINT, TIPS, CLAMP)}
#: the shape the hands start in (the benchmark starts them about flat)
START_SHAPE = "flat"
#: names the model may use for a shape
SHAPE_WORDS = {"open": "flat", "flat": "flat", "pinch": "pinch", "wrap": "wrap", "fist": "wrap", "point": "point",
               "tips": "tips", "tip": "tips", "fingertips": "tips", "clamp": "clamp", "lateral": "clamp"}


# -- the hand cameras -------------------------------------------------------------------------------------
#: each hand's camera (the robot's USD and robot config, read as data): an OpenCV fisheye of
#: 1920 x 1536 (up to Genie Sim 3e8c871 the requests mark its calibration unavailable, "unsupported lens model", and
#: its picture is a disc of about 76 degrees' half angle; since 203ecec they carry these numbers and the picture is
#: full to its corners, 102 degrees; the pinhole below ends at 63); fx, fy, cx, cy and k1..k4 at that size
CAMERA_SIZE = (1920, 1536)
CAMERA_K = (726.2366, 726.33655, 965.7987, 745.5315)
CAMERA_D = (-0.0024797623, -6.388e-7, -0.0013551259, 0.00023899999)
#: per hand, the camera's optical frame (x right, y down, z forward) in the end link: its centre (m) and its
#: rotation's rows; it sits at the heel of the palm on the little finger's side, about 2 cm proud of the palm,
#: looking along the fingers
CAMERA_MOUNT = {
    "right": ((-0.0220, -0.0473, 0.0298),
              ((0.4833, -0.84883, 0.21425), (0.87545, 0.4686, -0.11828), (0.0, 0.24473, 0.96959))),
    "left": ((-0.0220, 0.0459, 0.0300),
             ((-0.49603, -0.85988, 0.12068), (0.86611, -0.48009, 0.13917), (-0.06173, 0.17356, 0.98289))),
}
#: the pinhole camera the pictures are undistorted into: its size and focal length (px)
PINHOLE_SIZE = (800, 640)
PINHOLE_F = 260.0


def camera_mount(side: str) -> np.ndarray:
    """The hand camera's optical frame in its end link (4x4; the rotation made orthonormal)."""
    centre, rows = CAMERA_MOUNT[side]
    u, _, vt = np.linalg.svd(np.asarray(rows, float))
    return homogeneous(u @ vt, np.asarray(centre, float))


def shape_of(name) -> Shape:
    key = SHAPE_WORDS.get(str(name).lower()) if isinstance(name, str) else None
    if key is None:
        raise ValueError(f"a hand shape is one of {', '.join(repr(s) for s in SHAPES)}, not {name!r}")
    return SHAPES[key]


def finger_joints(finger: str, value, side: str) -> np.ndarray:
    """One finger's four joint targets (rad) from what the model gives: a curl 0..1 (0 straight, 1 curled: the
    fist's joints, the thumb tucked over the fingers) or four joint angles in degrees."""
    if finger not in FINGERS:
        raise ValueError(f"fingers are {', '.join(FINGERS)}, not {finger!r}")
    if isinstance(value, (int, float, np.integer, np.floating)) and not isinstance(value, bool):
        c = float(value)
        if not 0.0 <= c <= 1.0:
            raise ValueError(f"a finger's curl is 0 (straight) .. 1 (curled), not {value!r}")
        curled = np.array(THUMB_TUCKED if finger == "thumb" else FIST)
        straight = np.array((LIMITS[0, 0], 0.0, 0.0, 0.0)) if finger == "thumb" else np.zeros(4)
        q = straight + c * (curled - straight)
    else:
        try:
            q = np.radians(np.asarray(value, float).reshape(4))
        except (TypeError, ValueError):
            raise ValueError(f"a finger is a curl 0..1 or its four joint angles in degrees, not {value!r}") from None
        if side == "left" and finger != "thumb":
            q[1] = -q[1]  # the spread given as on the right hand: + toward the thumb
    return q


__all__ = ["FINGERS", "SHAPES", "Shape", "camera_mount", "clamp", "clamp_face", "clamp_gap", "face_offsets",
           "finger_frames", "finger_joints", "mirror_q", "pinch_gap", "points", "shape_of", "skeleton", "tip_patch",
           "tips_gap"]
