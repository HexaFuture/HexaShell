"""Mind2Act's two arms as a motion :class:`~hexashell.motion.rig.Rig`.

Mind2Act mounts RoboDojo's ARX X5 (the runner's robot profile is ``x5-robodojo-726``: the same drives,
4400 / 40, 5 rad/s) at RoboDojo's places, and the cameras are RoboDojo's (measured on learning
cases and in scripted probes): so the chains are :data:`~hexashell.motion.rig.ROBODOJO`'s
(``X5A.urdf``; the wrist cameras computed from it fell within 0.08 mm and 0.02 degrees of the stage's).
What differs:

- the bases face exactly +y (RoboDojo's fit: 0.017 degrees more), and the table top is at 0.768 (RoboDojo
  0.765), 1.30 m by 0.88 m (x -0.65 .. 0.65, y -0.29 .. 0.59); both are read per episode from the
  adapter's measurement of the stage (:func:`rig_for`);
- one step is one control row, 1/30 s (RoboDojo's action is 0.04 s);
- the gripper reading is the finger's own position, not the command: the runner reads joint7 (0 .. 0.044
  m) as ``(position + 0.01) / 0.054``, so a hand closed on nothing reads 0.185, and it moves the finger
  target at most 20 % of the 0.054 m scale per physics tick toward the command (``robot/profile.json``
  of the runner).  The gap between the pads is RoboDojo's free-gap estimate, ~0.108 r - 0.0193.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from ... import world as W
from ...motion.ik import Speed
from ...motion.rig import ROBODOJO, GripperModel, Rig
from . import protocol as P

#: a hand closed on nothing reads this (joint7 at 0)
CLOSED_READING = 0.01 / 0.054
#: the pads' gap when fully open (m)
OPEN_GAP_M = W.FREE_GAP_PER_UNIT + W.FREE_GAP_AT_ZERO


def finger_gap(reading: float, squeezing: bool) -> float:
    """Metres between the pads for a reading (the fingers' own position, squeezing or not)."""
    return max(0.0, W.FREE_GAP_AT_ZERO + W.FREE_GAP_PER_UNIT * float(reading))


TABLE_Z = 0.768
TABLE_X = (-0.65, 0.65)
TABLE_Y = (-0.29, 0.59)

MIND2ACT = dataclasses.replace(
    ROBODOJO,
    name="mind2act",
    bases={"left": ((-0.30, -0.45, 0.765), math.pi / 2), "right": ((0.30, -0.45, 0.765), math.pi / 2)},
    table_z=TABLE_Z,
    table_x=TABLE_X,
    table_y=TABLE_Y,
    # closed on nothing it reads 0.185; a reading this close to fully open after a close: the fingers did not move
    gripper=GripperModel(gap=finger_gap, closed=CLOSED_READING + 0.01, jammed=0.97, leads=False,
                         open_gap_m=OPEN_GAP_M),
    step_s=P.ROW_S,
)


def _heading(wxyz) -> float:
    """The rotation about world z of a mount's quaternion (refused when it is tilted)."""
    w, x, y, z = (float(v) for v in wxyz)
    if abs(x) > 1e-3 or abs(y) > 1e-3:
        raise ValueError(f"the arm's mount is tilted (wxyz {wxyz}); HexaShell's arms stand upright")
    return 2.0 * math.atan2(z, w)


def rig_for(station: dict | None) -> Rig:
    """The rig of an episode, from the adapter's measurement of its stage (the module's defaults where it has
    none: E1's station has no table top)."""
    if not station:
        return MIND2ACT
    bases = dict(MIND2ACT.bases)
    for arm, mount in (station.get("bases") or {}).items():
        if arm in bases:
            offset = np.asarray(mount.get("body1_offset") or (0.0, 0.0, 0.0), float)
            if np.linalg.norm(offset) > 1e-6:
                raise ValueError(f"{arm} base: the base link is off its joint by {offset.tolist()}")
            bases[arm] = (tuple(round(float(v), 6) for v in mount["xyz"]), _heading(mount["wxyz"]))
    table = station.get("table") or {}
    rig = dataclasses.replace(MIND2ACT, bases=bases)
    if table.get("top_z") is not None:
        lo, hi = table["min"], table["max"]
        rig = rig.on_table(float(table["top_z"]), x=(float(lo[0]), float(hi[0])), y=(float(lo[1]), float(hi[1])))
    return rig


#: how far off the table top's edges a spot may lie before it is warned of (as in RoboTwin and LIBERO-Pro 2)
TABLE_MARGIN = 0.05


def table_area(rig: Rig) -> tuple:
    """The episode's table area with the margin, ((x0, x1), (y0, y1)): spots off it are warned of."""
    (x0, x1), (y0, y1) = rig.table_x, rig.table_y
    return (x0 - TABLE_MARGIN, x1 + TABLE_MARGIN), (y0 - TABLE_MARGIN, y1 + TABLE_MARGIN)


def row_speed(speed: Speed) -> Speed:
    """A motion speed of RoboDojo's (per 0.04 s action) per Mind2Act row (1/30 s), at the same speed in metres
    and radians per second: the driver's limits per step were set on RoboDojo's arm, which this one is."""
    k = P.ROW_S / W.SECONDS_PER_ACTION
    return dataclasses.replace(speed, line_m=speed.line_m * k, line_rad=speed.line_rad * k,
                               cruise_m=speed.cruise_m * k, cruise_rad=speed.cruise_rad * k,
                               joint=speed.joint * k, joint_cruise=speed.joint_cruise * k,
                               fine_m=speed.fine_m * k, fine_rad=speed.fine_rad * k)
