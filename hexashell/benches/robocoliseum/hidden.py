"""Sides of a measured Thing that no camera saw past because an arm or the picture's edge was in the way.

The depth measurement (:class:`hexashell.vision.rgbd.DepthScene`) measures the surfaces the cameras see: where an
arm covers one end of an object in every picture that shows it, or the object runs out of the picture, the Thing
comes out short on that side, and nothing said so (board_dexmanip.md: a hand at its start pose covered part of
the scissors in the head picture; measured from the head alone they read about 1/8 short).  RoboDojo's
measurement says so (:meth:`hexashell.vision.scene.Scene._hidden`); this is the same check on the same pieces of
:mod:`hexashell.vision.hull`: each outline, with the robot's pixels of its picture, as a ``Sight``, the Thing's box
as a ``Shape``, and ``hidden_reach`` for how far past each side no camera's view gets through.

What is done with what it finds is a switch, the environment's ``HEXASHELL_PARTLY_HIDDEN`` (:func:`mode`, read at each
measurement): "show" adds the warning to the Thing's, "log" only logs it (the default), "off" skips the check (until a
batch has told how often it comes on each board, and what the model does with it, it is not shown).  The warning
gives the readings only, no advice - how far each side may reach, what was in front of it (an arm, a hand in front of
its own wrist camera, the robot, the picture's edge), that center and size may be off (advice such as "move the left
arm out of the way" would tell a hand at the object, or hovering over it to measure it again as the prompts ask, to
go away).  Nor is a side shown that an arm hides whose hand is at the Thing - a hand point within ``NEAR_HAND_M`` of
its box (the contact rule), whatever hid that side in the other pictures: the log keeps it, with that distance.

Two things differ, both because the box is measured from depth points instead of fitted to the outlines (checked
on synthetic scenes):

- a robot pixel is in the way only where the robot is nearer the camera than the space checked past the object
  (the Thing's box widened by ``hull.REACH_MAX``), as the depth picture reads it: a hand standing beside a box or
  right behind it hides nothing of it (with the robot's pixels alone, a hand a centimetre beside a box 'hid'
  60 mm past that side);
- what blocks a camera's view is read in every slab of the hidden span, not only in the first: the box's sides
  lie a little inside the outline (its depth points stop short of the robot's pixels and of the outline's edge,
  and its extent is read at percentiles), and past its far side the points checked below its top lie behind its
  own top, so ``hidden_reach`` names the outline (the object itself) for a far side that a hand above it covers.

Only the robot and the picture's edge count - from one camera the far side of every object is hidden by the
object itself - and the warning only from ``HIDDEN_WARN`` on.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Callable

import cv2
import numpy as np

from ...robot import results as R
from ...vision import hull
from ...vision import scene as dojo_scene
from ...vision.rgbd import DepthView
from .mask import MARGIN_PX
from .obs import DEPTH_NOISE_SHARE

#: a side that no camera saw past this far (m) or more, for an arm or the picture's edge, gets the warning:
#: RoboDojo's HIDDEN_WARN (vision/scene.py), so the warning means the same on both benches
HIDDEN_WARN = 0.02
#: sides hidden at least this far (m) go into the log (RoboDojo's HIDDEN_NOTE, the threshold of its note); the
#: model is told of HIDDEN_WARN and up only
HIDDEN_LOG = 0.01
#: a camera's view through a slab of the checked points is blocked when at least this share of them is blind in
#: it (hull.hidden_reach's own rule for its first slab)
BLIND_SHARE = 0.5
#: the arm named as in the way covers at least this share of the blocked slab's pixels (RoboDojo's
#: Scene._arm_hiding)
ARM_SHARE = 0.3
#: a robot pixel is in the way when the depth picture puts the robot nearer the camera than where the pixel's ray
#: enters the checked space by FRONT_M, or by FRONT_NOISE deviations of the simulator's depth noise there (per
#: pixel, about uniform, a deviation of obs.DEPTH_NOISE_SHARE of the depth: 1.1 cm at the head camera's 0.7 m
#: to the table, at most 1.9 cm off), whichever is more
FRONT_M = 0.01
FRONT_NOISE = 2.0
#: the checked points' heights: from this far (m) above the box's bottom to this far below its top (as
#: hull.hidden_reach)
PROBE_INSET = 0.003
#: a measured Thing is in a hand that holds something when the hand's grasp point is this close (m) to the Thing's
#: box (box_gap): RoboDojo's HELD_GAP (vision/scene.py), whose measurement then checks no side of it
#: (Scene._support).  A Thing measured again by words, an outline or a pixel gets a new id, not the one the hand
#: carries
HELD_GAP = dojo_scene.HELD_GAP
#: a hand is at a measured Thing - touching it, closing on it, just above it - when one of its points (the grasp
#: point; a five-finger hand's fingertips, index finger's last link and palm; a gripper's tip: the hand points of
#: motion.RobotDriver._arm_points) is this close (m) to the Thing's box (box_gap): a side its arm hides is logged, not
#: shown.  The contact rule (synthetic scenes of a 10 x 6 x 4 cm box seen by the head
#: camera): the hands that touched the box or hovered 1-4 cm above it came 3-27 mm from the box as measured (it reads
#: short on the hidden side), those 6-10 cm above it 45 mm.  The rule takes a side as a whole: a side that such an arm
#: hides in one picture is not shown even where another picture's edge cuts it off as well - a side is hidden only
#: where every picture is blocked, so without that arm the one picture would have seen past it; a side
#: that only pictures' edges cut off is shown as before.  The log keeps each picture's
#: cause (``why``)
NEAR_HAND_M = 0.03
#: the switch (an environment variable, read at each measurement as odometry's DUMP_ENV is) and its values: what
#: measure() does with a partly hidden Thing (see the module's text); another value reads as DEFAULT_MODE
#: (with the default "log" the model sees nothing of this, so the prompts do not mention it; a run that uses
#: "show" should add to the ⚠ list of prompts/robocoliseum/04_seeing.md and 04_seeing.hands.md: `partly hidden` (the
#: robot or the picture's edge kept every camera from seeing past a side: the object may reach further there))
MODE_ENV = "HEXASHELL_PARTLY_HIDDEN"
MODES = ("show", "log", "off")
DEFAULT_MODE = "log"


def mode() -> str:
    """What measure() does with a partly hidden Thing: MODE_ENV's value if it is one of MODES, else DEFAULT_MODE."""
    value = os.environ.get(MODE_ENV, "").strip().lower()
    return value if value in MODES else DEFAULT_MODE


@dataclass
class Side:
    """One side of a measured Thing that no camera saw past, for an arm or the picture's edge."""

    name: str  # '+x (far)', '-x (near)', '+y (left)' or '-y (right)'
    reach: float  # how far (m) past the measured side the object may go on unseen
    why: dict[str, str] = field(default_factory=dict)  # camera -> 'robot' or 'edge'
    arms: dict[str, str] = field(default_factory=dict)  # camera -> the arm in the way there, where it is known
    # the nearest hand point of the arms in the way (of every arm, where a camera's robot pixels are not put down to
    # one) to the Thing's box (m; None: the picture's edge alone, or no hand points), and whether that is within
    # NEAR_HAND_M: the hand is at the Thing (:func:`near_hands`)
    near_m: float | None = None
    near: bool = False

    def reasons(self) -> list[str]:
        """What was in front of it, per camera: readings, no advice."""
        out = []
        for cam, why in self.why.items():
            if why != "robot":
                out.append(f"it runs past the edge of the {cam} picture")
                continue
            arm = self.arms.get(cam)
            if arm is None:
                out.append(f"the robot was in front of it in {cam}")
            elif cam == f"{arm}_wrist":
                # the hand's own fingers, which move with its camera
                out.append(f"the {arm} hand was in front of its own camera ({cam})")
            else:
                out.append(f"the {arm} arm was in front of it in {cam}")
        return out

    @property
    def shown(self) -> bool:
        """Whether the warning gives this side: hidden HIDDEN_WARN or more, and no hand of an arm in its way at the
        Thing."""
        return self.reach >= HIDDEN_WARN - 1e-9 and not self.near


def side_words(normal) -> str:
    """The name of the world direction nearest an outward xy direction (x forward, y the robot's left)."""
    x, y = float(normal[0]), float(normal[1])
    if abs(x) >= abs(y):
        return "+x (far)" if x > 0 else "-x (near)"
    return "+y (left)" if y > 0 else "-y (right)"


def shape_of(thing: R.Thing) -> hull.Shape | None:
    """The Thing's box as hull's Shape.  Its grip_yaw closes down-pointing fingers across the short side, at yaw 0
    along y (``rgbd.closing_yaw_robocasa``, the scene's): the long side runs along that yaw."""
    if not thing.found or thing.center_xyz is None or thing.size is None or thing.top is None or thing.on_z is None:
        return None
    turn = None if thing.round or thing.grip_yaw is None else (float(thing.grip_yaw) + 90.0) % 180.0 - 90.0
    return hull.Shape(views=list(thing.views), top=float(thing.top), bottom=float(thing.on_z),
                      center=tuple(float(v) for v in thing.center_xyz), size=tuple(float(v) for v in thing.size),
                      yaw=turn, round=turn is None)


def box_gap(thing: R.Thing, point) -> float | None:
    """How far (m) a point is from the Thing's box (0: in it; None: it has no box): turned as :func:`shape_of`
    turns it, from its bottom (on_z) to its top, a round one an upright cylinder (RoboDojo's _box_gap)."""
    shape = shape_of(thing)
    if shape is None:
        return None
    p = np.asarray(point, float).reshape(-1)
    dx, dy = float(p[0]) - shape.center[0], float(p[1]) - shape.center[1]
    if shape.round:
        across = [max(math.hypot(dx, dy) - 0.5 * shape.size[0], 0.0)]
    else:
        t = math.radians(shape.yaw or 0.0)
        u, v = dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t)
        across = [max(abs(u) - 0.5 * shape.size[0], 0.0), max(abs(v) - 0.5 * shape.size[1], 0.0)]
    return math.hypot(*across, max(shape.bottom - float(p[2]), float(p[2]) - shape.top, 0.0))


def _entry_depth(view: DepthView, ys: np.ndarray, xs: np.ndarray, shape: hull.Shape) -> np.ndarray:
    """Depth (m, along the optical axis) at which each pixel's ray enters the space checked past the object: its box
    widened by hull.REACH_MAX on every side (a round one's as a square), from its bottom to its top (inf: the ray
    misses it)."""
    cam = view.camera
    rays = cam.rays(np.stack([xs, ys], axis=1).astype(float))
    t = math.radians(shape.yaw or 0.0) if not shape.round else 0.0
    rot = np.array([[math.cos(t), -math.sin(t), 0.0], [math.sin(t), math.cos(t), 0.0], [0.0, 0.0, 1.0]])
    width = shape.size[0] if shape.round else shape.size[1]
    top = max(shape.top, shape.bottom + 2 * PROBE_INSET)
    lo = np.array([-0.5 * shape.size[0] - hull.REACH_MAX, -0.5 * width - hull.REACH_MAX, shape.bottom])
    hi = np.array([0.5 * shape.size[0] + hull.REACH_MAX, 0.5 * width + hull.REACH_MAX, top])
    middle = np.array([shape.center[0], shape.center[1], 0.0])
    origin = (cam.position - middle) @ rot  # in the box's frame
    local = rays @ rot
    local = np.where(np.abs(local) < 1e-12, 1e-12, local)
    t1 = (lo - origin) / local
    t2 = (hi - origin) / local
    near = np.minimum(t1, t2).max(axis=1)
    far = np.maximum(t1, t2).min(axis=1)
    enter = np.where((far >= near) & (far > 0), np.maximum(near, 0.0), np.inf)
    return enter * (rays @ cam.axis)


def robot_in_front(view: DepthView, shape: hull.Shape) -> np.ndarray:
    """The picture's robot pixels (bool H x W) where the depth picture puts the robot in front of the space checked
    past the object: those can hide it."""
    ys, xs = np.nonzero(view.robot & view.valid())
    out = np.zeros(view.robot.shape, bool)
    if not len(xs):
        return out
    enter = _entry_depth(view, ys, xs, shape)
    d = view.depth[ys, xs].astype(float)
    margin = np.maximum(FRONT_M, FRONT_NOISE * DEPTH_NOISE_SHARE * np.where(np.isfinite(enter), enter, 0.0))
    front = np.isfinite(enter) & (d < enter - margin)
    out[ys[front], xs[front]] = True
    return out


def _in_picture(camera, points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(x, y) pixels of the points, and which of them land in the picture in front of the camera."""
    px, depth = camera.project(points)
    ok = (depth > 0.02) & (px[:, 0] >= 0) & (px[:, 0] <= camera.width - 1) & (px[:, 1] >= 0) \
        & (px[:, 1] <= camera.height - 1)
    return px, depth, ok


def _blocked(sight: hull.Sight, h: hull.Hidden) -> tuple[str, np.ndarray] | None:
    """What first blocks a camera's view past a side (``h``, of hull.hidden_reach) within the span no camera sees
    through: ('robot' or 'edge', the points of that slab), or None (only the object itself and its outline).  The
    slabs are hidden_reach's: its first one's points (``h.points``), each next one REACH_STEP further out."""
    step = hull.REACH_STEP * np.array([h.normal[0], h.normal[1], 0.0])
    for k in range(int(round(h.reach / hull.REACH_STEP))):
        pts = h.points + k * step
        if np.mean(sight.look(pts) == hull.BLIND) >= BLIND_SHARE:
            _, _, seen = _in_picture(sight.camera, pts)
            return ("robot" if seen.mean() >= 0.5 else "edge"), pts
    return None


ArmMasks = Callable[[DepthView, tuple[int, int, int, int]], "dict[str, np.ndarray] | None"]


def _arm_over(view: DepthView, points: np.ndarray, arm_masks: ArmMasks) -> str | None:
    """The arm whose pixels cover most of these points' pixels (at least ARM_SHARE of them), if one does.  The
    arms' pixels are asked for about those pixels only (a whole picture's take 0.2-0.75 s)."""
    px, _, ok = _in_picture(view.camera, points)
    if not ok.any():
        return None
    xi, yi = np.round(px[ok, 0]).astype(int), np.round(px[ok, 1]).astype(int)
    h, w = view.depth.shape
    r = MARGIN_PX + hull.ROBOT_PAD_PX + 1  # robot pixels this close can cover them, widened as below
    masks = arm_masks(view, (max(int(xi.min()) - r, 0), max(int(yi.min()) - r, 0), min(int(xi.max()) + r + 1, w),
                             min(int(yi.max()) + r + 1, h)))
    best = None
    for arm, m in (masks or {}).items():
        # as wide as the Sight's blind pixels: the robot's, widened by hull.ROBOT_PAD_PX
        near = cv2.dilate(np.asarray(m, np.uint8), np.ones((2 * hull.ROBOT_PAD_PX + 1,) * 2, np.uint8)) > 0
        share = float(near[yi, xi].mean())
        if share >= ARM_SHARE and (best is None or share > best[1]):
            best = (arm, share)
    return None if best is None else best[0]


def hidden_sides(thing: R.Thing, views: dict[str, DepthView], *, arm_masks: ArmMasks | None = None) -> list[Side]:
    """The sides of a measured Thing that no camera saw past for an arm or the picture's edge, at least HIDDEN_LOG
    far, farthest first.  ``views``: the picture each of its outlines was drawn in (by camera); ``arm_masks(view,
    (x0, y0, x1, y1))``: that picture's robot pixels by arm within those columns and rows (None: not known - the
    side then says 'the robot')."""
    shape = shape_of(thing)
    cams = [c for c in thing.masks if c in views]
    if shape is None or not cams:
        return []
    sights = {c: hull.Sight(c, views[c].camera, np.asarray(thing.masks[c].pixels, bool),
                            robot_in_front(views[c], shape)) for c in cams}
    found: dict[str, Side] = {}
    for h in hull.hidden_reach(list(sights.values()), shape):
        if h.reach < HIDDEN_LOG - 1e-9:
            continue
        why, arms = {}, {}
        for cam, sight in sights.items():
            got = _blocked(sight, h)
            if got is None:
                continue
            why[cam], points = got
            if why[cam] == "robot" and h.reach >= HIDDEN_WARN - 1e-9 and arm_masks is not None:
                arm = _arm_over(views[cam], points, arm_masks)
                if arm is not None:
                    arms[cam] = arm
        if not why:
            continue
        name = side_words(h.normal)  # a round object's eight directions share the four names
        old = found.get(name)
        if old is None:
            found[name] = Side(name, h.reach, why, arms)
        else:
            old.reach = max(old.reach, h.reach)
            old.why = {**why, **old.why}
            old.arms = {**arms, **old.arms}
    return sorted(found.values(), key=lambda s: -s.reach)


def near_hands(sides: list[Side], thing: R.Thing, hands: dict[str, np.ndarray]) -> None:
    """The contact rule (:data:`NEAR_HAND_M`), on each side the robot hides in some picture: how near (m) the hand
    points of the arms in its way - every arm's, where a camera's robot pixels are not put down to an arm (an older
    picture's) - come to the Thing's box, and whether that is within NEAR_HAND_M (``hands``: per arm, its hand points
    in base_link).  A near side is near as a whole, also where another picture's edge cut it off as well; a side only
    pictures' edges hide keeps None and is not near."""
    for s in sides:
        arms: set[str] = set()
        for cam, why in s.why.items():
            if why == "robot":
                arm = s.arms.get(cam)
                arms |= set(hands) if arm is None else {arm}
        gaps = [box_gap(thing, p) for arm in sorted(arms) for p in np.asarray(hands.get(arm, ()), float).reshape(-1, 3)]
        gaps = [g for g in gaps if g is not None]
        s.near_m = min(gaps) if gaps else None
        s.near = s.near_m is not None and s.near_m <= NEAR_HAND_M + 1e-9


def warning(sides: list[Side]) -> str | None:
    """The warning for the sides shown (:attr:`Side.shown`; None: none is): how far each may reach, and what was in
    front of it - readings only, no advice."""
    shown = [s for s in sides if s.shown]
    if not shown:
        return None
    reach = "; up to ".join(f"{1000 * s.reach:.0f} mm further on its {s.name} side ({', '.join(s.reasons())})"
                            for s in shown)
    return f"partly hidden: may reach up to {reach}; center and size may be off"


def event(thing: R.Thing, sides: list[Side], text: str | None, how: str) -> dict:
    """The log's record of the sides found: ``mode`` (:func:`mode`), ``warned`` (the model was told: "show" and a
    warning), ``text`` (the warning "show" gives, also where it is not shown), and per side whether that warning gives
    it (``shown``) and how near the hands of the arms in its way came to the Thing (``near_mm``)."""
    return {"kind": "partly_hidden", "id": thing.id, "label": thing.label, "step": thing.step,
            "views": list(thing.views), "mode": how, "warned": how == "show" and text is not None, "text": text,
            "sides": [{"side": s.name, "reach_mm": round(1000 * s.reach), "why": dict(s.why), "arms": dict(s.arms),
                       "near_mm": None if s.near_m is None else round(1000 * s.near_m, 1), "shown": s.shown}
                      for s in sides]}
