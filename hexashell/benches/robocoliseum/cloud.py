"""robot.points: the world points of a region of one camera's depth picture in one call.

Without it the model rebuilt point clouds itself with thousands to tens of thousands of ``to_world`` calls in one
cell (a table's height under an object, the top of a stack, the rim of a pot).  The points are the depth
picture's own readings, as ``to_world`` reads them pixel by pixel; no smoothing.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ...errors import Refused
from ...robot import results as R

#: the most points one call returns: a finer step over a bigger region is coarsened to stay under it
POINTS_MAX = 20000
STEP_DEFAULT = 4


@dataclass
class Points:
    """World points (metres) of one camera's depth pixels in a region: ``xyz`` (N, 3), ``px`` (N, 2) as (x, y)."""

    cam: str
    region: str
    step: int
    xyz: np.ndarray = field(repr=False)
    px: np.ndarray = field(repr=False)
    no_depth: int = 0
    robot: int = 0
    notes: list[str] = field(default_factory=list)

    def __len__(self) -> int:
        return int(len(self.xyz))

    def __repr__(self) -> str:
        left = [f"{n} {what}" for n, what in ((self.no_depth, "without depth"), (self.robot, "on the robot")) if n]
        head = (f"Points {self.cam}: {len(self)} world points from {self.region}, every {_nth(self.step)}pixel"
                + (f" ({' and '.join(left)} left out)" if left else ""))
        if len(self):
            lo, hi = self.xyz.min(axis=0), self.xyz.max(axis=0)
            head += (f": x {lo[0]:.3f}..{hi[0]:.3f}, y {lo[1]:.3f}..{hi[1]:.3f}, z {lo[2]:.3f}..{hi[2]:.3f} "
                     f"(median z {float(np.median(self.xyz[:, 2])):.3f})")
        lines = [head + ". .xyz (N, 3) in metres, .px (N, 2) the pixels (x, y)"]
        lines += [f"  note: {n}" for n in self.notes]
        return "\n".join(lines)

    __str__ = __repr__


def _nth(n: int) -> str:
    """'' for 1 (every pixel), '2nd ', '3rd ', '4th ' ..."""
    if n == 1:
        return ""
    return f"{n}" + {1: "st", 2: "nd", 3: "rd"}.get(n % 10 if n % 100 not in (11, 12, 13) else 0, "th") + " "


def region_mask(region, cam: str, shape: tuple[int, int]) -> tuple[np.ndarray, str]:
    """The pixels of ``region`` in a picture of ``shape`` (H, W): a box (x0, y0, x1, y1) inclusive, a Mask or a
    Thing (its outline in ``cam``), or a bool array of the picture's size; and how to name it."""
    h, w = shape
    if isinstance(region, R.Thing):
        masks = region.masks or {}
        if cam not in masks:
            seen = ", ".join(sorted(masks)) or "none"
            raise Refused(f"points({cam!r}, thing): that Thing has no outline in the {cam} picture (it has: {seen})")
        region = masks[cam]
    if isinstance(region, R.Mask):
        if region.cam != cam:
            raise Refused(f"points({cam!r}, mask): that Mask is of the {region.cam} picture")
        pixels = np.asarray(region.pixels, bool)
        if pixels.shape != (h, w):
            raise Refused("points(cam, mask): that Mask is of an older picture of another size")
        return pixels, f"Mask#{region.id} '{region.label}'"
    arr = np.asarray(region)
    if arr.ndim == 2:
        if arr.shape != (h, w):
            raise Refused(f"points(cam, mask): a mask is a bool array of the picture's size ({h}, {w})")
        return arr.astype(bool), "the mask"
    try:
        x0, y0, x1, y1 = (int(round(float(v))) for v in np.asarray(region, float).reshape(4))
    except (TypeError, ValueError):
        raise Refused("points(cam, region): region is a box (x0, y0, x1, y1) in pixels, a Mask, a Thing or a bool "
                      "array of the picture's size") from None
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    if x1 < 0 or y1 < 0 or x0 >= w or y0 >= h:
        raise Refused(f"points(cam, box): the box ({x0}, {y0})-({x1}, {y1}) lies off the {w}x{h} picture")
    x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w - 1), min(y1, h - 1)
    m = np.zeros((h, w), bool)
    m[y0:y1 + 1, x0:x1 + 1] = True
    return m, f"the box ({x0}, {y0})-({x1}, {y1})"


def points_of(view, region, *, step=STEP_DEFAULT, robot_too: bool = False) -> Points:
    """The world points of ``view``'s (a :class:`hexashell.vision.rgbd.DepthView`) depth pixels in ``region``, every
    ``step``-th pixel across and down; pixels without depth (and, unless ``robot_too``, the robot's own) left out."""
    try:
        step = int(step)
    except (TypeError, ValueError):
        raise Refused("points(..., step=): a whole number of pixels, 1 or more") from None
    if step < 1:
        raise Refused("points(..., step=): a whole number of pixels, 1 or more")
    mask, name = region_mask(region, view.cam, view.depth.shape)
    notes = []
    asked = step
    grid = np.zeros_like(mask)
    while True:
        grid[:] = False
        grid[::step, ::step] = True
        if np.count_nonzero(mask & grid) <= POINTS_MAX:
            break
        step += 1
    if step != asked:
        notes.append(f"every {_nth(asked)}pixel would be more than {POINTS_MAX} points: read every {_nth(step)}pixel")
    picked = mask & grid
    valid = view.valid()
    robot = picked & valid & view.robot if not robot_too else np.zeros_like(picked)
    keep = picked & valid & ~robot
    ys, xs = np.nonzero(keep)
    xyz = (view.back_project(xs.astype(float), ys.astype(float), view.depth[ys, xs].astype(float))
           if len(xs) else np.zeros((0, 3)))
    if not np.count_nonzero(picked):
        notes.append("no pixel of the region falls on the grid: a smaller step reads it")
    return Points(cam=view.cam, region=name, step=step, xyz=np.round(xyz, 4), px=np.stack([xs, ys], axis=1),
                  no_depth=int(np.count_nonzero(picked & ~valid)), robot=int(np.count_nonzero(robot)), notes=notes)
