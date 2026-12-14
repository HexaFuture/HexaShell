"""Depth from the pictures themselves (stereo), for a benchmark measured without a depth camera.

Two cameras that see the same surface give its distance.  The pictures are rectified (turned, from the
camera models, so that a surface point lies on the same row in both, the rows running along the line
between the cameras), OpenCV's semi-global block matching finds each pixel's partner on its row, and the
shift between the two (the disparity) gives the distance along the ray.  Each camera of the pair is
matched with the other as its partner, and a pixel keeps its depth only where the other camera's depth
picture puts the same surface point within a few centimetres (a wrong match in one picture rarely has
its counterpart in the other).  Plain surfaces without texture, small patches, surfaces only one camera
sees (past the edge of the other's view, or hidden from it by the robot) and see-through or mirror-like
ones mostly get none.  Rows of identical doors or drawers, and surfaces whose partner the robot hides, can
match one door over: such a match is consistent in both pictures, so the check does not catch it; with
the floor's height known, the many such matches that put a point under the floor are dropped.

RoboCasa's two agent-view cameras (left and right, 0.7 m apart behind the base, both looking at the
counter) are such a pair.  The wrist camera looks down from the hand at things a few decimetres away,
which the agent-view cameras see from a metre or more off and at another angle; block matching across
such different pictures does not work, so its depth is the points the pair measured, seen from the
wrist camera, where it sees them: a point is kept only where the wrist picture shows the colour the
point has in its own camera (else something nearer hides it from the wrist, or the match was wrong).
The robot's own pixels, drawn from its joint readings and its model, take no account of what of the scene
hides the robot (from the hand, the counter hides the base below it): a wrist pixel drawn as the robot is
the scene's where the pair's point there lies well in front of the robot part drawn at it.

Cameras are :class:`.cameras.Camera` models (looking along -z, +y up the picture); depths are metres
along a camera's optical axis, as a depth camera would give them, NaN where there is none.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .cameras import Camera

#: distances (m, along the pair's common forward axis) a match may give; beyond them a pixel has no depth
NEAR_M, FAR_M = 0.5, 4.0
#: block matching (on colour): block size (pixels), smoothness penalties per channel and block pixel, the lead
#: the best match needs over the second best (%), the disparity mismatch (pixels) OpenCV's own check from
#: the other picture allows, and speckles (connected patches up to SPECKLE_SIZE pixels whose disparity jumps
#: from what is around them by more than SPECKLE_RANGE) that are dropped.
BLOCK = 5
P1_PER, P2_PER = 4, 64
UNIQUENESS = 15
LR_MAX_DIFF = 1
SPECKLE_SIZE, SPECKLE_RANGE = 400, 1
#: a match within this many pixels (across) of a hidden pixel of the other picture does not count
HIDDEN_GROW = 3
#: a match within this many pixels of the end of the searched disparities is where the search stopped, not
#: a match
EDGE_DISP = 1.0
#: the two cameras' depths of one surface point agree within AGREE_M (m) + AGREE_REL of its distance
AGREE_M, AGREE_REL = 0.005, 0.02
#: the rectified pictures: a margin (pixels), and at most this many times the original width or height
PAD = 4
MAX_GROW = 1.8
#: points carried into another camera: each covers at least one pixel there, and up to SPLAT_MAX pixels
#: across when one pixel of its own camera covers more there (a close wrist camera).  Where the points of a
#: near surface leave gaps, points behind it (hidden from that camera) would show through: a pixel whose
#: point lies more than SEE_THROUGH_M + SEE_THROUGH_REL of its distance behind the nearest point within
#: SPLAT_MAX pixels of it is dropped.
SPLAT_MAX = 4
SEE_THROUGH_M, SEE_THROUGH_REL = 0.01, 0.08
#: a carried point counts only where the other camera's picture, at the point's pixel, has its colour within
#: this much (largest difference of the three 0-255 channels)
COLOUR_TOL = 30
#: with the floor's height given, a matched point more than this far under it is a wrong match and dropped
FLOOR_MARGIN_M = 0.05
#: a carried camera's pixel drawn as the robot shows the scene where the pair's point there lies more than
#: SCENE_AHEAD_M + SCENE_AHEAD_REL of the drawn part's nearest depth in front of that part
SCENE_AHEAD_M, SCENE_AHEAD_REL = 0.03, 0.05


def _cv_rotation(camera: Camera) -> np.ndarray:
    """Camera-to-world rotation in OpenCV's convention (x right, y down the picture, z forward)."""
    return np.asarray(camera.pose, float)[:3, :3] @ np.diag([1.0, -1.0, -1.0])


def _intrinsics(camera: Camera) -> np.ndarray:
    return np.array([[camera.fx, 0.0, camera.cx], [0.0, camera.fy, camera.cy], [0.0, 0.0, 1.0]])


@dataclass
class Rectification:
    """A pair of cameras turned to look the same way, the row direction from ``ref`` toward ``other``.
    ``extent_*``: (x/z min, x/z max, y/z min, y/z max) of a camera's picture in the turned frame."""

    rot: np.ndarray  # world -> rectified (rows: x along the baseline, y down, z forward)
    focal: float
    base: float  # m between the cameras
    extent_ref: tuple[float, float, float, float]
    extent_other: tuple[float, float, float, float]


def _border(camera: Camera, n: int = 24) -> np.ndarray:
    w, h = camera.width, camera.height
    t = np.linspace(0.0, 1.0, n)
    xs = np.concatenate([t * (w - 1), np.full(n, w - 1.0), (1 - t) * (w - 1), np.zeros(n)])
    ys = np.concatenate([np.zeros(n), t * (h - 1), np.full(n, h - 1.0), (1 - t) * (h - 1)])
    return np.stack([xs, ys], axis=1)


def _normalized(rot: np.ndarray, camera: Camera, pixels: np.ndarray) -> np.ndarray:
    """Rectified normalized coordinates (x/z, y/z) of a camera's pixels' rays, NaN behind."""
    k_inv = np.linalg.inv(_intrinsics(camera))
    rays = np.concatenate([pixels, np.ones((len(pixels), 1))], axis=1) @ k_inv.T
    n = rays @ (rot @ _cv_rotation(camera)).T
    out = np.full((len(pixels), 2), np.nan)
    ok = n[:, 2] > 1e-6
    out[ok] = n[ok, :2] / n[ok, 2:3]
    return out


def rectify(ref: Camera, other: Camera) -> Rectification | None:
    """The rectification of two cameras, or None when they are too close together or look too far apart."""
    b = np.asarray(other.position, float) - np.asarray(ref.position, float)
    base = float(np.linalg.norm(b))
    if base < 0.05:
        return None
    x = b / base
    fwd = _cv_rotation(ref)[:, 2] + _cv_rotation(other)[:, 2]
    z = fwd - float(fwd @ x) * x
    if float(np.linalg.norm(z)) < 1e-3:
        return None
    z /= float(np.linalg.norm(z))
    rot = np.stack([x, np.cross(z, x), z])
    focal = float(min(ref.fx, other.fx))
    ext = []
    for cam in (ref, other):
        q = _normalized(rot, cam, _border(cam))
        if np.isnan(q).any():
            return None  # part of the picture looks backward in the turned frame
        e = (float(q[:, 0].min()), float(q[:, 0].max()), float(q[:, 1].min()), float(q[:, 1].max()))
        if (e[1] - e[0]) * focal > MAX_GROW * cam.width or (e[3] - e[2]) * focal > MAX_GROW * cam.height:
            return None
        ext.append(e)
    return Rectification(rot=rot, focal=focal, base=base, extent_ref=ext[0], extent_other=ext[1])


def _maps(r: Rectification, camera: Camera, cx: float, cy: float, size: tuple[int, int]):
    """cv2.remap maps of a rectified picture (principal point cx, cy) from ``camera``'s picture."""
    w, h = size
    us, vs = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    rays = np.stack([(us - cx) / r.focal, (vs - cy) / r.focal, np.ones_like(us)], axis=-1)
    d = rays @ (r.rot @ _cv_rotation(camera))  # rectified -> camera: (R_cv^T rot^T ray)^T = ray^T rot R_cv
    zc = np.where(d[..., 2] > 1e-6, d[..., 2], np.nan)
    mx = (camera.fx * d[..., 0] / zc + camera.cx).astype(np.float32)
    my = (camera.fy * d[..., 1] / zc + camera.cy).astype(np.float32)
    mx[~np.isfinite(mx)] = -1e4
    my[~np.isfinite(my)] = -1e4
    return mx, my


def _matcher(num_disp: int) -> "cv2.StereoSGBM":
    area = 3 * BLOCK * BLOCK
    return cv2.StereoSGBM_create(minDisparity=0, numDisparities=num_disp, blockSize=BLOCK,
                                 P1=P1_PER * area, P2=P2_PER * area, disp12MaxDiff=LR_MAX_DIFF,
                                 uniquenessRatio=UNIQUENESS, speckleWindowSize=SPECKLE_SIZE,
                                 speckleRange=SPECKLE_RANGE, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def pair_depth(ref_image: np.ndarray, ref: Camera, other_image: np.ndarray, other: Camera, *,
               other_hidden: np.ndarray | None = None, near: float | None = None,
               far: float | None = None) -> np.ndarray | None:
    """Depth (m along ``ref``'s optical axis, float32, NaN where none) of ``ref``'s pixels, from matching its
    picture with ``other``'s; None when the two cameras cannot be paired.  ``other_hidden``: pixels of the
    other picture that cannot be a match (the robot, which hides what is behind it from one camera only)."""
    near = NEAR_M if near is None else near
    far = FAR_M if far is None else far
    r = rectify(ref, other)
    if r is None:
        return None
    fb = r.focal * r.base
    # disparity d = u_ref - u_other = fb / Z - fb / far: 0 at the far limit, num at the near one.  OpenCV gives
    # none for the first num columns, so ref's picture starts after them.
    num = int(math.ceil((fb / near - fb / far) / 16.0)) * 16
    a0, a1, b0, b1 = r.extent_ref
    c0, c1, e0, e1 = r.extent_other
    w = num + int(math.ceil((a1 - a0) * r.focal)) + 2 * PAD
    v0, v1 = min(b0, e0), max(b1, e1)
    h = int(math.ceil((v1 - v0) * r.focal)) + 2 * PAD
    cx_ref = num + PAD - a0 * r.focal
    cx_other = cx_ref + fb / far
    cy = PAD - v0 * r.focal
    maps_ref = _maps(r, ref, cx_ref, cy, (w, h))
    maps_other = _maps(r, other, cx_other, cy, (w, h))
    img_ref = cv2.remap(np.ascontiguousarray(ref_image), *maps_ref, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    img_oth = cv2.remap(np.ascontiguousarray(other_image), *maps_other, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    # SGBM's 3-way mode sweeps the rows one way only, and on surfaces whose disparity changes from row to row
    # (a counter or a floor seen at a slant) it lags by a fraction of a pixel in that direction; swept with
    # the rows running up the world it does not, so a picture whose rows run down (r.rot[1] = the row
    # direction) is matched upside down.
    if r.rot[1][2] < 0:
        disp = _matcher(num).compute(np.ascontiguousarray(img_ref[::-1]), np.ascontiguousarray(img_oth[::-1]))[::-1]
    else:
        disp = _matcher(num).compute(img_ref, img_oth)
    disp = disp.astype(np.float32) / 16.0
    disp[(disp < EDGE_DISP) | (disp > num - 1 - EDGE_DISP)] = np.nan
    # the match must land inside the other picture (with the block's half width to spare)
    cover = cv2.remap(np.full(other_image.shape[:2], 255, np.uint8), *maps_other, cv2.INTER_NEAREST,
                      borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    cover = cv2.erode(cover, np.ones((BLOCK, BLOCK), np.uint8))
    if other_hidden is not None:
        hidden = cv2.remap(np.asarray(other_hidden, np.uint8) * 255, *maps_other, cv2.INTER_NEAREST,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        cover[cv2.dilate(hidden, np.ones((HIDDEN_GROW, HIDDEN_GROW), np.uint8)) > 0] = 0
    cover = cover > 0
    # each original pixel of ref: where it lands in the rectified picture, and the disparity there
    hh, ww = ref.height, ref.width
    xs, ys = np.meshgrid(np.arange(ww, dtype=np.float64), np.arange(hh, dtype=np.float64))
    q = _normalized(r.rot, ref, np.stack([xs.ravel(), ys.ravel()], axis=1))
    u = q[:, 0] * r.focal + cx_ref
    v = q[:, 1] * r.focal + cy
    ui, vi = np.rint(u), np.rint(v)
    inside = np.isfinite(u) & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    d = np.full(len(u), np.nan)
    d[inside] = disp[vi[inside].astype(int), ui[inside].astype(int)]
    um = np.rint(u - d)
    ok = np.isfinite(um) & (um >= 0) & (um < w)
    hit = np.zeros(len(u), bool)
    hit[ok] = cover[vi[ok].astype(int), um[ok].astype(int)]
    d[~hit] = np.nan
    z_rect = fb / (d + fb / far)
    pts = np.stack([q[:, 0] * z_rect, q[:, 1] * z_rect, z_rect], axis=1)
    depth = pts @ (r.rot @ _cv_rotation(ref)[:, 2])  # along ref's own optical axis
    depth[~np.isfinite(depth) | (depth <= 0)] = np.nan
    return depth.reshape(hh, ww).astype(np.float32)


def back_project(camera: Camera, depth: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """World points (N, 3) of a depth picture's valid pixels, and the pixel footprint there (m per pixel)."""
    ys, xs = np.nonzero(np.isfinite(depth))
    d = depth[ys, xs].astype(float)
    local = np.stack([(xs - camera.cx) / camera.fx * d, -(ys - camera.cy) / camera.fy * d, -d], axis=1)
    pts = local @ np.asarray(camera.pose, float)[:3, :3].T + np.asarray(camera.pose, float)[:3, 3]
    return pts, d / camera.fx


def splat(camera: Camera, points: np.ndarray, footprint: np.ndarray, *, colours: np.ndarray | None = None,
          image: np.ndarray | None = None) -> np.ndarray:
    """Depth picture of ``camera`` made from world points (the nearest point at each pixel), each point
    spread over the pixels its own footprint covers there (at most SPLAT_MAX across).  With ``colours``
    (N, 3: each point's colour in its own camera) and ``image`` (``camera``'s picture), a point counts only
    where the picture at its pixel has its colour within COLOUR_TOL: elsewhere ``camera`` sees something
    else there (a nearer surface hides the point from it, or the point is a wrong match)."""
    h, w = camera.height, camera.width
    out = np.full((h, w), np.inf)
    if not len(points):
        return np.full((h, w), np.nan, np.float32)
    pose = np.asarray(camera.pose, float)
    local = (points - pose[:3, 3]) @ pose[:3, :3]
    z = -local[:, 2]
    ok = z > 1e-3
    local, z, fp = local[ok], z[ok], footprint[ok]
    x = camera.fx * local[:, 0] / z + camera.cx
    y = -camera.fy * local[:, 1] / z + camera.cy
    if colours is not None and image is not None:
        xi, yi = np.rint(x).astype(int), np.rint(y).astype(int)
        inside = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
        same = np.zeros(len(z), bool)
        seen = np.asarray(image)[yi[inside], xi[inside], :3].astype(np.int16)
        own = np.asarray(colours)[ok][inside, :3].astype(np.int16)
        same[inside] = np.abs(seen - own).max(axis=1) <= COLOUR_TOL
        x, y, z, fp = x[same], y[same], z[same], fp[same]
    across = np.clip(np.ceil(fp * camera.fx / z), 1, SPLAT_MAX).astype(int)
    for size in np.unique(across):
        sel = across == size
        r0 = -(size // 2)
        for dy in range(r0, r0 + size):
            for dx in range(r0, r0 + size):
                xi = np.rint(x[sel] + dx).astype(int)
                yi = np.rint(y[sel] + dy).astype(int)
                inside = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
                np.minimum.at(out, (yi[inside], xi[inside]), z[sel][inside])
    k = 2 * SPLAT_MAX + 1
    nearest = cv2.erode(out.astype(np.float32), np.ones((k, k), np.uint8), borderType=cv2.BORDER_REPLICATE)
    out[out > nearest * (1.0 + SEE_THROUGH_REL) + SEE_THROUGH_M] = np.inf
    out[~np.isfinite(out)] = np.nan
    return out.astype(np.float32)


def _seen_from(points: np.ndarray, camera: Camera) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pixel (x, y) and depth along the axis of world points in ``camera`` (NaN behind it)."""
    pose = np.asarray(camera.pose, float)
    local = (points - pose[:3, 3]) @ pose[:3, :3]
    z = -local[:, 2]
    z = np.where(z > 1e-6, z, np.nan)
    return camera.fx * local[:, 0] / z + camera.cx, -camera.fy * local[:, 1] / z + camera.cy, z


def cross_checked(depth: np.ndarray, camera: Camera, other_depth: np.ndarray, other: Camera) -> np.ndarray:
    """``depth`` where the other camera's depth picture puts the same surface point within AGREE_M +
    AGREE_REL of its distance (each picture was matched with the other as its partner, so a wrong match in
    one rarely has its counterpart in the other); NaN elsewhere."""
    out = np.full(depth.shape, np.nan, np.float32)
    ys, xs = np.nonzero(np.isfinite(depth))
    if not len(xs):
        return out
    pts, _ = back_project(camera, depth)
    u, v, z = _seen_from(pts, other)
    ui, vi = np.rint(u), np.rint(v)
    inside = np.isfinite(z) & (ui >= 0) & (ui < other.width) & (vi >= 0) & (vi < other.height)
    theirs = np.full(len(z), np.nan)
    theirs[inside] = other_depth[vi[inside].astype(int), ui[inside].astype(int)]
    agree = np.abs(theirs - z) <= AGREE_M + AGREE_REL * z
    out[ys[agree], xs[agree]] = depth[ys[agree], xs[agree]]
    return out


def above(depth: np.ndarray, camera: Camera, z_min: float) -> np.ndarray:
    """``depth`` without the pixels whose world point lies below height ``z_min``."""
    out = np.array(depth, np.float32, copy=True)
    ys, xs = np.nonzero(np.isfinite(out))
    if len(xs):
        pts, _ = back_project(camera, out)
        low = pts[:, 2] < z_min
        out[ys[low], xs[low]] = np.nan
    return out


def scene_in_front(depth: np.ndarray, nearest: np.ndarray) -> np.ndarray:
    """Bool: the pixels where ``depth`` (carried points) lies more than SCENE_AHEAD_M + SCENE_AHEAD_REL of
    ``nearest`` (the depth of the nearest point of the robot part drawn there; inf where none) in front of it."""
    nearest = np.asarray(nearest, np.float32)
    ahead = SCENE_AHEAD_M + SCENE_AHEAD_REL * nearest
    with np.errstate(invalid="ignore"):
        return np.isfinite(depth) & np.isfinite(nearest) & (depth < nearest - ahead)


def estimate(images: dict[str, np.ndarray], cameras: dict[str, Camera], pair: tuple[str, str],
             carried: tuple[str, ...] = (), hidden: dict[str, np.ndarray] | None = None,
             floor: float | None = None,
             hidden_nearest: dict[str, np.ndarray] | None = None) -> dict[str, np.ndarray]:
    """Depth pictures (m along each camera's axis, float32, NaN where none) from the pictures alone: each
    camera of ``pair`` matched with the other, the two kept where they agree (:func:`cross_checked`) and,
    with the ``floor``'s height (world z) given, not more than FLOOR_MARGIN_M under it; each camera of
    ``carried`` gets the pair's points it sees (:func:`splat` with their colours).  ``hidden``: camera ->
    pixels that cannot be a match (the robot); a carried camera has no depth on its own hidden pixels.
    ``hidden_nearest``: camera -> the depth of the robot part drawn at each hidden pixel (inf elsewhere); a
    carried camera's hidden pixel where the pair's point lies well in front of that (:func:`scene_in_front`)
    shows the scene: it keeps its depth and leaves ``hidden[cam]`` (the dict is updated)."""
    a, b = pair
    hidden = hidden or {}
    if a not in images or b not in images:
        return {}
    da = pair_depth(images[a], cameras[a], images[b], cameras[b], other_hidden=hidden.get(b))
    db = pair_depth(images[b], cameras[b], images[a], cameras[a], other_hidden=hidden.get(a))
    if da is None or db is None:
        return {}
    out = {a: cross_checked(da, cameras[a], db, cameras[b]), b: cross_checked(db, cameras[b], da, cameras[a])}
    if floor is not None:
        out = {c: above(out[c], cameras[c], floor - FLOOR_MARGIN_M) for c in pair}
    pts, fps, cols = [], [], []
    for c in pair:
        p, fp = back_project(cameras[c], out[c])
        ys, xs = np.nonzero(np.isfinite(out[c]))
        pts.append(p)
        fps.append(fp)
        cols.append(np.asarray(images[c])[ys, xs, :3])
    for cam in carried:
        if cam in cameras:
            depth = splat(cameras[cam], np.concatenate(pts), np.concatenate(fps), colours=np.concatenate(cols),
                          image=images.get(cam))
            if hidden.get(cam) is not None:
                mask = np.asarray(hidden[cam], bool)
                if hidden_nearest and hidden_nearest.get(cam) is not None:
                    mask = mask & ~scene_in_front(depth, hidden_nearest[cam])
                    hidden[cam] = mask
                depth[mask] = np.nan
            out[cam] = depth
    return out
