"""robot.points: the world points of a region of one depth picture in one call."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hexashell.benches.robocoliseum import cloud  # noqa: E402
from hexashell.errors import Refused  # noqa: E402
from hexashell.robot import results as R  # noqa: E402
from hexashell.vision.cameras import Camera  # noqa: E402
from hexashell.vision.rgbd import DepthView  # noqa: E402


def _view(h=120, w=160):
    """A camera 1.5 m up looking straight down at a table at z 0.8, a 10 cm block (top z 0.9) in the middle of the
    picture, the robot's own pixels along the left edge and no depth along the bottom rows."""
    pose = np.eye(4)
    pose[:3, 3] = (0.5, 0.0, 1.5)
    cam = Camera("head", 100.0, pose, w, h)
    depth = np.full((h, w), 0.7, np.float32)
    depth[50:70, 70:90] = 0.6
    depth[-5:, :] = 0.0
    robot = np.zeros((h, w), bool)
    robot[:, :10] = True
    return DepthView(cam="head", image=np.zeros((h, w, 3), np.uint8), depth=depth, camera=cam, robot=robot)


def test_points_of_a_box_are_the_depth_readings_back_projected():
    view = _view()
    pts = cloud.points_of(view, (60, 40, 99, 79), step=2)
    assert len(pts) == 20 * 20 and pts.xyz.shape == (400, 3) and pts.px.shape == (400, 2)
    top = (pts.px[:, 0] >= 70) & (pts.px[:, 0] < 90) & (pts.px[:, 1] >= 50) & (pts.px[:, 1] < 70)
    assert np.allclose(pts.xyz[top, 2], 0.9, atol=1e-4) and np.allclose(pts.xyz[~top, 2], 0.8, atol=1e-4)
    # each point is what to_world reads at its pixel, without the window
    x, y = pts.px[0]
    assert np.allclose(pts.xyz[0], view.back_project(np.array([float(x)]), np.array([float(y)]),
                                                     np.array([float(view.depth[y, x])]))[0], atol=1e-4)
    text = str(pts)
    assert text.startswith("Points head: 400 world points from the box (60, 40)-(99, 79), every 2nd pixel: ")
    assert "z 0.800..0.900" in text and ".xyz (N, 3)" in text


def test_points_leave_out_the_robot_and_pixels_without_depth_and_stay_under_the_cap(monkeypatch):
    view = _view()
    pts = cloud.points_of(view, (0, 100, 159, 119), step=1)
    assert pts.robot == 10 * 15 and pts.no_depth == 5 * 160
    assert len(pts) == 160 * 20 - pts.robot - pts.no_depth  # the robot's pixels without depth count as without depth
    assert "every pixel (800 without depth and 150 on the robot left out)" in str(pts)
    monkeypatch.setattr(cloud, "POINTS_MAX", 1000)
    big = cloud.points_of(view, (0, 0, 159, 119), step=1)
    assert big.step > 1 and np.count_nonzero(np.ones((120, 160))[::big.step, ::big.step]) <= 1000
    assert any("would be more than 1000 points" in n for n in big.notes)


def test_points_of_a_mask_or_a_thing_and_what_is_refused():
    view = _view()
    pixels = np.zeros((120, 160), bool)
    pixels[50:70, 70:90] = True
    mask = R.Mask(id=3, cam="head", label="block", score=0.9, pixels=pixels, box=(70, 50, 89, 69),
                  centroid=(79.5, 59.5), area=400)
    by_mask = cloud.points_of(view, mask, step=1)
    assert len(by_mask) == 400 and np.allclose(by_mask.xyz[:, 2], 0.9, atol=1e-4)
    assert "from Mask#3 'block'" in str(by_mask)
    thing = R.Thing(id=1, label="block", found=True, masks={"head": mask})
    assert len(cloud.points_of(view, thing, step=2)) == 100
    assert len(cloud.points_of(view, pixels, step=1)) == 400
    with pytest.raises(Refused, match="no outline in the head picture"):
        cloud.points_of(view, R.Thing(id=2, label="cup", found=True, masks={}))
    with pytest.raises(Refused, match="a box"):
        cloud.points_of(view, (1, 2, 3))
    with pytest.raises(Refused, match="off the 160x120 picture"):
        cloud.points_of(view, (200, 10, 300, 50))
    with pytest.raises(Refused, match="step="):
        cloud.points_of(view, (0, 0, 10, 10), step=0)
    with pytest.raises(Refused, match="picture's size"):
        cloud.points_of(view, np.zeros((10, 10), bool))
