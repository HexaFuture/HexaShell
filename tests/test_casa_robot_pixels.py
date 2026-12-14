"""The robot's pixels drawn from its joint readings and its model (:mod:`hexashell.benches.robocasa.robotpixels`).

A small MuJoCo robot under a ``robot0_base`` body (a base that slides and turns, a column that lifts, an arm on a
hinge, two fingers on slides) stands beside a box that is not the robot.  Its parts are a closed mesh, an open mesh,
a cylinder, a sphere, a box, a collision box the renderer hides and a see-through capsule.  The drawing is checked
against rays MuJoCo itself casts (``mj_ray``) at the robot's shown parts with the joints at their readings.
Needs MuJoCo (the RoboCasa or LIBERO environment); skipped without it.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

mujoco = pytest.importorskip("mujoco")

from hexashell.benches.robocasa.robotpixels import RobotPixels  # noqa: E402
from hexashell.vision.cameras import Camera  # noqa: E402

CUBE = "-1 -1 -1  1 -1 -1  1 1 -1  -1 1 -1  -1 -1 1  1 -1 1  1 1 1  -1 1 1"
CLOSED = "0 2 1  0 3 2  4 5 6  4 6 7  0 1 5  0 5 4  1 2 6  1 6 5  2 3 7  2 7 6  3 0 4  3 4 7"
OPEN = "0 2 1  0 3 2  0 1 5  0 5 4  1 2 6  1 6 5  2 3 7  2 7 6  3 0 4  3 4 7"  # no lid

XML = f"""
<mujoco>
  <compiler inertiafromgeom="false"/>
  <asset>
    <mesh name="cube" vertex="{CUBE}" face="{CLOSED}" scale="0.06 0.06 0.06"/>
    <mesh name="tray" vertex="{CUBE}" face="{OPEN}" scale="0.12 0.08 0.03"/>
  </asset>
  <worldbody>
    <body name="table" pos="0.9 0.6 0.3">
      <freejoint/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="box" size="0.1 0.1 0.1" group="1"/>
    </body>
    <body name="robot0_base">
      <body name="base">
        <inertial pos="0 0 0" mass="10" diaginertia="1 1 1"/>
        <joint name="forward" type="slide" axis="1 0 0"/>
        <joint name="turn" type="hinge" axis="0 0 1"/>
        <geom type="cylinder" size="0.18 0.06" pos="0 0 0.06" group="1"/>
        <geom type="box" size="0.25 0.25 0.08" group="0"/>
        <body name="column" pos="0 0 0.12">
          <inertial pos="0 0 0" mass="2" diaginertia="0.1 0.1 0.1"/>
          <joint name="lift" type="slide" axis="0 0 1"/>
          <geom type="mesh" mesh="cube" pos="0 0 0.08" group="1"/>
          <body name="arm" pos="0 0 0.25">
            <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
            <joint name="shoulder" type="hinge" axis="0 1 0"/>
            <geom type="mesh" mesh="tray" pos="0.2 0 0" group="1"/>
            <geom type="sphere" size="0.04" pos="0.36 0 0" group="1"/>
            <geom type="capsule" size="0.02 0.05" pos="0 0 0.3" group="1" rgba="1 0 0 0"/>
            <body name="finger_a" pos="0.42 0.03 0">
              <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
              <joint name="finger_a" type="slide" axis="0 1 0"/>
              <geom type="box" size="0.03 0.008 0.015" group="1"/>
            </body>
            <body name="finger_b" pos="0.42 -0.03 0">
              <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>
              <joint name="finger_b" type="slide" axis="0 -1 0"/>
              <geom type="box" size="0.03 0.008 0.015" group="1"/>
            </body>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""

W, H = 160, 120
FOCAL = 0.5 * H / math.tan(math.radians(30.0))
SHOWN = np.array([0, 1, 1, 0, 0, 0], np.uint8)


def look_at(eye, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Camera-to-world pose of a camera at ``eye`` looking at ``target`` (MuJoCo axes: looks along -z)."""
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    f = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(f, up)
    right /= np.linalg.norm(right)
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2], pose[:3, 3] = right, np.cross(right, f), -f, eye
    return pose


def robot():
    model = mujoco.MjModel.from_xml_string(XML)
    return model, mujoco.MjData(model), RobotPixels(model)


def cast(model, data, camera: Camera, robot_geoms) -> tuple[np.ndarray, np.ndarray]:
    """Bool (H, W): the pixel centres whose ray first meets a shown geom of the robot (with ``data``'s
    kinematics; the table is passed through), and the depth along the optical axis there (inf elsewhere)."""
    pose = np.asarray(camera.pose, float)
    table = model.body("table").id
    hit, depth = np.zeros((H, W), bool), np.full((H, W), np.inf)
    geom = np.zeros(1, np.int32)
    for y in range(H):
        for x in range(W):
            local = np.array([(x - camera.cx) / camera.fx, -(y - camera.cy) / camera.fy, -1.0])
            direction = pose[:3, :3] @ local
            t = mujoco.mj_ray(model, data, pose[:3, 3], direction, SHOWN, 1, table, geom)
            if t >= 0 and int(geom[0]) in robot_geoms:
                hit[y, x], depth[y, x] = True, t  # local's z is -1: t is the depth along the axis
    return hit, depth


def grown(mask: np.ndarray, px: int) -> np.ndarray:
    import cv2

    return cv2.dilate(mask.astype(np.uint8), np.ones((2 * px + 1, 2 * px + 1), np.uint8)) > 0


def test_the_robot_is_its_subtree_and_its_shown_geoms():
    model, _, pixels = robot()
    assert pixels.joint_names == ("forward", "turn", "lift", "shoulder", "finger_a", "finger_b")
    names = {model.geom(g).name or model.body(int(model.geom_bodyid[g])).name for g, _, _ in pixels.parts}
    kinds = sorted(int(model.geom_type[g]) for g, _, _ in pixels.parts)
    T = mujoco.mjtGeom
    # the cylinder, the two meshes, the sphere and the two fingers; not the collision box, the see-through
    # capsule or the table
    assert kinds == sorted(int(k) for k in (T.mjGEOM_CYLINDER, T.mjGEOM_MESH, T.mjGEOM_MESH, T.mjGEOM_SPHERE,
                                            T.mjGEOM_BOX, T.mjGEOM_BOX)), names
    # the cube is a closed surface (filled from its outline), the lidless tray is not (filled by its triangles)
    meshes = [(len(p.faces), c) for g, p, c in pixels.parts if int(model.geom_type[g]) == T.mjGEOM_MESH]
    assert sorted(meshes) == [(10, False), (12, True)]


@pytest.mark.parametrize("readings", [(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), (0.15, 0.5, 0.12, -0.6, 0.01, 0.02),
                                      (-0.1, -0.4, 0.05, 0.8, 0.0, 0.03)])
def test_the_drawing_matches_mujocos_own_rays_at_the_readings(readings):
    model, data, pixels = robot()
    data.qpos[pixels.qpos_index] = readings
    data.qpos[0:3] = (5.0, 5.0, 5.0)  # the table elsewhere: the scene's state does not move the robot
    mujoco.mj_kinematics(model, data)
    poses = pixels.place(pixels.readings(data))
    for (g, _, _), pose in zip(pixels.parts, poses):
        assert np.allclose(pose[:3, 3], data.geom_xpos[g])
        assert np.allclose(pose[:3, :3], data.geom_xmat[g].reshape(3, 3))
    data.qpos[0:3] = (0.9, 0.6, 0.3)
    mujoco.mj_kinematics(model, data)  # the table back where it was (the rays pass through it)
    robot_geoms = {g for g, _, _ in pixels.parts}
    for eye in ((1.2, 0.9, 0.9), (-0.8, -0.6, 1.1), (0.5, -1.0, 0.4)):
        camera = Camera("cam", FOCAL, look_at(eye, (0.1, 0.0, 0.35)), W, H)
        drawn, nearest = pixels.draw(camera, poses, nearest=True)
        assert (drawn == pixels.draw(camera, poses)).all() and (np.isfinite(nearest) == drawn).all()
        hit, depth = cast(model, data, camera, robot_geoms)
        assert hit.sum() > 200
        # every pixel the rays find is drawn; what is drawn lies on or next to them (a drawn pixel is one whose
        # square the part touches, a ray goes through the square's centre)
        assert not (hit & ~drawn).any()
        assert not (drawn & ~grown(hit, 1)).any()
        # the nearest drawn depth is never behind the surface the ray met
        assert (nearest[hit] <= depth[hit] + 1e-4).all()


def test_parts_behind_or_through_the_near_plane():
    model, data, pixels = robot()
    poses = pixels.place(pixels.readings(data))
    # looking away from the robot: nothing
    away = Camera("cam", FOCAL, look_at((1.0, 0.0, 0.4), (3.0, 0.0, 0.4)), W, H)
    assert not pixels.draw(away, poses).any()
    # right against the column's cube, looking along the arm: the cube is cut at the near plane, the rest drawn
    eye = np.array([0.0, 0.0, 0.2 + 0.06 - 0.01])
    inside = Camera("cam", FOCAL, look_at(eye, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), W, H)
    drawn, nearest = pixels.draw(inside, poses, nearest=True)
    assert drawn.any() and np.nanmin(np.where(drawn, nearest, np.nan)) >= pixels.near - 1e-6
