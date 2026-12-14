"""The robot's own pixels in RoboCasa's pictures, worked out from its joint readings and its model.

What the episode side takes for the robot in a picture is drawn here, the way :mod:`hexashell.vision.robotmask`
draws RoboDojo's arms; it is not read from the simulator's segmentation picture.  The robot (the PandaOmron: a
wheeled base, a torso that lifts, a Panda arm and its gripper) is put where its joint readings place it: the
readings (the base's travel and turn, the torso's height, the seven arm joints, the two finger joints) go into a
scratch MuJoCo state that holds nothing else, and MuJoCo's forward kinematics places the robot's parts.  Each part
the renderer shows (a visual geom of the robot: groups SHOWN_GROUPS, not see-through) is then filled into the
picture with robotmask's helpers: a closed mesh from its outline, an open one triangle by triangle, a box, a
cylinder or a round part as the convex hull of its corners; what reaches behind the renderer's near plane is cut
there.

Nothing of the scene goes in, so a part the scene hides from a camera is drawn all the same.  For a camera whose
depth is carried over from the stereo pair (the wrist camera), :meth:`RobotPixels.draw` also gives, at each robot
pixel, the depth of the nearest point of the nearest part drawn there; :func:`hexashell.vision.stereo.estimate`
gives back to the scene the robot pixels where the pair's points lie well in front of that.
"""

from __future__ import annotations

import cv2
import numpy as np

from ...geometry import invert
from ...vision import robotmask as RM
from ...vision.cameras import Camera

#: the body whose subtree is the robot: the base, the torso, the arm and the gripper hang from it
ROOT_BODY = "robot0_base"
#: geom groups robosuite's renderer shows (group 0 holds the collision shapes, which it hides)
SHOWN_GROUPS = (1, 2)
#: corners of a cylinder's or a round part's rings, and a round part's rings of latitude (the part is drawn
#: as the convex hull of its corners)
ROUND = 48
LATITUDES = 17
#: mesh corners closer than this (m) are one: a mesh repeats a corner for each face's own normal
WELD_M = 1e-7
#: MuJoCo's default geom colour: a geom with a material and this colour shows the material's colour
DEFAULT_RGBA = (0.5, 0.5, 0.5, 1.0)


def _within(model, body: int, root: int) -> bool:
    while body > 0:
        if body == root:
            return True
        body = int(model.body_parentid[body])
    return False


def shown(model, g: int) -> bool:
    """Whether the renderer draws geom ``g``: a shown group, and a colour that is not fully see-through."""
    if int(model.geom_group[g]) not in SHOWN_GROUPS:
        return False
    rgba = np.asarray(model.geom_rgba[g], float)
    mat = int(model.geom_matid[g])
    if mat >= 0 and np.allclose(rgba, DEFAULT_RGBA):
        rgba = np.asarray(model.mat_rgba[mat], float)
    return bool(rgba[3] > 0.0)


def _weld(verts: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The mesh with corners at the same place made one, and the faces that collapse dropped."""
    key = np.round(verts / WELD_M).astype(np.int64)
    _, first, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inverse = inverse.reshape(-1)
    faces = inverse[faces]
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    return verts[first], np.ascontiguousarray(faces[keep])


def _twins(faces: np.ndarray) -> tuple[np.ndarray, bool]:
    """For each face's three sides (corner k to k+1), the face that has the same side the other way round (-1:
    none); and whether a side runs the same way in two faces (then the mesh is not a closed surface)."""
    n_faces = len(faces)
    start = faces.reshape(-1).astype(np.int64)
    end = np.roll(faces, -1, axis=1).reshape(-1).astype(np.int64)
    n = int(faces.max()) + 1
    key, back = start * n + end, end * n + start
    order = np.argsort(key)
    ranked = key[order]
    at = np.clip(np.searchsorted(ranked, back), 0, len(ranked) - 1)
    face = np.repeat(np.arange(n_faces), 3)
    twins = np.where(ranked[at] == back, face[order[at]], -1)
    return twins.reshape(n_faces, 3), bool(len(np.unique(key)) != len(key))


def _corners(kind: int, size: np.ndarray) -> np.ndarray | None:
    """Points in the geom's frame whose convex hull is a box, a cylinder or a round geom (about, for a round
    one); None for a kind a robot does not have."""
    import mujoco

    T = mujoco.mjtGeom
    if kind == T.mjGEOM_BOX:
        return np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * size
    # rings around the round parts, a little outside them so that the rings' hull holds the part
    turn = np.linspace(0.0, 2.0 * np.pi, ROUND, endpoint=False)
    ring = np.stack([np.cos(turn), np.sin(turn), np.zeros_like(turn)], axis=1) / np.cos(np.pi / ROUND)
    if kind == T.mjGEOM_CYLINDER:
        return np.concatenate([ring * size[0] + np.array([0.0, 0.0, z]) for z in (-size[1], size[1])])
    if kind in (T.mjGEOM_SPHERE, T.mjGEOM_ELLIPSOID, T.mjGEOM_CAPSULE):
        # a sphere's rings of latitude (a capsule's two halves apart)
        lat = np.linspace(-np.pi / 2, np.pi / 2, LATITUDES)
        rings = [ring * np.cos(a) + np.array([0.0, 0.0, np.sin(a)]) for a in lat]
        ball = np.concatenate(rings) / np.cos(0.5 * (lat[1] - lat[0]))
        if kind == T.mjGEOM_SPHERE:
            return ball * size[0]
        if kind == T.mjGEOM_ELLIPSOID:
            return ball * size[:3]
        half = ball * size[0]
        return np.concatenate([half + np.array([0.0, 0.0, z]) for z in (-size[1], size[1])])
    return None


def _part(name: str, verts: np.ndarray, faces: np.ndarray, hull: bool) -> RM.Part:
    """A robotmask part (in the geom's own frame) of a mesh's corners and faces, or of a hull's corners."""
    verts = np.asarray(verts, float)
    faces = np.ascontiguousarray(faces, dtype=np.int64).reshape(-1, 3)
    center = (verts.min(axis=0) + verts.max(axis=0)) / 2
    a, b, c = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    normals = np.cross(b - a, c - a)
    twins = _twins(faces)[0] if len(faces) else np.zeros((0, 3), np.int64)
    return RM.Part(name=name, link=name, group=0, hull=hull, verts=np.ascontiguousarray(verts.T, dtype=np.float32),
                   center=center, radius=float(np.sqrt(((verts - center) ** 2).sum(axis=1).max())) + 1e-4,
                   faces=faces, corners=tuple(np.ascontiguousarray(faces[:, k]) for k in range(3)),
                   normals=np.ascontiguousarray(normals, dtype=np.float32),
                   offsets=np.einsum("ij,ij->i", normals, a).astype(np.float32), edges=RM._edges(faces, twins))


class RobotPixels:
    """The robot's shown parts, placed by its joint readings and drawn into a camera's picture."""

    def __init__(self, model):
        import mujoco

        self.model = model
        root = model.body(ROOT_BODY).id
        bodies = {b for b in range(model.nbody) if _within(model, b, root)}
        joints = [j for b in sorted(bodies) for j in range(int(model.body_jntadr[b]),
                                                           int(model.body_jntadr[b]) + int(model.body_jntnum[b]))]
        one_value = (int(mujoco.mjtJoint.mjJNT_SLIDE), int(mujoco.mjtJoint.mjJNT_HINGE))
        if any(int(model.jnt_type[j]) not in one_value for j in joints):
            raise RuntimeError("the robot has a joint that is neither a slide nor a hinge")
        #: the robot's joints and where their readings are in the state (one value each)
        self.joint_names = tuple(model.joint(j).name for j in joints)
        self.qpos_index = np.array([int(model.jnt_qposadr[j]) for j in joints], dtype=np.int64)
        #: the renderer's near plane (m): nearer than this it draws nothing
        self.near = float(model.vis.map.znear * model.stat.extent)
        self._data = mujoco.MjData(model)
        #: (geom, part, closed): a closed mesh is filled from its outline, an open one triangle by triangle
        self.parts: list[tuple[int, RM.Part, bool]] = []
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g]) not in bodies or not shown(model, g):
                continue
            name = model.geom(g).name or f"geom{g}"
            kind = int(model.geom_type[g])
            if kind == int(mujoco.mjtGeom.mjGEOM_MESH):
                mesh = int(model.geom_dataid[g])
                v0, nv = int(model.mesh_vertadr[mesh]), int(model.mesh_vertnum[mesh])
                f0, nf = int(model.mesh_faceadr[mesh]), int(model.mesh_facenum[mesh])
                verts, faces = _weld(np.asarray(model.mesh_vert[v0:v0 + nv], float),
                                     np.asarray(model.mesh_face[f0:f0 + nf], np.int64))
                if not len(faces):
                    continue
                twins, doubled = _twins(faces)
                self.parts.append((g, _part(name, verts, faces, False), bool((twins >= 0).all()) and not doubled))
            else:
                corners = _corners(kind, np.asarray(model.geom_size[g], float))
                if corners is None:
                    raise RuntimeError(f"robot geom {name} is of a kind that is not drawn ({kind})")
                self.parts.append((g, _part(name, corners, np.zeros((0, 3), np.int64), True), False))
        if not self.parts:
            raise RuntimeError(f"no shown geoms under {ROOT_BODY}")

    def readings(self, data) -> np.ndarray:
        """The robot's joint readings in ``data`` (in ``joint_names`` order)."""
        return np.array(data.qpos[self.qpos_index], dtype=float)

    def place(self, readings) -> list[np.ndarray]:
        """The world poses (4x4) of the parts with the robot's joints at ``readings`` (``joint_names`` order)."""
        import mujoco

        d = self._data
        d.qpos[:] = self.model.qpos0
        d.qpos[self.qpos_index] = np.asarray(readings, float)
        mujoco.mj_kinematics(self.model, d)
        poses = []
        for g, _, _ in self.parts:
            pose = np.eye(4)
            pose[:3, :3] = d.geom_xmat[g].reshape(3, 3)
            pose[:3, 3] = d.geom_xpos[g]
            poses.append(pose)
        return poses

    def draw(self, camera: Camera, poses: list[np.ndarray], *, nearest: bool = False):
        """Bool (H, W): the pixels of ``camera``'s picture that show a part at ``poses`` (as :meth:`place` gives
        them, taken into the frame ``camera.pose`` is in); with ``nearest`` also float32 (H, W): the depth (m along
        the optical axis) of the nearest point of the nearest part drawn at each pixel, inf at the others."""
        w, h = camera.width, camera.height
        to_cam = invert(np.asarray(camera.pose, float))
        planes = RM._frustum(camera, 1.0)
        mask = np.zeros((h, w), bool)
        depth = np.full((h, w), np.inf, np.float32) if nearest else None
        for (_, part, closed), pose in zip(self.parts, poses):
            mat = to_cam @ pose
            rot, shift = mat[:3, :3], mat[:3, 3]
            centre = rot @ part.center + shift
            if -centre[2] + part.radius <= self.near or (planes @ centre < -part.radius).any():
                continue  # wholly behind the near plane, or beside the picture
            points = rot.astype(np.float32) @ part.verts + shift.astype(np.float32)[:, None]
            drawn = self._fill(camera, part, closed, rot, shift, points, -centre[2] - part.radius > self.near)
            if drawn is None:
                continue
            pixels, (x0, y0, x1, y1) = drawn
            mask[y0:y1, x0:x1] |= pixels
            if nearest:
                near = np.float32(max(float((-points[2]).min()), self.near))
                there = depth[y0:y1, x0:x1]
                np.copyto(there, near, where=pixels & (there > near))
        return (mask, depth) if nearest else mask

    def _fill(self, camera: Camera, part: RM.Part, closed: bool, rot, shift, points, all_ahead: bool):
        """The part's pixels within its box on the picture, and the box (x0, y0, x1, y1; ends excluded); None
        when it shows nowhere."""
        w, h = camera.width, camera.height
        if part.hull:
            poly = RM._hull(camera, points, self.near)
            box = None if poly is None else RM._box(poly[:, 0], poly[:, 1], w, h)
            if box is None:
                return None
            x0, y0, x1, y1 = box
            out = np.zeros((y1 - y0, x1 - x0), np.uint8)
            corners = np.round((poly - np.array([x0, y0], np.float32)) * 16).astype(np.int32)
            cv2.fillConvexPoly(out, corners, 1, cv2.LINE_8, 4)
            return out.view(bool), box
        if closed:
            sides = RM._outline(camera, rot, shift, part, self.near, all_ahead)
            box = None if sides is None else RM._box(sides[0], sides[1], w, h)
            if box is None:
                return None
            x0, y0, x1, y1 = box
            return RM._paint([RM._Drawn(0, 0, 0.0, box, sides=sides)], w, h)[0][y0:y1, x0:x1], box
        tri = points.T.astype(float)[part.faces]
        if not all_ahead:
            tri = RM._clip_near(tri, self.near)
        if not len(tri):
            return None
        x, y = RM._pixels(camera, tri.transpose(2, 0, 1))
        box = RM._box(x, y, w, h)
        if box is None:
            return None
        x0, y0, x1, y1 = box
        return RM.raster_triangles(np.stack([x - x0, y - y0], axis=-1), x1 - x0, y1 - y0), box
