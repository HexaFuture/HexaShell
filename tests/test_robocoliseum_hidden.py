"""RoboColiseum Season II: measure()'s warning for a side of a Thing that no camera saw past because an arm or the
picture's edge was in the way (benches/robocoliseum/hidden.py), offline: what it finds, its words (readings only), the
switch that shows it, logs it (the default) or skips the check, and the contact rule (a side whose arm's hand is at the
Thing is logged, not shown).

The scenes are ray-cast: a table, boxes, and 'hands' (boxes), seen by pinhole cameras placed like the G2's (the head
camera at about (0.52, 0.02, 1.35) looking 63 degrees down, 640 x 400; the Wuji hand cameras' 800 x 640 pinhole).
The object's outline is its visible pixels, as SAM3 outlines it; the robot's pixels are the hands', widened as
mask.robot_mask widens them; the Thing is the shared depth measurement's (DepthScene) of that outline.
"""

from __future__ import annotations

import math
from collections import OrderedDict
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from hexashell.benches.robocoliseum import hidden as H
from hexashell.benches.robocoliseum import mask as M
from hexashell.benches.robocoliseum.host import ColiseumHost
from hexashell.vision import hull
from hexashell.vision.cameras import Camera
from hexashell.vision.rgbd import DepthScene, DepthView, _Candidate, closing_yaw_robocasa

TABLE_Z = 0.735


def _camera(name: str, position, target, *, width=640, height=400, f=306.6) -> Camera:
    p = np.asarray(position, float)
    ahead = np.asarray(target, float) - p
    ahead /= np.linalg.norm(ahead)
    up = np.array([0.0, 0.0, 1.0]) if abs(ahead[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    right = np.cross(ahead, up)
    right /= np.linalg.norm(right)
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2], pose[:3, 3] = right, np.cross(right, ahead), -ahead, p
    k = np.array([[f, 0.0, (width - 1) / 2.0], [0.0, f, (height - 1) / 2.0], [0.0, 0.0, 1.0]])
    return Camera(name, f, pose, width, height, k=k)


def _head() -> Camera:
    down = math.radians(63.0)
    return _camera("head", (0.52, 0.02, 1.35), (0.52 + math.cos(down), 0.02, 1.35 - math.sin(down)))


class _Box:
    """A box: its middle, its axes (the columns of ``rot``) and half its extents along them (m)."""

    def __init__(self, middle, half, rot=None):
        self.middle, self.half = np.asarray(middle, float), np.asarray(half, float)
        self.rot = np.eye(3) if rot is None else np.asarray(rot, float)

    def hit(self, origin, rays) -> np.ndarray:
        o = (origin - self.middle) @ self.rot
        d = rays @ self.rot
        d = np.where(np.abs(d) < 1e-12, 1e-12, d)
        t1, t2 = (-self.half - o) / d, (self.half - o) / d
        near, far = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
        return np.where((far >= near) & (far > 0), np.maximum(near, 0.0), np.inf)


def _on_table(x, y, size, *, z0=TABLE_Z) -> _Box:
    """A box standing at (x, y) with its bottom at z0; size (along x, along y, height)."""
    return _Box((x, y, z0 + size[2] / 2.0), np.asarray(size, float) / 2.0)


def _render(camera: Camera, objects: dict, hands: dict) -> tuple[np.ndarray, dict, dict]:
    """depth (H, W, along the optical axis), each object's visible pixels, each arm's pixels widened as
    mask.robot_mask widens the robot's (``hands``: arm -> its boxes)."""
    h, w = camera.height, camera.width
    ys, xs = np.mgrid[0:h, 0:w]
    rays = camera.rays(np.stack([xs.ravel(), ys.ravel()], axis=1).astype(float))
    origin = camera.position[None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        table = (TABLE_Z - origin[:, 2]) / rays[:, 2]
    names = list(objects) + [arm for arm, boxes in hands.items() for _ in boxes]
    prims = list(objects.values()) + [b for boxes in hands.values() for b in boxes]
    ts = np.stack([np.where(table > 0, table, np.inf)] + [p.hit(origin, rays) for p in prims], axis=1)
    which = np.argmin(ts, axis=1)
    t = ts[np.arange(len(ts)), which]
    depth = (t * (rays @ camera.axis)).reshape(h, w).astype(np.float32)
    depth[~np.isfinite(depth)] = np.nan
    which = which.reshape(h, w)
    seen = {name: np.zeros((h, w), bool) for name in names}
    for k, name in enumerate(names):
        seen[name] |= which == k + 1
    widen = np.ones((2 * M.MARGIN_PX + 1,) * 2, np.uint8)
    arms = {arm: cv2.dilate(seen[arm].astype(np.uint8), widen) > 0 for arm in hands}
    return depth, {n: seen[n] for n in objects}, arms


class _Scene(DepthScene):
    """The shared depth measurement without SAM3: outlines are given."""

    def __init__(self):  # noqa: D107
        self.log = lambda event: None
        self.records, self.carried, self.by_hand, self.hands = {}, {}, {}, {}
        self.masks = OrderedDict()
        self.cams = ["head", "left_wrist", "right_wrist"]
        self.closing_yaw = closing_yaw_robocasa
        self.next_thing = self.next_mask = 1


def _measured(cameras, objects: dict, hands: dict, *, name="obj", frame_id=""):
    """The Thing the depth measurement gives of ``name`` in these cameras, the scene, the pictures, and each
    picture's arm pixels."""
    scene = _Scene()
    cands, masks, views, arm_px = [], {}, {}, {}
    for cam in cameras:
        depth, seen, arms = _render(cam, objects, hands)
        robot = np.zeros(depth.shape, bool)
        for m in arms.values():
            robot |= m
        view = DepthView(cam.name, np.zeros((cam.height, cam.width, 3), np.uint8), depth, cam, robot,
                         frame_id=frame_id)
        views[cam.name], arm_px[cam.name] = view, arms
        if np.count_nonzero(seen[name]) < 50:
            continue
        cand = _Candidate(view, seen[name], 0.9)
        cand.points = view.points(seen[name])
        cands.append(cand)
        masks[cam.name] = scene.register(view, seen[name], name, 0.9, {"text": name})
    return scene._from_candidates(cands, name, masks=masks), scene, views, arm_px


def _sides(cameras, objects, hands):
    thing, _, views, arm_px = _measured(cameras, objects, hands)
    sides = H.hidden_sides(thing, {c: views[c] for c in thing.masks}, arm_masks=lambda view, box: arm_px[view.cam])
    return thing, sides, H.warning(sides)


BOX = _on_table(0.80, 0.0, (0.10, 0.06, 0.04))  # 10 cm along x, 6 cm across, 4 cm tall


def test_a_hand_over_the_far_end_hides_that_side_behind_that_arm_in_the_head_picture():
    # the left hand 10 cm above the table over the box's far end: the head sees only the near 6 cm of it
    hand = _Box((0.83, 0.0, TABLE_Z + 0.115), (0.04, 0.045, 0.015))
    thing, sides, text = _sides([_head()], {"obj": BOX}, {"left": [hand]})
    assert thing.size[0] < 0.07  # measured short: the far end is behind the hand
    assert [(s.name, s.why, s.arms) for s in sides] == [("+x (far)", {"head": "robot"}, {"head": "left"})]
    assert sides[0].reach >= H.HIDDEN_WARN
    # the readings, no advice ("move the left arm out of the way" would tell a hand at the object, or above it to
    # measure it again, to go away)
    assert text == ("partly hidden: may reach up to 60 mm further on its +x (far) side (the left arm was in front of "
                    "it in head); center and size may be off")
    # the bare library check names the object's own outline for that side (its first slab lies behind the box's top)
    plain = [hull.Sight(c, v.camera, thing.masks[c].pixels, v.robot) for c, v in _measured(
        [_head()], {"obj": BOX}, {"left": [hand]})[2].items()]
    assert all("robot" not in h.why.values() for h in hull.hidden_reach(plain, H.shape_of(thing)))


def test_an_object_in_plain_view_gets_no_warning():
    thing, sides, text = _sides([_head()], {"obj": BOX}, {})
    assert abs(thing.size[0] - 0.10) < 0.01 and sides == [] and text is None
    # nor with a hand far off to the side
    hand = _Box((0.70, 0.30, TABLE_Z + 0.115), (0.04, 0.045, 0.015))
    assert _sides([_head()], {"obj": BOX}, {"left": [hand]})[2] is None


def test_another_camera_that_sees_past_the_side_takes_the_warning_back():
    hand = _Box((0.83, 0.0, TABLE_Z + 0.115), (0.04, 0.045, 0.015))
    other = _camera("right_wrist", (1.00, -0.25, 0.95), (0.83, 0.0, TABLE_Z + 0.02), width=800, height=640, f=260.0)
    thing, sides, text = _sides([_head(), other], {"obj": BOX}, {"left": [hand]})
    assert sorted(thing.views) == ["head", "right_wrist"] and abs(thing.size[0] - 0.10) < 0.01
    assert text is None and all(s.reach < H.HIDDEN_WARN for s in sides)


def test_a_hand_beside_or_behind_the_object_hides_nothing_of_it():
    # the hand stands on the table a centimetre beside the box, or right behind it (or behind a flat thing): the head
    # picture shows it next to the outline, but it is not in front of anything past that side
    beside = _on_table(0.80, 0.07, (0.08, 0.06, 0.08))
    behind = _on_table(0.90, 0.0, (0.06, 0.08, 0.05))
    flat = _on_table(0.80, 0.0, (0.16, 0.02, 0.012))
    for obj, hand, plain_says_robot in ((BOX, beside, True), (BOX, behind, False),
                                        (flat, _on_table(0.92, 0.0, (0.06, 0.08, 0.05)), True)):
        thing, sides, text = _sides([_head()], {"obj": obj}, {"left": [hand]})
        assert text is None, text
        # with every robot pixel in the way (the bare library check), the hand beside the box and the one behind
        # the flat thing would have blocked the view 2 cm and more past that side
        _, _, views, _ = _measured([_head()], {"obj": obj}, {"left": [hand]})
        plain = [hull.Sight("head", views["head"].camera, thing.masks["head"].pixels, views["head"].robot)]
        assert plain_says_robot == any(h.reach >= H.HIDDEN_WARN and "robot" in h.why.values()
                                       for h in hull.hidden_reach(plain, H.shape_of(thing)))


def test_a_side_past_the_picture_edge_is_hidden_outside_that_picture():
    # 10 cm along y, its left end past the head picture's left edge
    edge = _on_table(0.80, 0.68, (0.06, 0.10, 0.04))
    thing, sides, text = _sides([_head()], {"obj": edge}, {})
    assert [(s.name, s.why) for s in sides] == [("+y (left)", {"head": "edge"})]
    assert "further on its +y (left) side (it runs past the edge of the head picture); center and size may be off" \
        in text and "measure it again" not in text
    # a wrist camera above it sees all of it
    above = _camera("left_wrist", (0.80, 0.68, TABLE_Z + 0.30), (0.80, 0.68, 0.0), width=800, height=640, f=260.0)
    assert _sides([_head(), above], {"obj": edge}, {})[2] is None


def test_a_hand_in_front_of_its_own_wrist_camera_is_named_so():
    # the left wrist camera moves with the left hand, whose fingers hid part of the box from it - "behind the left arm
    # in left_wrist" would read as if moving that arm let the camera see it
    wrist = _camera("left_wrist", (0.74, 0.0, TABLE_Z + 0.32), (0.80, 0.0, TABLE_Z), width=800, height=640, f=260.0)
    hand = _Box((0.83, 0.0, TABLE_Z + 0.115), (0.04, 0.045, 0.015))
    thing, sides, text = _sides([wrist], {"obj": BOX}, {"left": [hand]})
    assert [(s.name, s.why, s.arms) for s in sides] == [("+x (far)", {"left_wrist": "robot"}, {"left_wrist": "left"})]
    assert text == ("partly hidden: may reach up to 60 mm further on its +x (far) side (the left hand was in front of "
                    "its own camera (left_wrist)); center and size may be off")
    # another arm in that picture is an arm in front of it; the robot not put down to an arm, the robot; several
    # sides one after another, in hidden_sides' order (farthest first)
    sides = [H.Side("+x (far)", 0.06, {"left_wrist": "robot", "head": "robot"},
                    {"left_wrist": "right", "head": "left"}),
             H.Side("-y (right)", 0.03, {"head": "robot", "right_wrist": "edge"}, {})]
    assert H.warning(sides) == (
        "partly hidden: may reach up to 60 mm further on its +x (far) side (the right arm was in front of it in "
        "left_wrist, the left arm was in front of it in head); up to 30 mm further on its -y (right) side (the robot "
        "was in front of it in head, it runs past the edge of the right_wrist picture); center and size may be off")


def test_the_slabs_read_past_a_side_are_the_ones_hull_checks():
    # hidden.py uses hull.hidden_reach's sampling itself, not a copy.  With every pixel the robot's, hull checks every
    # side out to REACH_MAX, each slab REACH_STEP further out than the one before from its first (Hidden.points), and
    # _blocked reads the first as hull names it: the robot in the picture, the picture's edge outside it
    from hexashell.robot.results import Thing

    base = dict(label="x", found=True, center_xyz=(0.8, 0.0, 0.76), top=0.78, size=(0.10, 0.04, 0.04), on_z=0.74,
                views=["head"])
    away = _camera("head", (0.52, 0.02, 1.35), (0.52, 2.0, 1.35))  # looks to the left, past the object
    steps = int(round(hull.REACH_MAX / hull.REACH_STEP))
    for thing, n in ((Thing(id=1, grip_yaw=27.0, **base), 4), (Thing(id=2, grip_yaw=None, round=True, **base), 8)):
        for cam, why in ((_head(), "robot"), (away, "edge")):
            blind = np.ones((cam.height, cam.width), bool)
            sight = hull.Sight("head", cam, np.zeros_like(blind), blind)
            checked, look = [], sight.look
            sight.look = lambda pts, look=look: checked.append(np.array(pts)) or look(pts)
            found = hull.hidden_reach([sight], H.shape_of(thing))
            assert len(found) == n and len(checked) == n * steps
            sight.look = look
            for i, h in enumerate(found):
                assert np.isclose(h.reach, hull.REACH_MAX) and h.why == {"head": why}
                step = hull.REACH_STEP * np.array([h.normal[0], h.normal[1], 0.0])
                for k in range(steps):
                    assert np.allclose(checked[i * steps + k], h.points + k * step)
                got, pts = H._blocked(sight, h)
                assert got == why and np.array_equal(pts, h.points)


def test_the_gap_from_a_point_to_a_things_box():
    from hexashell.robot.results import Thing

    base = dict(label="x", found=True, center_xyz=(0.8, 0.0, 0.76), top=0.78, size=(0.10, 0.04, 0.04), on_z=0.74,
                views=["head"])
    box = Thing(id=1, grip_yaw=0.0, **base)  # 10 cm along x, 4 cm across, from z 0.74 to 0.78
    assert H.box_gap(box, (0.8, 0.0, 0.76)) == 0.0 and H.box_gap(box, (0.84, 0.01, 0.745)) == 0.0
    for point, gap in (((0.87, 0.0, 0.76), 0.02), ((0.8, -0.05, 0.76), 0.03), ((0.8, 0.0, 0.80), 0.02),
                       ((0.8, 0.0, 0.73), 0.01), ((0.89, 0.05, 0.76), 0.05)):
        assert np.isclose(H.box_gap(box, point), gap), point
    turned = Thing(id=2, grip_yaw=90.0, **base)  # its long side along y
    assert H.box_gap(turned, (0.8, -0.05, 0.76)) == 0.0 and np.isclose(H.box_gap(turned, (0.87, 0.0, 0.76)), 0.05)
    can = Thing(id=3, grip_yaw=None, round=True, **base)  # 10 cm across
    assert np.isclose(H.box_gap(can, (0.8 + 0.06 / math.sqrt(2), 0.06 / math.sqrt(2), 0.76)), 0.01)
    assert H.box_gap(Thing(id=4, label="y", found=False), (0.8, 0.0, 0.76)) is None


def test_the_box_is_turned_by_grip_yaw_and_round_things_name_four_sides():
    from hexashell.robot.results import Thing

    base = dict(id=1, label="x", found=True, center_xyz=(0.8, 0.0, 0.76), top=0.78, size=(0.10, 0.04, 0.04),
                on_z=0.74, views=["head"])
    # grip_yaw closes the fingers across the short side (along y at yaw 0): the long side runs along the yaw
    assert H.shape_of(Thing(grip_yaw=0.0, **base)).yaw == 0.0
    assert H.shape_of(Thing(grip_yaw=90.0, **base)).yaw == -90.0
    assert H.shape_of(Thing(grip_yaw=None, round=True, **base)).round
    assert H.shape_of(Thing(id=2, label="y", found=False)) is None
    assert [H.side_words(n) for n in ((1, 0.2), (-1, 0.3), (0.3, 1), (0.6, -0.8))] == \
        ["+x (far)", "-x (near)", "+y (left)", "-y (right)"]


# -- through robot.measure, with the arms placed by the Wuji start frame's readings ------------------------------------
def _palm(frame, arm: str) -> _Box:
    """That hand's palm box (mask.PALM_BOX) as the frame places it, a little smaller (its surface reads inside)."""
    end = frame.end_link(arm)
    (x0, x1), (y0, y1), (z0, z1) = M.PALM_BOX
    if arm == "left":
        y0, y1 = -y1, -y0
    middle = np.array([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return _Box(end[:3, :3] @ middle + end[:3, 3], np.array([x1 - x0, y1 - y0, z1 - z0]) / 2 - 0.002, end[:3, :3])


def _host(scene, frame, events, *, holding=None, grasp=(0.0, 0.0, 0.0)):
    """``holding``: the arm whose hand holds something; ``grasp``: every hand's grasp point (the hands' other points
    are the frame's: the Wuji start pose, the left hand's nearest 6 cm from the palm scene's box)."""
    host = ColiseumHost.__new__(ColiseumHost)  # only what measure() needs
    host.link = SimpleNamespace(runtime="isaac", latest=lambda: frame)
    pose = np.eye(4)
    pose[:3, 3] = grasp
    host.driver = SimpleNamespace(dexterous=True, drives=0, drive_end=0, arms=("left", "right"),
                                  holding=lambda arm: True if arm == holding else None, grasp_pose=lambda arm: pose)
    host.scene, host.log = scene, events.append
    return host


def _palm_scene(frame, *, frame_id):
    """A camera behind and above the left hand of the start frame, looking past its palm at a box whose left part
    the palm covers; the robot's pixels from the frame's arms (mask.robot_mask), as the host's pictures have them."""
    cam = _camera("head", (0.35, 0.35, 1.05), (0.62, 0.35, 0.75))
    box = _on_table(0.62, 0.30, (0.10, 0.06, 0.04))
    depth, seen, _ = _render(cam, {"obj": box}, {"left": [_palm(frame, "left")]})
    view = DepthView("head", np.zeros((cam.height, cam.width, 3), np.uint8), depth, cam,
                     M.robot_mask(cam, depth, M.frame_arms(frame)), frame_id=frame_id)
    scene = _Scene()
    cand = _Candidate(view, seen["obj"], 0.9)
    cand.points = view.points(seen["obj"])
    thing = scene._from_candidates([cand], "obj", masks={"head": scene.register(view, seen["obj"], "obj", 0.9, {})})
    scene.measure = lambda target, cams="auto": thing
    return scene, thing


def test_measure_warns_of_the_arm_the_frame_places_in_the_way_and_logs_it(monkeypatch):
    from test_robocoliseum_wuji import _frame

    monkeypatch.setenv(H.MODE_ENV, "show")
    frame = _frame()
    scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
    events = []
    got = _host(scene, frame, events)._measure("obj")
    assert got is thing and got.size[1] < 0.04  # the left 3 cm of its 6 are behind the palm
    assert got.warning.startswith("partly hidden: may reach up to ")
    assert got.warning.endswith("further on its +y (left) side (the left arm was in front of it in head); center and "
                                "size may be off") and "⚠ partly hidden" in repr(got)
    logged = [e for e in events if e["kind"] == "partly_hidden"]
    assert len(logged) == 1 and logged[0]["warned"] and logged[0]["id"] == thing.id
    assert logged[0]["mode"] == "show" and logged[0]["text"] == got.warning
    side = logged[0]["sides"][0]
    assert side["side"] == "+y (left)" and side["why"] == {"head": "robot"} and side["arms"] == {"head": "left"}
    assert side["reach_mm"] >= 20 and side["shown"] is True and side["near_mm"] > 1000 * H.NEAR_HAND_M


def test_an_older_picture_names_the_robot_and_a_carried_thing_is_not_checked(monkeypatch):
    from test_robocoliseum_wuji import _frame

    monkeypatch.setenv(H.MODE_ENV, "show")
    frame = _frame()
    # the outline is from an earlier request's picture: the arms' readings are not that picture's
    scene, thing = _palm_scene(frame, frame_id="older")
    events = []
    got = _host(scene, frame, events)._measure("obj")
    assert got.warning.endswith("(the robot was in front of it in head); center and size may be off")
    # a Thing a hand carries: the fingers hide part of it anyway
    scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
    scene.carried[thing.id] = np.eye(4)
    events = []
    got = _host(scene, frame, events)._measure("obj")
    assert got.warning is None and not [e for e in events if e["kind"].startswith("partly_hidden")]


def test_a_thing_measured_again_in_the_hand_that_holds_it_is_not_checked(monkeypatch):
    # measured again by words (or an outline, a pixel), a held Thing gets a new id, not the one the hand
    # carries; as RoboDojo's measurement, it is in a hand that holds whose grasp point is within HELD_GAP of its box
    from test_robocoliseum_wuji import _frame

    monkeypatch.setenv(H.MODE_ENV, "show")
    frame = _frame()
    scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
    assert thing.id not in scene.carried
    events = []
    got = _host(scene, frame, events, holding="left", grasp=thing.center_xyz)._measure("obj")
    assert got.warning is None and not [e for e in events if e["kind"].startswith("partly_hidden")]
    # a hand that holds something 10 cm above it: it is checked
    scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
    events = []
    above = (thing.center_xyz[0], thing.center_xyz[1], thing.center_xyz[2] + 0.10)
    got = _host(scene, frame, events, holding="left", grasp=above)._measure("obj")
    assert got.warning.endswith("(the left arm was in front of it in head); center and size may be off")
    assert [e["warned"] for e in events if e["kind"] == "partly_hidden"] == [True]


# -- the switch ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("value, how", [("show", "show"), (None, "log"), ("log", "log"), (" LOG ", "log"),
                                        ("off", "off"), ("loud", "log"), ("", "log")])
def test_the_switch_shows_the_warning_logs_it_or_skips_the_check(monkeypatch, value, how):
    # not shown on every board before a batch has told how often it comes or what the model does with it - logged
    # only by default; an unknown value logs, as the default does
    from test_robocoliseum_wuji import _frame

    if value is None:
        monkeypatch.delenv(H.MODE_ENV, raising=False)
    else:
        monkeypatch.setenv(H.MODE_ENV, value)
    assert H.mode() == how
    frame = _frame()
    scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
    thing.warning = "one view"  # what the measurement itself said
    events = []
    got = _host(scene, frame, events)._measure("obj")
    logged = [e for e in events if e["kind"].startswith("partly_hidden")]
    if how == "off":
        assert got.warning == "one view" and logged == []
        return
    (e,) = logged
    text = ("partly hidden: may reach up to {} mm further on its +y (left) side (the left arm was in front of it in "
            "head); center and size may be off").format(e["sides"][0]["reach_mm"])
    assert e["kind"] == "partly_hidden" and e["mode"] == how and e["text"] == text
    assert [(s["side"], s["shown"]) for s in e["sides"]] == [("+y (left)", True)]
    if how == "show":
        assert got.warning == f"one view; {text}" and e["warned"] is True
    else:
        assert got.warning == "one view" and e["warned"] is False


# -- the contact rule --------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("value", ["show", "log"])
def test_a_side_hidden_by_the_arm_of_a_hand_at_the_thing_is_logged_not_shown(monkeypatch, value):
    # the contact rule: a hand point within NEAR_HAND_M of the box - touching it, closing on it,
    # just above it: the side its arm hides is logged with that distance, not shown; a hand 10 cm above it is not at it
    from test_robocoliseum_wuji import _frame

    monkeypatch.setenv(H.MODE_ENV, value)
    frame = _frame()
    for above, near in ((0.01, True), (0.10, False)):
        scene, thing = _palm_scene(frame, frame_id=str(frame.seq))
        events = []
        grasp = (thing.center_xyz[0], thing.center_xyz[1], thing.top + above)  # every hand's grasp point there
        got = _host(scene, frame, events, grasp=grasp)._measure("obj")
        (e,) = [e for e in events if e["kind"] == "partly_hidden"]
        (side,) = e["sides"]
        assert side["arms"] == {"head": "left"} and side["shown"] is (not near), above
        if near:
            assert side["near_mm"] == pytest.approx(1000 * above, abs=0.1)
            assert got.warning is None and e["text"] is None and e["warned"] is False
        else:
            # the left hand's other points, at the start pose, 6 cm from it
            assert 1000 * H.NEAR_HAND_M < side["near_mm"] < 1000 * above
            assert e["text"].endswith("(the left arm was in front of it in head); center and size may be off")
            assert (got.warning == e["text"]) is (value == "show") and e["warned"] is (value == "show")


def test_a_hand_1_cm_above_the_far_end_is_at_the_thing_and_one_10_cm_above_it_is_not():
    # the contact rule in a rendered head picture: the left hand over the box's far end hides that side; its points
    # (the middle and corners of its underside) 1 cm above the box come 2-3 cm from the box as measured (it reads
    # short on that side): logged with that distance, not shown; 10 cm above it, 10 cm: shown
    for above, near in ((0.01, True), (0.10, False)):
        bottom = TABLE_Z + 0.04 + above
        hand = _Box((0.83, 0.0, bottom + 0.015), (0.04, 0.045, 0.015))
        thing, sides, _ = _sides([_head()], {"obj": BOX}, {"left": [hand]})
        points = np.array([[0.83, 0.0, bottom]] + [[0.83 + sx * 0.04, sy * 0.045, bottom] for sx in (-1, 1)
                                                  for sy in (-1, 1)])
        H.near_hands(sides, thing, {"left": points, "right": np.array([[0.80, -0.02, TABLE_Z + 0.045]])})
        (side,) = sides
        assert side.name == "+x (far)" and side.arms == {"head": "left"} and side.reach >= H.HIDDEN_WARN, above
        assert side.near is near and side.shown is (not near), above  # the right hand's point, 5 mm off, not counted
        logged = H.event(thing, sides, H.warning(sides), "show")
        assert logged["sides"][0]["near_mm"] == round(1000 * side.near_m, 1)
        if near:
            assert side.near_m <= H.NEAR_HAND_M and H.warning(sides) is None and logged["warned"] is False
            assert logged["sides"][0]["shown"] is False and logged["sides"][0]["reach_mm"] >= 20
        else:
            assert side.near_m == pytest.approx(above, abs=0.005) and logged["warned"] is True
            assert H.warning(sides) == ("partly hidden: may reach up to 60 mm further on its +x (far) side (the left "
                                        "arm was in front of it in head); center and size may be off")


def test_the_contact_rule_takes_the_arms_in_the_way_every_arm_where_none_is_known_and_never_the_edge():
    from hexashell.robot.results import Thing

    thing = Thing(id=1, label="x", found=True, center_xyz=(0.8, 0.0, 0.76), top=0.78, size=(0.10, 0.04, 0.04),
                  on_z=0.74, views=["head"], grip_yaw=0.0)
    hands = {"left": np.array([[0.8, 0.0, 0.79], [0.9, 0.0, 0.9]]),  # 1 cm above the box, and further off
             "right": np.array([[0.8, 0.0, 0.90]])}  # 12 cm above it
    sides = [H.Side("+x (far)", 0.06, {"head": "robot"}, {"head": "left"}),  # the left arm, its hand at it
             H.Side("-x (near)", 0.06, {"head": "robot"}, {"head": "right"}),  # the right arm, its hand 12 cm off
             H.Side("+y (left)", 0.06, {"head": "robot"}, {}),  # the robot, not put down to an arm: any hand
             H.Side("-y (right)", 0.06, {"head": "edge"}, {}),  # the picture's edge alone
             # the left arm, its hand at it, in head, and left_wrist's edge: the side as a whole (NEAR_HAND_M)
             H.Side("+x (far)", 0.06, {"head": "robot", "left_wrist": "edge"}, {"head": "left"})]
    H.near_hands(sides, thing, hands)
    assert [(s.near, None if s.near_m is None else round(s.near_m, 3)) for s in sides] == [
        (True, 0.01), (False, 0.12), (True, 0.01), (False, None), (True, 0.01)]
    assert [s.shown for s in sides] == [False, True, False, True, False]
    assert H.warning(sides) == (
        "partly hidden: may reach up to 60 mm further on its -x (near) side (the right arm was in front of it in "
        "head); up to 60 mm further on its -y (right) side (it runs past the edge of the head picture); center and "
        "size may be off")
    # a side hidden less than HIDDEN_WARN is logged only
    assert not H.Side("+x (far)", H.HIDDEN_WARN - 0.005, {"head": "edge"}).shown
