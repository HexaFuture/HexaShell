"""Depth from two pictures (:mod:`hexashell.vision.stereo`).

A textured scene (a counter top, a box on it and the wall behind, coloured by smooth noise fixed in the
world, so every camera sees the same surface pattern) is rendered from a rig like RoboCasa's: two cameras 0.7 m apart
behind the base, each turned in and looking down at the counter, and a wrist camera looking down from
above it.  The estimate is checked against the scene's true depth, which the estimate never sees.
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from fakes_casa import look_at  # noqa: E402
from hexashell.vision import stereo  # noqa: E402
from hexashell.vision.cameras import Camera  # noqa: E402

SIZE = 256
#: RoboCasa's cameras: 60 degrees across the picture
FOCAL = 0.5 * SIZE / math.tan(math.radians(30.0))
COUNTER_Z = 0.90
WALL_X = 1.4
BOX = (np.array([0.55, -0.12, COUNTER_Z]), np.array([0.70, 0.03, COUNTER_Z + 0.12]))
RIG = {"left": ((-0.5, 0.35, 1.75), (0.65, 0.12, COUNTER_Z)),
       "right": ((-0.5, -0.35, 1.75), (0.65, -0.12, COUNTER_Z)),
       "wrist": ((0.62, -0.04, 1.30), (0.64, -0.04, COUNTER_Z))}


def _waves(seed: int, n: int = 24) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    dirs = rng.normal(size=(n, 3))
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    freq = np.exp(rng.uniform(np.log(40.0), np.log(600.0), n))  # periods of 1 to 16 cm
    return dirs * freq[:, None], rng.uniform(0, 2 * np.pi, n), 1.0 / np.sqrt(freq)


WAVES = [_waves(k) for k in range(3)]


def texture(points: np.ndarray) -> np.ndarray:
    """RGB (uint8) of world points: a sum of waves in space, one set per channel."""
    out = np.empty((len(points), 3))
    for c, (k, phase, amp) in enumerate(WAVES):
        v = np.sin(points @ k.T + phase) @ amp
        out[:, c] = 128 + 110 * v / np.abs(amp).sum() * 2.5
    return np.clip(out, 0, 255).astype(np.uint8)


def camera(name: str) -> Camera:
    eye, target = RIG[name]
    up = (1.0, 0.0, 0.0) if name == "wrist" else (0.0, 0.0, 1.0)
    return Camera(name, FOCAL, look_at(eye, target, up), SIZE, SIZE)


def render(cam: Camera) -> tuple[np.ndarray, np.ndarray]:
    """RGB and the true depth along the optical axis (inf where the ray meets nothing)."""
    pose = np.asarray(cam.pose, float)
    ys, xs = np.mgrid[0:SIZE, 0:SIZE].astype(float)
    local = np.stack([(xs - cam.cx) / cam.fx, -(ys - cam.cy) / cam.fy, -np.ones_like(xs)], -1).reshape(-1, 3)
    d = local @ pose[:3, :3].T
    o = pose[:3, 3]
    best = np.full(len(d), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for t in ((COUNTER_Z - o[2]) / d[:, 2], (WALL_X - o[0]) / d[:, 0]):
            hit = np.isfinite(t) & (t > 0) & (t < best)
            best[hit] = t[hit]
        t1, t2 = (BOX[0] - o) / d, (BOX[1] - o) / d
        near = np.nanmax(np.minimum(t1, t2), axis=1)
        far = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (far >= near) & (near > 0) & (near < best)
        best[hit] = near[hit]
    rgb = np.zeros((len(d), 3), np.uint8)
    ok = np.isfinite(best)
    rgb[ok] = texture(o + best[ok, None] * d[ok])
    return rgb.reshape(SIZE, SIZE, 3), best.reshape(SIZE, SIZE).astype(np.float32)


def scene():
    cams = {name: camera(name) for name in RIG}
    shots = {name: render(cam) for name, cam in cams.items()}
    return cams, {k: v[0] for k, v in shots.items()}, {k: v[1] for k, v in shots.items()}


def test_rectified_pictures_put_a_point_on_one_row():
    cams, _, _ = scene()
    r = stereo.rectify(cams["left"], cams["right"])
    assert r is not None and abs(r.base - 0.7) < 1e-9
    pts = np.random.default_rng(1).uniform([0.3, -0.4, 0.9], [1.0, 0.4, 1.3], (50, 3))
    rows = []
    for cam in (cams["left"], cams["right"]):
        loc = (pts - cam.position) @ r.rot.T
        rows.append(loc[:, 1] / loc[:, 2])
        pix = np.array([cam.pixel(p) for p in pts], float)
        q = stereo._normalized(r.rot, cam, pix)  # the same points through the camera model: same rays
        assert np.allclose(q[:, 1], rows[-1], atol=1e-9) and np.allclose(q[:, 0], loc[:, 0] / loc[:, 2], atol=1e-9)
    assert np.allclose(rows[0], rows[1], atol=1e-9)
    # matched either way round, the rows run down the world for one camera and up for the other (the one
    # whose rows run down is matched upside down)
    back = stereo.rectify(cams["right"], cams["left"])
    assert r.rot[1][2] * back.rot[1][2] < 0
    # cameras on one spot, or one looking away from the other's view, are no pair
    assert stereo.rectify(cams["left"], cams["left"]) is None
    away = Camera("away", FOCAL, look_at((-0.5, -0.35, 1.75), (-2.0, -0.35, 1.75)), SIZE, SIZE)
    assert stereo.rectify(cams["left"], away) is None


def test_depth_from_the_two_pictures_matches_the_scene():
    cams, images, truth = scene()
    est = stereo.estimate(images, cams, ("left", "right"), ("wrist",))
    assert set(est) == {"left", "right", "wrist"}
    for name in ("left", "right", "wrist"):
        d, t = est[name], truth[name]
        assert d.shape == (SIZE, SIZE) and d.dtype == np.float32
        both = np.isfinite(t)
        ok = np.isfinite(d) & both
        err = np.abs(d[ok] - t[ok])
        share = ok.sum() / both.sum()
        assert share > (0.3 if name == "wrist" else 0.4), (name, share)
        assert np.median(err) < 0.004 and np.percentile(err, 98) < 0.03, (name, np.median(err), np.percentile(err, 98))
        assert not np.isfinite(d[~both]).any(), name  # nothing where there is nothing


def test_what_the_partner_cannot_see_gets_no_depth():
    cams, images, truth = scene()
    hidden = np.zeros((SIZE, SIZE), bool)
    hidden[60:200, 60:200] = True  # the robot in front of the right camera
    plain = stereo.pair_depth(images["left"], cams["left"], images["right"], cams["right"])
    masked = stereo.pair_depth(images["left"], cams["left"], images["right"], cams["right"], other_hidden=hidden)
    # where the left camera's point lies behind the hidden pixels in the right picture
    ys, xs = np.nonzero(np.isfinite(truth["left"]))
    pts = stereo.back_project(cams["left"], truth["left"])[0]
    u, v, _ = stereo._seen_from(pts, cams["right"])
    inside = (u >= 64) & (u < 196) & (v >= 64) & (v < 196)
    behind = np.zeros((SIZE, SIZE), bool)
    behind[ys[inside], xs[inside]] = True
    assert np.isfinite(plain[behind]).mean() > 0.4
    assert np.isfinite(masked[behind]).mean() < 0.002  # a look-alike elsewhere on the row can still match
    away = ~behind & np.isfinite(truth["left"])
    assert np.isfinite(masked[away]).mean() > 0.4


def test_points_under_the_floor_are_dropped():
    """With the floor's height given, a matched point more than FLOOR_MARGIN_M under it is a wrong match.
    Here the 'floor' is put above the counter: the counter's points go, the box's top stays."""
    cams, images, truth = scene()
    floor = COUNTER_Z + 0.08
    plain = stereo.estimate(images, cams, ("left", "right"), ("wrist",))
    cut = stereo.estimate(images, cams, ("left", "right"), ("wrist",), floor=floor)
    for name in ("left", "right", "wrist"):
        t = truth[name].copy()
        t[~np.isfinite(t)] = np.nan
        ys, xs = np.nonzero(np.isfinite(t))
        z = np.full(t.shape, np.nan)
        z[ys, xs] = stereo.back_project(cams[name], t)[0][:, 2]
        counter = np.abs(z - COUNTER_Z) < 0.002
        top = np.abs(z - BOX[1][2]) < 0.002
        assert np.isfinite(plain[name][counter]).mean() > 0.3, name
        assert np.isfinite(cut[name][counter]).mean() < 0.01, name
        assert np.isfinite(cut[name][top]).mean() > 0.3, name
        assert np.isfinite(cut[name][top]).sum() >= 0.97 * np.isfinite(plain[name][top]).sum(), name


def test_carried_points_count_only_where_the_wrist_picture_shows_their_colour():
    """A near surface the pair has no points on (plain, or hidden from both) covers part of the wrist's view:
    without the colour check the counter behind it would show through there; with it, it has no depth."""
    cams, images, truth = scene()
    est = stereo.estimate(images, cams, ("left", "right"))
    pts, fps, cols = [], [], []
    for c in ("left", "right"):
        p, fp = stereo.back_project(cams[c], est[c])
        ys, xs = np.nonzero(np.isfinite(est[c]))
        pts.append(p)
        fps.append(fp)
        cols.append(images[c][ys, xs])
    pts, fps, cols = np.concatenate(pts), np.concatenate(fps), np.concatenate(cols)
    wrist = images["wrist"].copy()
    wrist[90:150, 90:150] = (20, 200, 20)  # something plain and green right under the hand
    blind = stereo.splat(cams["wrist"], pts, fps)
    checked = stereo.splat(cams["wrist"], pts, fps, colours=cols, image=wrist)
    assert np.isfinite(blind[90:150, 90:150]).mean() > 0.3
    assert np.isfinite(checked[90:150, 90:150]).mean() < 0.02
    rest = np.ones((SIZE, SIZE), bool)
    rest[86:154, 86:154] = False
    ok = np.isfinite(blind) & rest
    assert np.isfinite(checked[ok]).mean() > 0.75  # where the wrist sees what the pair measured, it keeps most
    # the estimate does the same with the pictures it is given, and leaves the wrist's own robot pixels empty
    hand = np.zeros((SIZE, SIZE), bool)
    hand[200:, :] = True
    full = stereo.estimate({**images, "wrist": wrist}, cams, ("left", "right"), ("wrist",), hidden={"wrist": hand})
    assert np.isfinite(full["wrist"][90:150, 90:150]).mean() < 0.02
    assert not np.isfinite(full["wrist"][hand]).any() and np.isfinite(full["wrist"][:200]).mean() > 0.3


def test_a_wrist_pixel_drawn_as_the_robot_is_the_scenes_where_the_pair_sees_the_scene_in_front_of_it():
    cams, images, _ = scene()
    drawn = np.zeros((SIZE, SIZE), bool)
    drawn[200:, :] = True
    # drawn as a part 3 m off (as a base below the counter would be): the counter the pair measured lies in front
    hidden = {"wrist": drawn.copy()}
    far = np.where(drawn, np.float32(3.0), np.float32(np.inf))
    est = stereo.estimate(images, cams, ("left", "right"), ("wrist",), hidden=hidden, hidden_nearest={"wrist": far})
    back = drawn & ~hidden["wrist"]
    assert not (hidden["wrist"] & ~drawn).any() and back.sum() > 0.3 * drawn.sum()
    assert np.isfinite(est["wrist"][back]).all() and not np.isfinite(est["wrist"][hidden["wrist"]]).any()
    # drawn as a part right at the camera (the hand): nothing is in front of it
    hidden = {"wrist": drawn.copy()}
    near = np.where(drawn, np.float32(0.05), np.float32(np.inf))
    est = stereo.estimate(images, cams, ("left", "right"), ("wrist",), hidden=hidden, hidden_nearest={"wrist": near})
    assert (hidden["wrist"] == drawn).all() and not np.isfinite(est["wrist"][drawn]).any()
    # the margin: a point counts as in front only clearly so
    depth = np.array([[0.40, 0.40, np.nan, 0.40]], np.float32)
    nearest = np.array([[0.47, 0.45, 3.0, np.inf]], np.float32)
    assert stereo.scene_in_front(depth, nearest).tolist() == [[True, False, False, False]]


def test_a_wrong_match_in_one_picture_is_dropped_by_the_other():
    cams, images, truth = scene()
    left, right = truth["left"].copy(), truth["right"].copy()
    left[~np.isfinite(left)] = np.nan
    right[~np.isfinite(right)] = np.nan
    wrong = left.copy()
    wrong[100:140, 100:140] *= 1.15
    checked = stereo.cross_checked(wrong, cams["left"], right, cams["right"])
    assert not np.isfinite(checked[100:140, 100:140]).any()
    ok = np.isfinite(left)
    ok[100:140, 100:140] = False
    kept = np.isfinite(checked[ok]).mean()
    assert kept > 0.5 and np.allclose(checked[ok & np.isfinite(checked)], left[ok & np.isfinite(checked)])


def test_casa_host_estimates_depth_when_the_simulator_gives_none(monkeypatch):
    import fakes_casa as F
    from hexashell.benches.robocasa import protocol as P
    from hexashell.runtime.episode import Settings
    from hexashell.runtime.records import Records

    assert not P.DEPTH_CAMERA and P.STEREO_PAIR == ("left", "right") and P.STEREO_CARRIED == ("wrist",)
    kitchen = F.FakeKitchen(size=128)
    given = kitchen.op_observe

    def no_depth(cams=None, robot_mask=True):
        obs = given(cams, robot_mask)
        no_depth.true = obs["obs"].pop("depth")
        drawn = np.zeros((128, 128), bool)
        drawn[100:, :] = True  # robot drawn along the wrist picture's bottom (2 m off: below the counter)
        obs["obs"]["robot"]["wrist"] = drawn
        obs["obs"]["robot_nearest"] = {"wrist": np.where(drawn, np.float32(2.0), np.float32(np.inf))}
        return obs

    kitchen.op_observe = no_depth
    asked = []

    def fake_estimate(images, cameras, pair, carried=(), hidden=None, floor=None, hidden_nearest=None):
        asked.append((sorted(images), pair, carried, {k: v.copy() for k, v in (hidden or {}).items()}, floor,
                      hidden_nearest))
        hidden["wrist"] = np.zeros_like(hidden["wrist"])  # as if the pair saw the scene in front of all of it
        return {"left": no_depth.true["left"], "right": no_depth.true["right"]}  # no wrist answer

    monkeypatch.setattr(stereo, "estimate", fake_estimate)
    out = Path(tempfile.mkdtemp(prefix="hexashell-stereo-"))
    session = F.FakeCasaSession(sam3=False, size=128, kitchen=kitchen)
    rec = Records(out, session.info, name=session.record_name())
    session.open(Settings(sam3_url=""), rec, lambda kind, image, caption: None)
    try:
        views = session.host.views()
        assert len(asked) == 1
        names, pair, carried, hidden, floor, nearest = asked[0]
        assert names == ["left", "right", "wrist"] and pair == ("left", "right") and carried == ("wrist",)
        assert floor == 0.0  # the start frame's origin is on the floor
        assert set(hidden) == {"left", "right", "wrist"} and any(m.any() for m in hidden.values())
        # the depth of the robot drawn at the wrist's robot pixels goes along; the pixels the estimate gives back
        # to the scene are not the robot's in the view
        assert set(nearest) == {"wrist"} and np.array_equal(np.isfinite(nearest["wrist"]), hidden["wrist"])
        assert hidden["wrist"].any() and not views["wrist"].robot.any()
        assert np.array_equal(views["left"].robot, hidden["left"])
        assert np.array_equal(views["left"].depth, no_depth.true["left"])
        assert views["wrist"].depth.shape == (128, 128) and not np.isfinite(views["wrist"].depth).any()
        assert all(v.matched for v in views.values())  # all three: none came from the simulator
        assert views["wrist"].carried and not views["left"].carried and not views["right"].carried
        assert session.host.views() is views and len(asked) == 1  # once per step
    finally:
        session.close()


def test_without_matched_depth_the_answers_say_why_and_what_to_use():
    """An object the two pictures give no depth for (plain, or seen by one camera only): measuring it by
    words or at a pixel, and a spot on it, say that the depth is matched between pictures and that
    to_world with z= or pair= places it; a depth camera's missing readings keep their own reasons."""
    import fakes_casa as F
    from hexashell.vision.rgbd import MATCHED_NONE, MATCHED_SPOT_NONE, DepthScene, DepthView, spot

    kitchen = F.FakeKitchen(size=128)
    kitchen.reset()
    obs = kitchen.op_observe()["obs"]
    for matched in (True, False):
        views = {}
        for cam, image in obs["images"].items():
            c = obs["cameras"][cam]
            camera = Camera(cam, float(c["focal"]), np.asarray(c["pose"], float), int(c["width"]), int(c["height"]))
            views[cam] = DepthView(cam, image, np.full(image.shape[:2], np.nan, np.float32), camera,
                                   np.asarray(obs["robot"][cam], bool), matched=matched)
        ys, xs = np.nonzero(F.FakeSam3.classes(obs["images"]["left"]) == F.BOX)
        pixel = (float(np.median(xs)), float(np.median(ys)))
        scene = DepthScene("fake", cams=list(views), check_cam=lambda name: name, client=F.FakeSam3())
        scene.bind(lambda cams: {c: views[c] for c in cams if c in views})
        try:
            by_words = scene.measure("red box")
            at_pixel = scene.measure(("left", pixel))
        finally:
            scene.close()
        at_spot = spot(views, "left", pixel)
        assert not by_words.found and not at_pixel.found and at_spot.xyz is None
        if matched:
            assert "'red box' is outlined in left (1)" in by_words.why_missing
            assert MATCHED_NONE in by_words.why_missing and "to_world" in " ".join(by_words.notes)
            assert MATCHED_NONE in at_pixel.why_missing and "z=" in at_pixel.why_missing
            assert at_spot.warning == MATCHED_SPOT_NONE and "pair=" in at_spot.warning and "z=" in at_spot.warning
        else:
            assert by_words.why_missing.startswith("no 'red box' outlined in")
            assert "too near the camera" in at_pixel.why_missing
            assert at_spot.warning == "no depth reading there (off the picture, too far, or only the robot)"


def _fake_views(depth_of, *, carried=(), size=128):
    """The fake kitchen's start pictures as matched views, each camera's true depth passed through
    ``depth_of(cam, depth, box_pixels)``."""
    import fakes_casa as F
    from hexashell.vision.rgbd import DepthView

    kitchen = F.FakeKitchen(size=size)
    kitchen.reset()
    obs = kitchen.op_observe()["obs"]
    views = {}
    for cam, image in obs["images"].items():
        c = obs["cameras"][cam]
        camera = Camera(cam, float(c["focal"]), np.asarray(c["pose"], float), int(c["width"]), int(c["height"]))
        box = F.FakeSam3.classes(image) == F.BOX
        depth = depth_of(cam, np.asarray(obs["depth"][cam], np.float32).copy(), box)
        views[cam] = DepthView(cam, image, depth, camera, np.asarray(obs["robot"][cam], bool), matched=True,
                               carried=cam in carried)
    return views


def _measure(views, target, cams="auto"):
    import fakes_casa as F
    from hexashell.vision.rgbd import DepthScene

    scene = DepthScene("fake", cams=list(views), check_cam=lambda name: name, client=F.FakeSam3())
    scene.bind(lambda names: {c: views[c] for c in names if c in views})
    try:
        return scene.measure(target, cams=cams)
    finally:
        scene.close()


def test_matched_depth_notes_say_what_the_measurement_rests_on():
    from hexashell.vision.rgbd import MATCHED_INSTEAD

    # the pixel pointed at has no reading of its own: the rest of the outline is measured, and it says so
    def hole(cam, depth, box):
        ys, xs = np.nonzero(box)
        if cam == "left":
            y, x = int(np.median(ys)), int(np.median(xs))
            depth[y - 3:y + 4, x - 3:x + 4] = np.nan
        return depth

    views = _fake_views(hole)
    ys, xs = np.nonzero(_box(views["left"]))
    pointed = _measure(views, ("left", (float(np.median(xs)), float(np.median(ys)))))
    assert pointed.found
    said = " ".join([pointed.warning or ""] + pointed.notes)
    assert "no depth reading at the pixel pointed at" in said and MATCHED_INSTEAD in said

    # depth on a strip of the outline only: the note says its size and centre come from that part (the
    # pictures twice as large, so that the box is PART_MIN_PX or more across in every camera)
    def strip(cam, depth, box):
        ys, xs = np.nonzero(box)
        keep = box.copy()
        keep[:, int(np.percentile(xs, 30)) + 1:] = False
        depth[box & ~keep] = np.nan
        return depth

    part = _measure(_fake_views(strip, size=256), "red box")
    assert part.found and any("span only" in n for n in part.notes), part.notes
    whole = _measure(_fake_views(lambda cam, depth, box: depth, size=256), "red box")
    assert whole.found and not any("span only" in n for n in whole.notes)
    # a thin outline (3 pixels across, its edge pixels left out of its points) with depth all over is
    # not judged across: no such note
    from hexashell.vision.rgbd import PART_SHARE, _Candidate, _depth_part

    view = _fake_views(lambda cam, depth, box: depth)["left"]
    thin = np.zeros(view.depth.shape, bool)
    thin[40:70, 20:23] = True
    assert np.isfinite(view.depth[thin]).all()
    cand = _Candidate(view, thin, 0.9)
    cand.points = view.points(thin)
    share = _depth_part([cand])
    assert share is None or share[0] >= PART_SHARE, share
    assert not any("no depth reading at the pixel" in n for n in whole.notes)

    # seen only by a camera whose depth is carried from the pair: the note says what that depth is
    def only_left(cam, depth, box):
        return depth if cam == "left" else np.full(depth.shape, np.nan, np.float32)

    carried = _measure(_fake_views(only_left, carried=("left",)), "red box")
    assert carried.found and carried.views == ["left"]
    assert any("seen by left only, whose depth is the matched cameras' points" in n for n in carried.notes)
    own = _measure(_fake_views(only_left), "red box")
    assert any("seen by left only: its far side is hidden" in n for n in own.notes)


def _box(view):
    import fakes_casa as F

    return F.FakeSam3.classes(view.image) == F.BOX


def test_outlines_without_depth_that_are_another_instance_are_listed():
    """by words: an outline left out for want of depth is listed when no measured object falls on it (another
    instance), not when one does (the same object, measured from another camera)."""
    from hexashell.vision.rgbd import _Candidate, _unplaced

    views = _fake_views(lambda cam, depth, box: depth)
    left, right = views["left"], views["right"]
    measured = _Candidate(left, _box(left), 0.9)
    measured.points = left.points(measured.pixels)
    same = _Candidate(right, _box(right), 0.8)
    other_px = np.zeros_like(same.pixels)
    other_px[5:15, 5:15] = True
    other = _Candidate(right, other_px, 0.7)
    found = _unplaced([[measured]], {"right": [same, other], "left": []}, views)
    assert found == [("right", 9.5, 9.5, 0.7)]
    # a depth camera's views list nothing (their outlines without depth are on the robot or too near)
    own = {cam: type(v)(v.cam, v.image, v.depth, v.camera, v.robot) for cam, v in views.items()}
    assert _unplaced([[measured]], {"right": [_Candidate(own["right"], other_px, 0.7)]}, own) == []


def test_a_best_match_without_depth_is_named_when_a_lesser_one_is_measured():
    """by words: when the best-scoring outline has no depth and a lesser look-alike has some, the measured
    Thing (the look-alike) warns that the best match is elsewhere and unmeasured."""
    import fakes_casa as F
    from hexashell.vision.rgbd import DepthScene
    from hexashell.vision.sam3_client import Segment

    views = _fake_views(lambda cam, depth, box: depth)
    left = views["left"]
    box = _box(left)
    ys, xs = np.nonzero(box)
    plain = np.zeros_like(box)
    plain[4:20, 4:20] = True  # an outline where the left picture has no depth
    left.depth[plain] = np.nan

    class TwoMatches(F.FakeSam3):
        def segment(self, image, *, text=None, points=None, **kw):
            if text is None:
                return super().segment(image, text=text, points=points, **kw)
            if image is not left.image:
                return []
            return [Segment(mask=plain, score=0.9, box=(4, 4, 19, 19), area=int(plain.sum())),
                    Segment(mask=box, score=0.6, box=(int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())),
                            area=int(box.sum()))]

    scene = DepthScene("fake", cams=list(views), check_cam=lambda name: name, client=TwoMatches())
    scene.bind(lambda names: {c: views[c] for c in names if c in views})
    try:
        thing = scene.measure("red box", cams=["left"])
    finally:
        scene.close()
    assert thing.found
    said = " ".join([thing.warning or ""] + thing.notes)
    assert "the best match for the words (left (12, 12), score 0.90) has no depth" in said, said
