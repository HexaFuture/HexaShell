"""RoboColiseum Season II, the dexmanip board's G2 with Wuji five-finger hands: the hands' kinematics and shapes,
robot.hand and its holds, gripper and goto(grip=) on a hand, a press kept by a relative move, the fisheye hand
cameras, the self mask and the task card, offline.

The start state is that of a recorded request (pick_up_a_package, the first request of an episode).
"""

from __future__ import annotations

import dataclasses
import math

import cv2
import numpy as np
import pytest

from hexashell.benches.robocoliseum import dexterous as D
from hexashell.benches.robocoliseum import kinematics, motion, wuji
from hexashell.benches.robocoliseum import link as L
from hexashell.benches.robocoliseum import mask as M
from hexashell.benches.robocoliseum import obs as O
from hexashell.errors import Refused

JOINTS = [1.73779, -1.157128, -1.594264, -1.788436, -0.421014, 0.010765, 0.000866,
          -1.733886, -1.153122, 1.596391, -1.787571, 0.422871, 0.00533, -0.000711]
EFFECTORS = [0.0531, 0.0168, 0.0059, 0.0007, 0.0139, 0.0574, 0.0052, 0.0002, -0.0008, 0.059, -0.0, -0.0001,
             -0.0035, 0.0589, -0.001, -0.0001, -0.0105, 0.0564, -0.0034, -0.0003,
             0.053, 0.0163, 0.0058, 0.0006, 0.014, -0.0574, 0.0052, 0.0003, -0.0007, -0.0591, 0.0, -0.0001,
             -0.0035, -0.0591, -0.001, -0.0001, -0.0105, -0.0566, -0.0033, -0.0003]
WAIST = [-0.697541, 1.379489, -0.627112, 1.9e-05, -9e-06]
ARM_BASE = [[0.998497, -0.054809, 1e-05, 0.135351], [-9e-06, 1.9e-05, 1.0, -8e-06],
            [-0.054809, -0.998497, 1.8e-05, 1.171737], [0.0, 0.0, 0.0, 1.0]]
ENDS = {"left": ([0.44604, 0.357188, 0.857623], [0.715188, -0.018833, 0.698152, 0.027119]),
        "right": ([0.447411, -0.358995, 0.85979], [0.71198, 0.019233, 0.701462, -0.025806])}


def _end_pose(joints: np.ndarray) -> dict:
    out = {"base_link": {}, "arm_base_link": {}}
    models = kinematics.arm_models("g2_wuji")
    arm_base = np.array(ARM_BASE, float)
    for k, arm in enumerate(kinematics.ARMS):
        e_b = arm_base @ models[arm].end_pose(joints[7 * k:7 * k + 7])
        out["base_link"][f"{arm}_arm"] = {"position": list(e_b[:3, 3]),
                                          "orientation": kinematics.quat_xyzw_of(e_b[:3, :3])}
    return out


def _frame() -> O.Frame:
    joints = np.array(JOINTS, float)
    return O.Frame(seq=1, t=0.0, task_name="pick_up_a_package", episode_idx=0, prompt="test", done=False, segments=[],
                   robot="g2_wuji", joints=joints, effectors=np.array(EFFECTORS, float), waist=np.array(WAIST),
                   head=None, chassis=None, end_pose=_end_pose(joints), arm_base=np.array(ARM_BASE, float))


def _pinch_opening_at(side: str, width: float) -> float:
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if wuji.pinch_gap(side, wuji.PINCH.joints(side, mid)) > width else (mid, hi)
    return 0.5 * (lo + hi)


class WujiLink:
    """The arms follow the last row (``lag``: joints that stay behind, per arm); the hands follow theirs, except
    a pinch's thumb and index closing on something ``pinch[arm]`` m wide, a wrap's four fingers on a bar that
    stops them at opening ``bar[arm]``, and fingers held where something keeps them (``stuck[arm]``: {finger:
    its four joints})."""

    def __init__(self, *, pinch=None, bar=None, lag=None, stuck=None):
        self.first = _frame()
        self.robot = "g2_wuji"
        self.prompt = self.first.prompt
        self.command = L.start_command(self.first)
        self._frame = self.first
        self.chunks: list[list[dict]] = []
        self.pinch = dict(pinch or {})
        self.bar = dict(bar or {})
        self.lag = dict(lag or {})
        self.stuck = dict(stuck or {})
        self.over = False
        self.verdict = None

    @property
    def dispatches(self) -> int:
        return len(self.chunks)

    def latest(self) -> O.Frame:
        return self._frame

    def act(self, rows, need_depth):
        assert rows
        self.chunks.append(rows)
        self.command = L.copy_row(rows[-1])
        f = self._frame
        joints, eff = f.joints.copy(), f.effectors.copy()
        for k, arm in enumerate(kinematics.ARMS):
            joints[7 * k:7 * k + 7] = np.asarray(rows[-1][arm], float) - self.lag.get(arm, 0.0)
            q = np.asarray(rows[-1]["grip"][arm], float).reshape(20).copy()
            width = self.pinch.get(arm)
            if width is not None and wuji.pinch_gap(arm, q) < width:
                stop = wuji.PINCH.joints(arm, _pinch_opening_at(arm, width))
                for finger in ("thumb", "index"):
                    s = slice(wuji.FIRST[finger], wuji.FIRST[finger] + 4)
                    q[s] = stop[s]
            g = self.bar.get(arm)
            if g is not None:
                stop = wuji.WRAP.joints(arm, g)
                for finger in ("index", "middle", "ring", "pinky"):
                    s = slice(wuji.FIRST[finger], wuji.FIRST[finger] + 4)
                    if q[s][0] > stop[s][0]:  # curled further than the bar lets it
                        q[s] = stop[s]
            for finger, v in self.stuck.get(arm, {}).items():
                q[wuji.FIRST[finger]:wuji.FIRST[finger] + 4] = v
            eff[20 * k:20 * k + 20] = q
        self._frame = dataclasses.replace(f, seq=f.seq + 1, joints=joints, effectors=eff,
                                          end_pose=_end_pose(joints))
        return self._frame


def _driver(**kw) -> tuple[WujiLink, motion.RobotDriver]:
    link = WujiLink(**kw)
    return link, motion.RobotDriver(link)


# -- the hand's kinematics and shapes ------------------------------------------------------------------
def test_the_arm_chain_reproduces_the_reported_end_poses():
    joints = np.array(JOINTS, float)
    pose = _end_pose(joints)["base_link"]
    for arm, (p, quat) in ENDS.items():
        assert np.allclose(pose[f"{arm}_arm"]["position"], p, atol=1e-4)
        got = kinematics.pose_of(p, quat)[:3, :3]
        want = kinematics.pose_of(pose[f"{arm}_arm"]["position"], pose[f"{arm}_arm"]["orientation"])[:3, :3]
        assert np.allclose(got, want, atol=1e-3)


def test_the_left_hand_is_the_right_one_mirrored():
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = wuji.clamp(rng.uniform(wuji.LIMITS[:, 0], wuji.LIMITS[:, 1]))
        right = wuji.points("right", q)
        left = wuji.points("left", wuji.mirror_q(q))
        for name in wuji.FINGERS:
            assert np.allclose(left[name], right[name] * [1, -1, 1], atol=1e-4)


def test_the_pinch_gap_is_about_three_centimetres_times_the_opening():
    for side in ("left", "right"):
        for g in (0.0, 0.25, 0.5, 0.75, 1.0):
            gap = wuji.pinch_gap(side, wuji.PINCH.joints(side, g))
            assert abs(gap - 0.0302 * g) < 0.0012


def _opening_at(shape: wuji.Shape, side: str, width: float) -> float:
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if shape.gap(side, shape.joints(side, mid)) > width else (mid, hi)
    return 0.5 * (lo + hi)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_tips_and_clamp_close_one_finger_onto_the_other_linearly_and_alike_on_both_hands(name):
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    s = slice(wuji.FIRST[stays], wuji.FIRST[stays] + 4)
    assert sh.gaps and sh.closer in sh.holders and stays in sh.holders
    assert np.allclose(sh.joints("right", 0.0)[s], sh.joints("right", 1.0)[s])  # the other one stays put
    closed, widest = (sh.gap("right", sh.joints("right", g)) for g in (0.0, 1.0))
    assert abs(widest - sh.open_gap_m) < 0.001 and abs(closed + 0.004) < 0.0005  # closed 4 mm past the other face
    for g in np.linspace(0.0, 1.0, 11):
        right = sh.gap("right", sh.joints("right", g))
        assert abs(right - (closed + g * (widest - closed))) < 0.002
        assert abs(sh.gap("left", sh.joints("left", g)) - right) < 1e-4
        faces_r = sh.contact_points("right", sh.joints("right", g))
        faces_l = sh.contact_points("left", sh.joints("left", g))
        for f in ("thumb", "index"):  # the left index's last link is turned a little off the mirror: 0.4 mm there
            assert np.allclose(faces_l[f], faces_r[f] * [1, -1, 1], atol=5e-4)
    # the grasp point is the middle of the widest opening
    faces = sh.contact_points("right", sh.joints("right", 1.0))
    assert np.linalg.norm(0.5 * (faces["thumb"] + faces["index"]) - sh.point("right")) < 0.002


@pytest.mark.parametrize("shape", sorted(wuji.SHAPES))
def test_each_shape_has_its_grasp_point_and_a_right_handed_tool_frame(shape):
    models = kinematics.arm_models("g2_wuji", shape)
    for arm in kinematics.ARMS:
        m = models[arm]
        assert m.hand.dexterous and m.hand.shape == shape
        assert np.allclose(m.grasp_offset[:3, 3], wuji.SHAPES[shape].point(arm))
        t = m.tool_in_end
        assert np.allclose(t.T @ t, np.eye(3), atol=1e-9) and np.linalg.det(t) > 0.999
        # the approach is the end link's z but for tips and clamp, whose fingertips meet off it
        a = np.asarray(wuji.SHAPES[shape].approach, float) * ([1, -1, 1] if arm == "left" else 1)
        assert np.allclose(t[:, 0], a / np.linalg.norm(a))
        assert np.allclose(t[:, 0], [0, 0, 1]) == (shape not in ("tips", "clamp"))
    # pointing straight down at yaw 0, roll 0, both hands close along y (mirror images)
    yl = models["left"].tool_in_end[:, 1]
    yr = models["right"].tool_in_end[:, 1]
    assert np.allclose(yl * [1, -1, 1], -yr, atol=1e-9)


def test_the_flat_start_has_both_hands_pointing_forward_near_roll_zero():
    _, d = _driver()
    for arm in d.arms:
        p, y, r = d.start_angles[arm]
        assert abs(p) < 5 and abs(y) < 8 and abs(r) < 5
    assert d.dexterous and all(d.hands[a].shape == "flat" for a in d.arms)


# -- robot.hand ---------------------------------------------------------------------------------------------
def test_a_change_of_shape_is_one_paced_chunk_and_moves_the_grasp_point():
    link, d = _driver()
    before = d.grasp_pose("right")[:3, 3].copy()
    end = d.frame.end_link("right")
    res = d.hand("right", "pinch")
    assert link.dispatches == 1 and res.steps == len(link.chunks[0])
    rows = link.chunks[0]
    q = [np.asarray(r["grip"]["right"], float) for r in rows]
    step = max(float(np.max(np.abs(b - a))) for a, b in zip(q, q[1:]))
    assert step <= D.HAND_RAD_S * d.row_s + 1e-9
    target = D.targets("right", wuji.PINCH, 1.0, {})
    assert np.allclose(q[-1], target)
    settle = math.ceil(D.HAND_SETTLE_S / d.row_s - 1e-9)
    assert all(np.allclose(v, target) for v in q[-settle:])
    # the left hand and the arms held
    assert all(np.allclose(r["left"], link.first.arm_joints("left")) for r in rows)
    assert all(np.allclose(r["grip"]["left"], link.first.effector("left")) for r in rows)
    after = d.grasp_pose("right")[:3, 3]
    assert np.allclose(after, (end @ np.r_[wuji.PINCH.point("right"), 1.0])[:3], atol=1e-6)
    assert np.linalg.norm(after - before) > 0.04
    # a change of shape opens the new one: an open hand, not a missed close
    assert res.was == "flat" and res.shape == "pinch" and res.opening == 1.0 and res.holding is None and res.opened
    assert "grasp point now" in str(res) and "where the pads meet" in str(res)


def test_the_angles_last_asked_carry_over_into_the_new_shape():
    _, d = _driver()
    d.goto("right", by=(0.0, 0.0, 0.05), pitch=90, yaw=0, roll=0)
    rot_before = d.models["right"].end_rotation(motion.rotation_of(*d.asked["right"]))
    d.hand("right", "pinch")
    rot_after = d.models["right"].end_rotation(motion.rotation_of(*d.asked["right"]))
    assert np.allclose(rot_before, rot_after, atol=1e-3)  # the angles are kept rounded
    # pointing down, the pinch's yaw differs from the flat hand's, the wrist being the same
    assert abs(d.asked["right"][0] - 90.0) < 1.0


def test_a_pinch_on_something_two_centimetres_wide_holds_it():
    link, d = _driver(pinch={"right": 0.02})
    d.hand("right", "pinch")
    res = d.hand("right", opening=0.0)
    assert res.holding is True and set(res.holders) == {"thumb", "index"} and d.catches["right"] == 1
    assert abs(res.gap_m - 0.02) < 0.002 and "holding" in str(res) and "not a grasp" not in str(res)
    assert d.squeezing("right")
    status = str(d.arm_status("right"))
    assert "hand pinch, opening 0.00, holding" in status
    # opening wide lets go: the hand is open, not a close that missed
    link.pinch = {}
    res = d.hand("right", opening=1.0)
    assert res.holding is None and res.opened and not d.squeezing("right")
    assert "open: nothing between the thumb and index" in str(res) and "closed without stopping" not in str(res)


def test_a_pinch_that_closes_on_nothing_is_empty():
    _, d = _driver()
    d.hand("right", "pinch")
    res = d.gripper("right", "close")
    assert isinstance(res, D.Hand) and res.holding is False and d.catches["right"] == 0
    assert "empty" in str(res)


def test_a_wrap_catch_holds_once_a_lift_leaves_its_fingers_stopped():
    link, d = _driver(bar={"left": 0.6})
    d.hand("left", "wrap")
    res = d.hand("left", opening=0.0)
    # the thumb closes against nothing: the fingers may have stopped on a top they came down on
    assert res.holding is None and res.unsure and len(res.holders) == 4 and d.catches["left"] == 0
    assert "caught, not yet known to hold" in str(res) and "holding:" not in str(res)
    assert "Lift the hand 2 cm above where it caught and look before carrying it" in str(res)
    assert "not yet known to hold it" in str(d.arm_status("left"))
    # a move to the side tells nothing yet
    move = d.goto("left", by=(0.02, 0.0, 0.0))
    assert not move.dropped and d.hands["left"].unsure and d.holding("left") is None
    # the lift leaves the fingers stopped: it holds
    move = d.goto("left", by=(0.0, 0.0, 0.02))
    assert not move.dropped and d.holding("left") is True and d.catches["left"] == 1
    assert not d.hands["left"].unsure and "still stop on what they caught" in str(move)
    assert "hand wrap, opening 0.00, holding" in str(d.arm_status("left"))
    # the same wrap closed again keeps its hold
    res = d.hand("left", opening=0.05)
    assert res.holding is True and not res.unsure and d.catches["left"] == 1
    # the fingers close further but still stop well short: a note, not Dropped
    link.bar = {"left": 0.4}
    move = d.goto("left", by=(0.0, 0.0, 0.01))
    assert not move.dropped and d.holding("left") is True and "closed up to" in str(move)
    # they come near their targets: it let go
    link.bar = {"left": 0.2}
    move = d.goto("left", by=(0.0, 0.0, 0.01))
    assert move.dropped and move.halt == "Dropped" and d.holding("left") is False
    assert "what the left hand held slipped out on the way" in str(move) and "gripper" not in str(move)


def test_a_wrap_catch_whose_fingers_close_at_the_lift_held_nothing():
    link, d = _driver(bar={"right": 0.6})
    d.hand("right", "wrap")
    d.hand("right", opening=0.0)
    assert d.hands["right"].unsure
    link.bar = {}  # they had stopped on its top: they close as the hand rises
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert move.dropped and move.halt == "Dropped" and d.holding("right") is False and d.catches["right"] == 0
    assert "stayed behind" in str(move) and "gripper" not in str(move)
    st = d.hands["right"]
    assert not st.unsure and st.holders == () and st.touching == ()  # nothing still "touching"
    assert "touching" not in str(d.arm_status("right"))


def test_a_wrap_holds_at_once_with_the_palm_up_or_the_thumb_against_it():
    turn = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])  # the end link's -y to +z
    assert D.palm_up("right", turn) and not D.palm_up("left", turn)
    assert D.palm_up("left", turn.T) and not D.palm_up("right", np.eye(3))
    # the thumb, set on its own, stopped on it too: an opposed grasp
    thumb = wuji.finger_joints("thumb", 0.3, "left")
    link, d = _driver(bar={"left": 0.6}, stuck={"left": {"thumb": thumb}})
    d.hand("left", "wrap", fingers={"thumb": 1.0})
    res = d.hand("left", opening=0.0)
    assert res.holding is True and not res.unsure and d.catches["left"] == 1


def test_a_hand_opened_fully_holds_nothing_and_held_apart_is_not_a_grasp():
    # an open command whose fingers stopped short of open (not "holding")
    held = {f: wuji.PINCH.joints("right", 0.4)[wuji.FIRST[f]:wuji.FIRST[f] + 4] for f in ("thumb", "index")}
    link, d = _driver(stuck={"right": held})
    d.hand("right", "pinch", 0.4)
    res = d.hand("right", opening=1.0)
    assert res.holding is None and res.opened and "holding" not in str(res) and d.catches["right"] == 0
    # the pads held wider than a pinch opens: not a grasp, on the first line
    flat = wuji.FLAT.joints("right", 1.0)
    link.stuck = {"right": {f: flat[wuji.FIRST[f]:wuji.FIRST[f] + 4] for f in ("thumb", "index")}}
    res = d.hand("right", opening=0.0)
    lines = str(res).splitlines()
    assert res.holding is None and res.apart_m > D.widest_pinch_m("right") + D.APART_M
    assert lines[1].startswith("  not a grasp: the thumb and index stopped with their pads")
    assert "3.0 cm" in lines[1] and "holding" not in str(res) and d.catches["right"] == 0
    assert "not a grasp" in str(d.arm_status("right"))


def _stuck_at(sh: wuji.Shape, side: str, gap: float) -> dict:
    """The closing finger of tips or clamp held where its faces are ``gap`` m apart (something that thick between)."""
    s = slice(wuji.FIRST[sh.closer], wuji.FIRST[sh.closer] + 4)
    return {sh.closer: sh.joints(side, _opening_at(sh, side, gap))[s]}


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_tips_and_clamp_catch_what_their_closing_finger_stops_on_and_hold_it_once_lifted(name):
    sh = wuji.SHAPES[name]
    names = list(D.CONTACT_NAMES[name].values())
    link, d = _driver()
    res = d.hand("right", name)
    assert res.opened and res.holding is None and res.was == "flat"
    assert "open: nothing between the thumb and index" in str(res)
    assert [n for n, _ in res.faces] == names and "  faces: " in str(res)
    # something 1 cm thick stops the closing finger; the other one is not driven toward anything and reads as sent.
    # The closing finger stops as well on a surface under the fingers or something beside them, so this is a catch
    # not yet known to hold (read as held, such stops had the perception carry the nearest object along, and the
    # lift say that what it held slipped out)
    link.stuck = {"right": _stuck_at(sh, "right", 0.01)}
    res = d.hand("right", opening=0.0)
    text = str(res)
    assert res.holding is None and res.unsure and res.holders == (sh.closer,) and d.catches["right"] == 0
    assert abs(res.gap_m - 0.01) < 0.0005
    assert text.splitlines()[1].startswith(f"  caught, not yet known to hold: the {sh.closer} stopped on something (")
    assert f"in {name} the {D._stays(sh)} stays put (it is not driven toward the {sh.closer})" in text
    assert "lift the hand 2 cm above where it caught and look before carrying it" in text and "holding:" not in text
    assert "touching:" not in text and "not a grasp" not in text
    # the faces as read (in the world frame of goto's points), the gap between them
    a, b = (np.array(xyz) for _, xyz in res.faces)
    assert abs(np.linalg.norm(a - b) - 0.01) < 0.005
    status = str(d.arm_status("right"))
    assert f"hand {name}, opening 0.00, caught something with the {sh.closer} (" in status
    assert "not yet known to hold it" in status and all(n in status for n in names)
    # the lift counts from where it caught: the status gives the height to lift the grasp point to, and .unsure as
    # a Hand's (robot.state().right.unsure, not an AttributeError)
    caught_z = d.hands["right"].caught_z
    assert f"(lift the grasp point to z {caught_z + 0.02:.3f}, 2 cm above where it caught, and look)" in status
    assert d.arm_status("right").unsure is True and d.arm_status("right").holding is None
    # a move to the side tells nothing yet
    move = d.goto("right", by=(0.02, 0.0, 0.0))
    assert not move.dropped and d.hands["right"].unsure and d.holding("right") is None
    # the lift leaves the closing finger stopped: it holds
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert not move.dropped and d.holding("right") is True and d.catches["right"] == 1
    assert f"the {sh.closer} still stops on what it caught now that the hand is raised: the hand holds it" in str(move)
    assert abs(d.held_gap["right"] - 0.01) < 0.0005
    status = str(d.arm_status("right"))
    assert f"hand {name}, opening 0.00, holding (the {sh.closer} stopped on it, " in status
    assert d.arm_status("right").unsure is False and d.arm_status("right").holding is True
    # the same shape closed again keeps its hold
    res = d.hand("right", opening=0.05)
    assert res.holding is True and not res.unsure and d.catches["right"] == 1
    assert str(res).splitlines()[1].startswith(f"  holding: the {sh.closer} stopped on something (")
    assert f"in {name} the {D._stays(sh)} stays put and the {sh.closer} stops as well on anything else" in str(res)
    # it slips out on the way: Dropped
    link.stuck = {}
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert move.dropped and move.halt == "Dropped" and d.holding("right") is False
    assert "what the right hand held slipped out on the way" in str(move)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_tips_or_clamp_catch_whose_closing_finger_closes_at_the_lift_held_nothing(name):
    # the closing finger stopped on the table under the fingertips (the finger that stays put tells nothing: it is
    # not driven toward anything)
    sh = wuji.SHAPES[name]
    link, d = _driver()
    d.hand("right", name)
    link.stuck = {"right": _stuck_at(sh, "right", 0.012)}
    res = d.hand("right", opening=0.0)
    assert res.holding is None and res.unsure and d.catches["right"] == 0 and d.holding("right") is None
    link.stuck = {}  # it closes as the hand rises
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert move.dropped and move.halt == "Dropped" and d.holding("right") is False and d.catches["right"] == 0
    assert (f"the {sh.closer} of the right hand closed on the way: what it had stopped on stayed behind or slipped "
            "away") in str(move)
    st = d.hands["right"]
    assert not st.unsure and st.holders == () and st.touching == ()
    assert "touching" not in str(d.arm_status("right"))


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_tips_or_clamp_close_on_nothing_or_up_to_the_other_finger_is_empty(name):
    sh = wuji.SHAPES[name]
    link, d = _driver()
    d.hand("right", name)
    res = d.gripper("right", "close")
    assert res.holding is False and d.catches["right"] == 0 and res.gap_m == 0.0  # past the other face: read as 0
    assert f"empty: the {sh.closer} closed without stopping on anything" in str(res) and "-0.0" not in str(res)
    # stopped 1 mm short of the other face: a part that thin, or nothing - the readings cannot tell, and say so ("too
    # near to hold anything between them" would say that nothing could be there)
    d.hand("right", opening=1.0)
    link.stuck = {"right": _stuck_at(sh, "right", 0.001)}
    res = d.hand("right", opening=0.0)
    text = str(res)
    assert res.holding is False and sh.closer in res.touching and d.catches["right"] == 0
    assert text.splitlines()[1].startswith("  too near to tell: ")
    assert "a part that thin between them, or nothing" in text
    assert "too near to hold" not in text and "touching:" not in text and "without stopping" not in text
    status = str(d.arm_status("right"))
    assert "too near to tell (" in status and "touching something" not in status and "too near to hold" not in status
    # a dry run gives no faces
    dry = d.hand("left", name, dry_run=True)
    assert dry.dry_run and "faces:" not in str(dry)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_tips_or_clamp_hold_lost_with_the_closing_finger_still_stopped_is_empty_and_touching(name):
    # held at 3 cm, the closing finger closed to 7 mm on the way, still short of its target - the status must not say
    # it stopped "too near to hold anything between them", nor the same close sent again print 0.0 cm, nor a close
    # sent again on that reading count a second catch
    sh = wuji.SHAPES[name]
    link, d = _driver()
    d.hand("right", name)
    link.stuck = {"right": _stuck_at(sh, "right", 0.03)}
    d.hand("right", opening=0.0)
    d.goto("right", by=(0.0, 0.0, 0.02))
    assert d.holding("right") is True and d.catches["right"] == 1
    link.stuck = {"right": _stuck_at(sh, "right", 0.007)}
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert move.dropped and d.holding("right") is False and sh.closer in d.hands["right"].touching
    status = str(d.arm_status("right"))
    assert "too near" not in status and f"empty, the {sh.closer} touching something" in status
    res = d.hand("right", opening=0.0)  # the same close again: nothing is sent, the hand is read as it is
    text = str(res)
    assert res.steps == 0 and "already so" in text and abs(res.gap_m - 0.007) < 0.0005 and len(res.faces) == 2
    assert f"  empty: it holds nothing ({D.gap_words(name, res.gap_m)})" in text and "0.0 cm" not in text
    assert f"  touching: the {sh.closer} stopped short" in text and "too near" not in text and "faces:" in text
    res = d.gripper("right", 0.01)  # a near-identical close: a new catch, not yet known to hold - not a second one
    assert res.unsure and res.holding is None and d.catches["right"] == 1


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_tips_or_clamp_close_sent_again_reads_the_hand_as_it_is(name):
    # the result of a close sent again (already so) has the gap and the faces too
    sh = wuji.SHAPES[name]
    link, d = _driver()
    d.hand("right", name)
    link.stuck = {"right": _stuck_at(sh, "right", 0.01)}
    d.hand("right", opening=0.0)
    res = d.gripper("right", 0)
    assert res.steps == 0 and res.unsure and abs(res.gap_m - 0.01) < 0.0005 and len(res.faces) == 2
    assert "caught, not yet known to hold" in str(res) and "  faces: " in str(res)
    d.goto("right", by=(0.0, 0.0, 0.02))
    res = d.gripper("right", 0)
    text = str(res)
    assert res.steps == 0 and res.holding is True and abs(res.gap_m - 0.01) < 0.0005
    assert f"holding: the {sh.closer} stopped on something ({D.gap_words(name, res.gap_m)})" in text
    assert "  faces: " in text
    # a dry run still says only where the grasp point would be
    dry = d.hand("right", opening=0.0, dry_run=True)
    assert dry.gap_m is None and dry.faces == ()


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_an_opening_does_not_move_a_closing_finger_set_on_its_own(name):
    # the closer set by fingers= keeps its setting: the result must not say it "closed without stopping on
    # anything", nor robot.state() keep the opening before
    sh = wuji.SHAPES[name]
    link, d = _driver()
    d.hand("right", name, fingers={sh.closer: 0.3})
    n = link.dispatches
    res = d.gripper("right", 0)
    text = str(res)
    assert link.dispatches == n and res.steps == 0 and res.holding is False
    assert "closed without stopping" not in text
    assert f"  empty: the {sh.closer}, set on its own, has not stopped on anything" in text
    assert f"the {sh.closer} is set on its own (fingers=), so the opening does not move it" in text
    assert f"hand {name}, opening 0.00 ({sh.closer} set on its own), empty" in str(d.arm_status("right"))
    assert d.grip_goal["right"] == 0.0


def test_tips_and_clamp_measure_from_the_finger_that_stays_where_it_is_set_on_its_own():
    # tips' thumb set on its own opens it wider than tips opens - a stop there must not read as held apart ("not a
    # grasp"); nor clamp's index set straight read the thumb 0.0 cm from the plane of its side, the index 3.9 cm
    # away
    tips, clamp = wuji.TIPS, wuji.CLAMP
    own = {"thumb": wuji.finger_joints("thumb", 0.3, "right")}
    assert D.widest_gap_m(tips, "right", own) > D.widest_gap_m(tips, "right") + 0.03
    link, d = _driver()
    d.hand("right", "tips", fingers={"thumb": 0.3})
    s = slice(wuji.FIRST["index"], wuji.FIRST["index"] + 4)
    link.stuck = {"right": {"index": tips.joints("right", 0.5)[s]}}
    res = d.hand("right", opening=0.0)
    assert res.apart_m is None and "not a grasp" not in str(res) and res.unsure
    assert res.gap_m > D.widest_gap_m(tips, "right") + D.APART_M  # the faces' distance, past what tips opens alone
    link, d = _driver()
    d.hand("right", "clamp", fingers={"index": 0.0})
    res = d.gripper("right", "close")
    a, b = (np.array(xyz) for _, xyz in res.faces)
    assert res.holding is False and abs(res.gap_m - float(np.linalg.norm(a - b))) < 0.001 and res.gap_m > 0.03
    assert "thumb 0.0 cm from the index finger's side" not in str(res)


def test_gaps_below_zero_read_as_zero():
    # max(-0.0, 0.0) is -0.0, which would print "-0.0 cm"
    assert D.gap_words("clamp", -0.0) == "thumb 0.0 cm from the index finger's side"
    assert D.gap_words("tips", round(-0.00003, 4)) == "fingertips 0.0 cm apart"
    assert D.stopped_words("clamp", -0.0) == "the thumb stopped 0.0 cm from the index finger's side"
    assert D.stopped_words("tips", -0.004) == "the index stopped with the fingertips 0.0 cm apart"
    assert "-0.0" not in "".join(D.card_lines())


@pytest.mark.parametrize("runtime", ["libuipc", "newton"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_where_the_readings_cannot_tell_tips_and_clamp_give_no_faces(runtime, name):
    # the faces come from the same readings that cannot tell what the fingers meet there
    link = WujiLink()
    link.runtime = runtime
    d = motion.RobotDriver(link)
    d.hand("right", name)
    res = d.gripper("right", "close")
    again = d.gripper("right", "close")
    assert res.untold and res.faces == () and again.faces == () and "faces:" not in str(res) + str(again)
    # nor a gap (it would be made of those readings)
    assert res.gap_m is None and again.gap_m is None
    status = str(d.arm_status("right"))
    assert "touching or holding cannot be told here" in status
    assert not any(n in status for n in D.CONTACT_NAMES[name].values())


# -- tips and clamp: more cases ------------------------------------------------------------------------------------
def _carry_scene():
    """A DepthScene whose carry is the real one (grasped, released, _place), without SAM3."""
    from collections import OrderedDict

    from hexashell.vision.rgbd import DepthScene

    class Scene(DepthScene):
        def __init__(self):  # noqa: D107 - no client, no pictures
            self.log = lambda event: None
            self.records, self.carried, self.by_hand, self.hands = {}, {}, {}, {}
            self.masks = OrderedDict()

        def bind(self, get_views, hand=None, *, hands=None):
            self.get_views, self.hands = get_views, dict(hands or {})

    return Scene()


@pytest.mark.parametrize("lift", [0.02, 0.05])
@pytest.mark.parametrize("name", ["tips", "clamp", "wrap"])
def test_the_perception_carries_a_catch_a_lift_confirmed_from_where_it_was_caught(name, lift):
    # told of the hold after the lift that confirmed it, the perception looked for the part at the lifted hand: it took
    # the part 2 cm lower than it was after a 2 cm lift, and found nothing after a 5 cm one (the set-down 64 mm off)
    from hexashell.benches.robocoliseum.host import ColiseumHost
    from hexashell.robot.results import Thing
    from hexashell.vision.rgbd import _Record

    link = WujiLink(bar={"right": 0.6} if name == "wrap" else None)
    scene = _carry_scene()
    host = ColiseumHost(link, scene=scene)
    d = host.driver
    host.dispatch("hand", ("right", name), {})
    at = d.grasp_pose("right")[:3, 3].copy()
    part = Thing(id=1, label="part", found=True, center_xyz=tuple(at), size=(0.02, 0.01, 0.01))
    scene.records[1] = _Record(thing=part, points=np.zeros((0, 3)), text=None)
    if name != "wrap":
        link.stuck = {"right": _stuck_at(wuji.SHAPES[name], "right", 0.01)}
    host.dispatch("hand", ("right", None, 0.0), {})
    assert d.hands["right"].unsure and scene.carried == {}
    host.dispatch("goto", ("right",), {"by": (0.0, 0.0, lift)})
    assert d.holding("right") is True and sorted(scene.carried) == [1]
    assert abs(float(d.catch_pose("right")[2, 3]) - at[2]) < 0.002  # where it caught, not where the lift left it
    assert np.allclose(scene._place(1, scene.records[1]), d.grasp_pose("right")[:3, 3], atol=0.002)  # it rose along
    host.dispatch("goto", ("right",), {"by": (0.04, 0.0, 0.0)})
    down = d.grasp_pose("right")[:3, 3].copy()
    link.stuck, link.bar = {}, {}
    host.dispatch("gripper", ("right", "open"), {})
    assert scene.carried == {} and np.allclose(scene._place(1, scene.records[1]), down, atol=0.002)


@pytest.mark.parametrize("name", ["pinch", "tips", "clamp", "wrap"])
def test_an_open_sent_again_reads_open(name):
    # an open sent to an open hand (already so) read "empty: ... closed without stopping on anything"
    _, d = _driver()
    first = d.hand("right", name)
    again = d.gripper("right", "open")
    text = str(again)
    assert again.steps == 0 and "already so" in text and again.opened and again.holding is None
    assert text.splitlines()[1] == str(first).splitlines()[1] and "  open: nothing between the " in text
    assert "without stopping" not in text and "empty" not in text


@pytest.mark.parametrize("name", ["tips", "clamp"])
@pytest.mark.parametrize("ending", ["holds", "lost"])
def test_tips_and_clamp_name_only_their_closing_finger_as_catching_and_holding(name, ending):
    # the finger that stays put read stopped too (on the surface its fingertip reaches below the grasp point, say): the
    # status line and the notes said "the thumb and index" caught, held or closed - the closing one alone does; the
    # other is touching something
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    link, d = _driver()
    d.hand("right", name)
    s = slice(wuji.FIRST[stays], wuji.FIRST[stays] + 4)
    q = sh.joints("right", 1.0)[s].copy()
    q[1] += 0.12
    link.stuck = {"right": {**_stuck_at(sh, "right", 0.012), stays: q}}
    res = d.hand("right", opening=0.0)
    text = str(res)
    assert res.unsure and res.holders == (sh.closer,) and stays in res.touching
    assert (f"  touching: the {stays} stopped short of where it was sent (something is in the way, and it presses "
            "on it)") in text
    status = str(d.arm_status("right"))
    assert f"caught something with the {sh.closer} (" in status and f", the {stays} touching something" in status
    if ending == "holds":
        move = d.goto("right", by=(0.0, 0.0, 0.02))
        assert d.holding("right") is True and d.catches["right"] == 1
        assert (f"  note: the {sh.closer} still stops on what it caught now that the hand is raised: the hand holds "
                "it") in str(move)
        assert f"holding (the {sh.closer} stopped on it, " in str(d.arm_status("right"))
    else:
        link.stuck = {}
        move = d.goto("right", by=(0.0, 0.0, 0.02))
        assert move.dropped and (f"the {sh.closer} of the right hand closed on the way: what it had stopped on stayed "
                                 "behind or slipped away") in str(move)
    assert "thumb and index" not in str(move)


@pytest.mark.parametrize("name", ["tips", "clamp", "wrap"])
def test_a_lift_given_the_grip_the_hand_has_confirms_its_catch(name):
    # goto(..., grip=0) - the opening the hand had - judged the hand anew: a catch not yet known to hold started over
    # where the lift meant to confirm it ended, and the result said nothing
    link, d = _driver(bar={"right": 0.6} if name == "wrap" else None)
    d.hand("right", name)
    if name != "wrap":
        link.stuck = {"right": _stuck_at(wuji.SHAPES[name], "right", 0.012)}
    d.hand("right", opening=0.0)
    assert d.hands["right"].unsure and d.catches["right"] == 0
    move = d.goto("right", by=(0.0, 0.0, 0.02), grip=0.0)
    assert d.holding("right") is True and not d.hands["right"].unsure and d.catches["right"] == 1
    assert "still stop" in str(move) and "now that the hand is raised: the hand holds it" in str(move)
    # a grip that changes the opening still judges the hand anew: opened, it holds nothing (and lost nothing)
    move = d.goto("right", by=(0.0, 0.0, 0.02), grip=1.0)
    assert d.holding("right") is not True and not d.hands["right"].unsure and not move.dropped


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_goto_grip_says_it_does_not_move_a_closing_finger_set_on_its_own(name):
    sh = wuji.SHAPES[name]
    _, d = _driver()
    d.hand("right", name, fingers={sh.closer: 0.3})
    move = d.goto("right", by=(0.0, 0.0, 0.02), grip=0.0)
    assert f"the {sh.closer} is set on its own (fingers=), so grip= does not move it" in str(move)
    assert "set on its own" not in str(d.goto("right", by=(0.0, 0.0, 0.02)))


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_an_open_hand_whose_closing_finger_set_on_its_own_presses_on_something(name):
    # the closing finger set on its own and stopped short of it read "open: nothing between" above its touching line,
    # and a close then - nothing moves - gave no verdict
    sh = wuji.SHAPES[name]
    link, d = _driver()
    link.stuck = {"right": _stuck_at(sh, "right", 0.01)}
    res = d.hand("right", name, fingers={sh.closer: 0.9})
    text = str(res)
    assert res.opened and res.holding is None and sh.closer in res.touching
    assert "nothing between" not in text and text.splitlines()[1] == f"  open ({D.gap_words(name, res.gap_m)})"
    assert f"  touching: the {sh.closer} stopped short of where it was sent" in text
    res = d.gripper("right", 0)
    assert res.steps == 0 and res.unsure and res.holders == (sh.closer,) and abs(res.gap_m - 0.01) < 0.0005
    assert "  caught, not yet known to hold: " in str(res)
    assert f"the {sh.closer} is set on its own (fingers=), so the opening does not move it" in str(res)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_goto_closing_with_the_closing_finger_set_on_its_own_judges_what_it_presses_on(name):
    # the fingers' targets the same, goto's grip= moved as without it: a close with the closing finger set on its own
    # and pressing on something gave no verdict, and hand()'s close after it, the opening then the same, none either
    sh = wuji.SHAPES[name]
    link, d = _driver()
    link.stuck = {"right": _stuck_at(sh, "right", 0.01)}
    d.hand("right", name, fingers={sh.closer: 0.9})
    move = d.goto("right", by=(0.0, 0.0, 0.0), grip=0.0)
    assert f"the {sh.closer} is set on its own (fingers=), so grip= does not move it" in str(move)
    st = d.hands["right"]
    assert st.unsure and st.holders == (sh.closer,) and d.holding("right") is None and d.catches["right"] == 0
    # the same opening again, lifting: the catch it confirms is the one made at the close
    d.goto("right", by=(0.0, 0.0, 0.03), grip=0.0)
    assert d.holding("right") is True and not d.hands["right"].unsure and d.catches["right"] == 1


def test_a_pinch_measures_how_wide_it_opens_with_its_thumb_set_on_its_own():
    # the widest opening follows fingers=, for a pinch too, and the words say where a narrower opening than the
    # card's comes from
    own = {"thumb": wuji.finger_joints("thumb", 0.6, "right")}
    widest = D.widest_gap_m(wuji.PINCH, "right", own)
    assert widest < D.widest_pinch_m("right") - 0.01
    link, d = _driver(pinch={"right": 0.03})
    d.hand("right", "pinch", fingers={"thumb": 0.6})
    res = d.hand("right", opening=0.0)
    assert res.holding is None and abs(res.apart_m - 0.03) < 0.001 and d.catches["right"] == 0
    assert f"wider than a pinch opens ({100 * widest:.1f} cm with the thumb set on its own)" in str(res)
    # unset, the same stop is a hold
    link, d = _driver(pinch={"right": 0.03})
    d.hand("right", "pinch")
    res = d.hand("right", opening=0.0)
    assert res.holding is True and res.apart_m is None and d.catches["right"] == 1


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_finger_set_to_its_own_pose_reads_as_unset_and_a_set_closer_gives_the_faces_distance(name):
    # set on its own at all - even to its own pose - the finger that stays put made the gap the faces' distance: faces
    # that meet 2-4 mm off each other read a close on nothing as 0.4 cm apart and stops under 1.5 mm as caught
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    own = list(np.degrees(sh.joints("right", 1.0)[wuji.FIRST[stays]:wuji.FIRST[stays] + 4]))
    for stop in (None, 0.001, 0.01):
        seen = []
        for fingers in (None, {stays: own}):
            link, d = _driver()
            d.hand("right", name, fingers=fingers)
            if stop is not None:
                link.stuck = {"right": _stuck_at(sh, "right", stop)}
            res = d.hand("right", opening=0.0)
            seen.append((res.holding, res.unsure, res.gap_m, str(res).splitlines()[1]))
        # .gap_m is unrounded: the pose's round trip through degrees moves it
        # by well under a micrometre
        (held, unsure, gap, line), again = seen
        assert (held, unsure, line) == (again[0], again[1], again[3]), (stop, seen)
        assert (gap is None) == (again[2] is None) and (gap is None or abs(gap - again[2]) < 1e-6), (stop, seen)
    # the closing finger set on its own, off the closing line: the gap is the faces' distance (a centimetre more than
    # its part along that line)
    _, d = _driver()
    res = d.hand("right", name, fingers={sh.closer: 0.3})
    a, b = (np.array(xyz) for _, xyz in res.faces)
    assert abs(res.gap_m - float(np.linalg.norm(a - b))) < 0.001
    along, off = wuji.face_offsets(sh, "right", d.frame.effector("right"))
    assert off > D.FACING_M and res.gap_m > along + 0.005


def test_counts_as_held_is_not_in_any_hands_prompt():
    # "a catch counts as held only once a lift leaves it stopped" would read like a judging rule beside the rules'
    # scoring "counts"
    from hexashell.runtime import card

    for variant in ("hands", "hands_native"):
        text = " ".join(card.system_prompt("robocoliseum", variant=variant).split())
        assert "counts as held" not in text and "is known to hold only once a lift leaves it stopped" in text
        # the gap text reads plainly, 'across' the closing line is not used, and the yaw-0 sentence keeps its yaw 0 /
        # yaw 90 pair together
        assert ("if `abs(h.gap_m - width) > 0.01`, something else stopped the closing finger (`width`: the part's "
                "thickness along the closing line") in text and "across the closing line" not in text
        assert "for them yaw + 180 turns the wrist round" in text and "clamp's faces forward, tilted up" in text
        assert ("at yaw 0 every shape closes along y (left and right), at yaw 90 along x (forward and back); in "
                "general across the heading. At yaw 0 the left palm of flat, wrap and point faces the robot's right "
                "and the right palm its left") in text and "a little up" not in text
    native = " ".join(card.system_prompt("robocoliseum", variant="hands_native").split())
    assert "for tips and clamp, where the result gives a gap, also test it: if `abs(h.gap_m - width)" in native


def test_the_hands_texts_say_where_the_lift_counts_from_and_what_each_word_refers_to():
    # the 2 cm lift that tells a catch counts from where it caught; the tips and clamp bullet does not run on after a
    # colon, nor its "Each" read as each of the two faces; "where it points" and "the gaps ... at each" have a clear
    # noun; robot.state().<arm> has .unsure; the hand() docstring puts an open hand and a gap held apart in the None
    # list, and a catch whose fingers close in the Dropped clause
    import inspect

    from hexashell.benches.robocoliseum import proxy
    from hexashell.runtime import card

    for variant in ("hands", "hands_native"):
        text = " ".join(card.system_prompt("robocoliseum", variant=variant).split())
        # tips' and clamp's catch holds once the lift leaves it stopped and still
        assert ("is known to hold only once a lift leaves it stopped and still, neither finger moving on it. Before "
                "that lift, compare the gap in the result with what should be between them") in text
        assert "leaves it stopped: compare" not in text
        assert ("Tips and clamp each point their own way, not the wrist's (the task card says which, how far below "
                "the grasp point the hand reaches") in text and "Each has its own pointing direction" not in text
        assert "for them yaw + 180 turns the wrist round - the task card says where the wrist points)" in text
        assert "the gaps of pinch, tips and clamp at several openings" in text and "and clamp at each" not in text
        assert "`.holding` and `.unsure` (as a Hand's)" in text
        assert ("(`.unsure` True: lift the hand 2 cm above where it caught; that lift's result says whether the "
                "fingers still stop on it - and, for tips and clamp, whether both kept still: if they moved, a note "
                "says how far, and a lift to 2 cm above where they moved tells)") in text
        assert "(`.unsure`: lift" not in text
        # 06_checking: the lift that settles a catch, and the words that mean a step did not go as planned
        assert "`.unsure` True until a lift to 2 cm above where it caught leaves its fingers stopped" in text
        assert ("`empty`, `not a grasp` or `too near to tell` after a close, `touching`, and notes that report a "
                "problem mean the step did not go as planned") in text
        assert "stopped on something: lift the hand 2 cm above where it caught, and that result says whether" in text
        assert "first lift the hand 2 cm above where it caught: that result says whether it holds" in text
        assert "lift 2 cm" not in text, variant
    doc = " ".join(inspect.getdoc(proxy.Robot.hand).split())
    assert ("None for flat and point, an open hand, and a pinch, tips or clamp whose gap something holds wider than "
            "it opens;") in doc
    assert ("once a lift to 2 cm above where they caught left them stopped, and tips' and clamp's two fingers still "
            "(.unsure until then") in doc
    assert "a hold that slips later, or a catch whose fingers close later, raises Dropped in that motion" in doc


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_tips_or_clamp_held_wider_than_they_open_is_not_a_grasp(name):
    sh = wuji.SHAPES[name]
    s = slice(wuji.FIRST[sh.closer], wuji.FIRST[sh.closer] + 4)
    link, d = _driver()
    d.hand("right", name)
    link.stuck = {"right": {sh.closer: wuji.FLAT.joints("right", 1.0)[s]}}
    res = d.hand("right", opening=0.0)
    lines = str(res).splitlines()
    assert res.holding is None and res.apart_m > D.widest_gap_m(sh, "right") + D.APART_M
    assert lines[1].startswith(f"  not a grasp: the {sh.closer} stopped ") and f"wider than {name} opens" in lines[1]
    assert "the thumb stopped with the thumb" not in lines[1] and d.catches["right"] == 0
    assert "not a grasp" in str(d.arm_status("right"))


@pytest.mark.parametrize("name", ["pinch", "tips", "clamp"])
def test_a_gap_held_apart_prints_the_same_cm_in_the_hand_line_and_in_robot_state(name):
    # hand() and robot.state() round the gap held apart once, the same way (rounded twice in the one and once in the
    # other, a pinch held 36.5058 mm apart would read 3.6 cm and 3.7 cm)
    import re

    sh = wuji.SHAPES[name]
    moving = ("thumb", "index") if name == "pinch" else (sh.closer,)
    rows = {f: slice(wuji.FIRST[f], wuji.FIRST[f] + 4) for f in moving}
    shut, flat = np.array(sh.joints("right", 1.0), float), np.array(wuji.FLAT.joints("right", 1.0), float)

    def joints(t: float) -> np.ndarray:  # the moving fingers t of the way from the shape fully open to flat
        q = shut.copy()
        for s in rows.values():
            q[s] = (1 - t) * shut[s] + t * flat[s]
        return q

    def gap(t: float) -> float:
        return float(D.gap_of(sh, "right", joints(t)))

    least = D.widest_gap_m(sh, "right") + D.APART_M + 0.0005
    wanted = (0.0365058, 0.0374658) if name == "pinch" else (least + 0.0010058, least + 0.0015058)
    cm = re.compile(r"(\d+\.\d) cm")
    for want in wanted:
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if (gap(mid) < want) == (gap(1.0) > gap(0.0)) else (lo, mid)
        q = joints(0.5 * (lo + hi))
        link, d = _driver()
        d.hand("right", name)
        link.stuck = {"right": {f: q[s].copy() for f, s in rows.items()}}
        res = d.hand("right", opening=0.0)
        apart = d.hands["right"].apart_m
        assert apart is not None and abs(apart - want) < 1e-6 and res.apart_m == apart, (want, apart, res.apart_m)
        line, status = str(res).splitlines()[1], str(d.arm_status("right"))
        assert line.startswith("  not a grasp: ") and ", not a grasp (" in status, (line, status)
        said = [cm.search(t.split("not a grasp", 1)[1]).group(1) for t in (line, status)]
        assert said == [f"{100 * apart:.1f}"] * 2, (want, said)


# -- tips and clamp: the texts and the gap ----------------------------------------------------------------------
@pytest.mark.parametrize("arm", ["right", "left"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_hand_and_state_judge_a_near_stop_on_the_same_unrounded_gap(name, arm):
    # hand() judged the near stop on the gap rounded to 0.1 mm, robot.state() (as holds() and still_holds()) on the
    # gap as read: at 1.45-1.5 mm hand() said "empty: it holds nothing" where robot.state() said "too near to tell",
    # and a stop at 0.49 mm printed 0.1 cm in the one, 0.0 cm in the other
    sh = wuji.SHAPES[name]
    for mm in (1.45, 1.46, 1.47, 1.48, 1.49, 1.499, 1.501, 1.51, 1.52, 1.53, 1.54, 1.55):
        near = mm < 1.5
        # a fresh close
        link, d = _driver()
        d.hand(arm, name)
        link.stuck = {arm: _stuck_at(sh, arm, mm / 1000)}
        res = d.hand(arm, opening=0.0)
        raw = float(D.gap_of(sh, arm, d.frame.effector(arm)))
        # .gap_m is the gap as read, unrounded: on the same side of 0.15 cm as the verdict (rounded to 0.1 mm
        # it would read 0.0015 under "too near to tell" at 1.45-1.5 mm), and no field of its own for the raw one
        assert abs(raw - mm / 1000) < 1e-6 and res.gap_m == max(0.0, raw), (mm, raw)
        assert (res.gap_m < D.CLOSER_HOLD_GAP_M) == near and not hasattr(res, "raw_gap_m"), (mm, res.gap_m)
        line, status = str(res).splitlines()[1], str(d.arm_status(arm))
        if near:
            assert res.holding is False and not res.unsure, mm
            assert line.startswith(f"  too near to tell: {D.stopped_words(name, raw)} - "), (mm, line)
            assert f", too near to tell ({D.stopped_words(name, raw)}: " in status, (mm, status)
        else:
            assert res.holding is None and res.unsure, mm
            assert line.startswith(f"  caught, not yet known to hold: the {sh.closer} stopped on something "
                                   f"({D.gap_words(name, raw)})"), (mm, line)
            assert f", caught something with the {sh.closer} ({D.gap_words(name, raw)})" in status, (mm, status)
        assert "empty" not in line + status, mm
        # a hold that slips to there on the way, then the same close again (nothing sent: the hand read as it is)
        link, d = _driver()
        d.hand(arm, name)
        link.stuck = {arm: _stuck_at(sh, arm, 0.03)}
        d.hand(arm, opening=0.0)
        d.goto(arm, by=(0.0, 0.0, 0.02))
        assert d.holding(arm) is True
        link.stuck = {arm: _stuck_at(sh, arm, mm / 1000)}
        assert d.goto(arm, by=(0.0, 0.0, 0.02)).dropped and d.holding(arm) is False, mm
        status = str(d.arm_status(arm))
        res = d.hand(arm, opening=0.0)
        text = str(res)
        assert res.steps == 0 and res.holding is False and "already so" in text, mm
        assert (res.gap_m < D.CLOSER_HOLD_GAP_M) == near, (mm, res.gap_m)
        if near:
            assert f", too near to tell ({D.stopped_words(name, raw)}: " in status, (mm, status)
            assert text.splitlines()[1].startswith(f"  too near to tell: {D.stopped_words(name, raw)} - "), (mm, text)
            assert "empty" not in status + text, mm
        else:
            assert f", empty, the {sh.closer} touching something" in status, (mm, status)
            assert f"  empty: it holds nothing ({D.gap_words(name, raw)})" in text, (mm, text)
            assert f"  touching: the {sh.closer} stopped short" in text and "too near" not in status + text, mm
    # stopped 0.45-0.51 mm short: the same centimetres in both (rounded once, where printed)
    for mm in (0.45, 0.49, 0.51):
        link, d = _driver()
        d.hand(arm, name)
        link.stuck = {arm: _stuck_at(sh, arm, mm / 1000)}
        res = d.hand(arm, opening=0.0)
        words = D.stopped_words(name, float(D.gap_of(sh, arm, d.frame.effector(arm))))
        assert f"  too near to tell: {words} - " in str(res)
        assert f"too near to tell ({words}: " in str(d.arm_status(arm))


@pytest.mark.parametrize("name", ["tips", "clamp", "wrap"])
def test_a_catch_moved_down_first_is_confirmed_by_a_lift_above_where_it_caught(name):
    # moved down 3 cm first, the 2 cm lift the results asked for said nothing;
    # counting the lift from the lowest the hand went instead makes a stop on a surface, pressed down and lifted back,
    # read as a hold (test_a_stop_on_a_surface_pressed_down_and_lifted_back_is_not_a_hold).  The lift counts
    # from where it caught, and the texts say so: the status gives the height to lift the grasp point to
    from hexashell.benches.robocoliseum.host import ColiseumHost
    from hexashell.robot.results import Thing
    from hexashell.vision.rgbd import _Record

    link = WujiLink(bar={"right": 0.6} if name == "wrap" else None)
    scene = _carry_scene()
    host = ColiseumHost(link, scene=scene)
    d = host.driver
    host.dispatch("hand", ("right", name), {})
    at = d.grasp_pose("right")[:3, 3].copy()
    part = Thing(id=1, label="part", found=True, center_xyz=tuple(at), size=(0.02, 0.01, 0.01))
    scene.records[1] = _Record(thing=part, points=np.zeros((0, 3)), text=None)
    if name != "wrap":
        link.stuck = {"right": _stuck_at(wuji.SHAPES[name], "right", 0.01)}
    res = host.dispatch("hand", ("right", None, 0.0), {})
    st = d.hands["right"]
    caught = st.caught_z
    assert st.unsure and abs(caught - at[2]) < 0.002
    assert "lift the hand 2 cm above where it caught and look before carrying it" in str(res).lower()
    to = f"(lift the grasp point to z {caught + 0.02:.3f}, 2 cm above where it caught, and look)"
    assert to in str(d.arm_status("right"))
    move = host.dispatch("goto", ("right",), {"by": (0.0, 0.0, -0.03)})
    assert st.unsure and "note:" not in str(move) and scene.carried == {}
    # where it caught stays, and so does the height the status asks for
    assert st.caught_z == caught and to in str(d.arm_status("right"))
    move = host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.02)})  # 2 cm up, still below where it caught
    assert st.unsure and "note:" not in str(move) and scene.carried == {} and d.catches["right"] == 0
    move = host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.03)})  # to 2 cm above where it caught
    assert d.holding("right") is True and not st.unsure and d.catches["right"] == 1
    assert "now that the hand is raised: the hand holds it" in str(move)
    assert "not yet known" not in str(d.arm_status("right"))
    # the perception took up the part where the hand caught it, and it went up with the hand since
    assert sorted(scene.carried) == [1] and abs(float(d.catch_pose("right")[2, 3]) - at[2]) < 0.002
    assert np.allclose(scene._place(1, scene.records[1]), d.grasp_pose("right")[:3, 3], atol=0.002)


@pytest.mark.parametrize("arm", ["right", "left"])
@pytest.mark.parametrize("name", ["tips", "clamp", "wrap"])
def test_a_stop_on_a_surface_pressed_down_and_lifted_back_is_not_a_hold(name, arm):
    # the closing finger (a wrap's fingers) stopped on a surface: it stops only while the grasp point is at most 5 mm
    # above where it first stopped.  Counted from the lowest the hand went since, the lift that confirms a catch would
    # read a stop pressed 2-3 cm down and lifted 2 cm, back where it caught, as "the hand holds it", the host would
    # carry the part, and the next lift say a hold slipped out
    from hexashell.benches.robocoliseum.host import ColiseumHost
    from hexashell.kernel.host import CallFailed
    from hexashell.robot.results import Thing
    from hexashell.vision.rgbd import _Record

    sh = wuji.SHAPES[name]
    for press in (0.015, 0.02, 0.03):
        link, scene = WujiLink(), _carry_scene()
        host = ColiseumHost(link, scene=scene)
        d = host.driver

        def stop(on: bool) -> None:
            if name == "wrap":
                link.bar = {arm: 0.6} if on else {}
            else:
                link.stuck = {arm: _stuck_at(sh, arm, 0.01)} if on else {}

        host.dispatch("hand", (arm, name), {})
        at = d.grasp_pose(arm)[:3, 3].copy()
        part = Thing(id=1, label="part", found=True, center_xyz=tuple(at), size=(0.02, 0.01, 0.01))
        scene.records[1] = _Record(thing=part, points=np.zeros((0, 3)), text=None)
        stop(True)
        host.dispatch("hand", (arm, None, 0.0), {})
        st = d.hands[arm]
        caught = st.caught_z
        assert st.unsure and abs(caught - at[2]) < 0.002
        for dz in (-press, press):  # pressed down, and lifted back to where it caught: it still stops there
            stop(float(d.grasp_pose(arm)[2, 3]) + dz <= caught + 0.005)
            move = host.dispatch("goto", (arm,), {"by": (0.0, 0.0, dz)})
            assert not move.dropped and "note:" not in str(move), (press, dz, str(move))
            assert st.unsure and d.holding(arm) is None and d.catches[arm] == 0, (press, dz)
        assert scene.carried == {} and st.caught_z == caught, press
        # lifted above where it caught, the fingers close: the catch is lost (not a hold that slipped out), and the
        # part stayed where it was
        stop(False)
        with pytest.raises(CallFailed) as lost:
            host.dispatch("goto", (arm,), {"by": (0.0, 0.0, 0.02)})
        assert lost.value.kind == "Dropped" and d.holding(arm) is False and d.catches[arm] == 0, press
        assert f"of the {arm} hand closed on the way: what" in lost.value.text, press
        assert "held slipped out" not in lost.value.text, press
        assert scene.carried == {} and np.allclose(scene._place(1, scene.records[1]), at, atol=1e-9), press


@pytest.mark.parametrize("name", ["pinch", "tips", "clamp", "wrap"])
def test_the_status_of_an_open_hand_does_not_say_empty(name):
    # robot.state() must not say ", empty" right after a change of shape or an open while the Hand line says "open:
    # nothing between ..." (a pinch's and a wrap's too); nor after a partial open (gripper, hand() or goto's grip=),
    # nor keep .holding False where the result's is None; nor that opening sent again read "empty: ... closed
    # without stopping on anything"
    _, d = _driver()
    d.hand("right", name)
    status = d.arm_status("right")
    assert f"hand {name}, opening 1.00" in str(status) and "empty" not in str(status) and status.holding is None
    d.gripper("right", "close")
    status = d.arm_status("right")
    assert f"hand {name}, opening 0.00, empty" in str(status) and status.holding is False
    d.gripper("right", "open")
    status = d.arm_status("right")
    assert "empty" not in str(status) and status.holding is None
    holders = D._and(wuji.SHAPES[name].holders)
    for how in ("gripper", "hand", "goto"):
        for g in (0.5, 0.995):
            _, d = _driver()
            d.hand("right", name)
            d.gripper("right", "close")
            assert d.holding("right") is False
            if how == "goto":
                d.goto("right", by=(0.0, 0.0, 0.01), grip=g)
            else:
                res = d.gripper("right", g) if how == "gripper" else d.hand("right", opening=g)
                assert res.opened and res.holding is None and f"open: nothing between the {holders}" in str(res)
            status = d.arm_status("right")
            assert f"hand {name}, opening {g:.2f}" in str(status), (how, g, str(status))
            assert "empty" not in str(status) and status.holding is None and d.holding("right") is None, (how, g)
            # the same opening sent again: nothing moves, and it reads open as the first one did
            again = d.hand("right", opening=g)
            assert again.steps == 0 and again.opened and again.holding is None, (how, g)
            assert f"  open: nothing between the {holders}" in str(again) and "empty" not in str(again), (how, g)
            # a close after it is judged as before: empty
            res = d.gripper("right", "close")
            assert res.holding is False and not res.opened and "closed without stopping on anything" in str(res)
            assert f"hand {name}, opening 0.00, empty" in str(d.arm_status("right")), (how, g)


@pytest.mark.parametrize("name", ["pinch", "tips", "clamp", "wrap"])
@pytest.mark.parametrize("arm", ["right", "left"])
@pytest.mark.parametrize("how", ["hand", "gripper", "goto"])
def test_an_open_that_moves_nothing_reads_open_in_robot_state_too(name, arm, how):
    # the closing finger set on its own, a close (already so: judged, empty), then an open that moves nothing reads
    # "open" (holding None) in its result and in robot.state(), not holding False; after goto's grip=1 too.  Every
    # finger the opening drives is set on its own: tips' and clamp's closing finger, a pinch's thumb and index, a
    # wrap's four fingers
    sh = wuji.SHAPES[name]
    own = {f: 0.3 for f in ((sh.closer,) if sh.closer else sh.holders)}
    for g in (1.0, 0.5):
        link, d = _driver()
        d.hand(arm, name, fingers=own)
        closed = d.hand(arm, opening=0.0)
        assert closed.steps == 0 and closed.holding is False and d.arm_status(arm).holding is False
        n = link.dispatches
        if how == "goto":
            assert not d.goto(arm, by=(0.0, 0.0, 0.01), grip=g).dropped
        else:
            res = d.hand(arm, opening=g) if how == "hand" else d.gripper(arm, g)
            assert link.dispatches == n and res.steps == 0 and res.opened and res.holding is None, (how, g)
            assert "empty" not in str(res), str(res)
        status = d.arm_status(arm)
        assert status.holding is None and d.holding(arm) is None and "empty" not in str(status), (how, g, str(status))
        # sent again it reads open as well; a close after it is judged as before: empty
        again = d.hand(arm, opening=g)
        assert again.steps == 0 and again.opened and again.holding is None and d.arm_status(arm).holding is None
        res = d.gripper(arm, "close")
        assert res.holding is False and not res.opened and d.arm_status(arm).holding is False, (how, g)


@pytest.mark.parametrize("name", ["tips", "clamp"])
@pytest.mark.parametrize("arm", ["right", "left"])
@pytest.mark.parametrize("before", ["caught", "holds", "apart"])
def test_an_open_that_moves_nothing_keeps_what_the_hand_has_and_a_loss_on_the_way_stays_lost(name, arm, before):
    # an open that moves nothing (the closing finger set on its own) changes only an
    # empty hand - a hold, a catch not yet known to hold and a gap held apart stay as they were -, and goto's grip=
    # that moves nothing in the hand does not turn a hold or a catch lost on the way into an open hand
    sh = wuji.SHAPES[name]
    s = slice(wuji.FIRST[sh.closer], wuji.FIRST[sh.closer] + 4)

    def start():
        link, d = _driver()
        link.stuck = {arm: {sh.closer: wuji.FLAT.joints(arm, 1.0)[s]} if before == "apart"
                      else _stuck_at(sh, arm, 0.01)}
        d.hand(arm, name, fingers={sh.closer: 0.9})
        d.hand(arm, opening=0.0)  # a close that moves nothing: judged on what the closing finger stopped on
        if before == "holds":
            d.goto(arm, by=(0.0, 0.0, 0.03))
        return link, d

    def kept(d) -> bool:
        st, status = d.hands[arm], d.arm_status(arm)
        if before == "holds":
            return d.holding(arm) is True and d.squeezing(arm) and status.holding is True and not st.opened
        if before == "caught":
            return d.holding(arm) is None and st.unsure and status.unsure and not st.opened
        return (d.holding(arm) is None and st.apart_m is not None and "not a grasp" in str(status)
                and not st.opened)

    link, d = start()
    assert kept(d), str(d.arm_status(arm))
    for g in (1.0, 0.5):
        for how in ("hand", "gripper", "goto"):
            link, d = start()
            n, caught_z = link.dispatches, d.hands[arm].caught_z
            if how == "goto":
                assert not d.goto(arm, by=(0.0, 0.0, 0.0), grip=g).dropped
            else:
                res = d.hand(arm, opening=g) if how == "hand" else d.gripper(arm, g)
                assert res.steps == 0 and link.dispatches == n, (how, g)
            assert kept(d) and d.hands[arm].caught_z == caught_z, (how, g, str(d.arm_status(arm)))
        if before != "apart":
            # what it stopped on gone: the closing finger closes on the way, and the loss stays a loss
            link, d = start()
            link.stuck = {}
            move = d.goto(arm, by=(0.0, 0.0, 0.02), grip=g)
            assert move.dropped and d.holding(arm) is False and d.arm_status(arm).holding is False, (g, str(move))


def test_tips_and_clamp_answer_to_their_other_names():
    _, d = _driver()
    assert d.hand("right", "fingertips").shape == "tips" and d.hand("left", "lateral").shape == "clamp"
    with pytest.raises(Refused, match="'tips', 'clamp'"):
        d.hand("right", "claw")


def test_flat_and_point_have_no_opening():
    _, d = _driver()
    with pytest.raises(Refused, match="no opening"):
        d.gripper("right", "close")
    with pytest.raises(Refused, match="no opening"):
        d.goto("right", by=(0, 0, 0.02), grip=0.0)
    with pytest.raises(Refused, match="hand shape"):
        d.hand("right", "claw")
    res = d.hand("right", "point")
    assert res.holding is None and res.opening is None
    # a shape asked with an opening it does not have: the shape, without the opening (it raised, and the rest
    # of that reply's code did not run)
    res = d.hand("right", "flat", 0.0)
    assert d.hands["right"].shape == "flat" and res.opening is None and "the opening was left out" in str(res)
    # an opening alone, for a hand that has none, is still refused
    with pytest.raises(Refused, match="no opening"):
        d.hand("right", opening=0.5)



def test_a_change_to_an_open_shape_says_open_not_a_missed_close():
    _, d = _driver()
    res = d.hand("right", "pinch")
    assert res.opened and res.holding is None
    assert "open: nothing between the thumb and index" in str(res) and "empty" not in str(res)
    res = d.hand("left", "wrap", 1.0)
    assert res.opened and "open: nothing between the index, middle, ring and pinky" in str(res)
    # a close that stops on nothing is still empty
    res = d.gripper("right", "close")
    assert res.holding is False and not res.opened and "closed without stopping on anything" in str(res)
    # wider than it was is open too
    d.hand("right", opening=0.2)
    res = d.hand("right", opening=0.6)
    assert res.opened and res.holding is None

def test_fingers_set_on_their_own_and_dropped_on_a_change_of_shape():
    link, d = _driver()
    d.hand("right", "flat", fingers={"thumb": 1.0, "pinky": (60, 0, 30, 20)})
    q = np.asarray(link.command["grip"]["right"], float)
    assert np.allclose(q[0:4], wuji.clamp(np.r_[wuji.THUMB_TUCKED, np.zeros(16)])[0:4])
    assert np.allclose(q[16:20], np.radians([60, 0, 30, 20]))
    assert d.hands["right"].fingers.keys() == {"thumb", "pinky"}
    d.hand("right", "wrap")
    assert d.hands["right"].fingers == {}
    with pytest.raises(Refused):
        d.hand("right", fingers={"sixth": 0.5})


def test_the_same_shape_again_sends_nothing_and_a_dry_run_says_where_the_point_would_be():
    link, d = _driver()
    res = d.hand("right", "flat")
    assert link.dispatches == 1  # the start readings are not quite flat: one motion
    res = d.hand("right", "flat")
    assert link.dispatches == 1 and res.steps == 0
    dry = d.hand("left", "point", dry_run=True)
    assert link.dispatches == 1 and dry.dry_run and dry.steps > 0
    # a dry-run change of shape does not say "grasp point now": nothing moved
    assert "  grasp point would be (" in str(dry) and "grasp point now" not in str(dry)
    end = d.frame.end_link("left")
    assert np.allclose(dry.at, (end @ np.r_[wuji.POINT.point("left"), 1.0])[:3], atol=1e-4)
    assert d.hands["left"].shape == "flat"


# -- goto with a hand ---------------------------------------------------------------------------------------
def test_goto_grip_moves_the_fingers_along_and_never_turns_the_hand_half_round():
    link, d = _driver(pinch={"right": 0.02})
    d.hand("right", "pinch")
    n = link.dispatches
    move = d.goto("right", by=(0.0, 0.0, -0.01), grip=0.0)
    assert link.dispatches == n + 1 and move.reached
    rows = link.chunks[-1]
    hand_rows = D.path(link.chunks[-2][-1]["grip"]["right"], D.targets("right", wuji.PINCH, 0.0, {}), d.row_s)
    assert len(rows) >= len(hand_rows)
    assert d.holding("right") is True and d.catches["right"] == 1
    # an approach with the hand open: the fingers arrive as asked, never half a turn round
    d.hand("right", opening=1.0)
    move = d.goto("right", by=(0.05, 0.0, -0.05), pitch=90, yaw=0)
    assert "half a turn" not in str(move)


def test_a_hold_lost_on_the_way_is_dropped():
    link, d = _driver(pinch={"right": 0.02})
    d.hand("right", "pinch")
    d.hand("right", opening=0.0)
    assert d.holding("right") is True
    link.pinch = {}  # it slips out: the fingers reach their targets
    move = d.goto("right", by=(0.0, 0.0, 0.05))
    assert move.dropped and move.halt == "Dropped" and d.holding("right") is False
    assert "what the right hand held slipped out on the way" in str(move)
    assert d.hands["right"].touching == () and "touching" not in str(d.arm_status("right"))
    # a hand losing its hold while the other one moves its fingers: that one's result says so
    link.pinch = {"left": 0.02}
    d.hand("left", "pinch")
    d.hand("left", opening=0.0)
    link.pinch = {}
    res = d.hand("right", "flat")
    assert res.halt == "Dropped" and "what the left hand held slipped out meanwhile" in str(res)


def test_a_relative_move_of_pressing_hands_keeps_the_press():
    link, d = _driver()
    base = np.array(ARM_BASE, float)
    stays_behind = np.r_[0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0]
    for arm, dy in (("left", -0.03), ("right", 0.03)):
        # the palm closes on a box's side and stops there: from now on its joints stay behind their commands
        link.lag[arm] = stays_behind
        move = d.goto(arm, by=(0.0, dy, 0.0), contact=True)
        assert not move.blocked and "keeps pressing" in str(move)
        assert d.pressing[arm] > motion.CONTACT_STOP_M
    sent = {a: base @ d.models[a].grasp_pose(np.asarray(link.command[a], float)) for a in d.arms}
    moves = d.goto("both", by=(0.0, 0.0, 0.08))
    for m in moves:
        text = str(m)
        assert not m.blocked and m.reached and "and still presses: it ended" in text
        assert "the grasp point moved" in text and "along the 8.0 cm asked" in text
        assert "no longer presses" not in text
    for a in d.arms:
        now = base @ d.models[a].grasp_pose(np.asarray(link.command[a], float))
        assert np.allclose(now[:3, 3] - sent[a][:3, 3], [0, 0, 0.08], atol=0.003)
        assert d.pressing[a] > motion.CONTACT_STOP_M
    # the box slips out from between the palms: the hands reach their commands, and the results say so (not
    # "keeps pressing")
    link.lag = {}
    moves = d.goto("both", by=(0.0, 0.0, 0.02))
    for m in moves:
        text = str(m)
        assert "ended at its command: it no longer presses on anything" in text and "still presses" not in text
    assert all(d.pressing[a] == 0.0 for a in d.arms)
    # home lets go of the press
    d.home()
    assert all(d.pressing[a] == 0.0 for a in d.arms)



def test_a_contact_move_that_reaches_its_target_says_it_presses_on_nothing():
    link, d = _driver()
    move = d.goto("right", by=(0.0, 0.03, 0.0), contact=True)
    assert move.reached and "presses on nothing" in str(move) and "bent" not in str(move)
    # the arm at its command, but its fingers pushed back on the way: they press on something (a lid held
    # between two index fingers, not "presses on nothing")
    d.hand("left", "point")
    sent = np.asarray(link.command["grip"]["left"], float)
    link.stuck = {"left": {"index": sent[wuji.FIRST["index"]:wuji.FIRST["index"] + 4] + 0.25}}
    move = d.goto("left", by=(0.0, -0.03, 0.0), contact=True)
    text = str(move)
    assert "nothing stopped the arm" in text and "the index bent up to 14° away from where they were sent" in text
    assert "(it may be the table)" in text and "presses on nothing (what was in its way" not in text
    link.stuck = {}
    # stopped by something: it keeps pressing, and says that instead
    link.lag["right"] = np.r_[0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0]
    move = d.goto("right", by=(0.0, 0.03, 0.0), contact=True)
    assert "keeps pressing" in str(move) and "presses on nothing" not in str(move)
    # without contact=True nothing is said
    link.lag = {}
    move = d.goto("left", by=(0.0, -0.03, 0.0))
    assert "presses on nothing" not in str(move)

# -- the hand cameras, the mask, the card ---------------------------------------------------------------
def test_the_fisheye_pictures_become_a_pinhole_with_the_mount_pose():
    frame = _frame()
    w, h = wuji.CAMERA_SIZE
    rgb = np.full((h, w, 3), 90, np.uint8)
    fx, fy, cx, cy = wuji.CAMERA_K
    cv2.circle(rgb, (int(round(cx)), int(round(cy))), 30, (255, 0, 0), -1)
    depth = np.full((h, w), 0.5, np.float32)
    out_rgb, out_depth, cal = O._wuji_hand("right_wrist", frame, rgb, depth)
    assert out_rgb.shape == (wuji.PINHOLE_SIZE[1], wuji.PINHOLE_SIZE[0], 3) and out_depth.shape == out_rgb.shape[:2]
    py, px = int(round(cal.k[1, 2])), int(round(cal.k[0, 2]))
    assert out_rgb[py, px, 0] > 200 and out_rgb[py, px, 2] < 50  # the optical axis stays in the middle
    assert np.allclose(out_depth[py, px], 0.5)
    assert np.allclose(cal.pose, frame.end_link("right") @ wuji.camera_mount("right"))
    # the camera looks along the fingers: the index fingertip is ahead of it, in the picture
    end = frame.end_link("right")
    tip = (end @ np.r_[wuji.points("right", frame.effector("right"))["index"], 1.0])[:3]
    local = np.linalg.inv(cal.pose) @ np.r_[tip, 1.0]
    assert local[2] > 0.1
    u = cal.k[0, 0] * local[0] / local[2] + cal.k[0, 2]
    v = cal.k[1, 1] * local[1] / local[2] + cal.k[1, 2]
    assert 0 < u < wuji.PINHOLE_SIZE[0] and 0 < v < wuji.PINHOLE_SIZE[1]


def test_the_mask_marks_the_fingers_and_the_palm_but_not_what_is_ahead():
    frame = _frame()
    arms = M.frame_arms(frame)
    for arm in kinematics.ARMS:
        end = frame.end_link(arm)
        pts = wuji.points(arm, frame.effector(arm))
        inside = [(end @ np.r_[pts[n], 1.0])[:3] for n in ("index", "pinky", "palm", "index_link4")]
        ahead = [(end @ np.r_[pts["index"] + [0.0, 0.0, 0.06], 1.0])[:3]]
        got = M.inside_arm(np.array(inside + ahead), arms[arm])
        assert got[:4].all() and not got[4]


def test_the_card_describes_the_hands():
    from hexashell.benches.robocoliseum import session

    link, d = _driver()
    lines = session.robot_lines(link.first, d)
    text = "\n".join(lines)
    assert lines[0].startswith("Robot: AgiBot G2") and "Wuji five-finger hands" in lines[0] and "{" not in text
    assert any(line.startswith("- Hands (robot.hand") for line in lines)
    assert "1 -> 3.0 cm" in text and "Gripper:" not in text
    # what fits a pinch, where its curled fingers hang, that a wrap is a hook
    assert "nothing thicker than about 3.0 cm fits between them" in text
    assert "on the index finger's side of the pads, away from the thumb" in text and "4.8 cm" in text
    assert "a hook:" in text and "closes against nothing" in text
    assert any(line.startswith("- Wrist cameras: each sits at the heel of its palm") for line in lines)
    # tips and clamp - their gaps, where what they take ends up, which way they point, how low they reach
    assert "one of six shapes" in text and "'tips' (the thumb's fingertip against the index finger's" in text
    assert "'clamp' (the thumb's pad against the side of the index finger" in text
    assert "1 -> 4.9 cm" in text and "1 -> 4.0 cm" in text
    # what passes between the open fingers (the meshes: the finger bodies bulge in past the faces), where the face of
    # the finger that stays put is, the shift said plainly (which faces, clamp's gap named as tips' and the pinch's
    # are)
    assert "the fingers' bodies bulge in past the fingertips' faces, so what passes between them is less: 1 -> 4.3 " \
           "cm, 0.8 -> 3.2 cm" in text
    assert "the gap between the thumb's pad and the index finger's side at an opening g: 1 -> 4.0 cm" in text
    assert "what passes between them: 1 -> 3.6 cm, 0.8 -> 2.7 cm" in text
    assert "What lies between them ends up against the one that stays put" in text
    # the staying finger's near side, where its body begins (tips' thumb face itself is 2.5 cm off)
    assert "whose near side is 2.3 cm from the grasp point along the closing line in tips, 2.0 cm in clamp" in text
    assert "whose face is" not in text
    assert "pushed sideways by that distance minus half its width" in text and "pushed over" not in text
    assert "toward the robot's middle at yaw 0, forward at yaw -90 on the right hand and 90 on the left" in text
    # ... where the arm has little room to lift, without heights of any scene (the turn that leaves room,
    # from the arm alone - wuji.TIPS_TURN_DEG and test_tips_pointing_down_lifts_more_turned_toward_yaw_0; the dry run
    # before going in - turning at the grasp pose is turning among the objects; the call spelled out with the grasp
    # point as xyz - by= alone dry-runs a lift from where the hand is)
    assert ("before going in, dry-run the top of the lift at the grasp's angles (for an 8 cm lift: goto(arm, xyz, "
            "pitch=p, yaw=y, roll=r, by=(0, 0, 0.08), dry_run=True), with xyz the grasp point and p, y, r the grasp's "
            "angles); if it is refused, turn the heading toward yaw 0 by 45° or more (yaw -45 to 0 on the right hand, "
            "45 to 0 on the left; the nearer the grasp point is to the robot's middle and body, the further to turn) "
            "and dry-run again. At yaw 0 the arm may not reach far out to the side.") in text
    assert "goto with the grasp point" not in text
    assert "by 45° or more" in text and "(yaw -45 to 0 on the right hand, 45 to 0 on the left;" in text
    assert "before closing" not in text
    assert "take the part turned" not in text and "-60" not in text
    # clamp's palm, as tips' (02_world sends the reader here for it)
    assert ("Clamp points 35° off the wrist: pointing down, its palm faces forward, tilted 33° up, and the wrist "
            "points 55° below level, forward at yaw 0") in text
    # tips' palm tilt too (the hand model's palm normal, 26° off straight down)
    assert ("Tips points 64° off the wrist, toward the palm: pointing down, its palm faces down, tilted 26° toward the "
            "thumb's side, and the wrist points 26° below level along the closing line") in text
    assert "index fingertip 0.4 cm open, down to 2.0 cm while it closes" in text and "reaches 1.6 cm below it" in text
    # what the hand's own wrist camera does not see of a tips or clamp grasp (C2_1: wuji.TIPS_SEEN_BELOW_M and
    # CLAMP_HIDDEN_M); their catch is not yet a hold, in words that are not the benchmark's
    assert "A tips or clamp hand's own wrist camera does not show its grasp" in text and "That hand" not in text
    assert "what hangs some 10 cm or more below the grasp point shows once the hand is lifted" in text
    assert "most of a part less than about 2.5-3 cm thick and, closed, what lies below its fingers" in text
    assert "head picture or the other hand's wrist picture" in text
    assert "tips' and clamp's closing finger stops alike on what lies between the two and on anything else" in text
    # tips' and clamp's catch holds once the lift leaves them stopped and still
    assert ("so their catch is known to hold only once a lift to 2 cm above where they caught leaves them stopped - in "
            "tips and clamp, stopped and still: neither of the two fingers moving on it (if either moved, a lift to 2 "
            "cm above where the fingers moved tells; with both hands holding something and moving together, only the "
            "closing finger closing further counts; tips' and clamp's results") in text and "counts as" not in text
    assert "Tips and clamp each point their own way, not the wrist's. Tips points" in text and "Each points" not in text
    # what stands at least as high as the hand reaches below the grasp point ('only what stands about that high'
    # would rule out taller parts; 'that high' would point back at four reaches)
    assert ("So from a surface they can take only what stands, where they close on it, at least as high as the hand "
            "reaches below the grasp point (about 2.0 cm for tips, 1.6 cm for clamp), unless the hand comes in "
            "tilted.") in text
    assert "that high" not in text
    # the grasp point of tips and clamp: not '(below)', which reads as a place
    assert "tips and clamp, the middle of their widest opening (more on tips and clamp below); wrap," in text
    # a pinch's palm is turned from the robot's middle (not said to face it)
    assert "the palms of flat, wrap and point face the robot's middle, a pinch's turned 46° from it toward forward" \
        in text


def _tips_down_at(dx: float, dy: float, dz: float, yaw: float):
    """A right hand in tips at the start, pointing down at ``yaw`` at a point (dx forward, dy toward the hand's side,
    dz below) from the arm base's origin (the shoulders' middle): the driver, or None where the arm does not get
    there."""
    _, d = _driver()
    d.hand("right", "tips")
    o = np.array(ARM_BASE, float)[:3, 3]
    p = (float(o[0] + dx), float(o[1] - dy), float(o[2] - dz))
    move = d.goto("right", p, pitch=90, yaw=-yaw)
    return d if move.reached and abs(float(d.grasp_pose("right")[2, 3]) - p[2]) <= 0.01 else None


def _lifts(d, dz: float) -> bool:
    return d is not None and d.goto("right", by=(0.0, 0.0, dz), dry_run=True).reached


def test_tips_pointing_down_lifts_more_turned_toward_yaw_0():
    # the card's advice for tips pointing down (wuji.TIPS_TURN_DEG), from the arm alone - the
    # driver's own IK and planning on the fake link, the start posture, points taken from the shoulders, no scene; the
    # wider study (the torso leaning 0-45°, 192 cells, both hands) is in that constant's comment.  At the forward
    # heading (yaw -90 on the right hand) the forearm comes in from behind, nearly level, and has little room to lift
    turn = wuji.TIPS_TURN_DEG
    # 35 cm ahead, 15 cm to the side, 25 cm below: forward does not get there; turned 45° it lifts 8 cm
    assert not _lifts(_tips_down_at(0.35, 0.15, 0.25, 90), 0.08)
    assert _lifts(_tips_down_at(0.35, 0.15, 0.25, 90 - turn), 0.08)
    # nearer the body and lower: turned 45° is not enough, yaw 0 is
    near = (0.25, 0.15, 0.40)
    assert not _lifts(_tips_down_at(*near, 90), 0.08) and not _lifts(_tips_down_at(*near, 90 - turn), 0.08)
    assert _lifts(_tips_down_at(*near, 0), 0.08)
    # far out to the side: turned 45° lifts, yaw 0 does not get there
    assert _lifts(_tips_down_at(0.45, 0.35, 0.25, 90 - turn), 0.08)
    assert _tips_down_at(0.45, 0.35, 0.25, 0) is None


def test_even_extents_count_a_crowded_near_end_by_its_area():
    from hexashell.benches.robocoliseum.footprint import even_extent
    from hexashell.vision.rgbd import closing_yaw_robocasa

    rng = np.random.default_rng(1)
    # a 35 x 20 x 22 cm carton on a table at z 0.76, its length along x: the head sees its top evenly; a wrist
    # camera beside its near end sees the first 15 cm of a side face, a hundred times more densely
    top = np.c_[rng.uniform(0.60, 0.95, 4000), rng.uniform(-0.16, 0.04, 4000), np.full(4000, 0.98)]
    side = np.c_[rng.uniform(0.60, 0.75, 60000), np.full(60000, -0.16), rng.uniform(0.76, 0.98, 60000)]
    pts = np.r_[top, side]
    crowded = np.percentile(pts[:, 0], [3, 97])
    assert crowded[1] - crowded[0] < 0.2  # what the shared fit's percentiles see
    ext = even_extent(pts, closing_yaw_robocasa)
    assert 0.31 < ext.size[0] < 0.36 and 0.17 < ext.size[1] < 0.21 and abs(ext.size[2] - 0.22) < 0.025
    assert abs(ext.center[0] - 0.775) < 0.02 and abs(ext.bottom - 0.76) < 0.02 and abs(ext.top - 0.98) < 0.005
    assert not ext.round and abs(ext.grip_yaw) < 5  # the fingers close across its width, along y


def test_hands_get_their_own_parts_of_the_system_prompt():
    from types import SimpleNamespace

    from hexashell.benches.robocoliseum import session
    from hexashell.runtime import card

    def variant(dexterous):
        fake = SimpleNamespace(host=SimpleNamespace(driver=SimpleNamespace(dexterous=dexterous)))
        return session.ColiseumSession.prompt_variant(fake)

    assert variant(True) == "hands" and variant(False) is None
    hands, grippers = (" ".join(t.split()) for t in (card.system_prompt("robocoliseum", variant="hands"),
                                                       card.system_prompt("robocoliseum")))
    assert "a five-finger hand on each arm" in hands and "two-finger gripper" not in hands
    assert "two-finger gripper on each arm" in grippers and "five-finger hand on each arm" not in grippers
    assert "Turn a hand in the open" in hands and "An open, empty gripper is symmetric" not in hands
    # the hands have their own API and seeing parts too (not the grippers': "Grip right: closed on something",
    # `.width_m`, "work out where it is from the gripper")
    for part in ("04_seeing", "03_api"):
        plain, own = (" ".join((card.PROMPTS / "robocoliseum" / f"{part}{v}.md").read_text(encoding="utf-8").split())
                      for v in ("", ".hands"))
        assert plain in grippers and plain not in hands and own in hands
        for gone in ("Grip right", "width_m", "the gripper", "a gripper", "grippers", "robot.drive", "robot.body",
                     "robot.head"):
            assert gone not in own, (part, gone)
    assert "caught, not yet known to hold" in hands and "not a grasp" in hands and "five equal ways" in hands
    assert "tips, fingertip to fingertip" in hands and "clamp, the thumb onto the side of the index finger" in hands
