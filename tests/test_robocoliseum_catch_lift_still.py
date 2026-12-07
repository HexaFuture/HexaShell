"""RoboColiseum Season II, the dexmanip board's five-finger hands: a tips' or clamp's catch not yet known to hold is
confirmed by the lift only with its two fingers still (of 93 catches a lift confirmed at once, 37 dropped later, after
a result that said "the hand holds it").  On that lift the closing
finger that tightened, or - on a motion of that hand alone - closed ``LIFT_CLOSER_RAD`` further or the finger that
stays put moved ``LIFT_STAY_RAD``, keeps it unsure, with a note of the readings; only a further lift confirms it then,
the hand ``CAUGHT_LIFT_M`` above where that check found it with the fingers still since (not a wait, the other
hand's motion or a carry at that height).  The perception takes the part up
at the first check that finds the hand raised, whether it confirms the catch or withholds it, and keeps it through a
close of the same shape sent again that still catches it.  A wrap's catch is confirmed as before.  Offline, on the
fake link of test_robocoliseum_wuji (fingers held where ``stuck`` puts them)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from hexashell.benches.robocoliseum import dexterous as D
from hexashell.benches.robocoliseum import motion, wuji
from test_robocoliseum_wuji import WujiLink, _carry_scene, _stuck_at

#: the gap the closing finger stops at in these catches (m): far enough from its closed target that it can close a
#: little further and still stand (a tightened finger must stay LET_GO_RAD from it)
GAP_M = 0.03
#: a further lift these tests make to confirm a withheld catch (m): CAUGHT_LIFT_M and a little (the fake link's lifts
#: come about 0.2 % short of what goto asks)
FURTHER_M = 0.012


def _joints(finger: str) -> slice:
    return slice(wuji.FIRST[finger], wuji.FIRST[finger] + 4)


def _caught(name: str, side: str = "right", *, pushed: float = 0.0):
    """A tips or clamp catch not yet known to hold: the closing finger stopped GAP_M from the other face, the finger
    that stays put pushed ``pushed`` rad off where it was sent (one joint).  (link, driver, its events, the stuck
    fingers)."""
    sh = wuji.SHAPES[name]
    link = WujiLink()
    events: list[dict] = []
    d = motion.RobotDriver(link, log=events.append)
    d.hand(side, name)
    stuck = dict(_stuck_at(sh, side, GAP_M))
    if pushed:
        q = sh.joints(side, 0.0)[_joints(D._stays(sh))].copy()
        q[1] += pushed
        stuck[D._stays(sh)] = q
    link.stuck = {side: stuck}
    res = d.hand(side, opening=0.0)
    assert res.unsure and res.holding is None and d.catches[side] == 0
    return link, d, events, stuck


def _caught_both(name: str, *, pushed: float = 0.0):
    """A tips or clamp catch not yet known to hold in each hand, as :func:`_caught` makes one.  (link, driver, its
    events, the stuck fingers per side)."""
    sh = wuji.SHAPES[name]
    link = WujiLink()
    events: list[dict] = []
    d = motion.RobotDriver(link, log=events.append)
    stuck = {}
    for side in ("left", "right"):
        d.hand(side, name)
        stuck[side] = dict(_stuck_at(sh, side, GAP_M))
        if pushed:
            q = sh.joints(side, 0.0)[_joints(D._stays(sh))].copy()
            q[1] += pushed
            stuck[side][D._stays(sh)] = q
    link.stuck = stuck
    for side in ("left", "right"):
        res = d.hand(side, opening=0.0)
        assert res.unsure and res.holding is None and d.catches[side] == 0
    return link, d, events, stuck


def _withheld(name: str, side: str = "right", *, lift: float = 0.02):
    """A catch (:func:`_caught`, the finger that stays put pushed) whose lift found that finger moved 0.08 rad: not
    yet known to hold, its fingers moved on the lift.  (link, driver, its events, the stuck fingers)."""
    link, d, events, stuck = _caught(name, side, pushed=0.12)
    _move_stays(name, stuck, 0.08, side)
    move = d.goto(side, by=(0.0, 0.0, lift))
    st = d.hands[side]
    assert not move.dropped and st.unsure and st.moved_on_lift and d.holding(side) is None
    assert st.lift_z == pytest.approx(float(d.grasp_pose(side)[2, 3]), abs=1e-9)
    return link, d, events, stuck


def _close_further(name: str, stuck: dict, rad: float, side: str = "right") -> None:
    """The closing finger's joint that is furthest from its closed target ``rad`` nearer it."""
    sh = wuji.SHAPES[name]
    t = sh.joints(side, 0.0)[_joints(sh.closer)]
    q = np.array(stuck[sh.closer], float)
    k = int(np.argmax(np.abs(t - q)))
    q[k] += math.copysign(rad, t[k] - q[k])
    stuck[sh.closer] = q


def _move_stays(name: str, stuck: dict, rad: float, side: str = "right") -> None:
    """The finger that stays put: its second joint ``rad`` further along than it reads now (+: further from where it
    was sent, as pushed; -: back toward it)."""
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    q = np.array(stuck.get(stays, sh.joints(side, 0.0)[_joints(stays)]), float)
    q[1] += rad
    stuck[stays] = q


def _kinds(events: list[dict], kind: str) -> list[dict]:
    return [e for e in events if e.get("kind") == kind]


# -- the readings ------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_lift_moved_reads_the_closing_finger_and_the_one_that_stays_put(name):
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    target = sh.joints("right", 0.0)
    held = target.copy()
    held[_joints(sh.closer)] = _stuck_at(sh, "right", GAP_M)[sh.closer]
    held[wuji.FIRST[stays] + 1] += 0.12  # pushed off where it was sent at the catch
    st = D.HandState(shape=name, opening=0.0, target=target, holders=(sh.closer,), held=held.copy(), unsure=True)
    assert D.lift_moved(sh, st, held) == {}
    k = int(np.argmax(np.abs(target[_joints(sh.closer)] - held[_joints(sh.closer)])))
    i = wuji.FIRST[sh.closer] + k
    step = math.copysign(1.0, target[i] - held[i])
    for rad, told in ((D.LIFT_CLOSER_RAD - 0.002, False), (D.LIFT_CLOSER_RAD + 0.002, True)):
        r = held.copy()
        r[i] += step * rad
        got = D.lift_moved(sh, st, r)
        assert (sh.closer in got) is told and stays not in got, rad
        if told:
            assert got[sh.closer] == pytest.approx(rad, abs=1e-9)
    r = held.copy()
    r[i] -= step * 0.3  # opened further: not closed further
    assert D.lift_moved(sh, st, r) == {}
    j = wuji.FIRST[stays] + 1
    for rad, told in ((D.LIFT_STAY_RAD - 0.002, False), (D.LIFT_STAY_RAD + 0.002, True)):
        for sign, back in ((-1.0, True), (1.0, False)):  # - eases it back toward where it was sent
            r = held.copy()
            r[j] += sign * rad
            got = D.lift_moved(sh, st, r)
            assert (stays in got) is told and sh.closer not in got, (rad, sign)
            if told:
                assert got[stays] == pytest.approx(rad if back else -rad, abs=1e-9)
    # the other shapes are not checked so
    for other in ("pinch", "wrap", "flat"):
        assert D.lift_moved(wuji.SHAPES[other], st, r) == {}


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_the_note_gives_the_readings_and_nothing_about_the_part(name):
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    text = D.moved_words(name, {stays: math.radians(8), sh.closer: math.radians(3)})
    assert text == (f"the hand is raised, but the {stays}, which stays put, has moved 8° back toward where it was sent "
                    f"and the {sh.closer} has closed 3° further on what it caught: not yet known to hold it - look "
                    "before carrying it; the result of a lift to 2 cm above where the fingers moved says whether it "
                    "holds")
    text = D.moved_words(name, {stays: -math.radians(5)})
    assert f"the {stays}, which stays put, has moved 5° further from where it was sent:" in text
    assert f"the {sh.closer}" not in text
    for t in (text, D.moved_words(name, {sh.closer: 0.2})):
        assert "shift" not in t and "slip" not in t and "holds it:" not in t


# -- the lift ----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("way", ["eased", "pushed"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_catch_whose_finger_that_stays_put_moves_on_the_lift_is_not_yet_known_to_hold(name, way):
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    link, d, events, stuck = _caught(name, pushed=0.12)
    st = d.hands["right"]
    caught_z, at_catch = st.caught_z, st.held.copy()
    _move_stays(name, stuck, -0.08 if way == "eased" else 0.08)
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    text = str(move)
    assert not move.dropped and st.unsure and d.holding("right") is None and d.catches["right"] == 0
    words = "back toward" if way == "eased" else "further from"
    assert (f"  note: the hand is raised, but the {stays}, which stays put, has moved 5° {words} where it was sent: "
            "not yet known to hold it - look before carrying it; the result of a lift to 2 cm above where the "
            "fingers moved says whether it holds") in text
    assert "the hand holds it" not in text and f"the {sh.closer} has closed" not in text
    # the next check counts the lift from here and the fingers from the readings now; what it is lost by stays the
    # catch's, and so does the catch's height
    lift_z = float(d.grasp_pose("right")[2, 3])
    assert np.allclose(st.lift_from, link.latest().effector("right")) and np.allclose(st.held, at_catch)
    assert st.moved_on_lift and st.caught_z == caught_z and st.lift_z == pytest.approx(lift_z, abs=1e-9)
    [e] = _kinds(events, "caught_moved")
    assert e["arm"] == "right" and e["hand"] == name and e["together"] is False and set(e["moved"]) == {stays}
    assert abs(abs(e["moved"][stays]) - 0.08) < 1e-3 and (e["moved"][stays] > 0) is (way == "eased")
    assert not _kinds(events, "caught_holds")
    status = d.arm_status("right")
    assert status.unsure is True and status.holding is None
    # the height asked is 2 cm above where the fingers moved, above the hand (not 2 cm above where it caught, where
    # the hand already was)
    assert (f"not yet known to hold it (its fingers moved as the hand was raised: look, then lift it further, the "
            f"grasp point 2 cm or more above where the fingers moved (z {lift_z + 0.02:.3f}))") in str(status)
    assert f"(z {caught_z + 0.02:.3f})" not in str(status)
    # a further lift, the fingers still: it holds
    move = d.goto("right", by=(0.0, 0.0, FURTHER_M))
    assert not move.dropped and d.holding("right") is True and not st.unsure and d.catches["right"] == 1
    assert f"the {sh.closer} still stops on what it caught now that the hand is raised: the hand holds it" in str(move)
    assert not st.moved_on_lift and st.lift_z is None and st.lift_from is None
    assert len(_kinds(events, "caught_holds")) == 1
    assert f"holding (the {sh.closer} stopped on it, " in str(d.arm_status("right"))


@pytest.mark.parametrize("rad", [0.07, 0.15])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_catch_whose_closing_finger_closes_further_on_the_lift_is_not_yet_known_to_hold(name, rad):
    # 0.07: past LIFT_CLOSER_RAD, short of SLIP_RAD; 0.15: tightened as well - one note, of the readings, in place of
    # the tightened one ("it may have shifted in the hand") and of "the hand holds it"
    sh = wuji.SHAPES[name]
    link, d, events, stuck = _caught(name)
    st = d.hands["right"]
    at_catch = st.held.copy()
    _close_further(name, stuck, rad)
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    text = str(move)
    assert not move.dropped and st.unsure and d.holding("right") is None and d.catches["right"] == 0
    assert (f"  note: the hand is raised, but the {sh.closer} has closed {math.degrees(rad):.0f}° further on what it "
            "caught: not yet known to hold it") in text
    assert "the hand holds it" not in text and "shifted" not in text and text.count("note:") == 1
    # the next check counts the lift from the readings now; what it is lost by stays the catch's unless the finger
    # tightened (as on any check)
    now = link.latest().effector("right")
    assert np.allclose(st.lift_from, now) and st.moved_on_lift
    assert np.allclose(st.held, now if rad >= D.SLIP_RAD else at_catch)
    [e] = _kinds(events, "caught_moved")
    assert set(e["moved"]) == {sh.closer} and abs(e["moved"][sh.closer] - rad) < 1e-3
    # still: a further lift confirms it
    move = d.goto("right", by=(0.0, 0.0, FURTHER_M))
    assert d.holding("right") is True and "now that the hand is raised: the hand holds it" in str(move)


@pytest.mark.parametrize("how", ["wait", "check", "other_hand", "other_goto", "sideways", "short_lift"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_only_a_further_lift_confirms_a_catch_whose_fingers_moved_on_the_lift(name, how):
    # once a lift has found the fingers moved, not any later check with the hand raised and the fingers still confirms
    # the catch (a wait among them, with no word in its result): only a check that finds the hand CAUGHT_LIFT_M above
    # where they moved does; the others leave it as it is, with no note ("check": a check of the hand where it is, as
    # head() makes on a robot that has one - this one's head keeps its pose)
    sh = wuji.SHAPES[name]
    link, d, events, stuck = _withheld(name)
    st = d.hands["right"]
    lift_z, lift_from = st.lift_z, st.lift_from.copy()
    if how == "wait":
        assert d.wait(5) == 5
    elif how == "check":
        with pytest.raises(motion.Refused):
            d.head(pitch=10)
        assert d._slipped("right", link.latest()) is False
    elif how == "other_hand":
        res = d.hand("left", "pinch")
        assert "the right hand:" not in str(res)
    elif how == "other_goto":
        d.goto("left", by=(0.0, 0.0, 0.03))
    elif how == "sideways":
        move = d.goto("right", by=(0.0, 0.06, 0.0))
        assert "note:" not in str(move) and not move.dropped
    else:
        move = d.goto("right", by=(0.0, 0.0, 0.006))  # less than CAUGHT_LIFT_M above where the fingers moved
        assert "note:" not in str(move) and not move.dropped
    assert st.unsure and st.moved_on_lift and d.holding("right") is None and d.catches["right"] == 0, how
    assert st.lift_z == lift_z and np.allclose(st.lift_from, lift_from), how
    assert not _kinds(events, "caught_holds") and len(_kinds(events, "caught_moved")) == 1, how
    # the status still asks for the lift from where the fingers moved, above the hand
    assert f"above where the fingers moved (z {lift_z + 0.02:.3f})" in str(d.arm_status("right"))
    assert float(d.grasp_pose("right")[2, 3]) < lift_z + D.LIFT_ASKED_M
    # the further lift, the fingers still since: it holds
    move = d.goto("right", by=(0.0, 0.0, FURTHER_M + (0.0 if how != "short_lift" else -0.006)))
    assert d.holding("right") is True and not st.unsure and st.lift_z is None, how
    assert f"the {sh.closer} still stops on what it caught now that the hand is raised: the hand holds it" in str(move)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_further_lift_that_finds_the_fingers_moved_again_withholds_it_again_from_there(name):
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    link, d, events, stuck = _withheld(name)
    st = d.hands["right"]
    first_z = st.lift_z
    _move_stays(name, stuck, 0.07)
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert not move.dropped and st.unsure and st.moved_on_lift and d.holding("right") is None
    assert f"the {stays}, which stays put, has moved 4° further from where it was sent" in str(move)
    # from the readings and the height of this check: the ask moves up with it
    assert st.lift_z == pytest.approx(float(d.grasp_pose("right")[2, 3]), abs=1e-9) and st.lift_z > first_z + 0.015
    assert np.allclose(st.lift_from, link.latest().effector("right"))
    assert f"above where the fingers moved (z {st.lift_z + 0.02:.3f})" in str(d.arm_status("right"))
    assert len(_kinds(events, "caught_moved")) == 2 and not _kinds(events, "caught_holds")
    # still from there on: the next further lift confirms it
    d.goto("right", by=(0.0, 0.0, FURTHER_M))
    assert d.holding("right") is True and d.catches["right"] == 1 and st.lift_z is None


@pytest.mark.parametrize("name, openings", [("tips", (0.30, 0.22, 0.14)), ("clamp", (0.40, 0.29, 0.18))])
def test_a_closing_finger_that_creeps_toward_its_target_over_two_lifts_lets_go_as_in_one(name, openings):
    # each lift closes it about 0.06 rad - LIFT_CLOSER_RAD or more, short of SLIP_RAD: the first lift is withheld, and
    # what the catch is lost by still counts from the catch, so by the second it has let go (SLIP_RAD nearer its
    # target than at the catch, within LET_GO_RAD of it), as the same close in one lift does (counted from the
    # withheld lift, it would be withheld again, then read "the hand holds it")
    sh = wuji.SHAPES[name]
    s = _joints(sh.closer)
    for lifts in (openings[1:], openings[2:]):  # over two lifts, then in one
        link = WujiLink()
        events: list[dict] = []
        d = motion.RobotDriver(link, log=events.append)
        d.hand("right", name)
        link.stuck = {"right": {sh.closer: sh.joints("right", openings[0])[s].copy()}}
        assert d.hand("right", opening=0.0).unsure
        st = d.hands["right"]
        target, at_catch = st.target.copy(), st.held.copy()
        for k, g in enumerate(lifts):
            link.stuck["right"][sh.closer] = sh.joints("right", g)[s].copy()
            move = d.goto("right", by=(0.0, 0.0, 0.02))
            if k < len(lifts) - 1:
                assert not move.dropped and st.unsure and st.moved_on_lift, lifts
        r = link.latest().effector("right")
        assert float(np.max(np.abs(target[s] - at_catch[s]) - np.abs(target[s] - r[s]))) >= D.SLIP_RAD
        assert float(np.max(np.abs(target[s] - r[s]))) <= D.LET_GO_RAD
        assert move.dropped and move.halt == "Dropped" and d.holding("right") is False and d.catches["right"] == 0
        assert (f"the {sh.closer} of the right hand closed on the way: what it had stopped on stayed behind or "
                "slipped away") in str(move)
        assert "the hand holds it" not in str(move) and not _kinds(events, "caught_holds")
        [e] = _kinds(events, "dropped")
        assert e["caught"] is True and len(_kinds(events, "caught_moved")) == len(lifts) - 1


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_the_same_close_sent_again_after_a_withheld_lift_asks_for_a_further_lift_as_the_status_does(name):
    # 'already so' reads the hand as it is: not the first lift's ask, which the hand had already made
    sh = wuji.SHAPES[name]
    link, d, events, stuck = _caught(name, pushed=0.12)
    _move_stays(name, stuck, 0.08)
    d.goto("right", by=(0.0, 0.0, 0.05))
    assert d.hands["right"].moved_on_lift
    lift_z = d.hands["right"].lift_z
    again = d.hand("right", opening=0.0)
    text = str(again)
    ask = (f"its fingers moved as the hand was raised: look, then lift it further, the grasp point 2 cm or more above "
           f"where the fingers moved (z {lift_z + 0.02:.3f})")
    assert again.unsure and again.moved_on_lift and "already so: nothing was sent" in text
    assert f"  caught, not yet known to hold: the {sh.closer} stopped on something (" in text and ask in text
    assert "lift the hand 2 cm above where it caught" not in text
    assert ask in str(d.arm_status("right"))
    # a catch that has not been lifted yet still asks for the first lift
    link, d, events, stuck = _caught(name)
    again = d.hand("right", opening=0.0)
    assert not again.moved_on_lift and "lift the hand 2 cm above where it caught and look" in str(again)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_changes_short_of_the_thresholds_confirm_as_before(name):
    sh = wuji.SHAPES[name]
    link, d, events, stuck = _caught(name, pushed=0.12)
    _close_further(name, stuck, 0.03)
    _move_stays(name, stuck, -0.04)
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert d.holding("right") is True and d.catches["right"] == 1 and not _kinds(events, "caught_moved")
    assert f"the {sh.closer} still stops on what it caught now that the hand is raised: the hand holds it" in str(move)


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_move_that_does_not_raise_the_hand_confirms_nothing_and_notes_nothing(name):
    # the check is at the lift that would confirm it: a move to the side with the finger that stays put moving says
    # nothing yet, and that change since the catch counts at the lift
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    link, d, events, stuck = _caught(name, pushed=0.12)
    _move_stays(name, stuck, -0.08)
    move = d.goto("right", by=(0.02, 0.0, 0.0))
    assert "note:" not in str(move) and d.hands["right"].unsure and not _kinds(events, "caught_moved")
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert f"the {stays}, which stays put, has moved 5° back toward where it was sent" in str(move)
    assert d.holding("right") is None and d.hands["right"].unsure


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_on_a_lift_of_both_hands_sharing_a_load_only_a_tightened_closing_finger_keeps_the_catch_unsure(name):
    # where both hands move together while each holds something or has a catch, the finger that stays put moves with
    # the load (7 such confirmations, all held, 5 of them read as moved): only the tightened
    # closing finger counts there
    sh = wuji.SHAPES[name]
    for change, kept in (("stays", False), ("closer_a_little", False), ("closer_tightened", True)):
        link, d, events, stuck = _caught_both(name, pushed=0.12)
        if change == "stays":
            _move_stays(name, stuck["right"], -0.10)
        else:
            _close_further(name, stuck["right"], 0.07 if change == "closer_a_little" else 0.15)
        left, right = d.goto("both", by=(0.0, 0.0, 0.02))
        st = d.hands["right"]
        if kept:
            assert st.unsure and d.holding("right") is None and d.catches["right"] == 0, change
            assert f"the {sh.closer} has closed 9° further on what it caught: not yet known to hold it" in str(right)
            [e] = _kinds(events, "caught_moved")
            assert e["together"] is True and set(e["moved"]) == {sh.closer}
        else:
            assert d.holding("right") is True and not st.unsure and d.catches["right"] == 1, change
            assert "now that the hand is raised: the hand holds it" in str(right), change
            assert not _kinds(events, "caught_moved"), change
        # the left hand's catch, its fingers still, holds as well
        assert d.holding("left") is True and "now that the hand is raised: the hand holds it" in str(left), change


@pytest.mark.parametrize("how", ["both", "waist", "home"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_motion_of_both_hands_with_one_of_them_empty_checks_the_catch_as_a_lift_of_its_hand_alone(name, how):
    # goto('both'), home of both and the waist check the finger that stays put unless the other hand holds something
    # too; with the other hand empty nothing is shared, and that finger's 0.10 rad
    # withholds the catch as on a lift of its hand alone
    sh = wuji.SHAPES[name]
    stays = D._stays(sh)
    link, d, events, stuck = _caught(name, pushed=0.12)
    st = d.hands["right"]
    if how == "home":
        # off home, so that home moves the arm (sideways: no lift on the way)
        d.goto("right", by=(0.0, 0.04, 0.0))
        assert st.unsure and not st.moved_on_lift
    _move_stays(name, stuck, -0.10)
    if how == "both":
        left, right = d.goto("both", by=(0.0, 0.0, 0.02))
        text = str(right)
    else:
        # the fake link's waist and this home leave the grasp point's height as it is: the catch is taken as made
        # 2 cm lower, so that the check after the motion finds the hand raised
        st.caught_z -= 0.02
        text = d.waist(by=10) if how == "waist" else str(d.home("both"))
    assert st.unsure and st.moved_on_lift and d.holding("right") is None and d.catches["right"] == 0, how
    assert f"the {stays}, which stays put, has moved 6° back toward where it was sent" in text, how
    [e] = _kinds(events, "caught_moved")
    assert e["together"] is False and set(e["moved"]) == {stays}
    assert not _kinds(events, "caught_holds")


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_catch_left_unsure_on_the_lift_and_lost_later_is_a_catch_lost(name):
    sh = wuji.SHAPES[name]
    link, d, events, stuck = _caught(name, pushed=0.12)
    _move_stays(name, stuck, -0.08)
    d.goto("right", by=(0.0, 0.0, 0.02))
    assert d.hands["right"].unsure
    del link.stuck["right"][sh.closer]  # the closing finger closes: what it had stopped on is gone
    move = d.goto("right", by=(0.03, 0.0, 0.0))
    assert move.dropped and move.halt == "Dropped" and d.holding("right") is False and d.catches["right"] == 0
    assert (f"the {sh.closer} of the right hand closed on the way: what it had stopped on stayed behind or slipped "
            "away") in str(move)
    st = d.hands["right"]
    assert not st.unsure and not st.moved_on_lift and st.held is None
    [e] = _kinds(events, "dropped")
    assert e["caught"] is True


def test_a_wrap_catch_is_confirmed_as_before_when_its_fingers_close_further_on_the_lift():
    # the records have too few wrap catches to tell: a wrap's catch whose fingers tightened on the lift holds, with
    # the tightened note, as before
    link = WujiLink(bar={"right": 0.6})
    events: list[dict] = []
    d = motion.RobotDriver(link, log=events.append)
    d.hand("right", "wrap")
    assert d.hand("right", opening=0.0).unsure
    link.bar = {"right": 0.4}
    move = d.goto("right", by=(0.0, 0.0, 0.02))
    assert not move.dropped and d.holding("right") is True and d.catches["right"] == 1
    assert "closed up to" in str(move) and "still stop on what they caught now that the hand is raised" in str(move)
    assert not _kinds(events, "caught_moved") and not d.hands["right"].moved_on_lift


def _carry_host(name: str, opening: float = 0.0):
    """A ColiseumHost on the fake link with the real DepthScene carry, a part (Thing 1) where the right hand's grasp
    point is, and a tips or clamp catch of it not yet known to hold, closed to ``opening`` (the closing finger stops
    1.5 cm from the other face), the finger that stays put then moved 0.08 rad (the next lift finds it moved).
    (host, scene, link, the stuck fingers, the perception's calls)."""
    from hexashell.benches.robocoliseum.host import ColiseumHost

    sh = wuji.SHAPES[name]
    link = WujiLink()
    scene = _carry_scene()
    calls: list[str] = []
    inside: list[str] = []

    def spy(what: str):
        # the calls host._carry makes, not the one DepthScene.grasped makes itself (it lets go of what the hand
        # carried first)
        real = getattr(type(scene), what)

        def call(*a, **k):
            if not inside:
                calls.append(what)
            inside.append(what)
            try:
                return real(scene, *a, **k)
            finally:
                inside.pop()
        return call

    scene.grasped, scene.released = spy("grasped"), spy("released")
    host = ColiseumHost(link, scene=scene)
    d = host.driver
    host.dispatch("hand", ("right", name), {})
    _record(scene, d.grasp_pose("right")[:3, 3])
    stuck = dict(_stuck_at(sh, "right", 0.015))
    link.stuck = {"right": stuck}
    host.dispatch("hand", ("right", None, opening), {})
    assert d.hands["right"].unsure and scene.carried == {} and not calls
    _move_stays(name, stuck, 0.08)
    return host, scene, link, stuck, calls


def _record(scene, at) -> None:
    """Thing 1 measured with its center at ``at`` (a fresh record, as a measure(Thing) of a part not carried makes)."""
    from hexashell.robot.results import Thing
    from hexashell.vision.rgbd import _Record

    scene.records[1] = _Record(thing=Thing(id=1, label="part", found=True, center_xyz=tuple(float(v) for v in at),
                                           size=(0.03, 0.02, 0.02)), points=np.zeros((0, 3)), text=None)


@pytest.mark.parametrize("how", ["measured_between", "measured_between_2cm", "never_confirmed", "lifted_on"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_the_perception_takes_up_the_part_at_the_lift_that_withholds_it_and_keeps_it_through_the_confirmation(
        name, how):
    # taken up only at the confirmation, a part measured again while its catch was withheld would be left 10.8 cm from
    # where the hand let go (2.0 cm after the 2 cm lifts the texts ask for), and one set down unconfirmed 12.0 cm - the
    # perception takes it up when it did before the withholding: at the first
    # check that finds the hand raised, from where it caught; the later confirmation takes up nothing more
    host, scene, link, stuck, calls = _carry_host(name)
    d = host.driver
    st = d.hands["right"]
    caught_z = st.caught_z
    first = 0.08 if how == "measured_between" else 0.02
    host.dispatch("goto", ("right",), {"by": (0.0, 0.0, first)})
    assert st.unsure and st.moved_on_lift and d.holding("right") is None
    # host._carry lets go of what the hand carried before (nothing), then takes the part up
    assert sorted(scene.carried) == [1] and calls == ["released", "grasped"] and d.taken["right"] == 1
    assert abs(float(d.catch_pose("right")[2, 3]) - caught_z) < 1e-9  # from where it caught
    if how.startswith("measured_between"):
        # measure(Thing) of the part in the hand: a carried Thing is measured where the hand has it
        _record(scene, d.grasp_pose("right")[:3, 3])
        scene.carried[1] = d.grasp_pose("right").copy()
    if how == "never_confirmed":
        host.dispatch("goto", ("right",), {"by": (0.0, 0.12, -first)})  # carried aside, down to where it caught
        assert st.unsure and sorted(scene.carried) == [1]
    else:
        host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.02)})
        assert d.holding("right") is True and not st.unsure
        # confirmed: still carried, neither let go nor taken up again
        assert sorted(scene.carried) == [1] and calls == ["released", "grasped"] and d.taken["right"] == 1
        host.dispatch("goto", ("right",), {"by": (0.0, 0.10, 0.0)})
        host.dispatch("goto", ("right",), {"by": (0.0, 0.0, -0.06)})
    down = d.grasp_pose("right")[:3, 3].copy()
    link.stuck = {}
    host.dispatch("hand", ("right", None, 1.0), {})
    assert scene.carried == {} and calls == ["released", "grasped", "released"]
    placed = scene._place(1, scene.records[1])
    assert float(np.linalg.norm(placed - down)) < 0.001, how  # where the hand let go


@pytest.mark.parametrize("opening", [0.0, 0.3])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_the_perception_lets_go_of_a_withheld_catch_that_is_lost(name, opening):
    # and where: a withheld catch the perception took up is squeezing
    # as a hold is (RobotDriver.squeezing: carrying), so one lost at a partial opening counts as opened and lets the
    # part go where the motion started, as a hold lost so lets go; one closed fully where the motion ended
    host, scene, link, stuck, calls = _carry_host(name, opening)
    d = host.driver
    host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.02)})
    assert sorted(scene.carried) == [1]
    from hexashell.kernel.host import CallFailed

    start = d.grasp_pose("right")[:3, 3].copy()
    del link.stuck["right"][wuji.SHAPES[name].closer]  # the closing finger closes: what it had stopped on is gone
    with pytest.raises(CallFailed) as lost:
        host.dispatch("goto", ("right",), {"by": (0.0, 0.05, 0.0)})
    assert lost.value.kind == "Dropped" and d.holding("right") is False
    assert scene.carried == {} and calls == ["released", "grasped", "released"]
    end = d.grasp_pose("right")[:3, 3]
    assert float(np.linalg.norm(end - start)) > 0.04  # the carry moved the hand 5 cm
    placed = scene._place(1, scene.records[1])
    assert float(np.linalg.norm(placed - (start if opening > 0.05 else end))) < 0.001


@pytest.mark.parametrize("then", ["set_down", "confirmed"])
@pytest.mark.parametrize("how", ["hand", "goto_grip", "a_little_wider"])
@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_withheld_catch_closed_again_in_its_shape_stays_taken_up(name, how, then):
    # a withheld catch the perception had taken up, closed again in its shape - tighter by hand() or by the carry's
    # grip=, or a little wider with the closing finger still stopping - is judged as a new catch not yet known to hold;
    # let go of there, a part carried aside and set down would be left where the hand had closed again (10.2 cm off;
    # 2.0 cm after goto(grip=0)).  It stays taken up, as a hold closed again in its shape stays held, confirmed later
    # or not
    host, scene, link, stuck, calls = _carry_host(name, opening=0.0 if how == "a_little_wider" else 0.3)
    d = host.driver
    st = d.hands["right"]
    host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.02)})
    assert st.unsure and st.moved_on_lift and st.taken_up and sorted(scene.carried) == [1]
    assert calls == ["released", "grasped"] and d.taken["right"] == 1
    if how == "hand":
        host.dispatch("hand", ("right", None, 0.0), {})
    elif how == "a_little_wider":
        host.dispatch("hand", ("right", None, 0.2), {})  # the closing finger, 1.5 cm from the other face, still stops
    if how == "goto_grip":
        host.dispatch("goto", ("right",), {"by": (0.0, 0.10, 0.0), "grip": 0.0})  # the carry closes it tighter
    # judged anew: a new catch not yet known to hold, from where it closed again - still carried
    assert st.unsure and not st.moved_on_lift and st.taken_up and d.holding("right") is None, how
    assert d.carrying("right") and d.squeezing("right"), how
    assert sorted(scene.carried) == [1] and calls == ["released", "grasped"] and d.taken["right"] == 1, how
    lowered = 0.02
    if then == "confirmed":
        host.dispatch("goto", ("right",), {"by": (0.0, 0.0, FURTHER_M)})
        assert d.holding("right") is True and not st.unsure and not st.taken_up, how
        assert calls == ["released", "grasped"] and d.taken["right"] == 1, how  # nothing let go or taken up again
        lowered += FURTHER_M
    if how != "goto_grip":
        host.dispatch("goto", ("right",), {"by": (0.0, 0.10, 0.0)})
    host.dispatch("goto", ("right",), {"by": (0.0, 0.0, -lowered)})  # set down 10 cm aside
    down = d.grasp_pose("right")[:3, 3].copy()
    link.stuck = {}
    host.dispatch("hand", ("right", None, 1.0), {})
    assert scene.carried == {} and calls == ["released", "grasped", "released"], how
    placed = scene._place(1, scene.records[1])
    assert float(np.linalg.norm(placed - down)) < 0.001, how  # where the hand let go


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_withheld_catch_opened_fully_or_closed_again_on_nothing_lets_the_part_go_there(name):
    # the hand opened, or its closing finger went on to its target: the perception lets go where the hand is, as of a
    # hold (an open or a drop, as before)
    for how in ("open", "closed_on_nothing"):
        host, scene, link, stuck, calls = _carry_host(name, opening=0.3)
        d = host.driver
        host.dispatch("goto", ("right",), {"by": (0.0, 0.0, 0.02)})
        assert sorted(scene.carried) == [1] and calls == ["released", "grasped"]
        at = d.grasp_pose("right")[:3, 3].copy()
        if how == "open":
            host.dispatch("hand", ("right", None, 1.0), {})
        else:
            del link.stuck["right"][wuji.SHAPES[name].closer]
            host.dispatch("hand", ("right", None, 0.0), {})
        st = d.hands["right"]
        assert not st.unsure and not st.taken_up and not d.carrying("right") and d.holding("right") is not True, how
        assert scene.carried == {} and calls == ["released", "grasped", "released"], how
        host.dispatch("goto", ("right",), {"by": (0.0, 0.10, 0.0)})
        placed = scene._place(1, scene.records[1])
        assert float(np.linalg.norm(placed - at)) < 0.001, how  # where it opened, not where the hand went on to


# -- the texts ---------------------------------------------------------------------------------------------------
def test_every_hands_text_says_a_tips_or_clamp_catch_holds_once_stopped_and_still():
    import inspect

    from hexashell.benches.robocoliseum import proxy
    from hexashell.runtime import card

    for variant in ("hands", "hands_native"):
        text = " ".join(card.system_prompt("robocoliseum", variant=variant).split())
        assert "known to hold only once a lift leaves it stopped and still, neither finger moving on it" in text
        assert ("a catch of a wrap, tips or clamp once a lift left its fingers stopped, and tips' or clamp's two "
                "fingers still") in text
        # where the fingers moved, the lift that tells is 2 cm further ("a further lift"
        # would read as any, and any later check confirm it)
        assert ("for tips and clamp, also whether both fingers kept still: if either moved, a note says how far, "
                "the catch is still not known to hold, and a lift to 2 cm above where the fingers moved tells") in text
        assert ("if it says that tips' or clamp's fingers moved, look, then lift the hand to 2 cm above where they "
                "moved before carrying") in text
        assert ("leaves its fingers stopped, and tips' and clamp's two fingers still (if they close during the lift, "
                "it raises `Dropped`; if tips' or clamp's moved, it stays `.unsure`, a note says how far, and a lift "
                "to 2 cm above where they moved tells)") in text
        assert "if they moved, a note says how far, and a lift to 2 cm above where they moved tells)" in text
        assert "a further lift" not in text and "a little further" not in text, variant
        # a wrap's catch, as before
        assert "so its catch is known to hold only once a lift leaves them stopped. Open, its fingers" in text
        assert "shifted" not in text, variant
    card_text = " ".join(D.card_lines())
    assert ("in tips and clamp, stopped and still: neither of the two fingers moving on it (if either moved, a lift to "
            "2 cm above where the fingers moved tells; with both hands holding something and moving together, only "
            "the closing finger closing further counts;") in card_text
    for name in ("tips", "clamp"):
        sh = wuji.SHAPES[name]
        assert (f"(the result of that lift says whether the {sh.closer} still stops on it and both fingers kept "
                "still)") in D.caught_words((sh.closer,), name, 0.01)
        assert "a lift to 2 cm above where the fingers moved says whether it holds" in D.moved_words(name, {
            sh.closer: 0.1})
    assert "(the result of that lift says whether they still stop on it)" in D.caught_words(("index", "middle"))
    doc = " ".join(inspect.getdoc(proxy.Robot.hand).split())
    assert ("if tips' or clamp's fingers moved by that lift, a note says how far, and a lift to 2 cm above where "
            "they moved tells") in doc
