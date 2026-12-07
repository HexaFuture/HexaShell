"""RoboColiseum Season II: the grasp ledger (batch.py ``grasps``) - how our own hand and gripper judgements fared,
from synthetic records - and the key (``sent``) that pairs the robot's events with its readings (states.jsonl)."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from hexashell.benches.robocoliseum import batch as B
from hexashell.benches.robocoliseum import motion, wuji
from hexashell.benches.robocoliseum import obs as O
from test_robocoliseum_motion import FakeLink
from test_robocoliseum_wuji import WujiLink, _stuck_at

TIPS = wuji.SHAPES["tips"]
CLOSER = TIPS.closer
STAYS = next(f for f in TIPS.holders if f != TIPS.closer)
CHECKER = "stage_words_of_the_checker"  # in the verdict only: must never reach the tables


def _hand(base=None, **fingers) -> list[float]:
    """A five-finger hand's 20 readings: ``base`` (zeros) with these fingers' four joints at one value each."""
    q = [0.0] * 20 if base is None else list(base)
    for f, v in fingers.items():
        q[wuji.FIRST[f]:wuji.FIRST[f] + 4] = [v] * 4
    return [float(x) for x in q]


def _row(rows, right=None, left=None, right_end=(0.5, -0.3, 0.9), left_end=(0.5, 0.3, 0.9), sent=None) -> dict:
    """A states.jsonl row: the chunk's length, the hands' readings (left, then right), their end links."""
    r = {"rows": rows, "effectors": (left or _hand()) + (right or _hand()), "left_end": list(left_end),
         "right_end": list(right_end)}
    if sent is not None:
        r["sent"] = sent
    return r


def _ev(kind, arm="right", steps=40, **more) -> dict:
    return {"kind": kind, "arm": arm, "steps": steps, **more}


def _close(shape, opening, *, steps=32, holding=None, unsure=False, touching=(), apart_mm=None, gap_mm=None,
           error=None, arm="right") -> dict:
    """hand()'s event."""
    return _ev("hand", arm, steps, shape=shape, opening=opening, holding=holding, unsure=unsure,
               touching=list(touching), apart_mm=apart_mm, gap_mm=gap_mm, error=error or [0.0] * 20)


# a tips' catch (the closing finger stopped 0.3 rad short of its target), confirmed by a lift on which the closing
# finger closed 0.08 rad further, then dropped on a move sideways with the closing finger at its target; the other
# hand's goto between checks nothing of this one; a chunk without an event (a hold for a picture) lies between
TARGET = _hand(**{STAYS: 0.5, CLOSER: 1.0})
CAUGHT = _hand(TARGET, **{CLOSER: 0.7})
LIFTED = _hand(TARGET, **{CLOSER: 0.78})
OLD_EVENTS = [
    _close("tips", 1.0, steps=30, gap_mm=60.0),
    _close("tips", 0.0, unsure=True, touching=(CLOSER,), gap_mm=12.0, error=_hand(**{CLOSER: -0.3})),
    {"kind": "caught_holds", "arm": "right", "hand": "tips", "holders": [CLOSER]},
    _ev("goto", steps=40, halt=""),
    _ev("goto", "left", steps=41, halt=""),
    {"kind": "dropped", "arm": "right", "hand": "tips", "holders": [CLOSER], "caught": False, "reading": TARGET},
    _ev("goto", steps=42, halt="Dropped"),
]
OLD_STATES = [
    _row(30, right=_hand(TARGET, **{CLOSER: 0.0})),
    _row(32, right=CAUGHT),
    _row(40, right=LIFTED, right_end=(0.5, -0.3, 0.92)),
    _row(41, right=LIFTED, right_end=(0.5, -0.3, 0.92), left_end=(0.55, 0.3, 0.9)),
    _row(25, right=LIFTED, right_end=(0.5, -0.3, 0.92), left_end=(0.55, 0.3, 0.9)),
    _row(42, right=TARGET, right_end=(0.55, -0.3, 0.92), left_end=(0.55, 0.3, 0.9)),
]


def test_motions_pair_with_their_readings_by_sent_or_where_the_chunks_lengths_force_it():
    # in newer records every motion's event carries the rows sent after it, as its states.jsonl row does
    events = [_ev("goto", steps=40, sent=40), {"kind": "dropped", "arm": "right", "sent": 120},
              _ev("goto", steps=40, sent=120)]
    states = [_row(40, sent=40), _row(40, sent=80), _row(40, sent=120)]
    assert B.state_rows(events, states) == {0: 0, 2: 2}
    # older ones by their lengths, in order, chunks without an event between, and only where that is forced
    assert B.state_rows(OLD_EVENTS, OLD_STATES) == {0: 0, 1: 1, 3: 2, 4: 3, 6: 5}
    old = [{k: v for k, v in e.items() if k != "sent"} for e in events]
    assert B.state_rows(old, states) == {}  # two gotos of 40 rows in three chunks of 40: either could be either
    assert B.state_rows([_ev("goto", steps=25), _ev("goto", steps=40)],
                        [_row(40), _row(25), _row(40), _row(40)]) == {0: 1}


def test_a_tips_catch_confirmed_by_a_lift_then_dropped_on_a_move_sideways():
    closes, lives, strays = B.grasp_walk(OLD_EVENTS, OLD_STATES, "isaac")
    assert closes == [{"hand": "right", "shape": "tips", "opening": 0.0, "told": "caught", "switched": False}]
    assert strays == []
    (L,) = lives
    assert (L["kind"], L["confirmed_at"], L["confirmed_by"]) == ("caught", 1, "goto")
    assert (L["end"], L["end_at"], L["dropped_in"], L["dropped_way"]) == ("dropped", 2, "goto", "sideways")
    assert L["holder_left"] == pytest.approx(0.0)  # the closing finger at its target: it closed fully
    assert L["lift_closer"] == pytest.approx(0.08) and L["lift_stay"] == pytest.approx(0.0)
    n = B.grasp_counts(closes, lives, strays)
    assert (n["closes"], n["caught"], n["confirmed"], n["holds"], n["dropped_1st"], n["dropped_later"]) == (
        1, 1, 1, 1, 1, 0)
    assert (n["dropped_sideways"], n["drops"], n["drops_at_target"], n["drops_let_go"]) == (1, 1, 1, 0)
    assert (n["lift_read"], n["lift_closer"], n["lift_stay"], n["lift_shift"], n["lift_shift_dropped"]) == (
        1, 1, 0, 1, 1)


def test_an_old_records_drop_in_a_wait_is_placed_by_its_readings():
    # in older records robot.wait() logged nothing: the drop's event comes before the next motion's, its readings are
    # those of the wait's chunk
    held, lost = _hand(thumb=0.4, index=0.4), _hand(thumb=0.9, index=0.9)
    events = [_close("pinch", 1.0, steps=30), _close("pinch", 0.0, holding=True, touching=("thumb", "index")),
              {"kind": "dropped", "arm": "right", "hand": "pinch", "holders": ["thumb", "index"], "caught": False,
               "reading": lost},
              _ev("goto", steps=40)]
    states = [_row(30), _row(32, right=held), _row(25, right=lost),
              _row(40, right=_hand(thumb=1.0, index=1.0), right_end=(0.5, -0.3, 0.95))]
    closes, (L,), _ = B.grasp_walk(events, states, "isaac")
    assert [c["told"] for c in closes] == ["holding"]
    assert (L["kind"], L["end"], L["end_at"], L["dropped_in"], L["dropped_way"]) == (
        "held", "dropped", 1, "unlogged", "still")
    n = B.grasp_counts(closes, [L], [])
    assert (n["holds"], n["dropped_1st"], n["dropped_still"]) == (1, 1, 1)


def test_a_new_records_wait_is_a_motion_and_a_gripper_close_by_goto_counts():
    # all chunks 40 rows long, one without an event: only `sent` pairs them
    events = [_ev("gripper", "left", goal=0.0, reading=0.02, holding=True, sent=40),
              _ev("goto", "left", sent=120),
              {"kind": "dropped", "arm": "left", "reading": 0.0, "gap_mm": 0.0, "held_gap_mm": 20.0, "sent": 160},
              {"kind": "wait", "steps": 40, "sent": 160},
              _ev("goto", sent=200, grip=0.0, holding=False),  # goto(grip=0) on a gripper: closed on nothing
              _ev("goto", sent=240, grip=1.0, holding=None),  # an open: no close
              {"kind": "dropped", "arm": "right", "reading": 0.0, "sent": 280},  # nothing held: a stray
              _ev("goto", sent=280)]
    low, up = [0.5, 0.3, 0.9], [0.5, 0.3, 0.95]  # the left hand rises on its goto, then stands
    states = [{"rows": 40, "sent": 40 * k, "effectors": [0.02, 0.05], "left_end": up if k > 2 else low,
               "right_end": [0.5, -0.3, 0.9]} for k in range(1, 8)]
    assert B.state_rows(events, states) == {0: 0, 1: 2, 3: 3, 4: 4, 5: 5, 7: 6}
    closes, lives, strays = B.grasp_walk(events, states, "isaac")
    assert [(c["hand"], c["shape"], c["told"]) for c in closes] == [("left", "gripper", "holding"),
                                                                    ("right", "gripper", "empty")]
    (L,) = lives
    assert (L["end"], L["end_at"], L["dropped_in"], L["dropped_way"]) == ("dropped", 2, "wait", "still")
    assert strays == [{"hand": "right", "shape": "gripper"}]
    n = B.grasp_counts(closes, lives, strays)
    assert (n["closes"], n["holding"], n["empty"], n["holds"], n["dropped_1st"], n["dropped_later"]) == (
        2, 1, 1, 1, 0, 1)
    assert (n["dropped_still"], n["drops"], n["drops_without_hold"]) == (1, 1, 1)


def test_what_each_close_told_and_the_switches_after_a_failed_one():
    events = [_close("pinch", 1.0, steps=30),
              _close("pinch", 0.0, holding=False, gap_mm=0.0),  # empty
              _close("tips", 1.0, steps=30),
              _close("tips", 0.0, holding=False, touching=(CLOSER,), gap_mm=1.2),  # too near to tell
              _close("tips", 0.0, holding=False, touching=(CLOSER,), gap_mm=2.0),  # stopped, not near: empty
              _close("clamp", 0.0, holding=True, touching=("thumb", "index")),  # holding
              _close("clamp", 0.6, holding=None),  # opened: no close, the hold released
              _close("wrap", 0.0, holding=None, apart_mm=30.0),  # held apart: not a grasp
              _close("wrap", 1.0, steps=30)]
    closes, lives, strays = B.grasp_walk(events, [], "isaac")
    assert [(c["shape"], c["told"], c["switched"]) for c in closes] == [
        ("pinch", "empty", True), ("tips", "too_near", False), ("tips", "empty", True), ("clamp", "holding", False),
        ("wrap", "not_a_grasp", False)]
    (L,) = lives
    assert (L["shape"], L["kind"], L["end"], L["end_at"]) == ("clamp", "held", "released", 0)
    n = B.grasp_counts(closes, lives, strays)
    assert (n["closes"], n["empty"], n["too_near"], n["holding"], n["not_a_grasp"]) == (5, 2, 1, 1, 1)
    assert (n["switched_after_fail"], n["holds"], n["released"]) == (2, 1, 1)


def test_where_the_readings_tell_nothing_a_close_is_an_opening_below_the_one_before():
    # libuipc and Newton: the hand events' verdicts mean nothing there
    events = [_close("wrap", 1.0, steps=30), _close("wrap", 0.3, holding=True), _close("wrap", 0.2, holding=True),
              _close("wrap", 0.6, holding=True), _close("pinch", 0.6, holding=True)]
    closes, lives, strays = B.grasp_walk(events, [], "libuipc")
    assert [(c["shape"], c["opening"], c["told"]) for c in closes] == [
        ("wrap", 0.3, "untold"), ("wrap", 0.2, "untold"), ("pinch", 0.6, "untold")]
    assert lives == [] and strays == []


def test_catches_confirmed_by_both_hands_lost_on_the_lift_and_released():
    events = [_close("tips", 0.0, unsure=True, touching=(CLOSER,)),
              _close("clamp", 0.0, unsure=True, touching=("thumb",), arm="left"),  # checks the right hand's hold
              {"kind": "caught_holds", "arm": "right", "hand": "tips", "holders": [CLOSER]},
              {"kind": "caught_holds", "arm": "left", "hand": "clamp", "holders": ["thumb"]},
              _ev("goto", "both"),
              {"kind": "dropped", "arm": "left", "hand": "clamp", "holders": ["thumb"], "caught": False},
              _ev("goto", "left"),
              _close("tips", 1.0),  # the right hand opened: released
              _close("tips", 0.0, unsure=True, touching=(CLOSER,)),
              {"kind": "dropped", "arm": "right", "hand": "tips", "holders": [CLOSER], "caught": True},
              _ev("goto", "right")]
    closes, lives, strays = B.grasp_walk(events, [], "isaac")
    assert [c["told"] for c in closes] == ["caught"] * 3 and strays == []
    ends = [(L["hand"], L["shape"], L["confirmed_at"], L["confirmed_by"], L["end"], L["end_at"]) for L in lives]
    assert ends == [("left", "clamp", 1, "both", "dropped", 2), ("right", "tips", 2, "both", "released", 2),
                    ("right", "tips", None, None, "lost_on_lift", 1)]
    n = B.grasp_counts(closes, lives, strays)
    assert (n["confirmed"], n["confirmed_both_hands"], n["holds"], n["dropped_1st"], n["released"]) == (2, 2, 2, 1, 1)
    assert (n["lost_on_lift"], n["drops"], n["lift_read"]) == (1, 2, 0)  # a lift of both hands reads no shift


def test_motions_of_both_hands_together_are_the_drivers():
    # the motions that move both hands at once, where the driver did not check how the fingers moved (motion.
    # RobotDriver._slipped's together; now only while the hands share a load, which the
    # caught_holds event says - an older record's, without it, splits so): goto('both'), home of both, the waist, a
    # drive, the body - not home of one arm, a wait, the head
    together = [_ev("goto", "both"), _ev("home", arms=["left", "right"]), _ev("waist"), _ev("drive"), _ev("body")]
    alone = [_ev("goto"), _ev("home", arms=["right"]), _ev("wait"), _ev("head"), _close("pinch", 1.0, arm="left")]
    assert [B._together(e) for e in together] == [True] * 5 and not any(B._together(e) for e in alone)
    # a catch confirmed by the waist is confirmed by both hands, and its readings are no lift's; by home of its own
    # arm they are
    for motion_event, both in ((_ev("waist", sent=80), True), (_ev("home", arms=["right"], sent=80), False)):
        events = [{**_close("tips", 0.0, unsure=True, touching=(CLOSER,), error=_hand(**{CLOSER: -0.3})), "sent": 40},
                  {"kind": "caught_holds", "arm": "right", "hand": "tips", "holders": [CLOSER], "sent": 80},
                  motion_event]
        states = [_row(32, right=CAUGHT, sent=40), _row(40, right=CAUGHT, right_end=(0.5, -0.3, 0.92), sent=80)]
        closes, lives, strays = B.grasp_walk(events, states, "isaac")
        (L,) = lives
        n = B.grasp_counts(closes, lives, strays)
        assert (L["confirmed_by"], L["together"]) == (motion_event["kind"], both)
        assert (n["confirmed"], n["confirmed_both_hands"], n["lift_read"]) == (1, int(both), int(not both))


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_catch_confirmed_by_a_motion_of_both_hands_counts_as_the_driver_checked_it(name):
    # the driver reads only a tightened closing finger where both hands share a load, and
    # checks a catch moved with the other hand empty as a lift of its hand alone; its caught_holds event says which,
    # and the ledger counts that (by the motion, goto('both') read as both hands for either)
    from test_robocoliseum_catch_lift_still import GAP_M

    sh = wuji.SHAPES[name]
    for shared in (False, True):
        link = WujiLink()
        d, events, states = _recorded(link)
        sides = ("left", "right") if shared else ("right",)
        for side in sides:
            d.hand(side, name)
        link.stuck = {side: dict(_stuck_at(sh, side, GAP_M)) for side in sides}
        for side in sides:
            assert d.hand(side, opening=0.0).unsure
        d.goto("both", by=(0.0, 0.0, 0.02))
        assert all(d.holding(side) is True for side in sides)
        held = [e for e in events if e["kind"] == "caught_holds"]
        assert sorted((e["arm"], e["together"]) for e in held) == [(side, shared) for side in sides]
        closes, lives, strays = B.grasp_walk(events, states, "isaac")
        n = B.grasp_counts(closes, lives, strays)
        assert all(L["confirmed_by"] == "both" and L["together"] is shared for L in lives)
        assert (n["confirmed"], n["confirmed_both_hands"], n["lift_read"]) == (
            (2, 2, 0) if shared else (1, 0, 1)), shared
        # an older record, its caught_holds without `together`: by the motion
        old = [{k: v for k, v in e.items() if not (e["kind"] == "caught_holds" and k == "together")} for e in events]
        n = B.grasp_counts(*B.grasp_walk(old, states, "isaac"))
        assert (n["confirmed_both_hands"], n["lift_read"]) == (len(sides), 0), shared


@pytest.mark.parametrize("name", ["tips", "clamp"])
def test_a_catch_the_driver_withheld_on_the_lift_then_confirmed_or_lost_on_the_carry(name):
    # in newer records a lift that finds tips' or clamp's fingers moved withholds the confirmation (caught_moved); the
    # ledger counts those catches, and reads their fingers' change from the catch to the check that confirmed them
    from test_robocoliseum_catch_lift_still import GAP_M, _move_stays

    sh = wuji.SHAPES[name]
    for kept in (True, False):
        link = WujiLink()
        d, events, states = _recorded(link)
        d.hand("right", name)
        stuck = dict(_stuck_at(sh, "right", GAP_M))
        link.stuck = {"right": stuck}
        d.hand("right", opening=0.0)  # the catch: not yet known to hold
        _move_stays(name, stuck, -0.08)  # the finger that stays put eases back on the lift
        d.goto("right", by=(0.0, 0.0, 0.02))  # withheld
        if kept:
            d.goto("right", by=(0.0, 0.0, 0.012))  # a further lift, the fingers still: confirmed
        else:
            link.stuck = {}  # the part slips out on the carry
        d.goto("right", by=(0.05, 0.0, 0.0))  # carried sideways
        closes, lives, strays = B.grasp_walk(events, states, "isaac")
        (L,) = lives
        n = B.grasp_counts(closes, lives, strays)
        assert L["withheld"] == 1 and n["withheld"] == 1 and n["caught"] == 1
        if kept:
            assert [e["kind"] for e in events] == [
                "hand", "hand", "caught_moved", "goto", "caught_holds", "goto", "goto"]
            assert (L["confirmed_at"], L["confirmed_by"], L["together"], L["end"]) == (2, "goto", False, "at_end")
            # from the catch, over both lifts, as in an older record: the finger that stays put moved 0.08 rad
            assert L["lift_stay"] == pytest.approx(0.08, abs=1e-3) and L["lift_closer"] == pytest.approx(0.0, abs=1e-6)
            assert (n["withheld_confirmed"], n["withheld_confirmed_dropped"], n["withheld_lost"]) == (1, 0, 0)
            assert (n["confirmed"], n["lift_read"], n["lift_stay"], n["lift_shift"], n["lost_on_lift"]) == (
                1, 1, 1, 1, 0)
        else:
            assert [e["kind"] for e in events] == ["hand", "hand", "caught_moved", "goto", "dropped", "goto"]
            assert (L["confirmed_at"], L["end"], L["dropped_way"]) == (None, "lost_on_lift", "sideways")
            assert (n["withheld_confirmed"], n["withheld_lost"], n["lost_on_lift"], n["lost_sideways"]) == (0, 1, 1, 1)
            assert (n["confirmed"], n["holds"], n["drops"], n["dropped_sideways"], n["lift_read"]) == (0, 0, 1, 0, 0)


def test_the_ledgers_constants_are_the_drivers():
    from hexashell.benches.robocoliseum import dexterous as D
    from hexashell.benches.robocoliseum import protocol as P

    # the thresholds the driver withholds a confirmation by
    assert (B.LIFT_CLOSER_RAD, B.LIFT_STAY_RAD) == (D.LIFT_CLOSER_RAD, D.LIFT_STAY_RAD)
    # the runtimes whose hand readings tell neither touching nor holding
    for runtime in P.RUNTIMES:
        link = WujiLink()
        link.runtime = runtime
        assert motion.RobotDriver(link).hands_feel is (runtime not in B.SENSING_BLIND), runtime
    # a gripper's opening asked at GRIP_CLOSED or less closes it and is judged; a wider one opens it
    d = motion.RobotDriver(FakeLink("g2_omnipicker", held={"left": 0.04}))
    assert d.gripper("left", B.GRIP_CLOSED).holding is True
    assert d.gripper("left", B.GRIP_CLOSED + 0.01).holding is None


# -- the tables --------------------------------------------------------------------------------------------------------
def _record(batch, uid, task, runtime, events, states=()):
    d = Path(batch.adir(uid, 1)) / f"g2crsbwuji_dexmanip_{task}_i02_e0-20261207T120000"
    d.mkdir(parents=True)
    verdict = {"success": False, "msg": CHECKER, "stages": [{"name": CHECKER, "score": 1.0}],
               "sub_steps": [{"name": CHECKER, "score": 1.0}], "budget": {"step_out": 987654}}
    (d / "result.json").write_text(json.dumps({"board": "dexmanip", "robot": "g2_wuji", "task": task,
                                               "success": False, "score": 0.25, "verdict": verdict}))
    (d / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events) + "not json\n")
    (d / "states.jsonl").write_text("".join(json.dumps(s) + "\n" for s in states))
    batch.state[uid] = {"status": "done", "attempts": [{"n": 1, "host": "h", "gpu": "4", "t0": 0.0}]}


def _tsv(path):
    with path.open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def test_grasp_tables_from_own_records(tmp_path, capsys):
    root = tmp_path / "b"
    root.mkdir()
    units = [{"id": uid, "config": f"g2crsbwuji_dexmanip_{task}", "instance": 2, "runtime": runtime, "arm": arm,
              "code": f"/frozen/{code}"}
             for uid, task, runtime, arm, code in (("tips", "stack_bowls", "isaac", "sk", "code_a"),
                                                   ("pinch", "stack_bowls", "isaac", "ns", "code_a"),
                                                   ("cloth", "cloth_hanger", "libuipc", "sk", "code_b"),
                                                   ("idle", "take_the_book", "isaac", "ns", "code_a"),
                                                   ("busy", "take_the_book", "isaac", "ns", "code_a"))]
    (root / "units.json").write_text(json.dumps(units))
    batch = B.Batch(root)
    _record(batch, "tips", "stack_bowls", "isaac", OLD_EVENTS, OLD_STATES)
    _record(batch, "pinch", "stack_bowls", "isaac",
            [_close("pinch", 0.0, holding=True, touching=("thumb", "index")), _ev("goto")])
    _record(batch, "cloth", "cloth_hanger", "libuipc", [_close("wrap", 0.3), _close("wrap", 0.2)])
    _record(batch, "idle", "take_the_book", "isaac", [_ev("goto")])
    _record(batch, "busy", "take_the_book", "isaac", [_close("pinch", 0.0, holding=True)])
    batch.state["busy"]["status"] = "running"  # a unit still running is not read
    out = tmp_path / "out"
    path = batch.grasps(out)
    assert path == out / "grasps.tsv"
    assert sorted(p.name for p in out.iterdir()) == ["grasp_catches.tsv", "grasps.tsv", "grasps_README.txt"]
    assert not any((root / name).exists() for name in ("grasps.tsv", "grasp_catches.tsv", "grasps_README.txt"))
    assert all(CHECKER not in p.read_text() and "987654" not in p.read_text() for p in out.iterdir())
    assert path.read_text().splitlines()[0].split("\t") == list(B.GRASP_COLUMNS)
    rows = {(r["arm"], r["robot"], r["task"], r["runtime"], r["shape"]): r for r in _tsv(path)}
    assert sorted(rows) == [
        ("ns", "ALL", "ALL", "isaac", "pinch"),
        ("ns", "g2_wuji", "stack_bowls", "isaac", "pinch"), ("ns", "g2_wuji", "take_the_book", "isaac", "none"),
        ("sk", "ALL", "ALL", "isaac", "tips"), ("sk", "ALL", "ALL", "native", "wrap"),
        ("sk", "g2_wuji", "cloth_hanger", "libuipc", "wrap"), ("sk", "g2_wuji", "stack_bowls", "isaac", "tips")]
    tips = rows[("sk", "g2_wuji", "stack_bowls", "isaac", "tips")]
    assert {c: tips[c] for c in ("episodes", "closes", "caught", "confirmed", "dropped_1st", "dropped_sideways",
                                 "drops_at_target", "lift_shift_dropped", "code")} == {
        "episodes": "1", "closes": "1", "caught": "1", "confirmed": "1", "dropped_1st": "1", "dropped_sideways": "1",
        "drops_at_target": "1", "lift_shift_dropped": "1", "code": "code_a"}
    assert rows[("ns", "g2_wuji", "stack_bowls", "isaac", "pinch")]["held_at_end"] == "1"
    assert rows[("sk", "g2_wuji", "cloth_hanger", "libuipc", "wrap")]["untold"] == "2"
    assert rows[("sk", "ALL", "ALL", "native", "wrap")]["code"] == "code_b"
    assert rows[("ns", "g2_wuji", "take_the_book", "isaac", "none")]["closes"] == "0"
    assert rows[("ns", "ALL", "ALL", "isaac", "pinch")]["episodes"] == "2"  # pinch and idle: the arm's episodes
    catches = _tsv(out / "grasp_catches.tsv")
    assert [(c["unit"], c["shape"], c["kind"], c["end"]) for c in catches] == [
        ("tips", "tips", "caught", "dropped"), ("pinch", "pinch", "held", "at_end")]
    c = catches[0]
    assert (c["confirmed_at"], c["confirmed_by"], c["end_at"], c["dropped_in"], c["dropped_way"]) == (
        "1", "goto", "2", "goto", "sideways")
    assert (c["holder_left_rad"], c["lift_closer_rad"], c["lift_stay_rad"], c["opening"]) == (
        "0.000", "0.080", "0.000", "0.00")
    assert "never reads the benchmark's verdict" in (out / "grasps_README.txt").read_text()
    # the command, elsewhere again
    batch.save()
    assert B.main(["grasps", str(root), "--out", str(tmp_path / "again")]) == 0
    assert capsys.readouterr().out.strip() == str(tmp_path / "again" / "grasps.tsv")
    assert (tmp_path / "again" / "grasps.tsv").read_text() == path.read_text()


# -- the events the ledger reads -------------------------------------------------------------------------------------
def _recorded(link):
    """A driver whose events and states rows are kept as the host keeps them (states.jsonl: obs.summary of the frame,
    the chunk's rows and the rows sent); each event with the rows sent when it was logged (``_now``)."""
    events, states = [], []
    driver = None

    def on_frame(frame, rows):
        states.append({**O.summary(frame), "rows": len(rows), "sent": driver.rows})

    def log(event):
        events.append({**event, "_now": states[-1]["sent"] if states else 0})

    driver = motion.RobotDriver(link, log=log, on_frame=on_frame)
    return driver, events, states


def test_every_motion_and_hold_check_logs_the_rows_sent_with_its_frame():
    fake = FakeLink("g2_omnipicker", held={"left": 0.04})
    d, events, states = _recorded(fake)
    assert d.gripper("left", "close").holding
    d.goto("left", by=(0.0, 0.0, 0.03))
    fake.held = {}
    assert d.wait(10) == 10  # the hold is lost in the wait
    d.goto("right", by=(0.0, 0.0, 0.02), grip=0.0)
    d.home()
    d.waist(by=5)
    # the close from wide read before its pads moved is read again after a short hold: its
    # grip_reread event, and a chunk of its own whose row has no motion event (the gripper's event is the reading
    # after it)
    assert [e["kind"] for e in events] == ["grip_reread", "gripper", "goto", "dropped", "wait", "goto", "home", "waist"]
    assert all(e["sent"] == e["_now"] for e in events)  # the rows after the chunk it was read or sent in
    reread = events.pop(0)
    assert [e["sent"] for e in events if e["kind"] in B.MOTION_EVENTS] == [s["sent"] for s in states
                                                                          if s["sent"] != reread["sent"]]
    assert {k: v for k, v in events[3].items() if k != "_now"} == {"kind": "wait", "steps": 10,
                                                                    "sent": events[2]["sent"]}
    grip = events[4]
    assert (grip["grip"], grip["holding"]) == (0.0, False) and "judged" not in grip  # a gripper: always judged
    closes, lives, strays = B.grasp_walk(events, states, "isaac")
    assert [(c["hand"], c["told"]) for c in closes] == [("left", "holding"), ("right", "empty")] and strays == []
    (L,) = lives
    assert (L["end"], L["end_at"], L["dropped_in"], L["dropped_way"]) == ("dropped", 2, "wait", "still")


def test_a_gripper_closed_again_while_it_holds_keeps_its_hold_as_the_driver_does():
    # a hold carried with goto(grip=0) on each move is not a release and a new close at each (the driver's catches
    # count it once) - in newer records (the opens by goto(grip=) are logged too) such a close is a re-close: no close,
    # the hold goes on
    fake = FakeLink("g2_omnipicker", held={"left": 0.04})
    d, events, states = _recorded(fake)
    assert d.gripper("left", "close").holding
    for _ in range(3):  # carried, the grip asked closed on each move
        d.goto("left", by=(0.0, 0.0, 0.02), grip=0.0)
    assert d.catches["left"] == 1 and d.holding("left") is True
    fake.held = {}
    assert d.goto("left", by=(0.02, 0.0, 0.0)).halt == "Dropped"
    closes, lives, strays = B.grasp_walk(events, states, "isaac")
    assert [(c["told"], c.get("reclosed", False)) for c in closes] == [("holding", False)] + [(None, True)] * 3
    (L,) = lives
    assert (L["kind"], L["end"], L["end_at"], L["dropped_in"]) == ("held", "dropped", 4, "goto") and strays == []
    n = B.grasp_counts(closes, lives, strays)
    assert (n["closes"], n["holding"], n["reclosed"], n["holds"], n["released"]) == (1, 1, 3, 1, 0)
    assert (n["dropped_1st"], n["dropped_later"], n["drops"]) == (0, 1, 1)
    # a re-close that reads the hold lost, with no dropped event, releases it as before; an open, then a close, is a
    # close again
    events = [_ev("gripper", "left", goal=0.0, reading=0.02, holding=True, sent=40),
              _ev("gripper", "left", goal=0.0, reading=0.0, holding=False, sent=80),
              _ev("goto", "left", sent=120, grip=1.0, holding=None),
              _ev("goto", "left", sent=160, grip=0.0, holding=True)]
    closes, lives, strays = B.grasp_walk(events, [], "isaac")
    assert [(c["told"], c.get("reclosed", False)) for c in closes] == [("holding", False), (None, True),
                                                                       ("holding", False)]
    assert [(L["end"], L["end_at"]) for L in lives] == [("released", 0), ("at_end", 0)]
    # in older records (no `sent`) the same closes are closes, as they were: the opens by goto(grip=) were not logged
    old = [{k: v for k, v in e.items() if k != "sent"} for e in events]
    closes, lives, strays = B.grasp_walk(old, [], "isaac")
    assert [(c["told"], c.get("reclosed", False)) for c in closes] == [("holding", False), ("empty", False),
                                                                       ("holding", False)]


def test_an_empty_gripper_closed_again_is_no_new_close():
    # pressing, pushing or wiping with the gripper closed (goto(grip=0) on each move) does not count each move as an
    # empty close (in a test run such moves would have made 46 empty closes 65)
    fake = FakeLink("g2_omnipicker")
    d, events, states = _recorded(fake)
    assert d.gripper("right", "close").holding is False
    for _ in range(2):
        d.goto("right", by=(0.02, 0.0, 0.0), grip=0.0)
    d.goto("right", by=(0.0, 0.0, 0.02), grip=1.0)  # an open
    assert d.gripper("right", 0.0).holding is False  # a close again after it: a close
    closes, lives, strays = B.grasp_walk(events, states, "isaac")
    assert [(c["told"], c.get("reclosed", False)) for c in closes] == [("empty", False), (None, True), (None, True),
                                                                       ("empty", False)]
    assert lives == [] and strays == []
    n = B.grasp_counts(closes, lives, strays)
    assert (n["closes"], n["empty"], n["reclosed"], n["switched_after_fail"]) == (2, 2, 2, 0)


def test_a_five_finger_hands_goto_grip_logs_its_verdict_as_hand_does():
    link = WujiLink()
    d, events, states = _recorded(link)
    d.hand("right", "tips")
    link.stuck = {"right": _stuck_at(TIPS, "right", 0.012)}
    d.goto("right", by=(0.0, 0.0, 0.0), grip=0.0)  # the close: a catch, not yet known to hold
    close = events[-1]
    assert close["kind"] == "goto" and close["judged"] is True and (close["grip"], close["holding"]) == (0.0, None)
    assert (close["shape"], close["unsure"], close["apart_mm"]) == ("tips", True, None) and CLOSER in close["touching"]
    assert close["gap_mm"] == pytest.approx(12.0, abs=0.5) and len(close["error"]) == 20 and close["fingers"] == []
    d.goto("right", by=(0.0, 0.0, 0.02), grip=0.0)  # the lift, the grip the hand has: not judged anew
    held, lift = events[-2:]
    assert held["kind"] == "caught_holds" and (lift["judged"], lift["holding"]) == (False, True)
    assert "shape" not in lift and held["sent"] == lift["sent"] == states[-1]["sent"] == d.rows
    assert all(e["sent"] == e["_now"] for e in events)
    closes, lives, strays = B.grasp_walk(events, states, "isaac")
    assert [(c["shape"], c["told"]) for c in closes] == [("tips", "caught")] and strays == []
    (L,) = lives
    assert (L["confirmed_at"], L["confirmed_by"], L["end"]) == (1, "goto", "at_end")
    # the closing finger stayed where it stopped, the other one where it was sent
    assert L["lift_closer"] == pytest.approx(0.0, abs=1e-6) and L["lift_stay"] == pytest.approx(0.0, abs=1e-6)
    assert np.allclose(B._effector(states[-1], "right"), B._effector(states[-2], "right"))
