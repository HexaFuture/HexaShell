"""RoboColiseum Season II batches: what a plan holds, how an attempt is judged, how the failures ended."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import pytest

from hexashell.benches.robocoliseum import batch as B
from hexashell.benches.robocoliseum import protocol as P


def test_plan_of_the_learning_part():
    units = B.plan_units(["learn"], ("finemanip", "crsemb"))
    assert len(units) == 8 * 2 + 24 * 2  # 847bb9e: 10 instances an Isaac task, learning 0 and 5
    assert len({u["id"] for u in units}) == len(units)
    assert all(P.part_of(u["instance"]) == "learn" for u in units)
    assert [u["board"] for u in units] == sorted((u["board"] for u in units), key=B.PRIORITY.get)
    assert {u["robot"] for u in units} == {"g2_90d", "g2_omnipicker", "g1", "arx", "agilex"}


def test_plan_skips_what_the_bench_cannot_play(capsys, monkeypatch):
    monkeypatch.setattr(B, "playable", lambda robot: robot != "g2_wuji")
    with pytest.raises(SystemExit, match="no units"):
        B.plan_units(["validation"], ("dexmanip",))
    err = capsys.readouterr().err
    assert "robot g2_wuji" in err and "runtime" not in err  # every runtime is wired


def test_plan_of_the_dexterous_board():
    units = B.plan_units(["validation"], ("dexmanip",))
    assert {u["robot"] for u in units} == {"g2_wuji"} and {u["runtime"] for u in units} == set(P.RUNTIMES)
    isaac = ["cover_cup_lid", "pick_up_a_package", "stack_bowls", "take_the_book", "take_the_scissors"]
    units = B.plan_units(["learn"], ("dexmanip",), tasks=isaac, arms=["sk"])
    assert [u["instance"] for u in units] == [0, 5] * 5
    assert {u["runtime"] for u in units} == {"isaac"} and {u["task"] for u in units} == set(isaac)


def test_plan_arms_and_filters():
    units = B.plan_units(["learn"], ("crsemb",), robots=["g1"], tasks=["pour_50ml_into_graduated_cylinder"],
                         arms=["sk", "ns"])
    assert [u["id"] for u in units] == [f"g1_crsemb_pour_50ml_into_graduated_cylinder_i{i:02d}_{a}"
                                        for i in (0, 5) for a in ("ns", "sk")]
    assert all(u["env"]["HEXASHELL_SKILLS"] == ("1" if u["arm"] == "sk" else "0") for u in units)
    with pytest.raises(SystemExit):
        B.plan_units(["test"], ("crsemb",), repeats=2)


def test_judge(tmp_path):
    root = tmp_path / "b"
    root.mkdir()
    (root / "units.json").write_text(json.dumps([{"id": "u", "config": "c", "instance": 0}]))
    batch = B.Batch(root)
    run = root / "units" / "u" / "a1" / "run"
    run.mkdir(parents=True)
    assert batch.judge("u", {"n": 1}, 1) == (False, "rc 1, no run.json")
    data = {"end": "sim_exit", "result_files": ["evaluate_ret_00.json"],
            "results": [{"episode": 0, "valid": True, "score": 0.16, "progress": 0.2, "dispatches": 35}]}
    (run / "run.json").write_text(json.dumps(data))
    ok, why = batch.judge("u", {"n": 1}, 0)
    assert ok and "score 0.16" in why
    (run / "run.json").write_text(json.dumps({**data, "result_files": []}))
    assert not batch.judge("u", {"n": 1}, 0)[0]
    (run / "run.json").write_text(json.dumps({**data, "results": [{**data["results"][0], "valid": False}]}))
    assert not batch.judge("u", {"n": 1}, 0)[0]


def test_judge_wants_a_score(tmp_path):
    root = tmp_path / "b"
    root.mkdir()
    (root / "units.json").write_text(json.dumps([{"id": "u", "config": "c", "instance": 0}]))
    batch = B.Batch(root)
    run = root / "units" / "u" / "a1" / "run"
    run.mkdir(parents=True)
    # cloth_hanger i05: the run went to its end, the result file the benchmark left held no score
    data = {"end": "sim_exit_hung", "result_files": ["evaluate_ret_00.json"], "scored_files": [],
            "results": [{"episode": 0, "valid": None, "score": None, "progress": None, "dispatches": None}]}
    (run / "run.json").write_text(json.dumps(data))
    ok, why = batch.judge("u", {"n": 1}, 1)
    assert not ok and "scored 0" in why
    (run / "run.json").write_text(json.dumps({**data, "scored_files": ["evaluate_ret_00.json"]}))
    assert batch.judge("u", {"n": 1}, 0) == (False, "no verdict for the episode")
    scored = {**data, "scored_files": ["evaluate_ret_00.json"],
              "results": [{"episode": 0, "valid": True, "score": 0.0, "progress": 0.0, "dispatches": 61}]}
    (run / "run.json").write_text(json.dumps(scored))
    assert batch.judge("u", {"n": 1}, 0)[0]


def _batch_with(tmp_path, units, running):
    root = tmp_path / "b"
    root.mkdir()
    (root / "units.json").write_text(json.dumps(units))
    batch = B.Batch(root)
    for uid in running:
        batch.state[uid] = {"status": "running", "attempts": [{"n": 1, "host": "h", "gpu": "6", "t0": 0.0}]}
    return batch


def test_next_queued_keeps_a_runtime_at_its_cap(tmp_path):
    units = [{"id": "bag", "config": "c", "instance": 0, "runtime": "libuipc"},
             {"id": "fold", "config": "c", "instance": 5, "runtime": "libuipc"},
             {"id": "rubik", "config": "c", "instance": 1, "runtime": "mujoco"},
             {"id": "wok", "config": "c", "instance": 0, "runtime": "newton"}]
    batch = _batch_with(tmp_path, units, ["bag"])
    host = B.Host({"name": "h", "ssh": "", "code": "/c", "python": "python", "gpus": {"4": 1, "6": 1},
                   "runtime_max": {"libuipc": 1}})
    running = batch.running_on("h")
    assert running == ["bag"]
    assert batch.next_queued(host, running) == "rubik"  # fold waits: one libuipc run is on the machine
    batch.state["rubik"]["status"] = "done"
    assert batch.next_queued(host, running) == "wok"
    batch.state["bag"]["status"] = "done"
    assert batch.next_queued(host, batch.running_on("h")) == "fold"
    # without runtime_max: the order alone
    free = B.Host({"name": "h", "ssh": "", "code": "/c", "python": "python", "gpus": {"4": 1}})
    batch.state["bag"]["status"] = "running"
    assert batch.next_queued(free, batch.running_on("h")) == "fold"
    for uid in ("fold", "wok"):
        batch.state[uid]["status"] = "failed"
    assert batch.next_queued(host, batch.running_on("h")) is None


def test_libuipc_runs_wait_longer_for_the_end_and_the_verdict():
    from hexashell.benches.robocoliseum import link as L
    from hexashell.benches.robocoliseum import run as R

    # the benchmark gives the libuipc stream scorer 3600 s since 847bb9e (900 s before)
    assert R.exit_grace_s("libuipc") > 3600.0 > 900.0 > R.exit_grace_s("isaac") == R.EXIT_GRACE_S
    assert L.verdict_wait_s("libuipc") > 3600.0 > 900.0 > L.verdict_wait_s("newton") == L.VERDICT_S


def test_report_finds_the_records_of_units_with_a_variant(tmp_path):
    # rubik and wok: the record names the variant, <config>_rubik_2turn_10_seed1001_i01_e0-<time>
    units = [{"id": "rubik", "config": "c_rubik_cube_solve", "instance": 1},
             {"id": "bag", "config": "c_drawstring_bag", "instance": 0}]
    batch = _batch_with(tmp_path, units, [])
    for uid, rec in (("rubik", "c_rubik_cube_solve_rubik_2turn_10_seed1001_i01_e0-20261115T170553"),
                     ("bag", "c_drawstring_bag_i00_e0-20261115T181902")):
        batch.state[uid] = {"status": "done", "attempts": [{"n": 1, "host": "h", "gpu": "4", "t0": 0.0}]}
        d = Path(batch.adir(uid, 1)) / rec
        d.mkdir(parents=True)
        (d / "result.json").write_text(json.dumps({"task": uid, "score": 0.16, "verdict": {"stages": []}}))
    rows = batch.report().read_text().splitlines()
    assert [r.split("\t")[0] for r in rows[1:]] == ["rubik", "bag"]


# -- the failure table: how the episodes that are not a success ended, from our own records only -------------------
CHECKER = "stage_words_of_the_checker"  # in the verdict only: must never reach the tables


def _record(batch, uid, name, result, events=(), cells=(), status="done"):
    d = Path(batch.adir(uid, 1)) / name
    d.mkdir(parents=True)
    verdict = {"success": result.get("success"), "msg": CHECKER, "stages": [{"name": CHECKER, "score": 1.0}],
               "sub_steps": [{"name": CHECKER, "score": 1.0}], "budget": {"step_out": 987654}}
    (d / "result.json").write_text(json.dumps({"score": 0.25, "progress": 0.5, "step": 987654, "step_limit": 987654,
                                               "verdict": verdict, **result}))
    (d / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events) + "not json\n")
    (d / "cells.jsonl").write_text("".join(json.dumps(c) + "\n" for c in cells))
    batch.state[uid] = {"status": status, "attempts": [{"n": 1, "host": "h", "gpu": "4", "t0": 0.0}]}


def _result(task, runtime, success, end, motions, turns=20, finish=None, **more):
    return {"board": "dexmanip", "robot": "g2_wuji", "task": task, "config": f"g2crsbwuji_dexmanip_{task}",
            "instance": 2, "part": "test", "success": success, "end": end, "finish": finish, "turns": turns,
            "seconds": 1000.0, "open_s": 50.0, "gateway_lost_s": 0.0, "motions": motions,
            "link": {"hold_replies": 0}, "settings": {"max_turns": 80, "budget_s": 5400.0}, **more}


def _goto(t, halt=""):
    return {"t": t, "kind": "goto", "arm": "left", "halt": halt, "steps": 40}


def _failure_batch(tmp_path):
    tasks = {"stack": ("stack_bowls", "isaac"), "stack_ok": ("stack_bowls", "isaac"),
             "stack_ok2": ("stack_bowls", "isaac"), "cloth": ("cloth_hanger", "libuipc"), "wok": ("wok_flip", "newton"),
             "rubik": ("rubik_cube_solve", "mujoco"), "book": ("take_the_book", "isaac"),
             "busy": ("take_the_book", "isaac")}
    units = [{"id": uid, "config": f"g2crsbwuji_dexmanip_{task}", "instance": 2, "runtime": runtime,
              "arm": "ns" if uid == "book" else "sk"} for uid, (task, runtime) in tasks.items()]
    batch = _batch_with(tmp_path, units, [])
    rec = {uid: f"g2crsbwuji_dexmanip_{task}_i02_e0-20261205T120000" for uid, (task, _) in tasks.items()}
    # Isaac, ended by the benchmark: a drop (its event before its goto's), then a goto blocked in the last motion
    _record(batch, "stack", rec["stack"],
            _result("stack_bowls", "isaac", False, "episode_over", 4, turns=30, gateway_lost_s=100.0,
                    link={"hold_replies": 2}),
            [_goto(60.0), _goto(100.0), {"t": 150.0, "kind": "dropped", "arm": "left"}, _goto(150.1, "Dropped"),
             _goto(200.0, "Blocked"), {"t": 1250.0, "kind": "reply", "turn": 30}],
            [{"t": 1200.0, "seconds": 3.0, "step_after": None, "output": "", "error": None,
              "calls": [{"name": "goto", "error": "NotExecuted: Move left: NOT executed"},
                        {"name": "goto", "error": "Blocked: Move left: BLOCKED"}]}])
    # two successes: one with an own failure in its last motion, one without
    _record(batch, "stack_ok", rec["stack_ok"], _result("stack_bowls", "isaac", True, "episode_over", 6),
            [_goto(10.0 * k) for k in range(1, 6)] + [_goto(60.0, "Blocked")])
    _record(batch, "stack_ok2", rec["stack_ok2"], _result("stack_bowls", "isaac", True, "episode_over", 8),
            [_goto(10.0, "Blocked")] + [_goto(10.0 * k) for k in range(2, 9)])
    # libuipc: the agent finished with a quarter of the span left; its hand readings tell no drop
    _record(batch, "cloth", rec["cloth"],
            _result("cloth_hanger", "libuipc", False, "finish", 30,
                    finish={"status": "no_budget", "summary": "The shirt\tfell.\nIt is not hung."}),
            [_goto(10.0), _goto(20.0)],
            [{"t": 30.0, "seconds": 1.0, "step_after": 600, "calls": []},
             {"t": 900.0, "seconds": 1.0, "step_after": 1800, "calls": []}])
    # Newton: the benchmark ended it during a goto at 40% of the span (the host's event carries the verdict)
    _record(batch, "wok", rec["wok"], _result("wok_flip", "newton", False, "episode_over", 5),
            [_goto(10.0), {"t": 20.0, "kind": "episode_over", "during": "goto", "into": 0,
                           "verdict": {"msg": CHECKER, "sub_steps": [{"name": CHECKER}]}}],
            [{"t": 21.0, "seconds": 2.0, "step_after": 240, "calls": [{"name": "goto", "stop": "the episode ended"}]}])
    # MuJoCo: no step count kept, the last result printed 300 steps left; a drop in a wait (no event of its own)
    _record(batch, "rubik", rec["rubik"],
            _result("rubik_cube_solve", "mujoco", False, "finish", 3, finish={"status": "stuck", "summary": "x"}),
            [_goto(10.0), {"t": 15.0, "kind": "dropped", "arm": "left"}, _goto(20.0)],
            [{"t": 25.0, "seconds": 9.0, "calls": [],
              "output": "Move right: at (0.5, 0.0, 0.9)  [480 steps left]\nMove right: at (0.5, 0.0, 0.8)  "
                        "[300 steps left]"}])
    # Isaac, no own failure event: silent (another arm)
    _record(batch, "book", rec["book"],
            _result("take_the_book", "isaac", False, "finish", 2, finish={"status": "stuck", "summary": "lost"}),
            [_goto(10.0), _goto(20.0)])
    # a unit still running is not read
    _record(batch, "busy", rec["busy"], _result("take_the_book", "isaac", False, "turn_limit", 9), status="running")
    return batch


def _tsv(path):
    with path.open() as f:
        return list(csv.DictReader(f, delimiter="\t"))


def test_failures_table_from_own_records(tmp_path):
    batch = _failure_batch(tmp_path)
    out = tmp_path / "out"
    path = batch.failures(out)
    assert path == out / "failures.tsv"
    assert not (batch.root / "failures.tsv").exists()  # --out: nothing written in the batch folder
    texts = [p.read_text() for p in out.iterdir()]
    assert all(CHECKER not in t and "987654" not in t for t in texts)
    rows = {r["unit"]: r for r in _tsv(path)}
    assert sorted(rows) == ["book", "cloth", "rubik", "stack", "wok"]  # no success, no running unit
    stack = rows["stack"]
    assert (stack["ended"], stack["ended_during"], stack["runtime"], stack["motions"]) == (
        "benchmark_ended", "", "isaac", "4")
    # 80 - 30 replies; 5400 s less (1250 s at the last record line - 50 s to open - 100 s the gateway lost)
    assert (stack["replies_left"], stack["minutes_left"]) == ("50", "71.7")
    assert (stack["span_used"], stack["span_end"], stack["hold_rows"]) == ("", "", "2")
    assert (stack["drops"], stack["blocked"], stack["not_executed"]) == ("1", "1", "1")
    assert (stack["first_own_failure"], stack["first_own_failure_at"], stack["own_failure_last3"]) == (
        "Dropped", "3/4", "1")
    cloth = rows["cloth"]
    assert (cloth["ended"], cloth["span_used"], cloth["span_end"]) == ("finish_no_budget", "0.75", "span_used_up")
    assert (cloth["first_own_failure"], cloth["first_own_failure_at"]) == ("sensing_blind", "")
    assert cloth["finish_summary"] == "The shirt fell. It is not hung."
    wok = rows["wok"]
    assert (wok["ended"], wok["ended_during"], wok["span_used"], wok["span_end"]) == (
        "benchmark_ended", "goto", "0.40", "ended_early")
    assert wok["first_own_failure"] == "sensing_blind" and wok["own_failure_last3"] == "no"
    rubik = rows["rubik"]  # 900 - 300 steps of 900 used; the drop counts for the next recorded motion
    assert (rubik["ended"], rubik["span_used"], rubik["span_end"]) == ("finish_stuck", "0.67", "ended_early")
    assert (rubik["first_own_failure"], rubik["first_own_failure_at"], rubik["own_failure_last3"]) == (
        "Dropped", "2/2", "1")
    book = rows["book"]
    assert (book["arm"], book["first_own_failure"], book["own_failure_last3"]) == ("ns", "silent", "no")
    summary = {(r["arm"], r["task"], r["runtime"]): r for r in _tsv(out / "failures_summary.tsv")}
    s = summary[("sk", "stack_bowls", "isaac")]
    assert (s["episodes"], s["successes"], s["failures"], s["benchmark_ended"]) == ("3", "2", "1", "1")
    assert (s["own_failure"], s["benchmark_ended_last3"], s["successes_last3"]) == ("1", "1", "1")
    assert (s["median_motions_failures"], s["median_motions_successes"]) == ("4.0", "7.0")
    assert s["median_first_own_failure"] == "0.75"
    native = summary[("sk", "ALL", "native")]
    assert (native["episodes"], native["failures"], native["finish_no_budget"], native["finish_stuck"]) == (
        "3", "3", "1", "1")
    assert (native["benchmark_ended"], native["ended_early"], native["sensing_blind"], native["own_failure"]) == (
        "1", "2", "2", "1")
    assert native["median_span_used"] == "0.67"
    assert (summary[("sk", "ALL", "isaac")]["episodes"], summary[("ns", "ALL", "isaac")]["silent"]) == ("3", "1")
    assert ("ns", "take_the_book", "isaac") in summary and all(r["task"] != "busy" for r in _tsv(path))
    readme = (out / "failures_README.txt").read_text()
    assert "stage that timed out" in readme and "allowed region" in readme


def test_failures_command_writes_beside_the_batch_by_default(tmp_path, capsys):
    batch = _failure_batch(tmp_path)
    batch.save()
    assert B.main(["failures", str(batch.root)]) == 0
    assert capsys.readouterr().out.strip() == str(batch.root / "failures.tsv")
    assert {"failures.tsv", "failures_summary.tsv", "failures_README.txt"} <= {p.name for p in batch.root.iterdir()}
    assert B.main(["failures", str(batch.root), "--out", str(tmp_path / "elsewhere")]) == 0
    assert (tmp_path / "elsewhere" / "failures_summary.tsv").exists()


def test_units_the_batch_accepted_no_attempt_of_are_not_scored(tmp_path):
    # a unit whose simulator exited has a record that ended "episode_over" with no motion; the batch failed it (or
    # queued it for another attempt), and the benchmark did not end it
    units = [{"id": uid, "config": "g2crsbwuji_dexmanip_stack_bowls", "instance": 2, "runtime": "isaac", "arm": "sk"}
             for uid in ("gone", "again", "ended", "quiet", "won")]
    batch = _batch_with(tmp_path, units, [])
    rec = "g2crsbwuji_dexmanip_stack_bowls_i02_e0-20261205T120000"
    for uid, status in (("gone", "failed"), ("again", "queued")):
        _record(batch, uid, rec, _result("stack_bowls", "isaac", False, "episode_over", 0, turns=4), status=status)
    _record(batch, "ended", rec, _result("stack_bowls", "isaac", False, "episode_over", 4),
            [_goto(10.0), _goto(20.0), _goto(30.0, "Blocked"), _goto(40.0)])
    _record(batch, "quiet", rec, _result("stack_bowls", "isaac", False, "episode_over", 2), [_goto(10.0), _goto(20.0)])
    _record(batch, "won", rec, _result("stack_bowls", "isaac", True, "episode_over", 8),
            [_goto(10.0 * k) for k in range(1, 9)])
    out = tmp_path / "out"
    rows = {r["unit"]: r for r in _tsv(batch.failures(out))}
    assert sorted(rows) == ["again", "ended", "gone", "quiet"]
    for uid, status in (("gone", "failed"), ("again", "queued")):
        r = rows[uid]
        assert (r["ended"], r["status"], r["motions"]) == ("not_scored", status, "0")
        assert (r["first_own_failure"], r["first_own_failure_at"], r["own_failure_last3"]) == ("", "", "")
    assert (rows["ended"]["ended"], rows["ended"]["first_own_failure"], rows["ended"]["own_failure_last3"]) == (
        "benchmark_ended", "Blocked", "2")
    assert (rows["quiet"]["ended"], rows["quiet"]["first_own_failure"]) == ("benchmark_ended", "silent")
    s = {(r["task"], r["runtime"]): r for r in _tsv(out / "failures_summary.tsv")}[("stack_bowls", "isaac")]
    # episodes, successes and failures as summary.tsv counts them; the rest of the scored episodes only
    assert (s["episodes"], s["successes"], s["failures"], s["not_scored"], s["benchmark_ended"]) == (
        "5", "1", "4", "2", "2")
    assert (s["own_failure"], s["silent"], s["benchmark_ended_last3"]) == ("1", "1", "1")
    assert (s["median_motions_failures"], s["median_first_own_failure"]) == ("3.0", "0.75")
    assert "not_scored" in (out / "failures_README.txt").read_text()


def test_the_tables_of_a_batch_run_has_not_played_write_nothing_in_it(tmp_path, capsys):
    # failures and grasps do not make ctl/ in the batch folder, nor stop where it cannot be written
    root = tmp_path / "copied"
    root.mkdir()
    (root / "units.json").write_text(json.dumps([{"id": "u", "board": "dexmanip", "robot": "g2_wuji", "instance": 2,
                                                  "config": "g2crsbwuji_dexmanip_stack_bowls", "runtime": "isaac"}]))
    root.chmod(0o555)
    try:
        for cmd in ("failures", "grasps"):
            assert B.main([cmd, str(root), "--out", str(tmp_path / cmd)]) == 0
            assert "ctl/state.json is missing" in capsys.readouterr().err
            assert [p.name for p in root.iterdir()] == ["units.json"]
        assert B.main(["status", str(root)]) == 0 and not (root / "ctl").exists()
    finally:
        root.chmod(0o755)
    assert (tmp_path / "failures" / "failures.tsv").read_text().count("\n") == 1  # the header only
    # run's own writes make ctl/
    batch = B.Batch(root)
    batch.save()
    assert (root / "ctl" / "state.json").exists() and B.Batch(root).played


def test_own_result_and_rows_drop_the_verdict(tmp_path):
    res = tmp_path / "result.json"
    res.write_text(json.dumps({"success": False, "end": "finish", "step": 5, "step_limit": 9, "score": 0.5,
                               "verdict": {"sub_steps": [{"name": CHECKER}]}}))
    d = B.own_result(res)
    assert set(d) == set(B.OWN_RESULT_FIELDS) and d["end"] == "finish"
    events = tmp_path / "events.jsonl"
    events.write_text(json.dumps({"kind": "episode_over", "during": "goto", "verdict": {"msg": CHECKER}}) + "\n\n")
    assert B.own_rows(events) == [{"kind": "episode_over", "during": "goto"}]
    assert B.own_rows(tmp_path / "missing.jsonl") == []


def test_motion_failures_and_ends():
    events = [_goto(1.0), {"kind": "dropped"}, _goto(2.0, "Dropped"), _goto(3.0, "Blocked"), {"kind": "hand"},
              {"kind": "reply"}, {"kind": "goto", "arm": "both", "halt": ["", "Blocked"]}]
    assert B.motion_failures(events) == ["", "Dropped", "Blocked", "", "Blocked"]
    # a drop after the last motion event (in a wait, which logs none) counts for the last
    assert B.motion_failures(events + [{"kind": "dropped"}]) == ["", "Dropped", "Blocked", "", "Dropped"]
    assert B.motion_failures([{"kind": "dropped"}]) == ["Dropped"] and B.motion_failures([]) == []
    assert B.ended_as("episode_over", None) == "benchmark_ended"
    assert B.ended_as("finish", {"status": "keep_partial"}) == "finish_keep_partial"
    assert B.ended_as("finish", {"status": "done"}) == "finish_other"
    assert [B.ended_as(e, None) for e in ("turn_limit", "time_limit", "gateway_error", None)] == [
        "reply_limit", "time_limit", "gateway_error", "unknown"]


def test_motion_events_are_the_hosts_motions():
    from hexashell.benches.robocoliseum.host import MOTIONS

    assert set(B.MOTION_EVENTS) == set(MOTIONS)
    assert set(B.SENSING_BLIND) < set(P.EPISODE_ROWS)  # native runtimes
