"""Mind2Act's episode side against a fake adapter: the link protocol, the rows of a motion, the still row
that ends each motion, the two ends (ours: finish, then the adapter holds; the runner's: close), the rig
and the camera check; the adapter's hold after our side is done; the launcher's case list, specs and GPU
guard.  No Isaac, no model (scripted cells), no perception, no ``mind2act_eval``."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import socket
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

from hexashell.benches import wire
from hexashell.benches.mind2act import launch as LA
from hexashell.benches.mind2act import link as L
from hexashell.benches.mind2act import protocol as P
from hexashell.benches.mind2act.rig import CLOSED_READING, MIND2ACT, rig_for, row_speed
from hexashell.benches.mind2act.session import camera_problems, head_words, station_head_pose
from hexashell.motion.ik import speed_named
from hexashell.vision import cameras as C

START = [0.0, 1.1344640254974365, 1.7453292608261108, -1.1344640254974365, 0.0, 0.0]


def station(table: dict | None = None) -> dict:
    def cam(pose, focal_length, h, v):
        return {"pose": np.asarray(pose).tolist(), "focal_length": focal_length, "horizontal_aperture": h,
                "vertical_aperture": v}

    quarter = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
    return {
        "bases": {"left": {"xyz": [-0.3, -0.45, 0.765], "wxyz": quarter, "body1_offset": [0, 0, 0]},
                  "right": {"xyz": [0.3, -0.45, 0.765], "wxyz": quarter, "body1_offset": [0, 0, 0]}},
        "wrist_mounts": {"left": C.WRIST_MOUNT.tolist(), "right": C.WRIST_MOUNT.tolist()},
        "cameras": {"head": cam(C.HEAD_POSE, 10.0, 22.212, 16.659),
                    "left_wrist": cam(np.eye(4), 13.0, 20.955, 15.71625),
                    "right_wrist": cam(np.eye(4), 13.0, 20.955, 15.71625)},
        "table": table or {"min": [-0.65, -0.29, 0.728], "max": [0.65, 0.59, 0.768], "top_z": 0.768},
    }


def reading(command: float) -> float:
    """The runner's gripper reading for free fingers at a command (``robot/profile.json``)."""
    finger = min(0.044, max(0.0, -0.01 + 0.054 * command))
    return (finger + 0.01) / 0.054


class FakeAdapter(threading.Thread):
    """The adapter's side of the link, with arms that reach every row at once.  ``close_after_still``: the
    runner ends the episode after that many still rows (a result task done at a chunk's end)."""

    def __init__(self, path: str, *, physics_ticks: int = 16512, close_after_still: int | None = None,
                 table: dict | None = None):
        super().__init__(daemon=True)
        self.path = path
        self.physics_ticks = physics_ticks
        self.close_after_still = close_after_still
        self.table = table
        self.rows: list[dict] = []
        self.finish: dict | None = None
        self.replies = 0
        self.error: BaseException | None = None
        self.tick = 0
        self.state = {"left": list(START), "right": list(START), "left_gripper": 1.0, "right_gripper": 1.0}

    def obs(self, rgb: bool) -> dict:
        images = {}
        if rgb:
            for cam in P.CAMERAS.values():
                images[cam] = np.full((C.HEIGHT, C.WIDTH, 3), 90 + len(self.rows) % 100, np.uint8)
        return {"tick": self.tick, "sim_time_s": self.tick / P.PHYSICS_HZ,
                "left_arm": list(self.state["left"]), "right_arm": list(self.state["right"]),
                "left_gripper": reading(self.state["left_gripper"]),
                "right_gripper": reading(self.state["right_gripper"]),
                "instruction": "put the fruit on the left pan", "protocol_version": "test", "rgb": images}

    def run(self) -> None:
        try:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            for _ in range(200):
                try:
                    sock.connect(self.path)
                    break
                except OSError:
                    time.sleep(0.05)
            wire.send(sock, {"op": "open", "case": {"case_id": "CP06_easy_clean_015", "part": "learn", "task": "CP06",
                                                     "difficulty": "easy", "attempt": "CP06_easy_clean_015-attempt-01",
                                                     "batch": "test"},
                             "public": {"task": "CP06", "difficulty": "easy", "parameters": {}},
                             "clock": {"physics_hz": 120, "control_hz": 30, "rgb_hz": 30},
                             "limits": {"physics_ticks": self.physics_ticks, "wall_s": 21600.0,
                                        "policy_kind": P.POLICY_KIND, "budget_version": P.BUDGET_VERSION},
                             "station": station(self.table), "goal": "Goal: put the fruit on the left pan\n\nTASK RECIPE:\n# Test",
                             "first": self.obs(True)})
            still = 0
            while True:
                msg = wire.recv(sock)
                self.replies = max(self.replies, int(msg.get("replies", 0)))
                if msg["op"] == "finish":
                    self.finish = msg
                    wire.send(sock, {"op": "close", "rows": len(self.rows), "held_rows": 0})
                    break
                assert msg["op"] == "row", msg
                self.rows.append(msg)
                for key in ("left", "right", "left_gripper", "right_gripper"):
                    self.state[key] = msg[key]
                self.tick += P.TICKS_PER_ROW
                if self.tick >= self.physics_ticks:  # the runner's loop ends: its physics budget is spent
                    wire.send(sock, {"op": "close", "rows": len(self.rows), "held_rows": 0})
                    break
                if not msg["more"]:
                    still += 1
                    if self.close_after_still is not None and still >= self.close_after_still:
                        wire.send(sock, {"op": "close", "rows": len(self.rows), "held_rows": 0})
                        break
                wire.send(sock, {"op": "obs", "obs": self.obs(bool(msg["render_next"]))})
            sock.close()
        except BaseException as exc:  # noqa: BLE001 - reported by the test
            self.error = exc


SCRIPT = """
# %%
s = robot.state()
print(s)
# %%
m = robot.goto('right', (0.06, -0.19, 0.90), pitch=90, yaw=0)
print(m)
# %%
print(robot.gripper('right', 'close'))
print(robot.state().right.gripper)
# %%
print(robot.camera('right_wrist'))
print(robot.home())
"""


def run_episode(tmp_path: Path, adapter_kwargs: dict, sets: tuple[str, ...] = (),
                cells: str = SCRIPT) -> tuple[FakeAdapter, dict, dict]:
    script = tmp_path / "cells.py"
    script.write_text(cells)
    sock = str(tmp_path / "link.sock")
    adapter = FakeAdapter(sock, **adapter_kwargs)
    adapter.start()
    out = tmp_path / "episodes"
    assert L.main(["--socket", sock, "--out", str(out), "--config", str(tmp_path / "none.yml"),
                   "--set", f"script={script}", "--set", "sam3_url=", *(a for kv in sets for a in ("--set", kv)),
                   "--accept-s", "30"]) == 0
    adapter.join(timeout=30)
    assert adapter.error is None, adapter.error
    (record,) = list(out.iterdir())
    result = json.loads((record / "result.json").read_text())
    states = [json.loads(line) for line in (record / "states.jsonl").read_text().splitlines()]
    return adapter, result, {"states": states, "record": record}


def test_episode_ours_ends_with_finish(tmp_path):
    adapter, result, rec = run_episode(tmp_path, {})
    assert result["bench"] == "mind2act" and result["case"] == "CP06_easy_clean_015"
    assert result["end"] == "finish", result
    assert result["success"] is False and result["verdict"]["success"] is None
    assert result["verdict"]["ended_by"] == "ours"
    assert adapter.finish is not None and adapter.finish["replies"] == result["turns"] == 5  # 4 cells, then finish
    rows = adapter.rows
    # each motion: rows that go on (no picture), then one still row that ends the chunk and is pictured
    still = [i for i, r in enumerate(rows) if not r["more"]]
    assert len(still) == 3  # goto, gripper, home
    assert all(rows[i]["render_next"] for i in still)
    assert not any(r["render_next"] for r in rows if r["more"])
    goto_end = still[0]
    assert goto_end > 5 and rows[goto_end]["right"] == rows[goto_end - 1]["right"]
    # the gripper closed on nothing reads 0.185 and the driver takes it as closed
    text = (rec["record"] / "transcript.json").read_text()
    assert "closed fully" in text and "\\n0.185\\n" in text
    assert CLOSED_READING == pytest.approx(0.185, abs=0.01)
    assert result["mind2act"]["rows"] == len(rows) and result["mind2act"]["finished"]
    assert rec["states"][0]["seq"] == 0 and len(rec["states"]) == len(rows) + 1


def test_runner_ends_after_a_motion(tmp_path):
    adapter, result, rec = run_episode(tmp_path, {"close_after_still": 1})
    assert result["end"] == "episode_over", result
    assert result["verdict"]["ended_by"] == "runner_early"
    assert adapter.finish is None
    text = (rec["record"] / "transcript.json").read_text()
    assert "the benchmark ended it after step 23 of 4128" in text  # the goto's 22 rows and its still row
    assert result["verdict"]["step"] == 23 and len(adapter.rows) == 23
    assert result["turns"] == 2  # the state, then the goto that ended it


def test_physics_budget_ends_a_motion(tmp_path):
    adapter, result, rec = run_episode(tmp_path, {"physics_ticks": 40})
    assert result["end"] == "episode_over", result
    text = (rec["record"] / "transcript.json").read_text()
    assert "the simulated time is used up (10 steps)" in text
    assert result["verdict"]["step_limit"] == 10 and result["verdict"]["ended_by"] == "runner_budget"
    assert len(adapter.rows) == 10 and adapter.finish is None and result["verdict"]["step"] == 10


def test_rig_from_station_and_speed():
    rig = rig_for(station())
    assert rig.table_z == pytest.approx(0.768) and rig.table_y == pytest.approx((-0.29, 0.59))
    assert rig.bases["right"][0] == pytest.approx((0.3, -0.45, 0.765))
    assert rig.bases["left"][1] == pytest.approx(math.pi / 2)
    assert rig.step_s == pytest.approx(1 / 30)
    assert rig_for(None) is MIND2ACT
    v1 = speed_named("v1")
    per_row = row_speed(v1)
    assert per_row.line_m == pytest.approx(v1.line_m * (1 / 30) / 0.04)
    assert per_row.joint == pytest.approx(v1.joint * (1 / 30) / 0.04)
    tilted = station()
    tilted["bases"]["left"]["wxyz"] = [0.99, 0.1, 0.0, 0.0]
    with pytest.raises(ValueError):
        rig_for(tilted)


def test_camera_check():
    assert camera_problems(station()) == []
    moved = station()
    pose = np.array(moved["cameras"]["head"]["pose"])
    pose[2, 3] += 0.01
    moved["cameras"]["head"]["pose"] = pose.tolist()
    assert camera_problems(moved) == [] and station_head_pose(station()) is None
    assert station_head_pose(moved) == pytest.approx(pose)
    head_lens = station()
    head_lens["cameras"]["head"]["focal_length"] = 12.0
    assert [p.split(":")[0] for p in camera_problems(head_lens)] == ["head"] and station_head_pose(head_lens) is None
    lens = station()
    lens["cameras"]["right_wrist"]["focal_length"] = 12.0
    assert [p.split(":")[0] for p in camera_problems(lens)] == ["right_wrist"]


# -- the launcher ------------------------------------------------------------------------------------
def test_case_list():
    rows = P.case_list()["cases"]
    assert len(rows) == 90 * sum(P.PART_CASES.values())
    for part in P.PARTS:
        assert len(P.cases(part)) == 90 * P.PART_CASES[part]
        for task in P.TASKS:
            for difficulty in P.DIFFICULTIES:
                assert len(P.cases(part, task, difficulty)) == P.PART_CASES[part]
    for cid, row in rows.items():
        assert cid == P.case_id(row["task"], row["difficulty"], row["instance_id"])
        assert row["split"] == P.PART_SPLITS[row["part"]]
        assert row["spec"].startswith(row["asset_root"]) and len(row["spec_file_sha256"]) == 64
    # learning and validation layouts are different layouts
    assert not set(P.cases("learn")) & set(P.cases("validation"))
    assert P.parse_case(P.cases("learn", "CP06", "easy")[0]) == ("CP06", "easy")
    with pytest.raises(ValueError):
        P.parse_case("CP06_easy_nothing")
    order = [P.case_list()["cases"][c]["task"] for c in P.cases("learn")]
    assert order == sorted(order, key=P.TASKS.index)


def fake_spec(cameras=None) -> dict:
    config = {"instruction": "put the fruit on the left pan"}
    if cameras is not None:
        config["cameras"] = cameras
    return {"task_id": "CP06", "difficulty": "easy", "instance_id": "x-000", "config": config, "assets": {}}


def test_with_cameras():
    spec = fake_spec()
    filled = LA.with_cameras(spec)
    assert filled["config"]["cameras"] == P.CAMERA_SPECS and "cameras" not in spec["config"]
    own = fake_spec({"head": {"path": "/World/HeadCamera", "resolution": [640, 480]}})
    assert LA.with_cameras(own) is None


def make_case(tmp_path: Path, spec: dict, *, sha: str | None = None) -> tuple[Path, dict]:
    path = tmp_path / "train/CP06/b/spec.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(spec))
    row = {"task": "CP06", "difficulty": "easy", "part": "learn", "instance_id": spec["instance_id"],
           "asset_root": "train/CP06/b", "spec": "train/CP06/b/spec.json",
           "spec_file_sha256": sha or hashlib.sha256(path.read_bytes()).hexdigest()}
    return path, row


def test_case_spec(tmp_path):
    path, row = make_case(tmp_path, fake_spec())
    derived = tmp_path / "derived.spec.json"
    out = LA.case_spec(tmp_path, "CP06_easy_x-000", row, derived)
    assert out["path"] == derived and out["cameras_added"]
    assert out["cameras"] == {name: c["path"] for name, c in P.CAMERA_SPECS.items()}
    written = json.loads(derived.read_text())
    assert written["config"]["cameras"] == P.CAMERA_SPECS
    written["config"].pop("cameras")
    assert written == json.loads(path.read_text())  # nothing else changed
    # a spec with cameras is run as it is
    own = fake_spec(P.CAMERA_SPECS)
    path, row = make_case(tmp_path, own)
    out = LA.case_spec(tmp_path, "CP06_easy_x-000", row, tmp_path / "unused.spec.json")
    assert out["path"] == path and not out["cameras_added"] and not (tmp_path / "unused.spec.json").exists()
    # a changed spec is refused
    _, row = make_case(tmp_path, fake_spec(), sha="0" * 64)
    with pytest.raises(ValueError):
        LA.case_spec(tmp_path, "CP06_easy_x-000", row, derived)


def test_launch_guard(monkeypatch):
    class Deferred(Exception):
        pass

    monkeypatch.setattr(LA, "gpu_free_mib", lambda index: 4000)
    with pytest.raises(Deferred):
        with LA.launch_guard(3, 6.0, Deferred)():
            pass
    monkeypatch.setattr(LA, "gpu_free_mib", lambda index: 7000)
    with LA.launch_guard(3, 6.0, Deferred)():
        pass


def test_gpu_room_counts_other_users(monkeypatch):
    class Deferred(Exception):
        pass

    monkeypatch.setattr(LA, "gpu_free_mib", lambda index: 12000)
    monkeypatch.setattr(LA, "gpu_other_procs", lambda index: 2)
    assert LA.gpu_room(5, 9.0) is None
    assert "2 processes of other users" in LA.gpu_room(5, 9.0, 1)
    with pytest.raises(Deferred):
        with LA.launch_guard(5, 9.0, Deferred, 1)():
            pass
    monkeypatch.setattr(LA, "gpu_other_procs", lambda index: 1)
    with LA.launch_guard(5, 9.0, Deferred, 1)():
        pass


def test_batch_waits_for_room_without_holding_a_case(monkeypatch, tmp_path):
    import argparse
    rooms = iter(["busy", None])
    monkeypatch.setattr(LA, "gpu_room", lambda *a: next(rooms, None))
    monkeypatch.setattr(LA, "GPU_POLL_S", 0.0)
    batch = LA.Batch(argparse.Namespace(gpu_free_gib=9.0, max_other_procs=1), [("c1", {})], tmp_path, {}, tmp_path)
    assert batch.wait_room(2) and batch.todo == [("c1", {})]
    item = batch.take()
    batch.put_back(item)
    assert batch.todo == [("c1", {})]
    batch.take()
    monkeypatch.setattr(LA, "gpu_room", lambda *a: "busy")
    assert batch.wait_room(2) is False


def test_chosen():
    args = argparse.Namespace(case=None, part="validation", task=["CP06"], difficulty=["hard"])
    picked = LA.chosen(args)
    assert [row["task"] for _, row in picked] == ["CP06", "CP06"] and {row["difficulty"] for _, row in picked} == {"hard"}
    with pytest.raises(SystemExit):
        LA.chosen(argparse.Namespace(case=["nope"], part=None, task=None, difficulty=None))


def test_picture_size():
    from hexashell.benches.mind2act import host as H

    big = np.zeros((720, 960, 3), np.uint8)
    big[:360] = (200, 10, 10)
    small = H.picture(big)
    assert small.shape == (480, 640, 3) and small.dtype == np.uint8
    assert tuple(small[100, 100]) == (200, 10, 10) and tuple(small[400, 100]) == (0, 0, 0)
    same = np.full((480, 640, 3), 7, np.uint8)
    assert np.array_equal(H.picture(same), same)
    # another proportion is not HexaShell's picture: it stays as it is (the session refuses it)
    assert H.picture(np.zeros((480, 480, 3), np.uint8)).shape == (480, 480, 3)
    assert H.picture(np.zeros((960, 1280, 4), np.uint8)).shape == (480, 640, 3)


def test_hold_after_finish(monkeypatch):
    """Once our side is done the adapter holds the robot still for so many rows, then stops the episode."""
    from hexashell.benches.mind2act import adapter as AD

    class PolicyStop(Exception):
        pass

    contracts = types.ModuleType("mind2act_eval.contracts")
    contracts.PolicyStop = PolicyStop
    contracts.Action = lambda *row: row
    monkeypatch.setitem(sys.modules, "mind2act_eval", types.ModuleType("mind2act_eval"))
    monkeypatch.setitem(sys.modules, "mind2act_eval.contracts", contracts)

    assert AD.HexaShellAdapter({"mode": "link"}).hold_rows == P.HOLD_ROWS == 900
    adapter = AD.HexaShellAdapter({"mode": "link", "hold_rows": 3})
    adapter.row = {"left": START, "right": START, "left_gripper": 1.0, "right_gripper": 0.0}
    adapter.finished = True
    obs = types.SimpleNamespace(tick=40)
    for _ in range(3):
        assert adapter.act(obs) == (tuple(START), tuple(START), 1.0, 0.0)
        assert adapter.peek_next_action() is None  # every held row ends a chunk: a result task is checked after it
    with pytest.raises(PolicyStop) as stop:
        adapter.act(obs)
    assert stop.value.args == ("done", "held 3 rows after the finish")
    assert adapter.result_metadata()["hexashell"]["held_rows"] == 3


def test_head_pose_used():
    """A head camera aimed 5 degrees lower (DR3): its pose goes to every snapshot and the card says so."""
    import math as _m
    t = _m.radians(65.0)
    pose = C.HEAD_POSE.copy()
    pose[:3, 1] = (0.0, _m.sin(t), _m.cos(t))
    pose[:3, 2] = (0.0, -_m.cos(t), _m.sin(t))
    assert head_words(C.HEAD_POSE) == "at (0.000, -0.410, 1.308), looking forward and 60 degrees down"
    assert head_words(pose).endswith("65 degrees down")
    st = station()
    st["cameras"]["head"]["pose"] = pose.tolist()
    from hexashell.benches.mind2act.host import Snapshots
    from hexashell.vision.cameras import cameras_for
    snaps = Snapshots(rig_for(st), physics_ticks=400, task="DR3", case="c", instruction="i",
                      head_pose=station_head_pose(st))
    obs = {"tick": 0, "left_arm": [0.0] * 6, "right_arm": [0.0] * 6, "left_gripper": 1.0, "right_gripper": 1.0, "rgb": {}}
    snap = snaps.snapshot(obs, 0)
    assert cameras_for(snap)["head"].pose == pytest.approx(pose)
    plain = Snapshots(rig_for(station()), physics_ticks=400, task="DR3", case="c", instruction="i").snapshot(obs, 0)
    assert cameras_for(plain)["head"].pose == pytest.approx(C.HEAD_POSE)


def test_note_names_and_skill(tmp_path, monkeypatch):
    from hexashell.benches.mind2act import session as S
    assert S.note_names("CP10") == ["common", "mind2act", "CP10"]
    assert S.note_names("DR3") == ["common", "act", "DR3"] and S.note_names("PR6")[1] == "act"
    assert [S.task_group(t) for t in ("E1", "F2", "M1", "P2", "S2")] == ["mind"] * 5
    monkeypatch.setattr(S, "SKILLS", tmp_path)
    (tmp_path / "common.md").write_text("# common\n\n- Look first.\n", encoding="utf-8")
    (tmp_path / "act.md").write_text("# act\n\n", encoding="utf-8")
    assert S.skill("common") == "- Look first." and S.skill("act") is None and S.skill("DR3") is None


def test_card_gets_notes(tmp_path, monkeypatch):
    from hexashell.benches.mind2act import session as S
    notes = tmp_path / "notes"
    notes.mkdir()
    for name, text in (("common", "Common line."), ("mind2act", "Group line."), ("CP06", "Task line.")):
        (notes / f"{name}.md").write_text(f"# {name}\n\n{text}\n", encoding="utf-8")
    monkeypatch.setattr(S, "SKILLS", notes)
    adapter, result, rec = run_episode(tmp_path, {}, sets=("skills=true",))
    prompt = (rec["record"] / "prompt.md").read_text()
    heads = ("## Notes\n\nCommon line.", "## Notes for tasks of this kind\n\nGroup line.",
             "## Notes for this task\n\nTask line.")
    at = [prompt.index(h) for h in heads]
    assert at == sorted(at) and "# common" not in prompt
    assert result["card"]["notes"] == ["common", "mind2act", "CP06"] and result["card"]["skill"] is True


TABLE_CELLS = """
# %%
for name, p in (('near', (0.05, 0.10, 0.648)), ('far', (0.0, 0.60, 0.648))):
    s = robot.to_world('head', robot.to_pixel(p), z=0.648)
    print(name, 'z', s.xyz[2], 'warning:', s.warning)
"""


def test_to_world_checks_the_episode_table(tmp_path):
    """M1's table top is at 0.648 and reaches y = 0.64: spots on it are neither below the table top nor
    outside its area (RoboDojo's top is 0.765 and its area ends at y = 0.55)."""
    from hexashell.benches.mind2act.rig import rig_for, table_area

    low = {"min": [-0.65, -0.29, 0.608], "max": [0.65, 0.64, 0.648], "top_z": 0.648}
    (x0, x1), (y0, y1) = table_area(rig_for(station(low)))
    assert (x0, x1, y0, y1) == pytest.approx((-0.70, 0.70, -0.34, 0.69))
    texts = {}
    for name, table in (("low", low), ("usual", None)):
        (tmp_path / name).mkdir()
        _, result, rec = run_episode(tmp_path / name, {"table": table}, cells=TABLE_CELLS)
        texts[name] = (rec["record"] / "transcript.json").read_text()
    assert "near z 0.648 warning: None" in texts["low"] and "far z 0.648 warning: None" in texts["low"]
    assert "near z 0.648 warning: z = 0.648 is below the table top (0.768)" in texts["usual"]
    assert "outside the table area" not in texts["usual"]  # y 0.60 is on the usual Mind2Act table too
