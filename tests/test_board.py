"""Exercise the local launch boundary, the real episode recorder and browser-facing API offline."""

import json
import threading
import time

import httpx
import pytest

import fakes
from hexashell.board import launch
from hexashell.board.__main__ import serve
from hexashell.board.replay import Archive, snapshot
from hexashell.real.franka.server import build_service, serve as franka_server
from hexashell.xpl.adapter import PolicyHost
from test_llm import FakeGateway, SSE, _delta, _sse


@pytest.fixture()
def runner(tmp_path, monkeypatch):
    repo = tmp_path / "repo"
    seeds = repo / "Assets/Eval_Layout/RoboDojo/arx_x5/1"
    seeds.mkdir(parents=True)
    for name in ("stack_blocks_11", "stack_blocks_12", "align_blocks_11"):
        (seeds / (name + ".json")).touch()
    (repo / "XPolicyLab/policy").mkdir(parents=True)
    (repo / "XPolicyLab/policy/HexaShell").symlink_to(launch.ROOT / "xpolicylab/HexaShell")
    (repo / "env/seed_manager").mkdir(parents=True)
    (repo / "env/seed_manager/seed_manager.py").write_text("ROBODOJO_LAYOUT_IDS")
    env = tmp_path / "env.sh"
    env.write_text(f"export ROBODOJO_ROOT='{repo}'\n")
    monkeypatch.delenv("OPEN", raising=False)
    monkeypatch.delenv("HEXASHELL_DOJO_POLICY", raising=False)
    monkeypatch.setattr(launch, "choose_gpu", lambda *_: "2")
    return launch.Runner(tmp_path / "runs", env, {"model": "skydive"})


def test_coliseum_container_setup(tmp_path, monkeypatch):
    monkeypatch.setattr(launch.shutil, "which", lambda name: "/bin/docker")
    monkeypatch.setattr(launch.coliseum, "SOURCE", tmp_path)
    monkeypatch.setattr(launch.coliseum, "ASSETS", tmp_path)
    env = tmp_path / "missing.env"
    assert not launch.catalog(env, ())["reasons"]["robocoliseum"]
    monkeypatch.setattr(launch.coliseum, "RUN_CONTAINER", tmp_path / "missing.sh")
    assert launch.catalog(env, ())["reasons"]["robocoliseum"]


def test_scene_guards(runner, tmp_path):
    data = dict(bench="robodojo", group="1", layout=11, task="stack_blocks", model="model")
    cmd, env, info = runner.plan(data, tmp_path)
    assert cmd[2:6] == ["stack_blocks", "1", "11", "2"]
    assert env["HEXASHELL_API"] == "skydive" and env["HEXASHELL_BOARD_LIVE"] == "1"
    for invalid in (dict(layout=10), dict(layout=True), dict(task="align_blocks"), dict(group="2"),
                    dict(task="../../x"), dict(model="unknown"), dict(bench="franka", confirm=True)):
        with pytest.raises(ValueError):
            runner.plan({**data, **invalid}, tmp_path)

    runner.config["reasons"]["robocoliseum"] = ""
    found = 0
    for task, groups in runner.config["robocoliseum"].items():
        for group, entry in groups.items():
            for i in entry["layouts"]:
                cmd, _, meta = runner.plan(dict(data, bench="robocoliseum", task=task, group=group, layout=i), tmp_path)
                launch.coliseum.case_of(task, i, meta["part"], meta["seed"])
                assert ("--seed" in cmd) == (entry["seed"] is not None)
                found += 1
    assert found == sum(len(launch.coliseum.all_cases(p)) for p in launch.coliseum.PARTS)


def test_recorded_cell_and_authenticated_api(tmp_path, runner, monkeypatch):
    monkeypatch.setenv("HEXASHELL_BOARD_LIVE", "1")
    script = tmp_path / "script.py"
    script.write_text("robot.wait(1)\nrobot.look()\nprint('<div>text</div>')")
    root = tmp_path / "records"
    host = PolicyHost(dict(result_dir=str(root), poll_s=0.1, max_turns=1, script=str(script)))
    table = fakes.FakeTable([], step_limit=400)
    fakes.drive(table, host, timeout_s=20)
    [path] = root.iterdir()
    assert table.step == 1
    assert (path / "live.json").exists()
    assert len(list((path / "pictures").glob("*.jpg"))) == 4  # board frames never enter the model's input
    with (path / "cells.jsonl").open("ab") as f:
        f.write(b'{"partial":')
    (path / "pictures/bad.jpg").symlink_to(script)
    server = serve(runner, [str(root / "*")], 0, "local-only")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with httpx.Client(base_url=f"http://127.0.0.1:{server.server_port}", trust_env=False) as h:
            assert h.get("/").status_code == 200
            assert h.get("/api/runs").status_code == 401
            h.headers["Authorization"] = "Bearer local-only"
            assert h.get("/api/config", headers={"Host": "external"}).status_code == 403
            assert h.post("/api/runs", json={}, headers={"Origin": "http://example.org"}).status_code == 403
            [item] = h.get("/api/runs").json()
            url = "/api/runs/" + item["id"]
            view = h.get(url).json()
            assert len(view["cells"]) == 1 and "text" in view["cells"][0]["code"]
            assert "settings" not in view["info"] and "reasoning" not in view["cells"][0]["reply"]
            assert any(x["group"].startswith("move") for x in view["images"])
            assert h.get(url + "/" + view["images"][0]["file"]).content.startswith(b"\xff\xd8")
            for name in ("result.json", "pictures/bad.jpg", "pictures/%2E%2E/result.json", "workspace/file.jpg"):
                assert h.get(url + "/" + name).status_code == 404
            assert h.post(url + "/stop", json={}).status_code == 404
    finally:
        server.shutdown()
        server.server_close()


@pytest.mark.parametrize("protocol", ["responses", "chat"])
def test_simulated_robot_job(tmp_path, runner, monkeypatch, protocol):
    robot = franka_server(build_service(rig_path=None, sim=True, allow_motion=False), port=0)
    threading.Thread(target=robot.serve_forever, daemon=True).start()
    gateway = FakeGateway()
    monkeypatch.setenv("FRANKA_URL", f"http://127.0.0.1:{robot.server_port}")
    monkeypatch.delenv("FRANKA_TOKEN", raising=False)
    monkeypatch.setenv("HEXASHELL_API_BASE", gateway.url)
    monkeypatch.setenv("HEXASHELL_API_PROTOCOL", protocol)
    monkeypatch.setenv("HEXASHELL_API_KEY_FILE", str(tmp_path / "missing"))
    monkeypatch.setenv("OPENAI_API_KEY", "offline")
    runner.config.update(franka_sim=True)
    runner.config["reasons"]["franka"] = ""
    data = dict(model="model", bench="franka", task="--task=你好 $(touch BAD)")
    try:
        with pytest.raises(ValueError):
            runner.plan(data, tmp_path)
        data["confirm"] = True
        args, env, _ = runner.plan(data, tmp_path)
        assert "--task=" + data["task"] in args and env["HEXASHELL_STREAM_EXEC"] == "0"
        for name, arg in (("python", {"code": "print(robot.state())\nrobot.look()"}),
                          ("finish", {"status": "done", "summary": "Observed."})):
            tool = dict(index=0, type="function", id=name, function=dict(name=name, arguments=json.dumps(arg)))
            if protocol == "responses":
                item = dict(type="function_call", id="fc_" + name, call_id=name, **tool["function"])
                parts = _sse({"type": "response.completed", "response": {"output": [item]}})
            else:
                parts = _sse(_delta(tool_calls=[tool]), {"choices": [{"finish_reason": "tool_calls"}]})
            gateway.script.append((200, SSE, parts))
        key = runner.start(data)
        with pytest.raises(ValueError):
            runner.start(data)
        with pytest.raises(ValueError):
            runner.stop("another")
        end = time.monotonic() + 15
        while runner.active and time.monotonic() < end:
            time.sleep(0.05)
        assert not runner.active
        view = snapshot(*Archive(runner, []).get(key))
        assert view["info"]["success"] is None and view["info"]["sim"]
        assert view["finish"]["summary"] == "Observed."
        assert len(view["cells"]) == 1 and len(view["images"]) == 3
        limit = "max_output_tokens" if protocol == "responses" else "max_completion_tokens"
        assert len(gateway.bodies) == 2 and limit in gateway.bodies[0] and not view["info"]["stream_exec_active"]
    finally:
        if runner.active:
            runner.stop(runner.active[0]["id"])
        gateway.close()
        robot.shutdown()
        robot.server_close()


def test_aggregate_report(tmp_path):
    from hexashell.board.replay import analysis

    (tmp_path / "summary.json").write_text('{"pending":1,"counted":2,"timing_complete":2,"hidden":true}')
    (tmp_path / "timing.tsv").write_text("group\tscope\tn\tname\tshare\n全部已判分\t完整\t2\t动作\t0.5\n")
    (tmp_path / "group_stats.tsv").write_text("group\tn\tok\nstack_blocks\t2\t1\nworker-1\t2\t1\n")
    report = analysis(tmp_path)
    assert "hidden" not in report["stats"] and not report["comparison"]
    (tmp_path / "attribution.tsv").write_text(
        "scope\tn\tgroup\tname\tdelta_s\tpath\n无重试共同成功\t1\t阶段\t运动\t-2\t/private\n"
        "task-a 无重试\t1\t阶段\t运动\t-2\t/private\n")
    assert not analysis(tmp_path)["comparison"]  # skip stale data while a batch is running
    (tmp_path / "summary.json").write_text('{"pending":0,"counted":2,"timing_complete":2}')
    assert analysis(tmp_path)["comparison"] == [
        dict(scope="无重试共同成功", n="1", group="阶段", name="运动", delta_s="-2")]
    assert len(report["groups"]) == 1 and report["timing"][0]["name"] == "动作"


def test_cancel_only_own_execution(tmp_path, monkeypatch):
    (tmp_path / "action.json").write_text('"ours"')
    monkeypatch.setenv("FRANKA_URL", "http://localhost")
    monkeypatch.delenv("FRANKA_TOKEN", raising=False)
    calls = []

    def handle(request):
        calls.append(request.url.path)
        state = "cancelled" if "/api/cancel" in calls else "running"
        return httpx.Response(200, json={"execution": {"id": target, "state": state}})

    client = httpx.Client
    monkeypatch.setattr(launch.httpx, "Client", lambda **kw: client(transport=httpx.MockTransport(handle), **kw))
    monkeypatch.setattr(launch.time, "sleep", lambda _: None)
    target = "another"
    with pytest.raises(RuntimeError):
        launch.cancel_motion(tmp_path, "franka")
    assert "/api/cancel" not in calls
    target = "ours"
    launch.cancel_motion(tmp_path, "franka")
    assert calls.count("/api/cancel") == 1
