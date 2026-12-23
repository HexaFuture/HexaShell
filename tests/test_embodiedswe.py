"""RoboBench contracts and a full scripted episode. No simulator or credentials."""

import asyncio
import json
import subprocess
import time
from types import SimpleNamespace

import pytest
from PIL import Image

from hexashell.benches import run
from hexashell.benches.embodiedswe import protocol as P
from hexashell.benches.embodiedswe.host import Workspace
from hexashell.benches.embodiedswe.session import EmbodiedSWESession
from hexashell.kernel.host import CallFailed, Stop
from hexashell.runtime.card import system_prompt
from hexashell.runtime.episode import Episode, Settings, TOOLS


def protocol(task="assembly.bulb"):
    return {"schema_version": 1, "selection": P.SELECTION, "preset": P.PRESETS[task],
            "scene": task.split(".")[1], "seeds": [0, 7], "num_envs": 1,
            "cameras": task.startswith("deformable."), "max_submissions": 64,
            "rollout_timeout_sec": 1800, "termination_grace_sec": 30, "worker_user": "agent"}


def test_catalog_and_defaults(monkeypatch):
    assert "embodiedswe" in run.BENCHES
    assert len(P.PRESETS) == 28
    assert sum(t.startswith("deformable.") for t in P.PRESETS) == 4
    assert P.PRESETS["deformable.knot"] == "deformable.knot.aloha.joint"
    for task in P.PRESETS:
        assert P.check_protocol(protocol(task)) == task
    with pytest.raises(ValueError):
        run.bench_defaults("embodiedswe", "assembly.pc_motherboard_gpu_ram")
    monkeypatch.setenv("HEXASHELL_SKILLS", "1")
    settings = run.settings_for("embodiedswe", "all", None, ["max_turns=9", "skills=true", "ladder=true"])
    assert settings.max_turns == 9 and settings.budget_s == 14400
    assert not settings.skills and not settings.ladder
    text = system_prompt("embodiedswe")
    assert all(f"# {i}." in text for i in range(1, 7))
    assert "robot.goto" not in text and "robot.submit" in text


@pytest.mark.parametrize("change", [
    {"preset": "assembly.bulb.franka.joint"}, {"scene": "other"}, {"seeds": []},
    {"seeds": [1, 1]}, {"seeds": [True]}, {"num_envs": 0}, {"selection": "last"},
    {"rollout_timeout_sec": float("nan")}, {"max_submissions": 0}, {"worker_user": "root"},
])
def test_protocol_rejects_drift(change):
    with pytest.raises(ValueError):
        P.check_protocol({**protocol(), **change})


def test_newton_batch():
    with pytest.raises(ValueError):
        P.check_protocol({**protocol("deformable.latte"), "num_envs": 2})


class Fixture:
    """Run only the fixed scripts in this test on a temporary, CPU-only filesystem."""

    def __init__(self, root):
        self.root = root
        self.calls = []
        self.workspace = root / "workspace"
        self.workspace.mkdir()
        (root / "task").mkdir()
        (root / "task/task.md").write_text("Example goal\nSecond line\n")
        Image.new("RGB", (32, 40), (250, 20, 3)).save(self.workspace / "frame.png")
        submit = root / "submit"
        submit.write_text('#!/bin/sh\ntest -f solution/solve.py || exit 1\nprintf "Submitted %s" "$2"\n')
        submit.chmod(0o755)

    def execute(self, command, timeout):
        self.calls.append(command)
        if "from isaaclab.app import AppLauncher" in command:
            assert "env.reset(seed=seed)" in command
            return SimpleNamespace(return_code=0, stdout="development probe\n0", stderr="")
        command = command.replace("/workspace", str(self.workspace)).replace("/task/", str(self.root / "task") + "/")
        proc = subprocess.run(["bash", "-c", command], cwd=self.workspace,
                              env={"PATH": f"{self.root}:/usr/bin:/bin"}, timeout=timeout,
                              capture_output=True, text=True)
        return SimpleNamespace(return_code=proc.returncode, stdout=proc.stdout, stderr=proc.stderr)


def test_host_quoting_limits_and_failures(tmp_path):
    env = Fixture(tmp_path)
    host = Workspace(env.execute, protocol(), None, time.monotonic() + 60)
    filename = "solution/a b's.py"
    value = "hello '$(echo test)'\n"
    host.dispatch("write", (filename, value), {})
    host.dispatch("write", (filename, "z"), {"append": True})
    assert host.dispatch("read", (filename,), {}) == value + "z"
    assert host.dispatch("run", ("echo broken >&2; exit 4",), {}) == {"exit_code": 4, "output": "broken\n"}
    assert host.dispatch("run", ("sleep 4",), {"timeout_s": .05})["exit_code"] == 124
    assert len(host.dispatch("run", ("printf '%030000d' 1",), {})["output"]) == 16000
    for name, args in [("write", ("../x", "x")), ("write", ("/tmp/out", "x")),
                       ("look", ("missing",)), ("submit", ("missing solve.py",)),
                       ("_command", ("true",)), ("test", (-1,)), ("run", ("ls", -1))]:
        with pytest.raises(CallFailed):
            host.dispatch(name, args, {})
    assert host.error is None


def test_exec_failure_is_terminal():
    def broken(command, timeout):
        raise RuntimeError("container unavailable")

    host = Workspace(broken, protocol(), None, time.monotonic() + 10)
    with pytest.raises(Stop, match="container unavailable"):
        host.dispatch("run", ("true",), {})
    assert host.error


def test_development_runs_from_temporary_file(tmp_path, monkeypatch):
    """Kit 5.1 crashes on some inline commands. Exercise the actual shell invocation."""
    import sys
    from hexashell.benches.embodiedswe import host

    fixture = Fixture(tmp_path)
    monkeypatch.setattr(host, "DEVELOPMENT", """import sys
from pathlib import Path
assert Path(__file__).is_file()
print('seed', sys.argv[1])
raise SystemExit(3)
""")

    def execute(command, timeout):
        return fixture.execute(command.replace("/opt/venv/bin/python", sys.executable)
                               .replace("/tmp/hexashell.", "./hexashell."), timeout)

    workspace = Workspace(execute, protocol(), None, time.monotonic() + 30)
    assert workspace.dispatch("test", (), {}) == {"exit_code": 3, "output": "seed 0\n"}
    assert workspace.dispatch("test", (7,), {}) == {"exit_code": 3, "output": "seed 7\n"}
    assert not list(fixture.workspace.glob("hexashell.*"))


@pytest.mark.parametrize("task,terminate", [("assembly.bulb", False), ("deformable.knot", True)])
def test_development_probe(tmp_path, task, terminate):
    """Run the actual probe in a child process with a minimal simulator double."""
    import sys
    from hexashell.benches.embodiedswe.host import DEVELOPMENT

    (tmp_path / "protocol.json").write_text(json.dumps(protocol(task)))
    (tmp_path / "isaaclab").mkdir()
    (tmp_path / "isaaclab/__init__.py").touch()
    (tmp_path / "isaaclab/app.py").write_text(f"""
def AppLauncher(headless, enable_cameras=False, visualizer=None):
    assert headless and enable_cameras == {task == 'deformable.knot'}
    assert visualizer == (['kit'] if enable_cameras else None)
    return object()
""")
    (tmp_path / "robobench/core").mkdir(parents=True)
    (tmp_path / "robobench/__init__.py").write_text("def discover(): pass\n")
    (tmp_path / "robobench/core/registries.py").write_text(f"""
class Env:
    def build(self, num_envs, seed):
        assert seed == 7
        self.num_envs = num_envs
        return self
    def reset(self, seed):
        self.seed = seed
ENVS = {{{P.PRESETS[task]!r}: Env}}
""")
    (tmp_path / "solution").mkdir()
    (tmp_path / "solution/solve.py").write_text(f"""
import os, signal
def solve(env):
    assert env.seed == 7 and env.num_envs == 1
    print('entered solve', flush=True)
    if {terminate}:
        os.kill(os.getpid(), signal.SIGTERM)
""")
    (tmp_path / "probe.py").write_text(DEVELOPMENT.replace("/task/protocol.json", "protocol.json")
                                      .replace("/workspace/solution", "solution"))
    proc = subprocess.run([sys.executable, "-S", "probe.py", "7"], cwd=tmp_path, env={},
                          capture_output=True, text=True, timeout=10)
    assert proc.returncode == (124 if terminate else 0), proc.stderr
    assert "entered solve" in proc.stdout
    assert ("solve returned" in proc.stdout) == (not terminate)


def cells(path):
    path.write_text("""assert robot.read('/task/task.md', 2, 1).strip() == 'Second line'
src = 'def solve(env):\\n    pass\\n'
robot.write('solution/solve.py', src)
# %%
assert robot.read('solution/solve.py') == src
assert robot.run('test -s solution/solve.py')['exit_code'] == 0
assert robot.look('frame.png') == (32, 40)
assert robot.test(seed=7)['exit_code'] == 0
print(robot.submit("checkpoint 'one'"))
""")
    return str(path)


def test_scripted_session(tmp_path):
    env = Fixture(tmp_path)
    session = EmbodiedSWESession(protocol(), "Official example goal", env.execute)
    episode = Episode(session, Settings(script=cells(tmp_path / "cells.py"), skills=True), tmp_path / "records")
    episode.run()
    folder = episode.rec.dir
    result = json.loads((folder / "result.json").read_text())
    assert result["end"] == "finish" and not result["errors"]
    assert result["bench"] == "embodiedswe" and result["seed"] is None
    assert result["protocol"]["seeds"] == [0, 7]
    assert result["score"] is result["success"] is result["step"] is None
    assert result["robot_calls"] == {"read": 2, "write": 1, "look": 1, "run": 1, "submit": 1, "test": 1}
    assert not result["settings"]["skills"] and not result["card"]["skill"]
    assert result["pictures"]["shown"] == 1
    records = [json.loads(line) for line in (folder / "cells.jsonl").read_text().splitlines()]
    assert not any(row["error"] for row in records)
    assert "Submitted checkpoint 'one'" in records[-1]["output"]
    assert "Official example goal" in (folder / "prompt.md").read_text()
    assert "delivered" in str(episode.tools) and "delivered" not in str(TOOLS)


def test_harbor_agent(tmp_path):
    pytest.importorskip("harbor")
    from harbor.models.agent.context import AgentContext
    from hexashell.benches.embodiedswe.agent import HexaShellAgent

    fixture = Fixture(tmp_path)
    condition = {"skills": [], "tools": [], "features": {"control_mode": False}}

    class Environment:
        async def exec(self, command, timeout_sec, cwd=None):
            if cwd is None:
                return SimpleNamespace(return_code=0, stdout=json.dumps([protocol(), condition]))
            assert cwd == "/workspace"
            return fixture.execute(command, timeout_sec)

    async def trial():
        agent = HexaShellAgent(logs_dir=tmp_path / "logs", settings={"script": cells(tmp_path / "cells.py")})
        env, context = Environment(), AgentContext()
        await agent.setup(env)
        await agent.run("Agent wall-clock budget: 600 seconds.\n", env, context)
        assert context.n_input_tokens == 0 and context.metadata["end"] == "finish"
        assert agent.settings.budget_s == 600
        assert context.metadata["task"] == "assembly.bulb"
        condition["skills"] = ["staged_planning"]
        with pytest.raises(ValueError, match="condition.yaml"):
            await agent.setup(env)

    asyncio.run(trial())


def test_prepare_job_dir(tmp_path):
    from hexashell.benches.embodiedswe.launch import prepare_job_dir

    path = tmp_path / "jobs" / "one"
    prepare_job_dir(path)
    assert path.stat().st_mode & 0o777 == 0o700
    with pytest.raises(FileExistsError):
        prepare_job_dir(path)


def test_export_selection(tmp_path, monkeypatch):
    import sys
    from hexashell.benches.embodiedswe.launch import selected

    checked = []
    monkeypatch.setitem(sys.modules, "harbor_support.validate", SimpleNamespace(validate_dataset=checked.append))
    condition = {"features": {"control_mode": False}, "skills": [], "tools": []}
    names = ["assembly.bulb", "deformable.knot"]
    (tmp_path / "dataset.json").write_text(json.dumps({
        "tasks": [{"task": name} for name in names], "condition": condition}))
    for name in names:
        folder = tmp_path / name / "environment/task"
        tests = tmp_path / name / "tests"
        folder.mkdir(parents=True)
        tests.mkdir()
        (folder / "condition.json").write_text(json.dumps(condition))
        for path in (folder, tests):
            (path / "protocol.json").write_text(json.dumps(protocol(name)))
    assert selected(tmp_path, "all", None) == (names, 2)
    assert checked == [tmp_path]
    assert selected(tmp_path, name, None) == ([name], 2)
    with pytest.raises(ValueError, match="Omit --seed"):
        selected(tmp_path, name, 0)
    with pytest.raises(ValueError, match="missing"):
        selected(tmp_path, "cutting.dice", None)
    (tests / "protocol.json").write_text(json.dumps(dict(protocol(name), seeds=[0])))
    with pytest.raises(ValueError, match="protocols differ"):
        selected(tmp_path, name, None)
    (folder / "protocol.json").write_text((tests / "protocol.json").read_text())
    assert selected(tmp_path, name, 0) == ([name], 2)
    (folder / "skills").mkdir()
    with pytest.raises(ValueError, match="Unexpected skills"):
        selected(tmp_path, name, 0)


def test_cli_selection(tmp_path, monkeypatch):
    import subprocess

    command = ["--bench", "embodiedswe", "--task", "assembly.bulb.franka.osc", "--python", "harbor-python",
               "--dataset", str(tmp_path), "--seed", "0", "--check", "--egl", "2",
               "--set", "skills=true", "--set", "max_turns=5"]

    def launch(argv, *, input, text, env):
        assert argv == ["harbor-python", "-m", "hexashell.benches.embodiedswe.launch"]
        assert text and env["ROBOBENCH_GPU"] == "2"
        request = json.loads(input)
        assert request["task"] == "assembly.bulb" and request["seed"] == 0 and request["check"]
        assert request["settings"]["max_turns"] == 5 and not request["settings"]["skills"]
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(subprocess, "run", launch)
    assert run.main(command) == 0
    with pytest.raises(SystemExit):
        run.main(command + ["--sim-socket", "/tmp/sim"])
    with pytest.raises(SystemExit):
        run.main(["--bench", "libero", "--task", "libero_goal_swap_t3", "--python", "unused"])


def test_official_harbor_contract(monkeypatch):
    import os
    from pathlib import Path

    pytest.importorskip("harbor")
    root = Path(__file__).resolve().parents[1]
    upstream = Path(os.environ.get("HEXASHELL_EMBODIEDSWE_ROOT", root.parent / "EmbodiedSWE"))
    if not (upstream / "eval/harbor_support").is_dir():
        pytest.skip("Requires an EmbodiedSWE checkout")
    monkeypatch.syspath_prepend(str(upstream / "eval"))
    from envbuild.condition import load
    from harbor_support.catalog import TASKS
    from harbor_support.export import Settings as ExportSettings

    condition = load(root / "integrations/embodiedswe_harbor/condition.yaml")
    P.check_condition(condition.as_record())
    assert {t.id: t.preset for t in TASKS} == P.PRESETS
    for task in TASKS:
        assert P.check_protocol(ExportSettings(seeds=(0, 1)).protocol(task)) == task.id


def test_astra_judge_only_forwards_supported_images():
    import base64
    import io
    from hexashell.benches.embodiedswe.astra_judge import MODEL, request_for_judge

    buf = io.BytesIO()
    Image.new("RGB", (32, 32)).save(buf, "PNG")
    image = {"type": "input_image", "image_url": "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()}
    text = {"type": "input_text", "text": "task"}
    data = {"model": MODEL, "instructions": "system", "reasoning": {"effort": "medium"},
            "input": [{"role": "user", "content": [text, image]}], "extra": "drop this"}
    request = request_for_judge(data, "system", {"task"})
    assert "extra" not in request and request["model"] == "gpt-6.3-astra"
    assert request["input"][0]["content"][1] == {**image, "detail": "high"}
    with pytest.raises(ValueError):
        request_for_judge(data, "system", {"other task"})
    with pytest.raises(ValueError):
        request_for_judge({**data, "model": "other"}, "system", {"task"})
    with pytest.raises(ValueError):
        request_for_judge(data, "another system", {"task"})
    image["image_url"] = "https://example.com/"
    with pytest.raises(ValueError):
        request_for_judge(data, "system", {"task"})


def test_astra_optional_exporter(tmp_path, monkeypatch):
    """Uses the upstream CPU fixture when the reference checkout is available."""
    import os
    import runpy
    import sys
    from pathlib import Path
    from hexashell.benches.embodiedswe.astra_judge import GRADERS, prepare, prompts

    if not os.environ.get("HEXASHELL_EMBODIEDSWE_ROOT"):
        pytest.skip("Requires the upstream checkout")
    pytest.importorskip("harbor")
    root = Path(os.environ["HEXASHELL_EMBODIEDSWE_ROOT"]).resolve()
    monkeypatch.syspath_prepend(str(root / "eval"))
    from hexashell.benches.embodiedswe.launch import selected

    exporter = tmp_path / "exporter"
    prepare(root, exporter)
    assert prompts(root) == prompts(exporter)
    assert (root / GRADERS / "vlm_judge.py").read_bytes() != (exporter / GRADERS / "vlm_judge.py").read_bytes()
    with pytest.raises(FileExistsError):
        prepare(root, exporter)
    worlds = runpy.run_path(str(root / "tests/test_harbor_support.py"))["worlds"].__wrapped__(tmp_path)
    data = tmp_path / "tasks"
    condition = Path(__file__).resolve().parents[1] / "integrations/embodiedswe_harbor/condition.yaml"
    image = "test/image@sha256:" + "a" * 64
    subprocess.run([sys.executable, str(exporter / "eval/scripts/harbor_benchmark.py"), "export",
                    "--worlds", str(worlds), "--output", str(data), "--condition", str(condition),
                    "--physx-image", image, "--newton-image", image, "--agent-timeout-sec", "5400"], check=True)
    assert selected(data, "all", 0)[1] == 28
    for name in P.PRESETS:
        task = data / name
        newton = name.startswith("deformable.")
        for side in ("environment", "tests"):
            file = task / side / "docker-compose.yaml"
            assert ("HEXASHELL_JUDGE_SOCKET" in file.read_text()) == (newton and side == "tests")
        assert ("unix-verifier-transport" in (task / "task.toml").read_text()) == newton
        if newton:
            assert 'MODEL = "gpt-6.3-astra"' in (task / "tests/graders/vlm_judge.py").read_text()
            assert (task / "tests/grade.py").read_bytes() == (root / "eval/grader/grade.py").read_bytes()
