"""Server-owned runner configuration. The browser selects catalog entries, never a command or URL."""

from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import httpx

from ..benches.robocoliseum import protocol as coliseum

ROOT = Path(__file__).resolve().parents[2]
ROBOTS = ("urai", "franka")
OPEN = {"stack_blocks_by_language", "solve_equation", "general_pickup", "align_blocks",
        "classify_objects_by_language", "pick_from_conveyor_by_image", "pour_by_language", "store_tools_in_toolbox"}


def catalog(env_file, robots):
    """Use the exact indices supported by the local SeedManager and the Season II split guard."""
    dojo, seed_dirs = {}, []
    reason = "需要配置 RoboDojo 运行环境"
    if env_file.is_file():
        root = subprocess.check_output(["bash", "-ec", 'source "$1" >/dev/null; printf %s "$ROBODOJO_ROOT"',
                                        "_", str(env_file)], text=True, timeout=10)
        repo = Path(root)
        layouts = repo / "Assets/Eval_Layout/RoboDojo/arx_x5"
        if root and layouts.is_dir():
            seed_dirs = sorted(layouts.iterdir())
            policy = repo / "XPolicyLab/policy" / os.getenv("HEXASHELL_DOJO_POLICY", "HexaShell")
            manager = repo / "env/seed_manager/seed_manager.py"
            if policy.resolve() != (ROOT / "xpolicylab/HexaShell").resolve():
                reason = "请将 XPolicyLab 的 HexaShell 指向当前部署"
            elif not manager.is_file() or "ROBODOJO_LAYOUT_IDS" not in manager.read_text():
                reason = "当前 RoboDojo 不支持指定布局"
            else:
                reason = ""
    for folder in seed_dirs:
        if not folder.name.isdecimal() or not folder.is_dir():
            continue
        for f in folder.glob("*.json"):
            match = re.fullmatch(r"([A-Za-z0-9_]+)_([0-9]+)", f.stem)
            if match and (os.environ.get("OPEN") == "1" or match[1] not in OPEN):
                dojo.setdefault(match[1], {}).setdefault(folder.name, []).append(int(match[2]))
    for seeds in dojo.values():
        for layouts in seeds.values():
            layouts.sort()
    s2 = {}
    for part in coliseum.PARTS:
        for c in coliseum.all_cases(part):
            key = part + (f" · seed {c.seed}" if c.seed is not None else "")
            group = s2.setdefault(c.config, {}).setdefault(key, dict(part=part, seed=c.seed, layouts=[]))
            group["layouts"].append(c.instance)
    ready = (shutil.which("docker") and coliseum.SOURCE.is_dir() and coliseum.ASSETS.is_dir()
             and coliseum.RUN_CONTAINER.is_file())
    reasons = {"robodojo": reason, "robocoliseum": "" if ready else "需要配置 GenieSim 和 Docker"}
    for bench in ROBOTS:
        reasons[bench] = "" if bench in robots and os.environ.get(bench.upper() + "_URL") else "真机控制未启用"
    return dict(robodojo=dict(sorted(dojo.items())), robocoliseum=s2, reasons=reasons)


def choose_gpu(gpus, bench):
    if gpus != "auto" and not re.fullmatch(r"[0-9]+(,[0-9]+)*", gpus):
        raise ValueError("GPU 编号错误")
    try:
        info = subprocess.check_output(["nvidia-smi", "--query-gpu=index,memory.free",
                                        "--format=csv,noheader,nounits"], text=True, timeout=5)
        cards = [row.split(", ") for row in info.strip().splitlines()]
        free = [(int(mb), gpu) for gpu, mb in cards if gpus == "auto" or gpu in gpus.split(",")]
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        raise ValueError("无法读取 GPU 状态") from exc
    if not free or max(free)[0] < (10000 if bench == "robodojo" else 16000):
        raise ValueError("当前 GPU 空闲显存不足，请稍后重试")
    return max(free)[1]


def cancel_motion(directory, bench):
    """After stopping the agent, only cancel this job's own in-flight preview."""
    path = directory / "action.json"
    if not path.exists():
        return
    target = json.loads(path.read_text())
    key = bench.upper()
    token = os.getenv(key + "_TOKEN")
    headers = {"Authorization": f"Bearer {token}"} if token else {}
    with httpx.Client(base_url=os.environ[key + "_URL"], headers=headers, timeout=3, trust_env=False) as h:
        for i in range(20):
            execution = h.get("/api/state").raise_for_status().json()["execution"]
            if execution.get("id") == target:
                if execution["state"] not in ("running", "cancelling"):
                    return
                if execution["state"] == "running":
                    h.post("/api/cancel", json={}).raise_for_status()
            time.sleep(0.1)
    raise RuntimeError("unconfirmed motion state")


class Runner:
    def __init__(self, out, env_file, models, robots=(), gpus="auto", private_shm=False):
        self.root, self.env_file = out.resolve(), env_file.resolve()
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.config = catalog(self.env_file, robots)
        self.config["models"] = models
        self.gpus, self.private_shm = gpus, private_shm
        self.lock = threading.Lock()
        self.active = None

    def plan(self, data, directory):
        bench, model = data.get("bench"), data.get("model")
        task, layout, group = data.get("task"), data.get("layout"), data.get("group")
        if not all(isinstance(k, str) for k in (bench, model, task)) or model not in self.config["models"]:
            raise ValueError("请选择有效的任务和模型")
        reason = self.config["reasons"].get(bench, "未知平台")
        if reason:
            raise ValueError(reason)
        api = self.config["models"][model]
        env = dict(os.environ, HEXASHELL_MODEL=model, HEXASHELL_API=api, HEXASHELL_SCRIPT="",
                   HEXASHELL_BOARD_LIVE="1", HEXASHELL_ENV=str(self.env_file))
        for key in ("DISPLAY", "XAUTHORITY", "URAI_TOKEN", "FRANKA_TOKEN", "URAI_URL", "FRANKA_URL"):
            if not key.startswith(bench.upper() + "_"):
                env.pop(key, None)
        if api == "skydive":
            env.setdefault("HEXASHELL_REASONING_EFFORT", "low")
        meta = dict(bench=bench, model=model, task=task, api=api, started=time.time())
        if bench in ROBOTS:
            task = task.strip()
            if not 1 <= len(task) <= 1500 or "\0" in task:
                raise ValueError("请输入 1 到 1500 字的任务指令")
            if data.get("confirm") is not True:
                raise ValueError("请确认设备、工作区及急停条件")
            env.update(HEXASHELL_STREAM_EXEC="0", HEXASHELL_BOARD_ACTION=str(directory / "action.json"))
            meta.update(task=bench, instruction=task, sim=bench == "franka" and self.config.get("franka_sim", False))
            args = [sys.executable, "-m", f"hexashell.real.{bench}", f"--task={task}", "--name", "board",
                    "--results", str(directory)]
            return args, env, meta

        if not isinstance(group, str) or type(layout) is not int:
            raise ValueError("请选择有效场景")
        choice = self.config[bench].get(task, {}).get(group)
        if not choice or layout not in (choice if bench == "robodojo" else choice["layouts"]):
            raise ValueError("任务、种子或布局不匹配")
        gpu = choose_gpu(self.gpus, bench)
        meta.update(layout=layout, group=group, gpu=gpu)
        if bench == "robodojo":
            meta["seed"] = int(group)
            env["HEXASHELL_RESULT_DIR"] = str(directory)
            args = ["bash", "scripts/run_one.sh", task, group, str(layout), gpu, "1", "board_" + directory.name]
            if self.private_shm:
                args = ["unshare", "--user", "--map-current-user", "--mount", "--keep-caps", "bash", "-ec",
                        'mount -t tmpfs -o size=24G,mode=1777,nosuid,nodev tmpfs /dev/shm; exec "$@"', "_", *args]
        else:
            meta.update(seed=choice["seed"], part=choice["part"])
            env["GENIESIM_SOURCE"] = str(coliseum.SOURCE)
            args = [sys.executable, "-m", "hexashell.benches.robocoliseum.run", "--config", task,
                    "--part", choice["part"], "--instance", str(layout), "--gpu", gpu, "--out", str(directory)]
            if choice["seed"] is not None:
                args += ["--seed", str(choice["seed"])]
        return args, env, meta

    def start(self, data):
        with self.lock:
            if self.active:
                raise ValueError("请等待当前任务结束")
            directory = self.root / uuid.uuid4().hex
            args, env, info = self.plan(data, directory)
            directory.mkdir(mode=0o700)
            info.update(id=directory.name, state="running")
            (directory / "job.json").write_text(json.dumps(info))
            with (directory / "runner.log").open("wb") as log:
                proc = subprocess.Popen(args, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.active = info, proc
            threading.Thread(target=self._wait, args=(info, proc, directory), daemon=True).start()
            return info["id"]

    def _wait(self, info, proc, directory):
        rc = proc.wait()
        state = "stopped" if info["state"] == "stopping" else "failed" if rc else "finished"
        if info["bench"] in ROBOTS:
            try:
                cancel_motion(directory, info["bench"])
            except Exception:
                state = "unconfirmed"
                self.config["reasons"][info["bench"]] = "无法确认停止，请现场检查设备及急停"
        with self.lock:
            info.update(state=state, rc=rc, ended=time.time())
            tmp = directory / "job.tmp"
            tmp.write_text(json.dumps(info))
            tmp.replace(directory / "job.json")
            self.active = None

    def stop(self, key):
        with self.lock:
            if not self.active or self.active[0]["id"] != key:
                raise ValueError("只能停止本看板当前启动的任务")
            info, proc = self.active
            if proc.poll() is None and info["state"] == "running":
                info["state"] = "stopping"
                if info["bench"] == "robocoliseum":
                    proc.terminate()  # runner stops its own in-container process group
                else:
                    os.killpg(proc.pid, signal.SIGTERM)
