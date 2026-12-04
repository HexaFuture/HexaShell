"""Run Mind2Act World layouts on the official runner from our own launcher.

    source $MIND2ACT_ROOT/env.sh
    env -u DISPLAY -u XAUTHORITY $ISAAC_PYTHON -m hexashell.benches.mind2act.launch \\
        --batch <name> --gpus 3,4 --adapter-config <json> \\
        (--part learn [--task CP06] [--difficulty easy] | --case <id> ...)

(``hexashell`` must be importable: run from this checkout's root, or put it on PYTHONPATH.)

A case is a layout of ``cases.json`` (our learning and validation layouts).  Its job is built the way
``mind2act-eval run --agent`` builds it (``mind2act_eval.internal._job``: the spec, the adapter-config digest,
the agent budget of the spec's task and difficulty) and run by the official
``mind2act_eval.batch.run_attempt``: one fresh Isaac worker per case, with the official wall clock, sealing
and scoring.  Probe scripts (adapter ``"mode": "probe"``) run the same way and stop the episode themselves.

Differences from the official ``mind2act-eval run``:

- one job per GPU slot, many per batch; the official CLI runs one;
- a GPU is admitted while it has ``--gpu-free-gib`` free and, with ``--max-other-procs``, runs at most that
  many processes of other users: the GPUs are shared with other evaluations.  A worker takes a case only once
  its GPU has room, so a busy GPU holds none.  The check is made again just before the worker starts
  (``run_attempt``'s ``launch_guard``); a GPU without room defers the attempt and its case goes back to the
  front of the queue;
- a layout whose spec has no cameras gets the release's three (:func:`with_cameras`): the official runner
  observes only the head camera for any adapter but its XPolicyLab one.  The derived spec is written next to
  the attempt and its digest goes into ``batch.json``.

Kit starts are the official worker's own (one at a time, 60 s apart).  A GPU given twice in ``--gpus`` runs two
workers at once.

The episode's adapter gets ``--adapter-config`` with these keys added per case: ``case_id``, ``part``, ``task``,
``difficulty``, ``attempt``, ``batch``, ``cameras`` (the spec's camera paths) (written next to the attempt, its
digest pinned in the job), and in link mode (the adapter's default) ``socket``.

Link mode (a model episode): before each attempt the launcher starts the episode process
(:mod:`.link`, with ``--hexashell-python``, default ``$HEXASHELL_PYTHON``) on a new unix socket; it runs
the model and the robot calls, and the adapter in the worker connects to it.  Its record goes under
``<batch>/episodes/``, its summary line to ``<attempt>.link.json`` and its output to ``<attempt>.link.log``;
``--episode-set NAME=VALUE`` passes settings to it (``model``, ``reasoning_effort``, ``script`` ...).
Once the attempt is over the launcher waits for it (``LINK_EXIT_S``) and stops it if it has not ended.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from contextlib import contextmanager
from pathlib import Path

from . import protocol as P

#: this checkout's ``hexashell`` package
PACKAGE = Path(__file__).resolve().parents[2]
#: the adapter of a HexaShell episode (and of the probes)
ADAPTER = "hexashell.benches.mind2act.adapter:create"
#: how often a GPU without room is looked at again (s)
GPU_POLL_S = 30.0
#: this checkout (the episode process runs from it)
CHECKOUT = PACKAGE.parent
#: after the attempt, how long the episode process may take to write its record and end (s)
LINK_EXIT_S = 300.0
#: environment variables the episode process does not get: the Isaac worker's Python settings and proxies
LINK_ENV_DROP = ("PYTHONPATH", "PYTHONHOME", "PYTHONNOUSERSITE", "PYTHONSTARTUP", "VIRTUAL_ENV", "CONDA_PREFIX",
                 "HTTP_PROXY", "HTTPS_PROXY", "http_proxy", "https_proxy", "ALL_PROXY", "all_proxy",
                 "DISPLAY", "XAUTHORITY")


# -- what to run -------------------------------------------------------------------------------------
def chosen(args) -> list[tuple[str, dict]]:
    """(id, row) of the cases asked for, in the suites' order."""
    listed = P.case_list()["cases"]
    if args.case:
        ids = list(args.case)
    else:
        ids = [cid for cid in P.cases(args.part)
               if (not args.task or listed[cid]["task"] in args.task)
               and (not args.difficulty or listed[cid]["difficulty"] in args.difficulty)]
    out = []
    for cid in ids:
        if cid not in listed:
            raise SystemExit(f"{cid}: not one of our cases (cases.json)")
        out.append((cid, listed[cid]))
    return out


# -- the spec ----------------------------------------------------------------------------------------
def read_spec(asset_root: Path, case_id: str, row: dict) -> tuple[Path, dict]:
    """The case's spec file and its data, checked against ``cases.json``."""
    path = asset_root / row["spec"]
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != row["spec_file_sha256"]:
        raise ValueError(f"{case_id}: {path} differs from the released spec")
    spec = json.loads(data)
    if (spec["task_id"], spec["difficulty"], spec["instance_id"]) != (row["task"], row["difficulty"], row["instance_id"]):
        raise ValueError(f"{case_id}: {path} is the spec of another layout")
    return path, spec


def with_cameras(spec: dict) -> dict | None:
    """A copy of the spec with the release's cameras, when the spec has none (None: it has its own)."""
    if spec["config"].get("cameras"):
        return None
    out = copy.deepcopy(spec)
    out["config"]["cameras"] = copy.deepcopy(P.CAMERA_SPECS)
    return out


def case_spec(asset_root: Path, case_id: str, row: dict, derived: Path) -> dict:
    """The spec path the job runs (the released spec, or ``derived`` written with the cameras added) and what was
    done: ``path``, ``cameras_added``, ``cameras`` (name -> stage path) and ``sha256``."""
    path, spec = read_spec(asset_root, case_id, row)
    filled = with_cameras(spec)
    if filled is not None:
        derived.write_text(json.dumps(filled, indent=1) + "\n", encoding="utf-8")
        path, spec = derived, filled
    cameras = spec["config"]["cameras"]
    unknown = sorted(set(P.CAMERAS.values()) - set(cameras))
    if unknown:
        raise ValueError(f"{case_id}: the spec's cameras lack {', '.join(unknown)}")
    return {"path": path, "cameras_added": filled is not None,
            "cameras": {name: camera["path"] for name, camera in cameras.items()},
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


# -- admission ---------------------------------------------------------------------------------------
def gpu_free_mib(index: int) -> int:
    query = subprocess.run(["nvidia-smi", f"--id={index}", "--query-gpu=memory.free", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, check=True)
    return int(query.stdout.strip().splitlines()[0])


def gpu_other_procs(index: int) -> int:
    """How many compute processes on GPU ``index`` belong to other users (ones gone by the look are left out)."""
    query = subprocess.run(["nvidia-smi", f"--id={index}", "--query-compute-apps=pid", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, check=True)
    own, other = os.getuid(), 0
    for word in query.stdout.split():
        try:
            other += os.stat(f"/proc/{int(word)}").st_uid != own
        except (ValueError, OSError):
            continue
    return other


def gpu_room(index: int, free_gib: float, max_other: int | None = None) -> str | None:
    """Why GPU ``index`` has no room for a worker now, or None when it has."""
    free = gpu_free_mib(index)
    if free < free_gib * 1024:
        return f"GPU {index} has {free} MiB free, under {free_gib:g} GiB"
    if max_other is not None:
        other = gpu_other_procs(index)
        if other > max_other:
            return f"GPU {index} runs {other} processes of other users, over {max_other}"
    return None


def launch_guard(gpu: int, free_gib: float, deferred: type[Exception], max_other: int | None = None):
    """The ``run_attempt`` launch guard: room on the GPU (:func:`gpu_room`) at the worker's start."""
    @contextmanager
    def guard():
        why = gpu_room(gpu, free_gib, max_other)
        if why:
            raise deferred(why)
        yield
    return guard


def refused(result) -> bool:
    """``run_attempt`` deferred the attempt (``AttemptDeferred`` of :func:`launch_guard`): no worker was started."""
    from mind2act_eval.contracts import to_json
    data = to_json(result)
    return not data.get("ticks") and str(data.get("error") or "").startswith("AttemptDeferred")


# -- one attempt ---------------------------------------------------------------------------------------
def job_values(internal, case_id: str, row: dict, spec: dict, gpu: int, adapter_config: Path, args,
               asset_root: Path) -> dict:
    """The arguments of ``mind2act_eval.internal._job``: the official agent mode on one layout's spec."""
    values = internal._job_defaults()
    values.update(spec=str(spec["path"]), asset_root=str(asset_root / row["asset_root"]), backend="isaac",
                  adapter=args.adapter, adapter_config=str(adapter_config),
                  adapter_config_sha256=hashlib.sha256(adapter_config.read_bytes()).hexdigest(),
                  gpu=gpu, retries=0, video_hz=args.video_hz,
                  policy_kind=P.POLICY_KIND, budget_version=P.BUDGET_VERSION)
    return values


def write_adapter_config(path: Path, base: dict, case_id: str, row: dict, spec: dict, attempt: str, batch: str) -> Path:
    config = dict(base)
    config.update(case_id=case_id, part=row["part"], task=row["task"], difficulty=row["difficulty"],
                  attempt=attempt, batch=batch, cameras=spec["cameras"])
    path.write_text(json.dumps(config, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    return path


def to_json_error(result) -> str:
    from mind2act_eval.contracts import to_json
    return str(to_json(result).get("error"))


def summary_row(case_id: str, row: dict, spec: dict, gpu: int, directory: Path, result, started: float) -> dict:
    from mind2act_eval.contracts import to_json
    data = to_json(result)
    keep = ("score", "termination", "infra_valid", "model_tested", "ticks", "error", "calls_used", "calls_limit",
            "policy_kind", "budget_version", "timings", "budget_limits")
    out = {"case": case_id, "part": row["part"], "task": row["task"], "difficulty": row["difficulty"],
           "instance_id": row["instance_id"], "spec_sha256": spec["sha256"], "cameras_added": spec["cameras_added"],
           "gpu": gpu, "directory": directory.name, "wall_s": round(time.time() - started, 1)}
    out.update({k: data.get(k) for k in keep})
    return out


def socket_path(batch: str, attempt: str) -> Path:
    """A short unix socket path (at most 107 bytes) for an attempt's link, in a folder only this user reads."""
    folder = Path(tempfile.gettempdir()) / f"m2a-{os.getuid()}"
    folder.mkdir(mode=0o700, exist_ok=True)
    digest = hashlib.sha256(f"{batch}/{attempt}/{os.getpid()}".encode()).hexdigest()[:16]
    return folder / f"{digest}.sock"


def link_env() -> dict[str, str]:
    env = {k: v for k, v in os.environ.items() if k not in LINK_ENV_DROP and not k.startswith(("OMNI_", "ISAAC", "CARB_"))}
    env["PYTHONPATH"] = str(CHECKOUT)
    env["PYTHONUNBUFFERED"] = "1"
    return env


class EpisodeProcess:
    """The episode process of one attempt (:mod:`.link`)."""

    def __init__(self, args, root: Path, attempt: str, sock: Path):
        self.sock = sock
        self.out = root / f"{attempt}.link.json"
        self.log = root / f"{attempt}.link.log"
        command = [args.hexashell_python, "-m", "hexashell.benches.mind2act.link", "--socket", str(sock),
                   "--out", str(root / "episodes")]
        if args.episode_config:
            command += ["--config", str(args.episode_config)]
        for item in args.episode_set:
            command += ["--set", item]
        with self.out.open("wb") as out, self.log.open("ab") as log:
            self.proc = subprocess.Popen(command, cwd=str(CHECKOUT), env=link_env(), stdin=subprocess.DEVNULL,
                                         stdout=out, stderr=log, start_new_session=True)

    def wait_listening(self, timeout_s: float = 60.0) -> None:
        deadline = time.monotonic() + timeout_s
        while not self.sock.exists():
            if self.proc.poll() is not None:
                raise RuntimeError(f"the episode process ended at its start ({self.proc.returncode}): see {self.log.name}")
            if time.monotonic() > deadline:
                raise RuntimeError(f"the episode process does not listen after {timeout_s:.0f} s: see {self.log.name}")
            time.sleep(0.2)

    def finish(self, timeout_s: float = LINK_EXIT_S) -> dict:
        """Wait for the process to end (stop it after ``timeout_s``); its summary line."""
        stopped = None
        try:
            self.proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            stopped = self.proc.pid
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        try:
            self.sock.unlink()
        except OSError:
            pass
        lines = [line for line in self.out.read_text(encoding="utf-8", errors="replace").splitlines() if line.strip()]
        try:
            summary = json.loads(lines[-1]) if lines else {}
        except ValueError:
            summary = {"unreadable": lines[-1][:200]}
        summary["exit"] = self.proc.returncode
        if stopped is not None:
            summary["stopped"] = f"pid {stopped} still running {timeout_s:.0f} s after the attempt"
        return summary


class Batch:
    def __init__(self, args, todo: list[tuple[str, dict]], root: Path, base_config: dict, asset_root: Path):
        self.args = args
        self.todo = list(todo)
        self.root = root
        self.base_config = base_config
        self.asset_root = asset_root
        self.lock = threading.Lock()
        self.summary = root / "summary.jsonl"
        self.done = 0

    def take(self):
        with self.lock:
            return self.todo.pop(0) if self.todo else None

    def put_back(self, item) -> None:
        with self.lock:
            self.todo.insert(0, item)

    def wait_room(self, gpu: int) -> bool:
        """Wait until GPU ``gpu`` has room; False when no case is left to take."""
        while gpu_room(gpu, self.args.gpu_free_gib, self.args.max_other_procs):
            with self.lock:
                if not self.todo:
                    return False
            time.sleep(GPU_POLL_S)
        return True

    def record(self, row: dict) -> None:
        with self.lock:
            with self.summary.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(row, sort_keys=True) + "\n")
            self.done += 1
        print(json.dumps({k: row.get(k) for k in ("case", "gpu", "termination", "score", "infra_valid", "error", "wall_s")}),
              flush=True)

    def slot(self, gpu: int) -> None:
        from mind2act_eval import batch as official
        from mind2act_eval import internal
        while True:
            if not self.wait_room(gpu):
                return
            item = self.take()
            if item is None:
                return
            case_id, row = item
            if not self.attempt(gpu, case_id, row, official, internal):
                self.put_back(item)
                time.sleep(GPU_POLL_S)

    def attempt(self, gpu: int, case_id: str, row: dict, official, internal) -> bool:
        """Run one attempt of a case; False when the GPU's room was gone by the worker's start."""
        attempt = f"{case_id}-attempt-01"
        directory = self.root / attempt
        n = 1
        while directory.exists() or (self.root / f"{attempt}.adapter.json").exists():
            n += 1
            attempt = f"{case_id}-attempt-{n:02d}"
            directory = self.root / attempt
        base = dict(self.base_config)
        episode = None
        if base.get("mode", "link") == "link":
            base["socket"] = str(socket_path(self.root.name, attempt))
        started = time.time()
        try:
            spec = case_spec(self.asset_root, case_id, row, self.root / f"{attempt}.spec.json")
            config = write_adapter_config(self.root / f"{attempt}.adapter.json", base, case_id, row, spec,
                                          attempt, self.root.name)
            job = internal._job(argparse.Namespace(**job_values(internal, case_id, row, spec, gpu, config, self.args,
                                                                self.asset_root)))
            if "socket" in base:
                episode = EpisodeProcess(self.args, self.root, attempt, Path(base["socket"]))
                episode.wait_listening()
            result = official.run_attempt(job, directory,
                                          launch_guard=launch_guard(gpu, self.args.gpu_free_gib, official.AttemptDeferred,
                                                                     self.args.max_other_procs))
            if refused(result):
                if episode is not None:
                    episode.finish(timeout_s=0.0)
                with self.lock, (self.root / "refused.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps({"case": case_id, "gpu": gpu, "directory": directory.name,
                                             "error": to_json_error(result), "at": time.strftime("%H:%M:%S")})
                                 + "\n")
                return False
            out = summary_row(case_id, row, spec, gpu, directory, result, started)
            if episode is not None:
                out["episode"] = episode.finish()
            self.record(out)
        except Exception as exc:  # noqa: BLE001 - one case's failure does not stop the batch
            out = {"case": case_id, "part": row["part"], "task": row["task"], "difficulty": row["difficulty"],
                   "gpu": gpu, "directory": directory.name, "termination": "launcher_error",
                   "infra_valid": False, "error": f"{type(exc).__name__}: {exc}",
                   "traceback": traceback.format_exc(limit=8), "wall_s": round(time.time() - started, 1)}
            if episode is not None and episode.proc.poll() is None:
                out["episode"] = episode.finish(timeout_s=0.0)
            self.record(out)
        return True

    def run(self, gpus: list[int]) -> int:
        threads = [threading.Thread(target=self.slot, args=(gpu,), name=f"mind2act-gpu{gpu}-{i}", daemon=True)
                   for i, gpu in enumerate(gpus)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--batch", required=True, help="the batch's name: a folder under --runs (new)")
    parser.add_argument("--gpus", required=True, help="comma-separated GPU indices, one worker per entry")
    which = parser.add_mutually_exclusive_group(required=True)
    which.add_argument("--part", choices=P.PARTS)
    which.add_argument("--case", nargs="+")
    parser.add_argument("--task", nargs="+", choices=P.TASKS)
    parser.add_argument("--difficulty", nargs="+", choices=P.DIFFICULTIES)
    parser.add_argument("--adapter", default=ADAPTER)
    parser.add_argument("--adapter-config", type=Path, required=True,
                        help="JSON for the adapter; the per-case keys are added to it")
    parser.add_argument("--video-hz", type=int, default=6)
    parser.add_argument("--runs", type=Path, default=Path(os.environ.get("MIND2ACT_ROOT", ".")) / "runs")
    parser.add_argument("--asset-root", type=Path, default=Path(os.environ.get("MIND2ACT_ASSET_ROOT", "assets")),
                        help="where the development assets are extracted (with train/ and validation/)")
    parser.add_argument("--gpu-free-gib", type=float, default=6.0,
                        help="free GPU memory a worker needs to start (a CP06 probe peaked at 4.2 GiB)")
    parser.add_argument("--max-other-procs", type=int, default=None,
                        help="at most this many processes of other users on a GPU for a worker to start "
                             "(default: not checked)")
    parser.add_argument("--hexashell-python", default=os.environ.get("HEXASHELL_PYTHON"),
                        help="HexaShell's Python, for the episode process (default $HEXASHELL_PYTHON)")
    parser.add_argument("--episode-config", type=Path, default=None,
                        help="the episode's settings file (default the checkout's config/benches.yml)")
    parser.add_argument("--episode-set", action="append", default=[], metavar="NAME=VALUE",
                        help="an episode setting (model, reasoning_effort, script ...)")
    parser.add_argument("--dry-run", action="store_true", help="list what would run, start nothing")
    args = parser.parse_args(argv)

    asset_root = args.asset_root.resolve()
    base_config = json.loads(args.adapter_config.read_text(encoding="utf-8"))
    if base_config.get("mode", "link") == "link" and not args.hexashell_python:
        parser.error("link mode runs the episode with HexaShell's Python: --hexashell-python or $HEXASHELL_PYTHON")
    todo = chosen(args)
    if not todo:
        parser.error("no case matches")
    gpus = [int(g) for g in args.gpus.split(",") if g.strip()]
    if args.dry_run:
        for cid, row in todo:
            path, spec = read_spec(asset_root, cid, row)
            print(cid, row["part"], row["task"], row["difficulty"], "cameras added" if with_cameras(spec) else "own cameras")
        print(f"{len(todo)} cases on GPUs {gpus}")
        return 0

    runs = args.runs.resolve()
    root = runs / args.batch
    root.mkdir(parents=True, exist_ok=False)

    # the workers import the adapter from this checkout's package, and nothing else of it: a folder that
    # holds only a link to the package goes first on their PYTHONPATH
    path_dir = root / "pythonpath"
    path_dir.mkdir()
    (path_dir / "hexashell").symlink_to(PACKAGE, target_is_directory=True)
    os.environ["PYTHONPATH"] = os.pathsep.join([str(path_dir), *filter(None, [os.environ.get("PYTHONPATH")])])

    from mind2act_eval import batch as official  # noqa: F401 - fails early when the package is not there

    (root / "batch.json").write_text(json.dumps({
        "batch": args.batch, "started": time.strftime("%Y-%m-%d %H:%M:%S %z"), "argv": sys.argv,
        "gpus": gpus, "cases": [cid for cid, _ in todo], "adapter": args.adapter, "adapter_config": base_config,
        "episode_settings": args.episode_set, "episode_config": None if args.episode_config is None else str(args.episode_config),
        "policy_kind": P.POLICY_KIND, "budget_version": P.BUDGET_VERSION, "assets": P.ASSETS,
        "code_commit": P.CODE_COMMIT, "asset_root": str(asset_root), "gpu_free_gib": args.gpu_free_gib,
        "max_other_procs": args.max_other_procs,
        "differences": ["GPU admission by free memory and other users' processes", "cameras added to specs without them",
                        "our launcher, one job per GPU slot"],
    }, indent=1) + "\n", encoding="utf-8")
    return Batch(args, todo, root, base_config, asset_root).run(gpus)


if __name__ == "__main__":
    raise SystemExit(main())
