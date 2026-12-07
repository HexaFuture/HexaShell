"""A batch of RoboColiseum Season II runs over several machines.

    python -m hexashell.benches.robocoliseum.batch plan <batch dir> --part learn [validation ..] [--boards ..]
                                                       [--robots ..] [--tasks ..] [--configs ..] [--repeats N]
                                                       [--arms sk ns [--arms-where-noted]]
    python -m hexashell.benches.robocoliseum.batch run <batch dir> --hosts <hosts.json>
    python -m hexashell.benches.robocoliseum.batch status <batch dir>
    python -m hexashell.benches.robocoliseum.batch report <batch dir>
    python -m hexashell.benches.robocoliseum.batch failures <batch dir> [--out DIR]
    python -m hexashell.benches.robocoliseum.batch grasps <batch dir> [--out DIR]

A unit is one run (:mod:`.run`): one instance of one config, one episode.  ``plan`` lists the units of a part
of our split (:func:`.protocol.cases`; Isaac tasks only, robots with robot calls only) in ``units.json``, by
board (:data:`PRIORITY`), then config and instance; ``--arms sk ns`` plans every unit once per arm (``sk``
with the skills, ``ns`` without: the unit's own env sets HEXASHELL_SKILLS over the host's), side by side, so a
control and its treatment run in one batch at the same time (``--arms-where-noted``: only the tasks that get a
note).  ``run`` plays them on the machines of the hosts file and is the only writer of ``ctl/state.json``;
stopped and started again, it picks up where it was.  A file ``ctl/STOP`` lets running units end and starts no
new ones.  The hosts file is read again every round, so machines and slots can change while it runs.
``report`` writes ``episodes.tsv`` (one row per unit's last attempt) and ``summary.tsv``.  ``failures`` writes
``failures.tsv`` (one row per episode of those that is not a success: how it ended, what was left, our own failure
events) and ``failures_summary.tsv`` (per arm and task), with ``failures_README.txt``, from our own records only
(:meth:`Batch.failures`; ``--out``: elsewhere than the batch folder).  ``grasps`` writes ``grasps.tsv`` (per arm,
task and grasp shape: the closes, what they told, and what became of each hold and catch - confirmed, lost, dropped
at which motion and moving which way), ``grasp_catches.tsv`` (one row per hold or catch) and ``grasps_README.txt``,
from our own events and readings only (:meth:`Batch.grasps`; ``--out`` as for ``failures``).

Each attempt of a unit has its folder ``units/<id>/a<n>/``: ``run/`` (the run folder), the episode's record,
``run.out``, ``pid`` and ``rc``.  The batch folder has the same absolute path on every machine; a remote
machine's attempt folder is copied back when the attempt ends.  An attempt without a result file (the
simulator failed, the machine lost it) is tried again, up to ``--attempts`` in all.  A run uses the container
of its GPU (``hexashell-geniesim-gpu<N>``, started when missing: :func:`.sim.ensure`), so the machines need
the image and the assets (``protocol.IMAGE``, ``protocol.ASSETS``).

hosts file: a JSON list of {"name", "ssh" (user@address or an ssh alias; "" for this machine), "ssh_key"
(optional), "code" (the checkout there), "python", "gpus" {index: units at once},
"need_mb" (free GPU memory to start one), "max" (units at once on the machine), "runtime_max" {runtime: units
of that runtime at once on the machine} (optional; e.g. {"libuipc": 1}: the benchmark pins the stream scorer of
every libuipc run to the machine's highest CPU, and two at once starve both), "env" {NAME: VALUE} (e.g.
HEXASHELL_SAM3_URL)}.  A queued unit whose runtime is at its cap waits; the next one in the order may start.  A
unit's own "code" (a checkout at the same path on every machine), when units.json gives one, runs it instead of the
host's: two versions of the skills as two arms of one batch.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import statistics
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

from . import dexterous as D
from . import kinematics, wuji
from . import protocol as P

OK_ENDS = ("sim_exit", "sim_exit_hung")
ROUND_S = 30.0
#: seconds between two starts on one machine (a simulator's start is heavy)
LAUNCH_GAP_S = 90.0
#: a unit started this recently may not hold all its GPU memory yet; it is counted as SIM_MB more
LOADING_S = 420.0
SIM_MB = 9000
#: a unit's cap: a cold start (45 min), the episode (90 min) and the end, with room
UNIT_TIMEOUT_S = 4 * 3600
#: order of the boards in a plan
PRIORITY = {b: k for k, b in enumerate(P.BOARDS)}
#: arms a unit can be planned in: the env its run gets on top of the host's
ARMS = {"sk": {"HEXASHELL_SKILLS": "1"}, "ns": {"HEXASHELL_SKILLS": "0"}}
NO_PROXY = ("HTTPS_PROXY", "HTTP_PROXY", "https_proxy", "http_proxy", "ALL_PROXY", "all_proxy")


def playable(robot: str) -> bool:
    """Whether the bench has robot calls for this robot (:data:`.session.ROBOT_WORDS`)."""
    from .session import ROBOT_WORDS

    return robot in ROBOT_WORDS


def has_note(t: P.Task) -> bool:
    """Whether a card of this task gets any note (:func:`.session.note_names`), i.e. whether the arms differ."""
    from .session import note_names, notes_folder, skill

    folder = notes_folder(t)
    return any(skill(name, folder) is not None for name, _ in note_names(t))


def plan_units(parts, boards=P.BOARDS, robots=None, tasks=None, configs=None, repeats: int = 1, arms=None,
               arms_where_noted: bool = False) -> list[dict]:
    """The units of one part or several: the tasks of ``boards`` (``robots``, ``tasks``: only these robots and
    base tasks; ``configs``: only these configs) on robots the bench plays, one unit per case (our own wok_flip
    and Rubik's cube cases carry their seed and archive); ``repeats``: each unit
    that many times (the k-th repeat's id ends in ``_r<k>``); ``arms``: each unit once per arm (:data:`ARMS`;
    the id ends in ``_<arm>``; ``arms_where_noted``: a task that gets no note once, in the first arm)."""
    parts = (parts,) if isinstance(parts, str) else tuple(parts)
    if repeats > 1 and "test" in parts:
        raise SystemExit("the test episodes are played once each")
    units, skipped = [], Counter()
    for part in parts:
        for config in P.configs(boards, robots):
            t = P.task(config)
            if (tasks and t.task not in tasks) or (configs and config not in configs):
                continue
            if t.runtime not in P.RUNTIMES:
                skipped[f"{t.runtime} runtime"] += 1
                continue
            if not playable(t.robot):
                skipped[f"robot {t.robot}"] += 1
                continue
            unit_arms = arms
            if arms and arms_where_noted and not has_note(t):
                unit_arms = arms[:1]
            for case in P.cases(config, part):
                for k in range(1, repeats + 1):
                    unit = {"id": case.name + (f"_r{k}" if k > 1 else ""), "config": config,
                            "instance": case.instance, "part": part, "board": t.board, "robot": t.robot,
                            "task": t.task, "repeat": k, "runtime": t.runtime,
                            **({"seed": case.seed} if case.seed is not None else {}),
                            **({"archive": case.archive} if case.archive else {})}
                    if not unit_arms:
                        units.append(unit)
                    for arm in unit_arms or ():
                        units.append({**unit, "id": f"{unit['id']}_{arm}", "arm": arm, "env": dict(ARMS[arm])})
    if configs:
        unknown = set(configs) - set(P.TASKS)
        if unknown:
            raise SystemExit(f"not Season II configs: {sorted(unknown)}")
    if skipped:
        print("not planned (configs x parts): " + ", ".join(f"{k} {n}" for k, n in sorted(skipped.items())),
              file=sys.stderr)
    if not units:
        raise SystemExit("no units: nothing matches")
    units.sort(key=lambda u: (PRIORITY[u["board"]], u["repeat"], u["config"], u["instance"], u.get("seed") or 0,
                              u.get("arm", "")))
    return units


def write_json(path: Path, data) -> None:
    tmp = path.with_name(path.name + ".new")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n")
    os.replace(tmp, path)


def _no_proxy_env() -> dict:
    return {k: v for k, v in os.environ.items() if k not in NO_PROXY}


class Host:
    def __init__(self, spec: dict):
        self.update(spec)
        self.last_launch = 0.0
        self.polled = False
        self.gpu_mb: dict[str, tuple[int, int]] = {}  # index -> (used, total)

    def update(self, spec: dict) -> None:
        self.spec = spec
        self.name = spec["name"]
        self.ssh = spec.get("ssh") or ""
        self.code = spec["code"]
        self.python = spec["python"]
        self.gpus = {str(k): int(v) for k, v in spec.get("gpus", {}).items()}
        self.need_mb = int(spec.get("need_mb", 12000))
        self.max = int(spec.get("max", sum(self.gpus.values())))
        self.runtime_max = {str(k): int(v) for k, v in spec.get("runtime_max", {}).items()}
        self.env = dict(spec.get("env", {}))
        control = Path("/tmp") / f"hexashell-robocoliseum-ssh-{os.getuid()}"
        control.mkdir(mode=0o700, exist_ok=True)
        # commands share one master connection, started on its own (a master started by a command whose
        # output is captured would keep that output open while it lives)
        base = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=15", "-o", "ServerAliveInterval=30",
                "-o", f"ControlPath={control}/ssh-%C"]
        if spec.get("ssh_key"):
            base = ["-i", os.path.expanduser(spec["ssh_key"]), "-o", "IdentitiesOnly=yes", *base]
        self.ssh_opts = [*base, "-o", "ControlMaster=no"]
        self.master_opts = [*base, "-o", "ControlMaster=yes", "-o", "ControlPersist=1800"]

    def ensure_master(self) -> None:
        if not self.ssh:
            return
        quiet = dict(stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     env=_no_proxy_env())
        try:
            if subprocess.run(["ssh", *self.ssh_opts, "-O", "check", self.ssh], timeout=20, **quiet).returncode != 0:
                subprocess.run(["ssh", *self.master_opts, "-fN", self.ssh], timeout=60, **quiet)
        except subprocess.TimeoutExpired:
            pass

    def sh(self, script: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        cmd = ["ssh", *self.ssh_opts, self.ssh, "bash -s"] if self.ssh else ["bash", "-s"]
        return subprocess.run(cmd, input=script, capture_output=True, text=True, timeout=timeout,
                              env=_no_proxy_env())

    def launch_script(self, unit: dict, gpu: str, adir: str) -> str:
        env = " ".join(f"{k}={shlex.quote(str(v))}" for k, v in {**self.env, **unit.get("env", {})}.items())
        unset = " ".join(f"-u {k}" for k in ("DISPLAY", "XAUTHORITY", *NO_PROXY))
        inner = (f"env {unset} PYTHONPATH=. {env} timeout {UNIT_TIMEOUT_S} {shlex.quote(self.python)} "
                 f"-m hexashell.benches.robocoliseum.run --config {shlex.quote(unit['config'])} "
                 f"--instance {int(unit['instance'])} --part {shlex.quote(unit['part'])} --gpu {int(gpu)} "
                 + (f"--seed {int(unit['seed'])} " if unit.get("seed") is not None else "") +
                 f"--out {shlex.quote(adir)} --run-dir {shlex.quote(adir + '/run')} "
                 f"> {shlex.quote(adir + '/run.out')} 2>&1; echo $? > {shlex.quote(adir + '/rc')}")
        code = unit.get("code") or self.code
        return (f"set -e\nmkdir -p {shlex.quote(adir)}\ncd {shlex.quote(code)}\n"
                f"setsid nohup bash -c {shlex.quote(inner)} > /dev/null 2>&1 < /dev/null &\n"
                f"echo $! > {shlex.quote(adir + '/pid')}\necho $!\n")

    def poll_script(self, adirs: list[str]) -> str:
        lines = []
        for a in adirs:
            q = shlex.quote(a)
            lines.append(f'if [ -f {q}/rc ]; then echo "R {a} $(cat {q}/rc)"; '
                         f'elif [ -f {q}/pid ] && kill -0 "$(cat {q}/pid)" 2>/dev/null; then echo "A {a}"; '
                         f'else echo "G {a}"; fi')
        lines.append("nvidia-smi --query-gpu=index,memory.used,memory.total --format=csv,noheader,nounits "
                     "| sed 's/^/M /'")
        return "\n".join(lines) + "\n"

    def fetch(self, adir: str) -> bool:
        """Copy a remote attempt folder back (this machine's are in place)."""
        if not self.ssh:
            return True
        Path(adir).mkdir(parents=True, exist_ok=True)
        cmd = ["rsync", "-a", "-e", " ".join(["ssh", *map(shlex.quote, self.ssh_opts)]), f"{self.ssh}:{adir}/",
               f"{adir}/"]
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800, env=_no_proxy_env())
        return r.returncode == 0


# -- the failure table (``failures``): how the episodes that are not a success ended, from our own records only -------
#: the result.json fields it reads: never "verdict" (the benchmark's stages, sub-steps, budget and message), nor
#: "step" and "step_limit" (copied from the verdict); score, progress and dispatches are not needed
OWN_RESULT_FIELDS = ("board", "robot", "task", "config", "instance", "part", "success", "end", "finish", "turns",
                     "seconds", "open_s", "gateway_lost_s", "motions", "link", "settings")
#: the event kinds of the robot's motions (host.MOTIONS); robot.wait() logs one (none in older records)
MOTION_EVENTS = ("goto", "gripper", "hand", "home", "wait", "waist", "drive", "body", "head")
#: how an episode ended (runtime/episode.py's ``end``) in the table's words; a finish is "finish_<status>" (the
#: statuses of the finish tool, else "finish_other")
ENDED = {"episode_over": "benchmark_ended", "turn_limit": "reply_limit", "time_limit": "time_limit",
         "gateway_error": "gateway_error", "no_tool_call": "no_tool_call", "error": "error"}
FINISH_STATUSES = ("no_budget", "stuck", "keep_partial")
#: the summary's columns of ends, in this order (any other end counts in "other_end"); "not_scored": a unit the batch
#: accepted no attempt of (Batch.failures)
END_COLUMNS = ("benchmark_ended", "finish_no_budget", "finish_stuck", "finish_keep_partial", "finish_other",
               "reply_limit", "time_limit", "gateway_error", "not_scored")
#: a native episode ended early when at least this share of its span was left by our own count: PyRUA-Dex's measure
#: of a program that returned with 30% or more of its step budget unused
EARLY_LEFT = 0.30
#: what a robot result prints of the span on a native runtime (hexashell/robot/results.py); the last one printed gives
#: the count when the cells kept none
STEPS_LEFT = re.compile(r"\[(\d+) steps left\]")
#: the runtimes whose hand readings tell neither touching nor holding (motion.RobotDriver.hands_feel: libuipc's cloth
#: tasks, Newton's wok), where no drop can show: an episode there without an own failure event is "sensing_blind",
#: not "silent"
SENSING_BLIND = ("libuipc", "newton")
#: an own failure event in this many of the last recorded motions, or fewer, came near the end (in a dexmanip test
#: run, 40 of 77 Isaac failures the benchmark ended had one in their last 3 motions, 4 of 36 successes)
NEAR_END_MOTIONS = 3
#: characters of a finish summary the table keeps (one line)
SUMMARY_CHARS = 300
FAILURE_COLUMNS = ("unit", "arm", "board", "robot", "task", "config", "instance", "part", "status", "attempt",
                   "runtime", "ended", "ended_during", "motions", "replies_left", "minutes_left", "span_used",
                   "span_end", "hold_rows", "drops", "blocked", "not_executed", "first_own_failure",
                   "first_own_failure_at", "own_failure_last3", "finish_summary", "record")
SUMMARY_COLUMNS = ("episodes", "successes", "failures", *END_COLUMNS, "other_end", "ended_early", "own_failure",
                   "silent", "sensing_blind", "benchmark_ended_last3", "successes_last3", "median_first_own_failure",
                   "median_motions_failures", "median_motions_successes", "median_replies_left",
                   "median_minutes_left", "median_span_used")
FAILURES_README = """\
failures.tsv: one row per episode that is not a success (each ended unit's last attempt, as in episodes.tsv).
failures_summary.tsv: per arm, board, robot and task, then per arm, board and runtime family (robot and task ALL,
runtime isaac or native): counts and medians.

Made by `python -m hexashell.benches.robocoliseum.batch failures` from our own records only: result.json's success,
end, finish, turns, seconds, open_s, gateway_lost_s, motions, link and settings, events.jsonl and cells.jsonl.  It
never reads the benchmark's verdict (stages, sub-steps, budget, message), the stages column of episodes.tsv, the
evaluate_ret files, bench.log or the stage counts of the end texts.

ended, how the episode ended:
- benchmark_ended: the benchmark ended it.  On Isaac this mixes a stage that timed out (it ran out of its steps)
  with an object that left the allowed region: our records cannot tell the two apart, and the motions are only a
  hint.  An own failure event in the last motions before the end (own_failure_last3) points to the second.
  On the native runtimes (libuipc, Newton, MuJoCo) it is the span used up, or the runtime stopping the episode
  early (a joint past its range, a collision, ...): span_used tells an early end from the span's end.
- finish_no_budget, finish_stuck, finish_keep_partial (finish_other: another status): the agent called finish.
- reply_limit, time_limit: the agent used up its replies or its minutes; gateway_error: the model could not be
  reached; no_tool_call: the agent stopped calling tools; error: our side failed.
- not_scored: the batch accepted no attempt of the unit (its status in ctl/state.json is failed, or queued for
  another attempt while the batch runs: the simulator exited, say), whatever its record says - an episode_over there
  is not the benchmark ending it.  Its row leaves first_own_failure, first_own_failure_at and own_failure_last3 empty,
  and failures_summary.tsv counts it in episodes, failures and not_scored only.

failures.tsv, the other columns:
- runtime: isaac, libuipc, newton or mujoco.
- ended_during: the robot call during which the benchmark ended the episode (a motion cut short so has no event of
  its own); empty when it ended between calls or the agent ended it.
- motions: the robot's motions (result.json, the host's count; waits included).
- replies_left, minutes_left: what was left of the agent's replies and minutes (settings max_turns, budget_s) at the
  end; the minutes from the last record line, less the episode's opening and what the gateway's failures took, as
  the episode counts them.
- span_used (native runtimes): the share of the episode's one span of steps (protocol.EPISODE_ROWS) used at the end,
  by our own step count (the cells' step_after; else the last "[N steps left]" a result printed).  On MuJoCo the
  count can trail the runtime's by the chunk that was playing when it ended.
- span_end (native runtimes): ended_early with 30% or more of the span left (PyRUA-Dex's measure of an early
  return), else span_used_up (under 30% left: used up, or nearly).
- hold_rows: one-row holds our link sent because no motion was ready in time (the link's hold_replies; each is a
  dispatch).
- drops: "dropped" events (a hand or gripper lost what it held, as our readings tell).
- blocked, not_executed: robot calls that failed with Blocked or NotExecuted (cells.jsonl).
- first_own_failure: the first own failure event, Blocked (a goto halted short of its target) or Dropped (a drop);
  else silent (none, where our readings could show one) or sensing_blind (none, on a runtime whose hand readings
  tell neither touching nor holding: libuipc's cloth tasks and Newton's wok).
- first_own_failure_at: k/N, its motion among the N motions the events record (robot.wait() logged no event in older
  records, and the motion the end cut short has none).
- own_failure_last3: 1, 2 or 3 when the last own failure event came in the last, second or third last recorded
  motion; no when it did not.
- finish_summary: the agent's finish summary, on one line, clipped.

failures_summary.tsv: episodes, successes, failures; the failures by how they ended (other_end: the rest); of the
scored episodes only (not not_scored): ended_early: native failures with 30% or more of the span left; own_failure,
silent, sensing_blind: the failures by their first own failure event; benchmark_ended_last3: benchmark_ended failures
with an own failure event in their last 3 recorded motions, and successes_last3 the successes with one (to compare);
medians: of the failures, the first own failure's place (k/N), motions (and of the successes,
median_motions_successes), replies_left, minutes_left and span_used.
"""


def own_result(path: Path) -> dict:
    """A result.json's fields of :data:`OWN_RESULT_FIELDS`; the rest (the benchmark's verdict) is dropped as it is
    read."""
    data = json.loads(path.read_text())
    return {k: data.get(k) for k in OWN_RESULT_FIELDS}


def own_rows(path: Path) -> list[dict]:
    """A JSON-lines record (events.jsonl, cells.jsonl) as rows, each without "verdict" (the host's episode_over event
    carries the benchmark's); none when the file is missing.  A line that does not parse is skipped."""
    rows: list[dict] = []
    if not path.exists():
        return rows
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if isinstance(row, dict):
                row.pop("verdict", None)
                rows.append(row)
    return rows


def ended_as(end, finish) -> str:
    """The table's words for how an episode ended (:data:`ENDED`; a finish: "finish_<status>")."""
    if end == "finish":
        status = str((finish or {}).get("status") or "")
        return f"finish_{status}" if status in FINISH_STATUSES else "finish_other"
    return ENDED.get(str(end), str(end or "unknown"))


def motion_failures(events: list[dict]) -> list[str]:
    """Per motion the events record, in order, its own failure event: "Dropped" (a "dropped" event, which is logged
    before the event of the motion it came in, or a goto halted by a drop), "Blocked" (a goto halted short of its
    target), else "".  In older records robot.wait() logged no event, so there waits are not in the list; neither is a
    motion the end cut short; a drop after the last motion event (in such a wait) counts for the last."""
    out: list[str] = []
    lost = False
    for e in events:
        kind = e.get("kind")
        if kind == "dropped":
            lost = True
        elif kind in MOTION_EVENTS:
            halts = e.get("halt")
            halts = halts if isinstance(halts, list) else [halts]
            out.append("Dropped" if lost or "Dropped" in halts else "Blocked" if "Blocked" in halts else "")
            lost = False
    if lost:
        if out:
            out[-1] = "Dropped"
        else:
            out.append("Dropped")
    return out


def _number(v) -> float | None:
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def episode_facts(rec: Path, runtime: str) -> dict:
    """How an episode went by our own records (the record folder ``rec``: result.json's own fields, events.jsonl,
    cells.jsonl), for the failure table: the columns of :data:`FAILURE_COLUMNS` from "ended" on (numbers unformatted,
    None where they do not apply), and "success" and "first_share" (the first own failure's place in the recorded
    motions) for the summary."""
    d = own_result(rec / "result.json")
    events = own_rows(rec / "events.jsonl")
    cells = own_rows(rec / "cells.jsonl")
    settings = d.get("settings") or {}
    turns, max_turns = _number(d.get("turns")), _number(settings.get("max_turns"))
    replies_left = int(max_turns - turns) if turns is not None and max_turns is not None else None
    # the agent's seconds at its last record line, as runtime/episode.py counts them (Episode._agent_seconds)
    budget = _number(settings.get("budget_s"))
    times = [t for t in (_number(r.get("t")) for r in events + cells) if t is not None]
    last_t = max(times) if times else _number(d.get("seconds"))
    minutes_left = None
    if budget is not None and last_t is not None:
        used_s = last_t - (_number(d.get("open_s")) or 0.0) - min(_number(d.get("gateway_lost_s")) or 0.0, budget)
        minutes_left = max(0.0, budget - used_s) / 60.0
    span = P.EPISODE_ROWS.get(runtime)
    span_used = None
    if span:
        steps = [s for s in (_number(c.get("step_after")) for c in cells) if s is not None]
        shown = [int(m.group(1)) for c in cells for key in ("output", "error")
                 for m in STEPS_LEFT.finditer(str(c.get(key) or ""))]
        if steps:
            used = steps[-1]
        elif shown:
            used = span - shown[-1]
        else:  # no step count kept: none used if no motion was made (a finish before any cell ran)
            used = 0.0 if d.get("motions") == 0 else None
        span_used = None if used is None else min(max(used, 0.0), span) / span
    calls = [c for cell in cells for c in cell.get("calls") or [] if isinstance(c, dict)]
    errors = Counter(str(c["error"]).split(":", 1)[0] for c in calls if c.get("error"))
    fails = motion_failures(events)
    first = next((k for k, f in enumerate(fails) if f), None)
    last = next((k for k, f in enumerate(reversed(fails), 1) if f), None)
    summary = " ".join(str((d.get("finish") or {}).get("summary") or "").split())
    if len(summary) > SUMMARY_CHARS:
        summary = summary[:SUMMARY_CHARS - 3] + "..."
    return {
        **{k: d.get(k) for k in ("board", "robot", "task", "config", "instance", "part")},
        "success": bool(d.get("success")),
        "ended": ended_as(d.get("end"), d.get("finish")),
        "ended_during": next((str(e.get("during") or "") for e in events if e.get("kind") == "episode_over"), ""),
        "motions": d.get("motions"),
        "replies_left": replies_left,
        "minutes_left": minutes_left,
        "span_used": span_used,
        "span_end": (None if span_used is None else
                     "ended_early" if span_used <= 1.0 - EARLY_LEFT + 1e-9 else "span_used_up"),
        "hold_rows": (d.get("link") or {}).get("hold_replies"),
        "drops": sum(1 for e in events if e.get("kind") == "dropped"),
        "blocked": errors["Blocked"],
        "not_executed": errors["NotExecuted"],
        "first_own_failure": (fails[first] if first is not None else
                              "sensing_blind" if runtime in SENSING_BLIND else "silent"),
        "first_own_failure_at": f"{first + 1}/{len(fails)}" if first is not None else None,
        "first_share": (first + 1) / len(fails) if first is not None else None,
        "own_failure_last3": str(last) if last is not None and last <= NEAR_END_MOTIONS else "no",
        "finish_summary": summary,
    }


def _median(values, digits: int) -> str:
    vals = [float(v) for v in values if v is not None]
    return f"{statistics.median(vals):.{digits}f}" if vals else ""


def failure_summary(facts: list[dict]) -> dict:
    """The columns of :data:`SUMMARY_COLUMNS` for a group of episodes (:func:`episode_facts`); those after the ends
    of the scored episodes only (not "not_scored": :meth:`Batch.failures`)."""
    ends = Counter(f["ended"] for f in facts if not f["success"])
    scored = [f for f in facts if f["ended"] != "not_scored"]
    fails = [f for f in scored if not f["success"]]
    wins = [f for f in scored if f["success"]]
    firsts = Counter(f["first_own_failure"] for f in fails)
    return {"episodes": len(facts), "successes": sum(1 for f in facts if f["success"]),
            "failures": sum(ends.values()), **{c: ends[c] for c in END_COLUMNS},
            "other_end": sum(n for c, n in ends.items() if c not in END_COLUMNS),
            "ended_early": sum(1 for f in fails if f["span_end"] == "ended_early"),
            "own_failure": firsts["Blocked"] + firsts["Dropped"], "silent": firsts["silent"],
            "sensing_blind": firsts["sensing_blind"],
            "benchmark_ended_last3": sum(1 for f in fails if f["ended"] == "benchmark_ended"
                                         and f["own_failure_last3"] != "no"),
            "successes_last3": sum(1 for f in wins if f["own_failure_last3"] != "no"),
            "median_first_own_failure": _median((f["first_share"] for f in fails), 2),
            "median_motions_failures": _median((f["motions"] for f in fails), 1),
            "median_motions_successes": _median((f["motions"] for f in wins), 1),
            "median_replies_left": _median((f["replies_left"] for f in fails), 1),
            "median_minutes_left": _median((f["minutes_left"] for f in fails), 1),
            "median_span_used": _median((f["span_used"] for f in fails), 2)}


def unit_runtime(unit: dict) -> str:
    """A unit's runtime (units.json; else its config's, empty for a config this season does not have)."""
    if unit.get("runtime"):
        return str(unit["runtime"])
    try:
        return P.task(unit["config"]).runtime
    except P.TaskError:
        return ""


def _text(v, digits: int = 1) -> str:
    """A table cell: empty for None, a float with ``digits`` decimals."""
    if v is None:
        return ""
    if isinstance(v, float):
        return f"{v:.{digits}f}"
    return str(v)


# -- the grasp ledger (``grasps``): how our own hand and gripper judgements fared, from our own records only ---------
#: a five-finger hand's shapes that close on something (:mod:`.wuji`: an opening, and fingers that hold)
GRASP_SHAPES = tuple(name for name, sh in wuji.SHAPES.items() if sh.holders and not sh.fixed)
#: a gripper's opening asked at most this closes it and is judged; a wider one opens it and lets go
#: (motion.RobotDriver.gripper, goto and _grip_asked)
GRIP_CLOSED = 0.05
#: what a close told, in the ledger's words: holding; caught, not yet known to hold (a tips', clamp's or wrap's catch,
#: which a lift confirms); empty; too near to tell (tips' or clamp's closing finger stopped less than
#: dexterous.CLOSER_HOLD_GAP_M from the other face); not a grasp (held apart wider than the shape opens); untold (a
#: runtime whose hand readings tell neither touching nor holding: SENSING_BLIND)
TOLD = ("holding", "caught", "empty", "too_near", "not_a_grasp", "untold")
#: the closes that failed: the same hand's next close in another shape is a switch after a failed close
FAILED = ("empty", "too_near", "not_a_grasp")
#: a tips' or clamp's catch confirmed by a check that reads its fingers (not both hands sharing a load: _together),
#: between the catch and that check: the closing finger closed at least LIFT_CLOSER_RAD further, or the finger that
#: stays put moved at least LIFT_STAY_RAD - a sign of a part that shifted between the fingers on the lift (chosen
#: after looking at dexmanip records, so in-sample).  The driver's own thresholds (dexterous.lift_moved), which now
#: withhold such a confirmation (caught_moved)
LIFT_CLOSER_RAD = D.LIFT_CLOSER_RAD
LIFT_STAY_RAD = D.LIFT_STAY_RAD
#: the motion a hold was lost in, by its hand's end link (states.jsonl): moved less than DROP_STILL_M (m) - it stood (a
#: wait, the other hand's motion) -, else less than DROP_SIDEWAYS_M sideways - up or down -, else sideways (the split
#: used to check the drops after a confirmation)
DROP_STILL_M = 0.01
DROP_SIDEWAYS_M = 0.02
#: a dropped event's readings and the states row of its chunk agree within this (rad; m for a gripper's one value):
#: the event rounds a five-finger hand's to 3 decimals, a gripper's to 4, the states row both to 4
DROP_READ_TOL = {"hand": 0.0015, "gripper": 0.001}
#: the ways a drop's hand moved (:func:`_way`)
WAYS = ("up", "down", "sideways", "still")
GRASP_COLUMNS = ("arm", "board", "robot", "task", "runtime", "shape", "episodes", "closes", *TOLD,
                 "switched_after_fail", "reclosed", "lost_on_lift", "confirmed", "confirmed_both_hands",
                 "caught_released", "caught_at_end", "withheld",
                 "withheld_confirmed", "withheld_confirmed_dropped", "withheld_lost",
                 "holds", "dropped_1st", "dropped_later", "released", "held_at_end",
                 *(f"dropped_{w}" for w in WAYS), *(f"lost_{w}" for w in WAYS), "drops", "drops_at_target",
                 "drops_let_go", "lift_read", "lift_closer", "lift_stay", "lift_shift", "lift_shift_dropped",
                 "drops_without_hold", "code")
CATCH_COLUMNS = ("unit", "arm", "board", "robot", "task", "runtime", "hand", "shape", "kind", "opening", "gap_mm",
                 "fingers_set", "confirmed_at", "confirmed_by", "withheld", "end", "end_at", "dropped_in",
                 "dropped_way", "holder_left_rad", "lift_closer_rad", "lift_stay_rad", "record")
GRASPS_README = f"""\
grasps.tsv: per arm, board, robot, task and runtime, and per grasp shape (a five-finger hand's
{", ".join(GRASP_SHAPES)}; "gripper" for a two-finger gripper): how our own judgements of what a hand holds fared;
then per arm, board and runtime family (robot and task ALL, runtime isaac or native).
grasp_catches.tsv: one row per close that held or caught something, from the close to its end.

Made by `python -m hexashell.benches.robocoliseum.batch grasps` from our own records only: events.jsonl (the motions'
events, dropped, caught_holds and caught_moved), states.jsonl (the readings after each chunk the robot calls sent),
units.json, and of result.json only the board, robot and task.  It never reads the benchmark's verdict (stages,
sub-steps, budget, message), the stages column of episodes.tsv, the evaluate_ret files, bench.log or the stage counts
of the end texts.  It checks our judgements against our own later readings, not against the benchmark's.

What counts:
- a close: hand() (or, in newer records, goto(grip=)) sending a five-finger hand's grasp shape below opening 1
  ({D.OPEN_HAND}), unless the hand opened wider than it was and holds nothing; gripper() (or goto(grip=) in newer
  records) with an opening of {GRIP_CLOSED} or less.  In older records a close made by goto(grip=) left no verdict in
  the events:
  it is not counted, and a drop of what it held is in drops_without_hold; nor is an open made by goto(grip=) seen:
  the hold it ended lasts to the hand's next hand() or gripper() (released) or the end (held_at_end), or takes the
  drop of what a later close by goto(grip=) held (in a test run, 2 of the 61 gripper holds dropped_later read
  the gripper open between the close and the drop).
- a re-close (newer records, where an open by goto(grip=) is seen too): a gripper's close sent while its last
  command was a close (gripper() or goto(grip=) at {GRIP_CLOSED} or less, no open between) - closed again to press,
  push or carry on.  It is no close (closes, what it told): it keeps the hold it finds, as the driver does (its
  catches count it once), and counts in reclosed; a hold it reads lost (holding False) with no dropped event is
  released, as before.  One that reads holding with no hold open is a close (the driver counts a catch there).  In
  older records every such close is a close: the opens between were not seen, so most of them were new grasps (in a
  test run, all 6 that read holding with a hold open came after an open by goto(grip=)).  A five-finger
  hand's close sent again is a close, as before.
- the motions after a close are counted per hand: those that moved it or checked its hold - a goto of that hand (or of
  both), home, wait, waist, drive, body, head, and hand() of the other hand (a goto of the other hand and a gripper's
  open or close check nothing).  Older records log no robot.wait(): a hold lost or confirmed in a wait counts
  at the next logged motion there.

grasps.tsv, the columns:
- episodes: the records of that arm, board, robot, task and runtime.
- closes and what they told: {", ".join(TOLD)}
  (untold: libuipc's cloth tasks and Newton's wok, whose hand readings tell neither).  switched_after_fail: failed
  closes ({", ".join(FAILED)}) that the same hand's next close followed in another shape.  reclosed: a
  gripper's re-closes (see a re-close), in none of those.
- a catch (caught) ends one of: lost_on_lift (dropped before a lift confirmed it: on that lift, or later - carried
  unconfirmed), confirmed (a lift left its fingers stopped: caught_holds; confirmed_both_hands of them by a motion of
  both hands sharing a load, each holding something or with a catch, where the driver reads only a tightened closing
  finger - as its caught_holds event says, in newer records; in older ones by a motion of
  both hands together: goto('both'), home of both, the waist, a drive, the body), caught_released (judged anew by the
  hand's next hand() or goto(grip=) first), caught_at_end (the episode ended first).
- withheld (newer records): catches whose confirmation the driver withheld at least once - the lift that would
  have confirmed it found tips' or clamp's fingers moved (caught_moved: the closing finger closed {LIFT_CLOSER_RAD} rad
  or more further, or tightened, or the one that stays put moved {LIFT_STAY_RAD} rad or more) -; withheld_confirmed: of
  those, confirmed by a later check, and withheld_confirmed_dropped of these, dropped later; withheld_lost: of those,
  lost before a confirmation (in lost_on_lift).
- holds: closes that held at once (holding) and confirmed catches.  Each ends one of: dropped_1st (Dropped at the 1st
  motion after the hold began - the close, or the confirming lift - for a gripper: holding, then Dropped at the next
  motion), dropped_later (at the 2nd or a later one), released (the hand judged anew: opened, closed again - not a
  gripper's re-close that reads it held -, another shape), held_at_end.
- dropped_up, dropped_down, dropped_sideways, dropped_still: the holds dropped (dropped_1st + dropped_later) by how the
  hand's end link moved over the chunk the drop was read after: less than {100 * DROP_STILL_M:.0f} cm (still: a wait,
  the other hand's motion), else less than {100 * DROP_SIDEWAYS_M:.0f} cm sideways (up, down), else sideways; the rest
  could not be placed in states.jsonl.  lost_up, lost_down, lost_sideways, lost_still: the catches lost_on_lift so.
- drops: lost_on_lift + dropped_1st + dropped_later; drops_at_target, drops_let_go: of those with the readings (a
  five-finger hand's), the holding finger nearest its target was within {D.TOUCH_RAD} rad of it (TOUCH_RAD: it closed
  fully), or within {D.LET_GO_RAD} (LET_GO_RAD: it let go); the target is the catch's readings less the joint errors
  its hand event logged.
- lift_read: catches confirmed other than in confirmed_both_hands (above) with the readings at the catch and at the
  check that confirmed it (tips and clamp); lift_closer: the closing finger closed {LIFT_CLOSER_RAD} rad or more
  further between the two; lift_stay: the finger that stays put moved {LIFT_STAY_RAD} rad or more; lift_shift: either
  (a sign of a part that shifted between the fingers, thresholds chosen in-sample: the driver's own);
  lift_shift_dropped: of lift_shift, those dropped later.  A catch withheld first reads its change over all its
  lifts: in newer records the driver withholds the confirmation while the fingers move, so there lift_shift counts
  catches withheld and confirmed later (withheld_confirmed), measured as before.
- drops_without_hold: dropped events of a hand without a hold or catch counted here: a close the events do not show
  (goto(grip=) in older records, see a close), or, in older records, a hand event that read holding at opening 1 (no
  close: a change of shape could read so).
- code: the code tree the arm ran (units.json), "mixed" for several.

grasp_catches.tsv, the columns: hand (left, right); kind (held at once, caught); opening and gap_mm (as the close's
event logged them); fingers_set (set on their own); confirmed_at, end_at: the motion of the confirmation and of the
end, counted from the close; confirmed_by: the motion that confirmed it (goto, both, home, wait, ...); withheld: a
catch's checks that withheld its confirmation (caught_moved); end: lost_on_lift, dropped, released, at_end;
dropped_in: the motion it was dropped in (unlogged: a chunk without an event, a wait in older records); dropped_way:
still, up, down, sideways; holder_left_rad: the holding finger nearest its target at the drop, how far from it;
lift_closer_rad, lift_stay_rad: between the catch and the check that confirmed it, how much further the closing
finger closed and how far the finger that stays put moved.

Readings: the motions' events in newer records carry `sent`, the key of their states.jsonl row.  Older events are
paired with the rows by their chunks' lengths, in order (chunks without an event - a wait, a hold for a picture -
lie between), and a pairing is used only where it is forced: where the earliest and the latest pairing of the event
agree.  A dropped event read after a chunk without an event is placed by its readings.  Where nothing places a row, the
columns that need it stay empty.
"""


def _steps(e: dict) -> int:
    v = e.get("steps")
    return int(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else 0


def state_rows(events: list[dict], states: list[dict]) -> dict[int, int]:
    """Per motion event that sent rows (its index in ``events``), the index of its row in ``states`` (states.jsonl:
    one row per chunk the robot calls sent, after it).  Events that carry ``sent`` (newer records) are paired on it.
    Older ones are paired by their chunk's length, in order - chunks without an event (robot.wait()'s in older
    records, a hold for a picture) lie between - and kept only where the pairing is forced: where the earliest and
    the latest placement of the event agree, as every placement that keeps the order and the lengths then does."""
    motions = [(i, e) for i, e in enumerate(events) if e.get("kind") in MOTION_EVENTS and _steps(e) > 0]
    if motions and all("sent" in e for _, e in motions):
        at = {s.get("sent"): j for j, s in enumerate(states)}
        return {i: at[e["sent"]] for i, e in motions if e["sent"] in at}
    lengths = [s.get("rows") for s in states]
    first: list[int] = []
    j = 0
    for _, e in motions:
        while j < len(lengths) and lengths[j] != _steps(e):
            j += 1
        if j == len(lengths):
            break  # the rest have no row (a record cut short)
        first.append(j)
        j += 1
    last: list[int | None] = [None] * len(first)
    j = len(lengths) - 1
    for k in range(len(first) - 1, -1, -1):
        while j >= 0 and lengths[j] != _steps(motions[k][1]):
            j -= 1
        if j < 0:
            break
        last[k] = j
        j -= 1
    return {motions[k][0]: first[k] for k in range(len(first)) if last[k] == first[k]}


def _effector(state: dict | None, side: str) -> list[float] | None:
    """A hand's readings in a states.jsonl row: a five-finger hand's 20 joints, a gripper's one value."""
    eff = (state or {}).get("effectors")
    if not isinstance(eff, list) or not eff or len(eff) % 2:
        return None
    m = len(eff) // 2
    k = kinematics.ARMS.index(side)
    return [float(v) for v in eff[m * k:m * k + m]]


def _way(states: list[dict], k: int | None, side: str) -> str | None:
    """How a hand's end link moved over the chunk of the states row ``k`` (from the row before): still, up, down or
    sideways (:data:`DROP_STILL_M`, :data:`DROP_SIDEWAYS_M`); None without the rows."""
    if k is None or k < 1:
        return None
    ends = [(states[x].get(f"{side}_end") or []) for x in (k - 1, k)]
    if any(not isinstance(v, list) or len(v) != 3 for v in ends):
        return None
    d = [float(b) - float(a) for a, b in zip(*ends)]
    if math.sqrt(sum(v * v for v in d)) < DROP_STILL_M:
        return "still"
    if math.hypot(d[0], d[1]) < DROP_SIDEWAYS_M:
        return "up" if d[2] > 0 else "down"
    return "sideways"


def _checked(e: dict) -> tuple[str, ...]:
    """The hands a motion moved or whose hold it checked (motion.RobotDriver): a goto its hand (both: each), home the
    hands it sent home, hand() the other hand, wait, waist, drive, body and head every hand, a gripper's open or close
    none."""
    kind, arm = e.get("kind"), e.get("arm")
    if kind == "goto":
        return tuple(kinematics.ARMS) if arm == "both" else (str(arm),)
    if kind == "home":
        return tuple(str(a) for a in e.get("arms") or kinematics.ARMS)
    if kind == "hand":
        return tuple(a for a in kinematics.ARMS if a != arm)
    if kind == "gripper":
        return ()
    return tuple(kinematics.ARMS)


def _motion_name(e: dict | None) -> str:
    if e is None:
        return "unlogged"
    return "both" if e.get("kind") == "goto" and e.get("arm") == "both" else str(e.get("kind"))


def _together(e: dict | None) -> bool:
    """Whether a motion moved both hands at once: goto('both'), home of both, the waist, a drive, the body.  The
    driver's hold check once skipped dexterous.lift_moved on every such motion (motion.RobotDriver._slipped's
    ``together``: the finger that stays put moves while the hands share a load); now only where both hands share a
    load, each holding something or with a catch (RobotDriver._shared_load), which its caught_holds event says
    (``together``).  Where the event does not (older records) the ledger splits by the motion, as the driver did
    then."""
    if e is None:
        return False
    kind = e.get("kind")
    if kind == "goto":
        return e.get("arm") == "both"
    if kind == "home":
        return len(e.get("arms") or kinematics.ARMS) > 1
    return kind in ("waist", "drive", "body")


def _told(e: dict, shape: str) -> str:
    """What a five-finger hand's close told (:data:`TOLD` but untold), from its event (hand(), or a goto that judged
    the hand anew); "opened": it opened wider than it was and holds nothing - no close."""
    if e.get("apart_mm") is not None:
        return "not_a_grasp"
    if e.get("holding") is True:
        return "holding"
    if e.get("unsure"):
        return "caught"
    if e.get("holding") is False:
        closer = wuji.SHAPES[shape].closer
        gap = e.get("gap_mm")
        if (closer and closer in (e.get("touching") or ()) and isinstance(gap, (int, float))
                and gap < 1000 * D.CLOSER_HOLD_GAP_M):
            return "too_near"
        return "empty"
    return "opened"


def grasp_walk(events: list[dict], states: list[dict], runtime: str) -> tuple[list[dict], list[dict], list[dict]]:
    """A record's closes, holds and drops, from its events (events.jsonl) and readings (states.jsonl): (closes, lives,
    strays), each in order.

    closes: per close (see :data:`GRASPS_README`), its hand, shape, opening, what it told (:data:`TOLD`) and whether
    the same hand's next close took another shape after it failed (``switched``); and a gripper's re-closes (newer
    records), with ``reclosed`` True and nothing told, which :func:`grasp_counts` counts apart.
    lives: per close that held or caught something, what became of it - confirmed by a lift (a catch, after the checks
    that withheld that, if any: caught_moved), lost, released when the hand was judged anew, or held at the end - with
    the motions counted per hand (:func:`_checked`), and where the readings place them, the drop's way and the holding
    finger's distance to its target, and the change of the closing finger and of the one that stays put between the
    catch and the check that confirmed it.
    strays: dropped events of a hand without a hold or catch counted here (drops_without_hold in
    :data:`GRASPS_README`)."""
    at = state_rows(events, states)
    by_sent = {s.get("sent"): j for j, s in enumerate(states) if s.get("sent") is not None}
    # a newer record (its motions' events carry ``sent``) logs a gripper's opens by goto(grip=) as well: there a
    # close sent while the gripper's last command was a close is seen as such, a re-close (not a release and a new
    # close: the driver's catches count the hold once)
    motions = [e for e in events if e.get("kind") in MOTION_EVENTS and _steps(e) > 0]
    recent = bool(motions) and all("sent" in e for e in motions)
    shut = {side: False for side in kinematics.ARMS}  # a gripper's last command was a close
    untold = runtime in SENSING_BLIND
    closes: list[dict] = []
    lives: list[dict] = []
    strays: list[dict] = []
    shape = {side: wuji.START_SHAPE for side in kinematics.ARMS}
    opening: dict[str, float | None] = {side: None for side in kinematics.ARMS}
    life: dict[str, dict] = {}
    last: dict[str, dict] = {}
    pending: list[dict] = []
    before: int | None = -1  # the states row of the motion before (None: not placed)

    def placed_drop(c: dict, e: dict | None, j: int | None) -> tuple[int | None, bool]:
        """The states row a dropped event was read after, and whether that chunk had no event (a wait in an older
        record): by ``sent``; else the row of the motion it was put down to, if its readings are the drop's, or of a
        chunk without an event between that motion and the one before whose readings are."""
        if "sent" in c:
            k = by_sent.get(c["sent"])
            return k, e is None or e.get("sent") != c["sent"]
        reading = c.get("reading")
        want = reading if isinstance(reading, list) else [reading] if isinstance(reading, (int, float)) else None
        tol = DROP_READ_TOL["hand" if isinstance(reading, list) else "gripper"]
        side = str(c.get("arm"))

        def same(k: int) -> bool:
            got = _effector(states[k], side)
            return (want is not None and got is not None and len(got) == len(want)
                    and max(abs(a - float(b)) for a, b in zip(got, want)) < tol)

        if j is not None and same(j):
            return j, False
        if j is not None and before is not None:
            for k in range(j - 1, before, -1):
                if same(k):
                    return k, True
        return None, False

    def lift(L: dict, k: int | None) -> None:
        """A tips' or clamp's closing finger's and the one that stays put's change between the catch and the check
        that confirmed it (rad: :func:`.dexterous.finger_changes`, as the driver's check reads them) - over all its
        lifts, where some withheld it."""
        sh = wuji.SHAPES.get(L["shape"])
        if sh is None or not sh.closer or k is None or L["row"] is None or not isinstance(L["error"], list):
            return
        r0, r1 = _effector(states[L["row"]], L["hand"]), _effector(states[k], L["hand"])
        if r0 is None or r1 is None or not len(r0) == len(r1) == len(L["error"]) == 4 * len(wuji.FINGERS):
            return
        t = [a - float(b) for a, b in zip(r0, L["error"])]
        L["lift_closer"], stay = D.finger_changes(sh, t, r0, r1)
        L["lift_stay"] = abs(stay)

    def resolve(c: dict, e: dict | None, j: int | None, sides: tuple) -> None:
        """A hold check's event (dropped, caught_holds, caught_moved), put down to the motion ``e`` (None: after the
        last one)."""
        side = str(c.get("arm"))
        L = life.get(side)
        if L is not None and side not in sides:
            L["motions"] += 1  # it came in a motion without an event (robot.wait() in an older record)
        if c.get("kind") == "caught_moved":
            # the lift that would have confirmed the catch found its fingers moved: still not known to hold
            if L is not None and L["kind"] == "caught" and L["confirmed_at"] is None:
                L["withheld"] += 1
            return
        if c.get("kind") == "caught_holds":
            if L is not None and L["kind"] == "caught" and L["confirmed_at"] is None:
                L["confirmed_at"], L["confirmed_by"] = L["motions"], _motion_name(e if side in sides else None)
                # as the driver checked it (the event's together, in newer records), else by the
                # motion (:func:`_together`)
                L["together"] = bool(c["together"]) if "together" in c else side in sides and _together(e)
                lift(L, by_sent.get(c["sent"]) if "sent" in c else j if side in sides else None)
            return
        if L is None:
            strays.append({"hand": side, "shape": str(c.get("hand") or "gripper")})
            return
        k, unlogged = placed_drop(c, e, j)
        L["end"] = "lost_on_lift" if L["kind"] == "caught" and L["confirmed_at"] is None else "dropped"
        L["end_at"], L["dropped_in"] = L["motions"], "unlogged" if unlogged else _motion_name(e)
        L["dropped_way"] = _way(states, k, side)
        reading = c.get("reading")
        if isinstance(reading, list) and L["row"] is not None and isinstance(L["error"], list):
            r0 = _effector(states[L["row"]], side)
            if r0 is not None and len(r0) == len(L["error"]) == len(reading):
                t = [a - float(b) for a, b in zip(r0, L["error"])]
                holders = [f for f in (c.get("holders") or ()) if f in wuji.FIRST]
                if holders:
                    L["holder_left"] = min(max(abs(t[x] - float(reading[x])) for x in range(wuji.FIRST[f],
                                                                                          wuji.FIRST[f] + 4))
                                           for f in holders)
        lives.append(life.pop(side))

    def judged(side: str, e: dict, j: int | None) -> None:
        """The hand judged anew (hand(), a gripper's open or close, goto(grip=) in newer records): what it held ends; a
        close starts what it holds or caught.  A gripper's re-close (newer records: closed again, its last command a
        close)
        keeps what it holds, unless it reads it lost; it is listed with ``reclosed`` and counted in no close."""
        gripper = e.get("kind") == "gripper" or (e.get("kind") == "goto" and "judged" not in e)
        if gripper:
            g = e.get("goal", e.get("grip"))
            closing = isinstance(g, (int, float)) and g <= GRIP_CLOSED
            holds = e.get("holding") is True
            if closing and recent and shut[side] and (side in life or not holds):
                closes.append({"hand": side, "shape": "gripper", "opening": float(g), "told": None, "switched": False,
                               "reclosed": True})
                if side in life and not holds:
                    L = life.pop(side)
                    L["end"], L["end_at"] = "released", L["motions"]
                    lives.append(L)
                return
            shut[side] = closing
        L = life.pop(side, None)
        if L is not None:
            L["end"], L["end_at"] = "released", L["motions"]
            lives.append(L)
        if gripper:
            if not closing:
                return
            name, g, told = "gripper", float(g), "holding" if holds else "empty"
        else:
            name = str(e.get("shape") or shape[side])
            g = e.get("opening", e.get("grip"))
            was_shape, was = shape[side], opening[side]
            shape[side], opening[side] = name, (float(g) if isinstance(g, (int, float)) else None)
            if name not in GRASP_SHAPES or not isinstance(g, (int, float)) or g >= D.OPEN_HAND:
                return
            if untold:
                # the readings tell nothing: a close is an opening below the one the shape had
                if name == was_shape and was is not None and g >= was - 1e-3:
                    return
                told = "untold"
            else:
                told = _told(e, name)
                if told == "opened":
                    return
        close = {"hand": side, "shape": name, "opening": g, "told": told, "switched": False}
        prev = last.get(side)
        if prev is not None and prev["told"] in FAILED and prev["shape"] != name:
            prev["switched"] = True
        last[side] = close
        closes.append(close)
        if told in ("holding", "caught"):
            life[side] = {"hand": side, "shape": name, "kind": "held" if told == "holding" else "caught",
                          "opening": g, "gap_mm": e.get("gap_mm"), "fingers": list(e.get("fingers") or ()),
                          "error": e.get("error"), "row": j, "motions": 0, "confirmed_at": None,
                          "confirmed_by": None, "together": False, "withheld": 0, "end": None, "end_at": None,
                          "dropped_in": None, "dropped_way": None, "holder_left": None, "lift_closer": None,
                          "lift_stay": None}

    for i, e in enumerate(events):
        kind = e.get("kind")
        if kind in ("dropped", "caught_holds", "caught_moved"):
            pending.append(e)
            continue
        if kind not in MOTION_EVENTS or _steps(e) <= 0:
            continue
        j = at.get(i)
        sides = _checked(e)
        for side, L in life.items():
            if side in sides:
                L["motions"] += 1
        for c in pending:
            resolve(c, e, j, sides)
        pending = []
        side = str(e.get("arm"))
        # a goto with grip= (newer records): a gripper's is judged anew; a five-finger hand's where it says so
        if kind in ("hand", "gripper") or (kind == "goto" and "grip" in e and side in kinematics.ARMS
                                           and e.get("judged", True)):
            judged(side, e, j)
        before = j
    for c in pending:
        resolve(c, None, None, ())
    for L in life.values():
        L["end"], L["end_at"] = "at_end", L["motions"]
        lives.append(L)
    return closes, lives, strays


def grasp_counts(closes: list[dict], lives: list[dict], strays: list[dict]) -> Counter:
    """The counts of :data:`GRASP_COLUMNS` of a group's closes, lives and strays (:func:`grasp_walk`)."""
    n: Counter = Counter()
    for c in closes:
        if c.get("reclosed"):
            n["reclosed"] += 1  # a gripper's re-close: no close (GRASPS_README)
            continue
        n["closes"] += 1
        n[c["told"]] += 1
        n["switched_after_fail"] += c["switched"]
    for L in lives:
        end, confirmed = L["end"], L["confirmed_at"] is not None
        if L["kind"] == "caught" and not confirmed:
            n[{"lost_on_lift": "lost_on_lift", "released": "caught_released", "at_end": "caught_at_end"}[end]] += 1
            if end == "lost_on_lift" and L["dropped_way"]:
                n[f"lost_{L['dropped_way']}"] += 1
        if confirmed:
            n["confirmed"] += 1
            n["confirmed_both_hands"] += L["together"]
        if L["withheld"]:
            n["withheld"] += 1
            n["withheld_confirmed"] += confirmed
            n["withheld_confirmed_dropped"] += confirmed and end == "dropped"
            n["withheld_lost"] += end == "lost_on_lift"
        if L["kind"] == "held" or confirmed:
            n["holds"] += 1
            if end == "dropped":
                n["dropped_1st" if L["end_at"] - (L["confirmed_at"] or 0) <= 1 else "dropped_later"] += 1
                if L["dropped_way"]:
                    n[f"dropped_{L['dropped_way']}"] += 1
            else:
                n["released" if end == "released" else "held_at_end"] += 1
        if confirmed and not L["together"] and L["lift_closer"] is not None:
            closer, stay = L["lift_closer"] >= LIFT_CLOSER_RAD, L["lift_stay"] >= LIFT_STAY_RAD
            n["lift_read"] += 1
            n["lift_closer"] += closer
            n["lift_stay"] += stay
            n["lift_shift"] += closer or stay
            n["lift_shift_dropped"] += (closer or stay) and end == "dropped"
        if end in ("lost_on_lift", "dropped"):
            n["drops"] += 1
            left = L["holder_left"]
            if left is not None:
                n["drops_at_target"] += left <= D.TOUCH_RAD
                n["drops_let_go"] += D.TOUCH_RAD < left <= D.LET_GO_RAD
    n["drops_without_hold"] += len(strays)
    return n


class Batch:
    def __init__(self, root: Path):
        self.root = Path(os.path.abspath(root))  # not resolved: the same path names it on every machine
        # ctl/ is made where it is written (save, log), not here: status, report, failures and grasps only read the
        # batch folder (else they would make it in a folder that had none)
        self.ctl = self.root / "ctl"
        self.units = {u["id"]: u for u in json.loads((self.root / "units.json").read_text())}
        self.order = list(self.units)
        path = self.ctl / "state.json"
        self.played = path.exists()  # run has played it (it is the only writer of state.json)
        self.state: dict[str, dict] = json.loads(path.read_text()) if self.played else {}
        for uid in self.order:
            self.state.setdefault(uid, {"status": "queued", "attempts": []})

    def save(self) -> None:
        self.ctl.mkdir(parents=True, exist_ok=True)
        write_json(self.ctl / "state.json", self.state)

    def log(self, text: str) -> None:
        line = f"{time.strftime('%m-%d %H:%M:%S')} {text}"
        self.ctl.mkdir(parents=True, exist_ok=True)
        with open(self.ctl / "ctl.log", "a", encoding="utf-8") as f:
            f.write(line + "\n")
        print(line, flush=True)

    def adir(self, uid: str, n: int) -> str:
        return str(self.root / "units" / uid / f"a{n}")

    def judge(self, uid: str, attempt: dict, rc: int | None) -> tuple[bool, str]:
        """An attempt counts when the benchmark ended on its own and wrote its result file, and our episode
        ended with a result (its score is the benchmark's, whatever it is)."""
        run = Path(self.adir(uid, attempt["n"])) / "run" / "run.json"
        if not run.exists():
            return False, f"rc {rc}, no run.json"
        data = json.loads(run.read_text())
        played = data.get("results") or []
        # a result file can hold no score: a cloth_hanger run went to its end, its scorer was stopped while
        # it still caught up, and the file the benchmark left had no details (run.json from before scored_files
        # was written: the result files count)
        scored = data.get("scored_files", data.get("result_files")) or []
        if data.get("end") not in OK_ENDS or not scored or not played:
            return False, (f"rc {rc}, end {data.get('end')}, result files {len(data.get('result_files') or [])}, "
                           f"scored {len(scored)}, episodes {len(played)}")
        first = played[0]
        if first.get("valid") is False:
            return False, f"the benchmark marked the episode invalid (score {first.get('score')})"
        if first.get("valid") is None and first.get("score") is None:
            return False, "no verdict for the episode"
        return True, f"score {first.get('score')} progress {first.get('progress')} dispatches {first.get('dispatches')}"

    def finish(self, host: Host, uid: str, rc: int | None, attempts_max: int) -> None:
        st = self.state[uid]
        attempt = st["attempts"][-1]
        adir = self.adir(uid, attempt["n"])
        fetched = host.fetch(adir)
        ok, why = self.judge(uid, attempt, rc)
        attempt.update(t1=round(time.time(), 1), rc=rc, ok=ok, why=why, fetched=fetched)
        if ok:
            st["status"] = "done"
        elif len(st["attempts"]) < attempts_max:
            st["status"] = "queued"
        else:
            st["status"] = "failed"
        self.save()
        self.log(f"{'done' if ok else 'FAIL'} {uid} a{attempt['n']} on {host.name}:{attempt['gpu']} ({why})"
                 f"{'' if fetched else ' [copy back failed]'} -> {st['status']}")

    def running_on(self, host: str) -> list[str]:
        return [uid for uid in self.order if self.state[uid]["status"] == "running"
                and self.state[uid]["attempts"][-1]["host"] == host]

    def next_queued(self, host: Host, running: list[str]) -> str | None:
        """The first queued unit, in the order, whose runtime is not at its cap on this machine (``runtime_max``)."""
        busy = Counter(self.units[u].get("runtime") for u in running)
        for uid in self.order:
            if self.state[uid]["status"] != "queued":
                continue
            runtime = self.units[uid].get("runtime")
            cap = host.runtime_max.get(runtime) if runtime is not None else None
            if cap is None or busy[runtime] < cap:
                return uid
        return None

    def run(self, hosts_path: Path, attempts_max: int) -> int:
        hosts: dict[str, Host] = {}
        noted: set[str] = set()
        self.log(f"start: {len(self.order)} units, hosts from {hosts_path}")
        while True:
            specs = json.loads(hosts_path.read_text())
            for spec in specs:
                if spec["name"] in hosts:
                    hosts[spec["name"]].update(spec)
                else:
                    hosts[spec["name"]] = Host(spec)
            for uid in self.order:  # units running on a machine no longer listed stay polled through it
                st = self.state[uid]
                if st["status"] == "running" and st["attempts"][-1]["host"] not in hosts and uid not in noted:
                    noted.add(uid)
                    self.log(f"note: {uid} runs on {st['attempts'][-1]['host']}, not in the hosts file")
            now = time.time()
            for host in hosts.values():
                host.ensure_master()
                running = self.running_on(host.name)
                try:
                    r = host.sh(host.poll_script([self.adir(u, self.state[u]["attempts"][-1]["n"]) for u in running]))
                except subprocess.TimeoutExpired:
                    host.polled = False
                    self.log(f"poll {host.name}: timed out")
                    continue
                if r.returncode != 0:
                    host.polled = False
                    self.log(f"poll {host.name}: rc {r.returncode} {r.stderr.strip()[:200]}")
                    continue
                host.polled = True
                host.gpu_mb = {}
                for line in r.stdout.splitlines():
                    parts = line.split()
                    if not parts:
                        continue
                    if parts[0] == "M" and len(parts) >= 4:
                        idx, used, total = (p.strip(",") for p in parts[1:4])
                        host.gpu_mb[idx] = (int(used), int(total))
                    elif parts[0] in ("R", "G") and len(parts) >= 2:
                        uid = Path(parts[1]).parent.name
                        rc = int(parts[2]) if parts[0] == "R" and len(parts) >= 3 and parts[2].lstrip("-").isdigit() else None
                        if uid in self.state and self.state[uid]["status"] == "running":
                            self.finish(host, uid, rc, attempts_max)
            stop = (self.ctl / "STOP").exists()
            if not stop:
                for host in hosts.values():
                    self.maybe_launch(host, now)
            left = [u for u in self.order if self.state[u]["status"] in ("queued", "running")]
            if not left or (stop and not any(self.state[u]["status"] == "running" for u in self.order)):
                self.log("all units ended" if not left else "stopped (ctl/STOP), nothing running")
                return 0
            time.sleep(ROUND_S)

    def maybe_launch(self, host: Host, now: float) -> None:
        if not host.polled or now - host.last_launch < LAUNCH_GAP_S:
            return
        running = self.running_on(host.name)
        if len(running) >= host.max:
            return
        uid = self.next_queued(host, running)
        if uid is None:
            return
        best, best_free = None, None
        for gpu, cap in host.gpus.items():
            if gpu not in host.gpu_mb:
                continue
            ours = [u for u in running if self.state[u]["attempts"][-1]["gpu"] == gpu]
            if len(ours) >= cap:
                continue
            loading = sum(1 for u in ours if now - self.state[u]["attempts"][-1]["t0"] < LOADING_S)
            used, total = host.gpu_mb[gpu]
            free = total - used - loading * SIM_MB
            if free >= host.need_mb and (best_free is None or free > best_free):
                best, best_free = gpu, free
        if best is None:
            return
        st = self.state[uid]
        n = len(st["attempts"]) + 1
        adir = self.adir(uid, n)
        try:
            r = host.sh(host.launch_script(self.units[uid], best, adir))
        except subprocess.TimeoutExpired:
            self.log(f"launch {uid} on {host.name}: timed out")
            return
        host.last_launch = now
        if r.returncode != 0 or not r.stdout.strip().isdigit():
            self.log(f"launch {uid} on {host.name}:{best} failed: rc {r.returncode} {r.stderr.strip()[:200]}")
            return
        st["attempts"].append({"n": n, "host": host.name, "gpu": best, "pid": int(r.stdout.strip()),
                               "t0": round(now, 1)})
        st["status"] = "running"
        self.save()
        self.log(f"start {uid} a{n} on {host.name}:{best} (free {best_free} MiB, "
                 f"{len(running) + 1} running there)")

    def status(self) -> str:
        def group(u):  # the board and robot, and the arm when the batch has arms
            unit = self.units[u]
            return f"{unit['board']} {unit['robot']}" + (f" {unit['arm']}" if unit.get("arm") else "")

        c = Counter((group(u), self.state[u]["status"]) for u in self.order)
        groups = sorted({g for g, _ in c}, key=lambda g: (PRIORITY[g.split()[0]], g))
        out = []
        for g in groups:
            out.append(f"{g:24s} " + " ".join(f"{s} {c[(g, s)]}" for s in ("done", "running", "queued", "failed")
                                                if c[(g, s)]))
        hosts = Counter(self.state[u]["attempts"][-1]["host"] for u in self.order
                        if self.state[u]["status"] == "running")
        out.append("running: " + ", ".join(f"{h} {n}" for h, n in sorted(hosts.items())))
        return "\n".join(out)

    def _unplayed(self) -> None:
        """Say so (stderr) where ``run`` has not played the batch: without ctl/state.json no unit has ended, and
        tables of the ended units are empty."""
        if not self.played:
            print(f"{self.ctl / 'state.json'} is missing: `batch.py run` has not played this batch, so no unit has "
                  "ended and the tables are empty", file=sys.stderr)

    def records(self):
        """The records of each ended unit's last attempt, in the order of the units: (unit id, its state, the
        attempt, a record folder with a result.json) - what ``report`` and ``failures`` read."""
        for uid in self.order:
            st = self.state[uid]
            if not st["attempts"] or st["status"] == "running":
                continue
            a = st["attempts"][-1]
            # a record is <config>[_<variant>]_i<NN>_e<k>-<time>: the native rubik and wok units name a variant
            for rec in sorted(Path(self.adir(uid, a["n"])).glob(f"{self.units[uid]['config']}_*")):
                if (rec / "result.json").exists():
                    yield uid, st, a, rec

    def report(self) -> Path:
        """``episodes.tsv``: one row per ended unit's last attempt (from its record's result.json), and
        ``summary.tsv``: per board, robot and task (and arm), episodes, successes, mean score and progress."""
        cols = ["unit", "arm", "board", "robot", "task", "config", "instance", "part", "status", "attempt", "success",
                "score", "progress", "valid", "dispatches", "stages", "end", "turns", "seconds", "prompt_tokens",
                "errors", "record"]
        rows, per = ["\t".join(cols)], {}
        for uid, st, a, rec in self.records():
            d = json.loads((rec / "result.json").read_text())
            v = d.get("verdict") or {}
            stages = " ".join(f"{x.get('name')}:{x.get('score')}/{x.get('count')}of{x.get('baseline')}"
                              for x in v.get("stages") or [])
            arm = self.units[uid].get("arm", "")
            row = [uid, arm, d.get("board"), d.get("robot"), d.get("task"), d.get("config"), d.get("instance"),
                   d.get("part"), st["status"], a["n"], d.get("success"), d.get("score"), d.get("progress"),
                   d.get("valid"), d.get("dispatches"), stages, d.get("end"), d.get("turns"), d.get("seconds"),
                   (d.get("tokens") or {}).get("prompt"), len(d.get("errors") or []), rec.name]
            rows.append("\t".join("" if x is None else str(x) for x in row))
            key = (arm, d.get("board"), d.get("robot"), d.get("task"))
            n, ok, score, prog = per.get(key, (0, 0, 0.0, 0.0))
            per[key] = (n + 1, ok + bool(d.get("success")), score + float(d.get("score") or 0.0),
                        prog + float(d.get("progress") or 0.0))
        path = self.root / "episodes.tsv"
        path.write_text("\n".join(rows) + "\n")
        arms = sorted({k[0] for k in per})
        lead = "arm\t" if arms not in ([], [""]) else ""
        lines = [lead + "board\trobot\ttask\tepisodes\tsuccesses\tmean_score\tmean_progress"]

        def line(arm, board, robot, task, n, ok, score, prog):
            lines.append((f"{arm}\t" if lead else "") + f"{board}\t{robot}\t{task}\t{n}\t{ok}\t{score / n:.3f}\t"
                         f"{prog / n:.3f}")

        for (arm, board, robot, task), vals in sorted(per.items(), key=lambda kv: (
                PRIORITY.get(kv[0][1], 9), kv[0][2], kv[0][3], kv[0][0])):
            line(arm, board, robot, task, *vals)
        for arm in arms:
            for board in sorted({k[1] for k in per if k[0] == arm}, key=lambda b: PRIORITY.get(b, 9)):
                vals = [v for k, v in per.items() if k[0] == arm and k[1] == board]
                line(arm, board, "ALL", "ALL", *(sum(v[i] for v in vals) for i in range(4)))
        (self.root / "summary.tsv").write_text("\n".join(lines) + "\n")
        return path

    def failures(self, out: Path | None = None) -> Path:
        """``failures.tsv``: one row per episode that is not a success, of the records ``report`` reads (each ended
        unit's last attempt), from our own records only (:func:`episode_facts`, :data:`FAILURE_COLUMNS`);
        ``failures_summary.tsv``: per arm, board, robot and task, then per arm, board and runtime family (isaac,
        native), :data:`SUMMARY_COLUMNS` (:func:`failure_summary`); ``failures_README.txt`` says what the columns
        are (:data:`FAILURES_README`).  ``out``: the folder for them (default: the batch folder).  A unit the batch
        accepted no attempt of (its status not done) ended "not_scored", whatever its record says (else the
        simulator's exit would read as episode_over, with no motion - "benchmark_ended", "silent")."""
        self._unplayed()
        out = self.root if out is None else Path(out)
        out.mkdir(parents=True, exist_ok=True)
        rows, groups = ["\t".join(FAILURE_COLUMNS)], {}
        digits = {"span_used": 2}  # the other numbers with one decimal
        for uid, st, a, rec in self.records():
            unit = self.units[uid]
            runtime = unit_runtime(unit)
            f = episode_facts(rec, runtime)
            if st["status"] != "done":
                f.update(ended="not_scored", first_own_failure=None, first_own_failure_at=None, first_share=None,
                         own_failure_last3=None)
            arm = unit.get("arm", "")
            groups.setdefault((arm, f["board"], f["robot"], f["task"], runtime), []).append(f)
            if f["success"]:
                continue
            f = {**f, "unit": uid, "arm": arm, "status": st["status"], "attempt": a["n"], "runtime": runtime,
                 "record": rec.name}
            rows.append("\t".join(_text(f.get(c), digits.get(c, 1)) for c in FAILURE_COLUMNS))
        path = out / "failures.tsv"
        path.write_text("\n".join(rows) + "\n")
        arms = sorted({k[0] for k in groups})
        lead = ["arm"] if arms not in ([], [""]) else []
        lines = ["\t".join([*lead, "board", "robot", "task", "runtime", *SUMMARY_COLUMNS])]

        def line(key, facts):
            arm, board, robot, task, runtime = key
            cols = failure_summary(facts)
            lines.append("\t".join([*([arm] if lead else []), str(board), str(robot), str(task), runtime,
                                    *(str(cols[c]) for c in SUMMARY_COLUMNS)]))

        for key, facts in sorted(groups.items(), key=lambda kv: (
                PRIORITY.get(kv[0][1], 9), str(kv[0][2]), str(kv[0][3]), kv[0][0])):
            line(key, facts)
        for arm in arms:
            for board in sorted({k[1] for k in groups if k[0] == arm}, key=lambda b: PRIORITY.get(b, 9)):
                for family in ("isaac", "native"):
                    facts = [f for k, fs in groups.items() if k[0] == arm and k[1] == board
                             and (k[4] in P.EPISODE_ROWS) == (family == "native") for f in fs]
                    if facts:
                        line((arm, board, "ALL", "ALL", family), facts)
        (out / "failures_summary.tsv").write_text("\n".join(lines) + "\n")
        (out / "failures_README.txt").write_text(FAILURES_README)
        return path

    def grasps(self, out: Path | None = None) -> Path:
        """``grasps.tsv``: per arm, board, robot, task, runtime and grasp shape, how our own judgements of what a hand
        holds fared (:func:`grasp_walk`, :func:`grasp_counts`: :data:`GRASP_COLUMNS`), then per arm, board and runtime
        family (isaac, native); ``grasp_catches.tsv``: one row per close that held or caught something
        (:data:`CATCH_COLUMNS`); ``grasps_README.txt`` says what the columns are (:data:`GRASPS_README`).  Of the
        records ``report`` reads (each ended unit's last attempt), from our own records only.  ``out``: the folder
        for them (default: the batch folder)."""
        self._unplayed()
        out = self.root if out is None else Path(out)
        out.mkdir(parents=True, exist_ok=True)
        groups: dict[tuple, dict] = {}
        rows = ["\t".join(CATCH_COLUMNS)]
        digits = {"opening": 2, "holder_left_rad": 3, "lift_closer_rad": 3, "lift_stay_rad": 3}  # else one decimal
        for uid, _st, _a, rec in self.records():
            unit = self.units[uid]
            runtime = unit_runtime(unit)
            d = own_result(rec / "result.json")
            closes, lives, strays = grasp_walk(own_rows(rec / "events.jsonl"), own_rows(rec / "states.jsonl"),
                                               runtime)
            arm = unit.get("arm", "")
            key = (arm, str(d.get("board") or unit.get("board") or ""), str(d.get("robot") or unit.get("robot") or ""),
                   str(d.get("task") or unit.get("task") or ""), runtime)
            g = groups.setdefault(key, {"episodes": 0, "codes": set(), "closes": [], "lives": [], "strays": []})
            g["episodes"] += 1
            g["codes"].add(Path(str(unit.get("code") or "")).name)
            g["closes"] += closes
            g["lives"] += lives
            g["strays"] += strays
            for L in lives:
                row = {"unit": uid, "arm": arm, "board": key[1], "robot": key[2], "task": key[3], "runtime": runtime,
                       **{k: L[k] for k in ("hand", "shape", "kind", "opening", "gap_mm", "confirmed_at",
                                            "confirmed_by", "end", "end_at", "dropped_in", "dropped_way")},
                       "fingers_set": " ".join(L["fingers"]), "holder_left_rad": L["holder_left"],
                       "withheld": L["withheld"] if L["kind"] == "caught" else None,
                       "lift_closer_rad": L["lift_closer"], "lift_stay_rad": L["lift_stay"], "record": rec.name}
                rows.append("\t".join(_text(row.get(c), digits.get(c, 1)) for c in CATCH_COLUMNS))
        (out / "grasp_catches.tsv").write_text("\n".join(rows) + "\n")
        order = {s: k for k, s in enumerate((*GRASP_SHAPES, "gripper"))}
        lines = ["\t".join(GRASP_COLUMNS)]

        def emit(names: tuple, gs: list[dict]) -> None:
            closes = [c for g in gs for c in g["closes"]]
            lives = [L for g in gs for L in g["lives"]]
            strays = [s for g in gs for s in g["strays"]]
            codes = set().union(*(g["codes"] for g in gs))
            shapes = sorted({x["shape"] for x in closes + lives + strays}, key=lambda s: (order.get(s, 9), s))
            for shape in shapes or ["none"]:
                n = grasp_counts([c for c in closes if c["shape"] == shape], [L for L in lives if L["shape"] == shape],
                                 [s for s in strays if s["shape"] == shape])
                cells = {**dict(zip(("arm", "board", "robot", "task", "runtime"), names)), "shape": shape,
                         "episodes": sum(g["episodes"] for g in gs),
                         "code": next(iter(codes)) if len(codes) == 1 else "mixed"}
                lines.append("\t".join(str(cells[c]) if c in cells else str(n[c]) for c in GRASP_COLUMNS))

        for key in sorted(groups, key=lambda k: (PRIORITY.get(k[1], 9), k[2], k[3], k[0], k[4])):
            emit(key, [groups[key]])
        for arm in sorted({k[0] for k in groups}):
            for board in sorted({k[1] for k in groups if k[0] == arm}, key=lambda b: PRIORITY.get(b, 9)):
                for family in ("isaac", "native"):
                    gs = [g for k, g in groups.items() if k[0] == arm and k[1] == board
                          and (k[4] in P.EPISODE_ROWS) == (family == "native")]
                    if gs:
                        emit((arm, board, "ALL", "ALL", family), gs)
        path = out / "grasps.tsv"
        path.write_text("\n".join(lines) + "\n")
        (out / "grasps_README.txt").write_text(GRASPS_README)
        return path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m hexashell.benches.robocoliseum.batch",
                                 description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("dir")
    p.add_argument("--part", nargs="+", choices=P.PARTS, required=True)
    p.add_argument("--boards", nargs="+", default=list(P.BOARDS), choices=P.BOARDS)
    p.add_argument("--robots", nargs="+", default=None, choices=sorted(P.ROBOTS), help="only these robots")
    p.add_argument("--tasks", nargs="+", default=None, help="only these base tasks (e.g. hang_cups_on_cup_tree)")
    p.add_argument("--configs", nargs="+", default=None, help="only these configs")
    p.add_argument("--repeats", type=int, default=1, help="each unit this many times (learning, validation)")
    p.add_argument("--arms", nargs="+", default=None, choices=sorted(ARMS),
                   help="each unit once per arm: sk = skills on, ns = skills off (a control in the same batch)")
    p.add_argument("--arms-where-noted", action="store_true",
                   help="with --arms: tasks that get no note (the same prompt in every arm) once, in the first arm")
    r = sub.add_parser("run")
    r.add_argument("dir")
    r.add_argument("--hosts", required=True)
    r.add_argument("--attempts", type=int, default=2)
    s = sub.add_parser("status")
    s.add_argument("dir")
    t = sub.add_parser("report")
    t.add_argument("dir")
    f = sub.add_parser("failures", help="how the episodes that are not a success ended, from our own records")
    f.add_argument("dir")
    f.add_argument("--out", default=None, help="the folder for the tables (default: the batch folder)")
    g = sub.add_parser("grasps", help="how our own judgements of what a hand holds fared, from our own records")
    g.add_argument("dir")
    g.add_argument("--out", default=None, help="the folder for the tables (default: the batch folder)")
    args = ap.parse_args(argv)
    root = Path(args.dir)

    if args.cmd == "plan":
        root.mkdir(parents=True, exist_ok=True)
        if (root / "units.json").exists():
            raise SystemExit(f"{root / 'units.json'} exists: a batch is planned once")
        if args.arms_where_noted and not args.arms:
            raise SystemExit("--arms-where-noted needs --arms")
        units = plan_units(args.part, args.boards, args.robots, args.tasks, args.configs, args.repeats, args.arms,
                           args.arms_where_noted)
        write_json(root / "units.json", units)
        c = Counter(f"{u['board']} {u['robot']}" for u in units)
        print(", ".join(f"{k} {n}" for k, n in c.items()), f"- {len(units)} units")
        return 0
    batch = Batch(root)
    if args.cmd == "run":
        return batch.run(Path(args.hosts), args.attempts)
    if args.cmd == "status":
        print(batch.status())
        return 0
    if args.cmd == "failures":
        print(batch.failures(Path(args.out) if args.out else None))
        return 0
    if args.cmd == "grasps":
        print(batch.grasps(Path(args.out) if args.out else None))
        return 0
    print(batch.report())
    return 0


if __name__ == "__main__":
    sys.exit(main())
