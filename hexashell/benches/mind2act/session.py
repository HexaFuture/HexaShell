"""A Mind2Act episode on HexaShell's side: the task card, the robot calls and the end.

The official runner drives the episode (:mod:`.launch`, :mod:`.adapter`); this session lives in the episode
process (:mod:`.link`) and plays each motion's rows through the adapter's link.  Its parts:

- the opening the adapter sent: the case, the public task (task, difficulty), the clock and limits, the
  station it measured (bases, cameras, table) and the first observation, with the official coding-agent
  goal (``Goal: <instruction>`` and the cell's TASK RECIPE, from ``render_coding_input``);
- the robot: RoboDojo's calls on Mind2Act's rows (:class:`.host.Mind2ActHost`), the rig from the station
  (:func:`.rig.rig_for`), RoboDojo's motion speeds per row (:func:`.rig.row_speed`) and RoboDojo's
  perception from the colour pictures (the cameras are RoboDojo's: :func:`camera_problems` refuses a
  station whose cameras are not);
- the card: the official goal text, how the task is checked, the step budget (the runner's physics
  ticks, four per step), the table, the bases and the start poses;
- the end: the runner ends the episode (task complete, physics budget) and the link closes, or our side
  ends (finish, replies or time used up) and the adapter holds the robot until the runner's end.  The
  score is the runner's: HexaShell's ``result.json`` has none (``success`` null); the launcher's summary
  has it.

Records: ``states.jsonl`` has one line per row (joints, grippers, the row sent, whether it was rendered).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

from ...motion.driver import display_angles
from ...motion.ik import speed_named
from ...runtime.session import Attach, Session
from ...vision import cameras as C
from . import protocol as P
from .host import Mind2ActHost, Snapshots
from .rig import rig_for, row_speed

ROOT = Path(__file__).resolve().parents[3]
SKILLS = ROOT / "skills" / "mind2act"
NOTE_TITLES = ("Notes", "Notes for tasks of this kind", "Notes for this task")


def task_group(task: str) -> str:
    """The benchmark's group of a task: ``mind`` (E, F, M, P, S), ``act`` (DR, PR) or ``mind2act`` (CP)."""
    return "mind2act" if task.startswith("CP") else "act" if task[:2] in ("DR", "PR") else "mind"


def note_names(task: str) -> list[str]:
    """The notes a card gets, in order: ``common``, the task's group's, the task's."""
    return ["common", task_group(task), task]


def skill(name: str) -> str | None:
    """``skills/mind2act/<name>.md`` without its title line, or None (no file, or nothing in it)."""
    path = SKILLS / f"{name}.md"
    if not path.exists():
        return None
    lines = path.read_text(encoding="utf-8").strip().splitlines()
    if lines and lines[0].startswith("# "):
        lines = lines[1:]
    return "\n".join(lines).strip() or None


CAMERA_WORDS = {"head": "above and behind the arms, looking down at the table",
                "left_wrist": "on the left hand, looking where its fingers point",
                "right_wrist": "on the right hand, looking where its fingers point"}
#: how far a station's camera may be from HexaShell's model of it: metres, degrees, pixels of focal length
CAMERA_TOLERANCE = (0.002, 0.2, 0.5)


def _turn_deg(a: np.ndarray, b: np.ndarray) -> float:
    r = np.asarray(a, float)[:3, :3].T @ np.asarray(b, float)[:3, :3]
    return math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(r)) - 1.0) / 2.0))))


def _focal_px(cam: dict) -> float:
    return float(cam["focal_length"]) / float(cam["horizontal_aperture"]) * C.WIDTH


def _head_lens_ok(cam: dict) -> bool:
    aspect = float(cam["vertical_aperture"]) / float(cam["horizontal_aperture"]) * C.WIDTH
    return abs(_focal_px(cam) - C.HEAD_FOCAL) <= CAMERA_TOLERANCE[2] and abs(aspect - C.HEIGHT) <= 0.5


def station_head_pose(station: dict) -> np.ndarray | None:
    """The station's head camera pose when it is placed or aimed otherwise than the model's but has the
    model's lens and picture (DR3's looks 5 degrees lower): HexaShell then uses this pose; None otherwise."""
    cam = (station.get("cameras") or {}).get("head")
    if not cam or cam.get("pose") is None or not _head_lens_ok(cam):
        return None
    pose = np.asarray(cam["pose"], float)
    moved = float(np.linalg.norm(pose[:3, 3] - C.HEAD_POSE[:3, 3]))
    if moved <= CAMERA_TOLERANCE[0] and _turn_deg(pose, C.HEAD_POSE) <= CAMERA_TOLERANCE[1]:
        return None
    return pose


def head_words(pose: np.ndarray) -> str:
    """Where a head camera stands and looks, in the words of the prompt's section 2."""
    d = -np.asarray(pose, float)[:3, 2]
    down = math.degrees(math.asin(max(-1.0, min(1.0, -d[2]))))
    side = math.degrees(math.atan2(d[0], d[1]))
    x, y, z = (float(v) for v in np.asarray(pose, float)[:3, 3])
    turn = f", turned {abs(side):.0f} degrees to the {'right' if side > 0 else 'left'}" if abs(side) >= 0.5 else ""
    return f"at ({x:.3f}, {y:.3f}, {z:.3f}), looking forward and {down:.0f} degrees down{turn}"


def camera_problems(station: dict) -> list[str]:
    """How the station's cameras differ from HexaShell's models of RoboDojo's (none: the same cameras).
    A head camera with the model's lens may stand or look elsewhere (:func:`station_head_pose`)."""
    out = []
    cams = station.get("cameras") or {}
    mounts = station.get("wrist_mounts") or {}
    dist, turn, focal = CAMERA_TOLERANCE
    checks = [("head", cams.get("head"), (cams.get("head") or {}).get("pose"), C.HEAD_POSE, C.HEAD_FOCAL)]
    for arm in ("left", "right"):
        cam = cams.get(f"{arm}_wrist")
        checks.append((f"{arm}_wrist", cam, mounts.get(arm), C.WRIST_MOUNT, C.WRIST_FOCAL))
    for name, cam, pose, model, model_focal in checks:
        if cam is None or pose is None:
            out.append(f"{name}: not measured")
            continue
        pose = np.asarray(pose, float)
        moved = float(np.linalg.norm(pose[:3, 3] - model[:3, 3]))
        turned = _turn_deg(pose, model)
        f = _focal_px(cam)
        aspect = float(cam["vertical_aperture"]) / float(cam["horizontal_aperture"]) * C.WIDTH
        if name == "head" and _head_lens_ok(cam):
            continue
        if moved > dist or turned > turn or abs(f - model_focal) > focal or abs(aspect - C.HEIGHT) > 0.5:
            out.append(f"{name}: {moved * 1000:.1f} mm and {turned:.2f} degrees from the model, focal {f:.2f} px "
                       f"(model {model_focal:.2f}), {aspect:.1f} rows")
    return out


class Mind2ActSession(Session):
    bench = "mind2act"
    #: the official wall clock is the hard end: no time given back for gateway failures beyond one budget
    deadline_budgets = 1

    def __init__(self, info: dict[str, Any], link):
        super().__init__(info)
        self.link = link
        opening = link.opening
        self.case = dict(opening.get("case") or {})
        self.public = dict(opening.get("public") or {})
        self.limits = dict(opening.get("limits") or {})
        self.clock = dict(opening.get("clock") or {})
        self.station = dict(opening.get("station") or {})
        self.goal = opening.get("goal")
        self.task = str(self.public.get("task") or self.case.get("task"))
        self.difficulty = str(self.public.get("difficulty") or self.case.get("difficulty"))
        self.case_id = str(self.case.get("case_id") or "")
        self.rec = None
        self.host: Mind2ActHost | None = None
        self.snapshots: Snapshots | None = None
        self.first = None
        self.rig = None
        self.head_pose = None

    # -- names -----------------------------------------------------------------------------------
    def record_name(self) -> str | None:
        attempt = str(self.case.get("attempt") or "")
        return attempt or self.case_id or None

    def labels(self) -> dict[str, Any]:
        return {"task": self.task, "seed": self.case_id, "layout": self.difficulty, "case": self.case_id,
                "difficulty": self.difficulty}

    # -- lifetime ------------------------------------------------------------------------------
    def open(self, settings, rec, attach: Attach) -> None:
        self.rec = rec
        first_obs = self.link.opening["first"]
        problems = camera_problems(self.station)
        if problems:
            raise RuntimeError("the station's cameras are not HexaShell's models of them: " + "; ".join(problems))
        self.rig = rig_for(self.station)
        self.head_pose = station_head_pose(self.station)
        self.snapshots = Snapshots(self.rig, physics_ticks=int(self.limits["physics_ticks"]), task=self.task,
                                   case=self.case_id, instruction=str(first_obs.get("instruction") or ""),
                                   head_pose=self.head_pose)
        first = self.snapshots.snapshot(first_obs, 0)
        missing = [cam for cam in P.CAMERAS if cam not in first.images]
        if missing:
            raise RuntimeError(f"the first observation has no picture from {', '.join(missing)}")
        for cam, image in first.images.items():
            if image.shape[:2] != (C.HEIGHT, C.WIDTH):
                raise RuntimeError(f"{cam}: a {image.shape[1]} x {image.shape[0]} picture, not {C.WIDTH} x {C.HEIGHT}")
        rec.event({"kind": "m2a_open", "case": self.case, "public": {k: self.public.get(k) for k in ("task", "difficulty")},
                   "limits": self.limits, "clock": self.clock, "station": self.station,
                   "rig": {"bases": {a: [list(p), h] for a, (p, h) in self.rig.bases.items()},
                           "table_z": self.rig.table_z, "table_x": list(self.rig.table_x),
                           "table_y": list(self.rig.table_y)}})
        self._log_state(0, first_obs, None)
        scene = self._scene(settings)
        self.host = Mind2ActHost(self.link, self.snapshots, first, scene=scene, log=rec.event, attach=attach,
                                 on_step=self._log_state, speed=row_speed(speed_named(settings.motion)), rig=self.rig)
        self.first = first
        self.perception = scene is not None

    def _scene(self, settings):
        if not settings.sam3_url:
            return None
        try:
            from .scene import Mind2ActScene  # takes the host's rig when the host binds it

            return Mind2ActScene(settings.sam3_url, log=self.rec.event)
        except Exception as exc:  # noqa: BLE001 - run without perception, and say so
            self.errors.append(f"perception unavailable: {exc}")
            self.rec.event({"kind": "perception_unavailable", "error": str(exc)})
            return None

    def conclude(self, timeout_s: float) -> dict | None:
        if not self.link.closed:
            self.link.finish("done")
        return self.verdict

    def close(self) -> None:
        if self.host is not None and self.host.scene is not None:
            try:
                self.host.scene.close()
            except Exception:  # noqa: BLE001
                pass
        self.link.wait_close()

    # -- during the episode ----------------------------------------------------------------------
    @property
    def over(self) -> bool:
        return self.link.closed or (self.host is not None and self.host.over())

    @property
    def verdict(self) -> dict | None:
        return self.link.verdict()

    def dispatch(self, name: str, args: tuple, kwargs: dict) -> Any:
        return self.host.dispatch(name, args, kwargs)

    @property
    def step(self) -> int | None:
        return None if self.host is None else self.host.snap.step

    @property
    def step_limit(self) -> int | None:
        return None if self.snapshots is None else self.snapshots.step_limit

    @property
    def instruction(self) -> str | None:
        return None if self.first is None else self.first.instruction

    def frames(self) -> dict[str, np.ndarray]:
        if self.host is None:
            return {}
        return dict(self.host.snap.images)

    def start_pictures(self) -> list[tuple[str, np.ndarray]]:
        return [(cam, self.first.images[cam]) for cam in P.CAMERAS if cam in self.first.images]

    def over_text(self) -> str:
        return f"The episode is over: {self.link.over_reason()}."

    def finished_text(self) -> str:
        return (f"Finishing: your control ends now. The robot holds still as it is for {P.HOLD_S:.0f} s of simulated "
                "time (or until the simulated time runs out), and the scene is judged then.")

    def card(self, settings) -> tuple[str, dict]:
        rig = self.rig
        limit = self.step_limit
        checked = ("all the time, during motions too (a task about timing or order)" if self.task in P.EVENT_TASKS
                   else "each time a robot call that moves the robot ends")
        lines = ["# Task card", "",
                 "From the benchmark (it is authoritative):", "",
                 str(self.goal or f"Goal: {self.instruction}"), "",
                 "---", "",
                 f"Task: {self.task} ({P.TITLES.get(self.task, '')}), {self.difficulty} (Mind2Act).",
                 f"The benchmark checks the task {checked}; the episode ends by itself the moment it is complete.",
                 f"Step budget: {limit} steps of 1/30 s for the whole episode ({limit / P.CONTROL_HZ:.0f} s of "
                 f"simulated time; used so far: {self.step or 0}).",
                 ]
        if self.head_pose is not None:
            lines.append(f"Head camera in this episode: {head_words(self.head_pose)} (not as in section 2; "
                         "every tool uses this pose).")
        table = self.station.get("table") or {}
        if table.get("top_z") is not None:
            lines.append(f"Table top: z = {rig.table_z:.3f}, from x = {rig.table_x[0]:.2f} to {rig.table_x[1]:.2f} and "
                         f"from y = {rig.table_y[0]:.2f} to {rig.table_y[1]:.2f} (measured in this episode).")
        else:
            lines.append("Table top: this station has no work table of its own: measure the heights of the surfaces "
                         "things stand on before you rely on them.")
        bases = "; ".join(f"{arm} at ({', '.join(f'{v:.3f}' for v in rig.bases[arm][0])})" for arm in rig.arms)
        lines.append(f"Arm bases: {bases}, both facing +y.")
        lines.append("Start pose of each arm (robot.home() returns to it):")
        for arm in rig.arms:
            pose = self.host.driver.start_pose[arm]
            p, y, r = (round(v) + 0 for v in display_angles(pose[:3, :3]))  # + 0: no "-0"
            xyz = ", ".join(f"{v:.3f}" for v in pose[:3, 3])
            lines.append(f"- {arm}: grasp point ({xyz}), pitch {p} yaw {y} roll {r}, gripper "
                         f"{self.first.arms[arm].gripper:.2f}")
        shown = [c for c in P.CAMERAS if c in self.first.images]
        words = "; ".join(f"{c} ({CAMERA_WORDS[c]})" for c in shown)
        lines.append(f"Pictures 1-{len(shown)} below: {words}, at the start; they stay in the conversation.")
        used = {"task": self.task, "difficulty": self.difficulty, "case": self.case_id, "goal": bool(self.goal),
                "table_z": rig.table_z, "skill": False, "notes": []}
        if settings.skills:
            for name, title in zip(note_names(self.task), NOTE_TITLES):
                text = skill(name)
                if text:
                    lines += ["", f"## {title}", "", text]
                    used["notes"].append(name)
            used["skill"] = bool(used["notes"])
        return "\n".join(lines) + "\n", used

    def result_fields(self, verdict: dict) -> dict[str, Any]:
        return {"task": self.task, "seed": self.case_id, "case": self.case_id, "difficulty": self.difficulty,
                "part": self.case.get("part"), "attempt": self.case.get("attempt"), "batch": self.case.get("batch"),
                "instruction": self.instruction, "table_z": None if self.rig is None else self.rig.table_z}

    def report(self, finish: dict | None) -> dict[str, Any]:
        return {"mind2act": self.link.report()}

    # -- records ---------------------------------------------------------------------------------
    def _log_state(self, seq: int, obs: dict, row) -> None:
        record: dict[str, Any] = {"seq": seq, "tick": int(obs["tick"]), "rendered": bool(obs.get("rgb"))}
        for arm in ("left", "right"):
            record[arm] = {"joints": [round(float(v), 5) for v in obs[f"{arm}_arm"]],
                           "gripper": round(float(obs[f"{arm}_gripper"]), 4)}
        if row is not None:
            hold = isinstance(row, dict) and "hold" in row
            sent = row["hold"] if hold else row
            record["row"] = {k: ([round(float(x), 5) for x in v] if isinstance(v, list) else round(float(v), 4))
                             for k, v in sent.items()}
            record["hold"] = hold
        self.rec.state(record)
