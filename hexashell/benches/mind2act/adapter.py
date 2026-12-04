"""The adapter the Mind2Act runner calls (``hexashell.benches.mind2act.adapter:create``).

It runs in the official worker's Isaac interpreter, which imports it from this package (see
:mod:`.launch`): the standard library, numpy and :mod:`hexashell.benches.wire` only, and ``pxr`` /
``omni.usd`` of the worker for the measurement at reset.  The runner calls ``act`` once per control row
(1/30 s, four physics ticks); physics stands still until ``act`` returns.

Modes (config ``mode``):

- ``link``: the episode's HexaShell process (:mod:`.link`) listens on the unix socket ``socket``.  Each
  observation goes there and the row to play comes back; the model's thinking happens while ``act``
  waits.  Replies count against the decision budget: each row says how many model replies there have
  been, and every new one is a ``decision()`` of the runner's budget (the 151st raises its
  ``CallBudgetExhausted``: the runner ends the episode and scores the scene as it stands).
- ``probe``: no model, for checking the setup.  It plays ``script`` (joint targets reached linearly in so many rows)
  and saves the observations it is told to under ``record_dir``, then stops (``PolicyStop("done")``).

Chunks: the runner checks a result task's success after a row only when ``peek_next_action`` says the
chunk ends there (None), "never in the middle of a motion".  A row the HexaShell side marks as not the
last of its motion is answered by peek with the same row (the runner interpolates toward the following
row, so the target simply holds for the row's four ticks); the last row of a motion, and every row
while held, ends a chunk.

After the HexaShell side is done (``finish``: the model says so, or its turns or time are used up), the
robot is held where it was last sent, one row per call, without pictures, for :data:`.protocol.HOLD_S` of
simulated time (or until the runner ends the episode: its physics budget, or a result task reached); then
the adapter stops it (``PolicyStop("done")``, scored as the scene stands).  PR1 and PR2 ask the scene to
stay put after the hand lets go, which these rows give.  The adapter never gives up on its own.  Holding
to the end of the physics budget (2,000 to 200,000 ticks) took up to an hour and more of the worker's time
and could pass the official wall clock.

The measurement at reset reads from the stage what the official deployment gives its coding agent
(the arms' mounts and the table height) and the camera models; nothing else of the stage is read:

- each arm's base: its ``FixedBase`` joint (body0 the world) that ``mind2act_eval.robot`` places the
  arm with (``configure_stage``, ``mount_bases``);
- each wrist camera's pose in the frame of its arm's ``link6``, from the asset's authored poses, and
  its lens;
- the head camera's world pose and lens (the spec's camera paths, given in the config: the launcher adds them);
- the table top: the top of ``/World/Worktable``'s world bounding box (none: E1's station has no
  tabletop).

The opening also carries the task as the official deployment words it for its coding agent
(``mind2act_eval.adapters.agent_input.recipes.render_coding_input`` of the observation's public task,
difficulty, parameters and instruction: the goal line and the TASK RECIPE with its score table); None,
with a ``goal_error`` event, if that fails.  The gripper readings passed on are the observation's: where
the fingers are (``(joint7 + 0.01) / 0.054``; about 0.185 closed on nothing), not the last command.

Matrices are 4x4 for column vectors (``p_world = M @ p``), cameras in USD's axes (looking along -z, y up).
"""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path
from typing import Any

import numpy as np

from .. import wire
from . import protocol as P

#: the stage paths of the two arms (``mind2act_eval.robot.ROOTS``)
ROOTS = {"left": "/World/RobotLeft/Asset", "right": "/World/RobotRight/Asset"}
#: the cameras' stage paths when the config names none (:mod:`.launch` passes the case's spec's)
CAMERA_PATHS = {name: camera["path"] for name, camera in P.CAMERA_SPECS.items()}
TABLE_PRIM = "/World/Worktable"
#: seconds to wait for the HexaShell side to accept the connection
CONNECT_S = 120.0


# -- the measurement --------------------------------------------------------------------------------
def _matrix(m) -> list[list[float]]:
    """A Gf.Matrix4d (row vectors) as a 4x4 list for column vectors."""
    return np.array(m, dtype=float).T.tolist()


def measure_station(stage, cameras: dict[str, str] | None = None) -> dict[str, Any]:
    """What the episode's station shows of the arms, the cameras and the table (see the module doc)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    cameras = dict(cameras or CAMERA_PATHS)
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    out: dict[str, Any] = {"bases": {}, "base_links": {}, "wrist_mounts": {}, "cameras": {}, "table": None,
                           "convention": "4x4 for column vectors; cameras look along -z with y up (USD)"}
    for arm, root in ROOTS.items():
        joint = stage.GetPrimAtPath(root + "/FixedBase")
        if not joint or not joint.IsA(UsdPhysics.FixedJoint):
            raise RuntimeError(f"{root}/FixedBase is missing: the shared X5 is not mounted")
        fixed = UsdPhysics.FixedJoint(joint)
        if fixed.GetBody0Rel().GetTargets() or not fixed.GetJointEnabledAttr().Get():
            raise RuntimeError(f"{root}/FixedBase is not an enabled joint to the world")
        pos, rot = fixed.GetLocalPos0Attr().Get(), fixed.GetLocalRot0Attr().Get()
        pos1, rot1 = fixed.GetLocalPos1Attr().Get(), fixed.GetLocalRot1Attr().Get()
        out["bases"][arm] = {"xyz": [float(v) for v in pos],
                             "wxyz": [float(rot.GetReal()), *(float(v) for v in rot.GetImaginary())],
                             "body1_offset": [float(v) for v in pos1],
                             "body1_wxyz": [float(rot1.GetReal()), *(float(v) for v in rot1.GetImaginary())]}
        base = stage.GetPrimAtPath(root + "/base_link")
        out["base_links"][arm] = _matrix(cache.GetLocalToWorldTransform(base)) if base else None
        link6 = stage.GetPrimAtPath(root + "/link6")
        cam = stage.GetPrimAtPath(cameras.get(f"{arm}_wrist", CAMERA_PATHS[f"{arm}_wrist"]))
        if link6 and cam:
            rel = cache.GetLocalToWorldTransform(cam) * cache.GetLocalToWorldTransform(link6).GetInverse()
            out["wrist_mounts"][arm] = _matrix(rel)
    for name, path in cameras.items():
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsA(UsdGeom.Camera):
            out["cameras"][name] = None
            continue
        camera = UsdGeom.Camera(prim)
        out["cameras"][name] = {
            "path": path, "pose": _matrix(cache.GetLocalToWorldTransform(prim)),
            "focal_length": float(camera.GetFocalLengthAttr().Get()),
            "horizontal_aperture": float(camera.GetHorizontalApertureAttr().Get()),
            "vertical_aperture": float(camera.GetVerticalApertureAttr().Get()),
            "horizontal_aperture_offset": float(camera.GetHorizontalApertureOffsetAttr().Get() or 0.0),
            "vertical_aperture_offset": float(camera.GetVerticalApertureOffsetAttr().Get() or 0.0),
            "clipping_range": [float(v) for v in (camera.GetClippingRangeAttr().Get() or (0.0, 0.0))],
            "projection": str(camera.GetProjectionAttr().Get())}
    out["fingers"] = {arm: _fingers(stage, cache, root) for arm, root in ROOTS.items()}
    table = stage.GetPrimAtPath(TABLE_PRIM)
    if table:
        bound = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(table)
        box = bound.ComputeAlignedRange()
        if not box.IsEmpty():
            out["table"] = {"path": TABLE_PRIM, "min": [float(v) for v in box.GetMin()],
                            "max": [float(v) for v in box.GetMax()], "top_z": float(box.GetMax()[2])}
    return out


def _fingers(stage, cache, root: str) -> dict[str, Any] | None:
    """The two fingers' boxes in the frame of ``link6`` (the robot's own geometry, as the stage has it at
    reset), and the finger joints' travel: where the pads are, for the grasp and tip reach."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    link6 = stage.GetPrimAtPath(root + "/link6")
    if not link6:
        return None
    to_link6 = cache.GetLocalToWorldTransform(link6).GetInverse()
    boxes = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "proxy", "guide"])
    out: dict[str, Any] = {}
    for link in ("link7", "link8"):
        prim = stage.GetPrimAtPath(f"{root}/{link}")
        if not prim:
            continue
        box = boxes.ComputeUntransformedBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            continue
        rel = cache.GetLocalToWorldTransform(prim) * to_link6
        lo, hi = box.GetMin(), box.GetMax()
        corners = [rel.Transform(Gf.Vec3d(x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                   for z in (lo[2], hi[2])]
        pts = np.array([[float(c[0]), float(c[1]), float(c[2])] for c in corners])
        out[link] = {"min": pts.min(axis=0).tolist(), "max": pts.max(axis=0).tolist(), "origin": _matrix(rel)}
    for name in ("joint7", "joint8"):
        prim = stage.GetPrimAtPath(f"{root}/joints/{name}") or stage.GetPrimAtPath(f"{root}/{name}")
        if not prim:
            prim = next((p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.GetName() == name), None)
        if prim and prim.IsA(UsdPhysics.PrismaticJoint):
            joint = UsdPhysics.PrismaticJoint(prim)
            out[name] = {"path": str(prim.GetPath()), "axis": str(joint.GetAxisAttr().Get()),
                         "lower": joint.GetLowerLimitAttr().Get(), "upper": joint.GetUpperLimitAttr().Get()}
    return out


def current_stage():
    import omni.usd

    return omni.usd.get_context().get_stage()


# -- the adapter ------------------------------------------------------------------------------------------
def _action(row: dict):
    from mind2act_eval.contracts import Action

    return Action(tuple(float(v) for v in row["left"]), tuple(float(v) for v in row["right"]),
                  float(row["left_gripper"]), float(row["right_gripper"]))


def _obs_payload(obs, with_images: bool) -> dict[str, Any]:
    payload = {"tick": int(obs.tick), "sim_time_s": float(obs.sim_time_s),
               "left_arm": [float(v) for v in obs.left_arm], "right_arm": [float(v) for v in obs.right_arm],
               "left_gripper": float(obs.left_gripper), "right_gripper": float(obs.right_gripper),
               "instruction": obs.instruction, "protocol_version": obs.protocol_version, "rgb": {}}
    if with_images:
        for name, image in obs.rgb.items():
            arr = np.asarray(image)
            if arr.dtype != np.uint8:
                arr = arr.astype(np.uint8)
            payload["rgb"][str(name)] = np.ascontiguousarray(arr[..., :3])
    return payload


class HexaShellAdapter:
    """See the module doc.  The runner sets the hooks below in this order: bind_public_task,
    bind_decision_budget, reset, validate_clock, validate_limits, then act / peek_next_action per row."""

    def __init__(self, config: dict[str, Any]):
        self.config = dict(config)
        self.mode = self.config.get("mode", "link")
        if self.mode not in ("link", "probe"):
            raise ValueError(f"unknown mode {self.mode!r} (link or probe)")
        self.case = {k: self.config.get(k) for k in ("case_id", "part", "task", "difficulty", "attempt", "batch")}
        self.camera_paths = dict(self.config.get("cameras") or CAMERA_PATHS)
        self.public: dict[str, Any] = {}
        self.budget = None
        self.clock: dict[str, Any] = {}
        self.limits: dict[str, Any] = {}
        self.station: dict[str, Any] | None = None
        self.sock: socket.socket | None = None
        self.opened = False
        #: model replies the budget has been told of
        self.replies = 0
        #: the row being played, and whether the chunk goes on after it
        self.row: dict | None = None
        self.more = False
        #: the HexaShell side is done: hold self.row for hold_rows, then stop (or the runner ends the episode)
        self.finished = False
        self.hold_rows = int(self.config.get("hold_rows", P.HOLD_ROWS))
        self.finish_reason: str | None = None
        self.rows = 0
        self.held_rows = 0
        self.render_next = True
        self.events: list[dict] = []
        self.started = time.monotonic()
        # probe
        self.script = list(self.config.get("script") or [])
        #: where a probe saves what it records (and the measurement): a folder per attempt
        self.record_dir = None
        if self.config.get("record_dir"):
            self.record_dir = (Path(self.config["record_dir"]) / str(self.case.get("batch") or "no_batch")
                               / str(self.case.get("attempt") or "probe"))
        self.step_index = 0
        self.step_row = 0
        self.step_from: dict | None = None
        self.record_next = False

    # -- the runner's hooks -------------------------------------------------------------------------
    def bind_public_task(self, task_id, difficulty, parameters) -> None:
        self.public = {"task": str(task_id), "difficulty": str(difficulty), "parameters": dict(parameters or {})}
        if self.case.get("task") and self.case["task"] != task_id:
            raise ValueError(f"the runner's task {task_id} is not the config's {self.case['task']}")

    def bind_decision_budget(self, budget) -> None:
        self.budget = budget

    def reset(self, seed) -> None:
        self.station = measure_station(current_stage(), self.camera_paths)
        if self.record_dir is not None:
            self.record_dir.mkdir(parents=True, exist_ok=True)
            (self.record_dir / "station.json").write_text(json.dumps(self.station, indent=1) + "\n", encoding="utf-8")
        if self.mode == "link":
            self.sock = self._connect(self.config["socket"])

    def validate_clock(self, clock) -> None:
        self.clock = {"physics_hz": int(clock.physics_hz), "control_hz": int(clock.control_hz),
                      "rgb_hz": int(getattr(clock, "rgb_hz", clock.control_hz))}
        if self.clock["physics_hz"] // self.clock["control_hz"] != P.TICKS_PER_ROW:
            raise ValueError(f"clock {self.clock}: HexaShell plays rows of {P.TICKS_PER_ROW} ticks")

    def validate_limits(self, limits) -> None:
        self.limits = {"physics_ticks": int(limits.physics_ticks), "wall_s": float(limits.wall_s),
                       "policy_kind": limits.policy_kind, "budget_version": limits.budget_version}

    @property
    def requires_rgb(self) -> bool:
        return bool(self.render_next)

    def act(self, obs):
        if self.finished:
            if self.held_rows >= self.hold_rows:
                from mind2act_eval.contracts import PolicyStop

                self.events.append({"tick": int(obs.tick), "stop": f"held {self.held_rows} rows"})
                raise PolicyStop("done", f"held {self.held_rows} rows after the finish")
            self.held_rows += 1
            self.more = False
            return _action(self.row)
        row = self._probe(obs) if self.mode == "probe" else self._link(obs)
        self.row = row
        self.rows += 1
        return _action(row)

    def peek_next_action(self):
        if self.more and self.row is not None and not self.finished:
            return _action(self.row)
        return None

    def result_metadata(self) -> dict[str, Any]:
        return {"hexashell": {"mode": self.mode, "rows": self.rows, "held_rows": self.held_rows,
                              "replies": self.replies, "finished": self.finished, "finish_reason": self.finish_reason,
                              "wall_s": round(time.monotonic() - self.started, 1), "events": self.events[-20:]}}

    def close(self) -> None:
        if self.sock is not None:
            try:
                wire.send(self.sock, {"op": "close", "rows": self.rows, "held_rows": self.held_rows})
            except wire.WireError:
                pass
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    # -- link -----------------------------------------------------------------------------------------
    def _connect(self, path: str) -> socket.socket:
        deadline = time.monotonic() + float(self.config.get("connect_s", CONNECT_S))
        while True:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                sock.connect(path)
                return sock
            except OSError:
                sock.close()
                if time.monotonic() > deadline:
                    raise
                time.sleep(1.0)

    def _count(self, replies: int) -> None:
        """Tell the runner's budget of the model's new replies (it raises at the one over its limit)."""
        while self.replies < int(replies):
            self.replies += 1
            if self.budget is not None:
                self.budget.decision()

    def _goal(self, obs) -> str | None:
        """The official coding agent's goal text: ``Goal: <instruction>`` and the cell's TASK RECIPE."""
        try:
            from mind2act_eval.adapters.agent_input.recipes import render_coding_input

            return render_coding_input(self.public["task"], self.public["difficulty"], self.public.get("parameters"),
                                       instruction=obs.instruction)
        except Exception as exc:  # noqa: BLE001 - the episode goes on with the instruction alone, and says so
            self.events.append({"tick": int(obs.tick), "goal_error": f"{type(exc).__name__}: {exc}"})
            return None

    def _open(self, obs) -> None:
        wire.send(self.sock, {"op": "open", "case": self.case, "public": self.public, "clock": self.clock,
                              "limits": self.limits, "station": self.station, "goal": self._goal(obs),
                              "first": _obs_payload(obs, True)})
        self.opened = True

    def _link(self, obs) -> dict:
        if not self.opened:
            self._open(obs)
        else:
            wire.send(self.sock, {"op": "obs", "obs": _obs_payload(obs, bool(obs.rgb))})
        reply = wire.recv(self.sock)
        op = reply.get("op")
        self._count(reply.get("replies", self.replies))
        if op == "row":
            self.more = bool(reply.get("more", False))
            self.render_next = bool(reply.get("render_next", True))
            return reply
        if op == "finish":
            self.finished = True
            self.finish_reason = str(reply.get("reason") or "done")
            self.events.append({"tick": int(obs.tick), "finish": self.finish_reason})
            self.render_next = False
            self.more = False
            hold = self.row or self._hold_of(obs)
            if reply.get("row"):
                hold = reply["row"]
            self.row = hold
            self.held_rows += 1
            return hold
        raise RuntimeError(f"the HexaShell side answered {op!r}: {reply.get('error') or reply}")

    # -- probe ----------------------------------------------------------------------------------------
    @staticmethod
    def _hold_of(obs) -> dict:
        return {"left": list(obs.left_arm), "right": list(obs.right_arm),
                "left_gripper": float(obs.left_gripper), "right_gripper": float(obs.right_gripper)}

    def _probe(self, obs) -> dict:
        from mind2act_eval.contracts import PolicyStop

        if self.config.get("log_rows") and self.record_dir is not None:
            with (self.record_dir / "rows.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps({"tick": int(obs.tick), "left_arm": list(obs.left_arm),
                                         "right_arm": list(obs.right_arm), "left_gripper": float(obs.left_gripper),
                                         "right_gripper": float(obs.right_gripper), "command": self.row}) + "\n")
        if self.record_next or obs.tick == 0:
            self._record(obs)
            self.record_next = False
        if self.row is None:
            self.row = self._hold_of(obs)
        while self.step_index < len(self.script):
            step = self.script[self.step_index]
            n = max(1, int(step.get("rows", 1)))
            if self.step_row == 0:
                self.step_from = dict(self.row)
            if self.step_row < n:
                self.step_row += 1
                share = self.step_row / n
                row = {}
                for key in ("left", "right"):
                    start = np.asarray(self.step_from[key], float)
                    goal = np.asarray(step.get(key) if step.get(key) is not None else start, float)
                    row[key] = (start + share * (goal - start)).tolist()
                for key in ("left_gripper", "right_gripper"):
                    start = float(self.step_from[key])
                    goal = float(step[key]) if step.get(key) is not None else start
                    row[key] = start + share * (goal - start)
                last = self.step_row == n
                self.more = not last
                self.render_next = bool(last and step.get("record", False))
                self.record_next = self.render_next
                if last:
                    self.step_index += 1
                    self.step_row = 0
                return row
        raise PolicyStop("done", "probe script played")

    def _record(self, obs) -> None:
        if self.record_dir is None:
            return
        tag = f"tick{obs.tick:06d}"
        state = {"tick": int(obs.tick), "sim_time_s": float(obs.sim_time_s),
                 "left_arm": list(obs.left_arm), "right_arm": list(obs.right_arm),
                 "left_gripper": float(obs.left_gripper), "right_gripper": float(obs.right_gripper),
                 "command": self.row, "cameras": sorted(obs.rgb)}
        (self.record_dir / f"{tag}.json").write_text(json.dumps(state) + "\n", encoding="utf-8")
        for name, image in obs.rgb.items():
            arr = np.asarray(image)[..., :3].astype(np.uint8)
            try:
                from PIL import Image

                Image.fromarray(arr).save(self.record_dir / f"{tag}_{name}.png")
            except ImportError:
                np.save(self.record_dir / f"{tag}_{name}.npy", arr)


def create(config: dict[str, Any]) -> HexaShellAdapter:
    return HexaShellAdapter(config)
