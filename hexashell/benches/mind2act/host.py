"""The host side of ``robot.*`` for Mind2Act: RoboDojo's robot calls on Mind2Act's two arms.

The calls, their arguments and their results are RoboDojo's (:class:`hexashell.robot.host.RobotHost`, its
motion :class:`~hexashell.motion.driver.Driver` and its perception, from the colour pictures and the camera
models); the arms and the cameras are RoboDojo's too (:mod:`.rig`).  What differs is underneath:

- a step is one control row of the official runner (1/30 s), played through the episode's link to the
  adapter (:mod:`.link`, :mod:`.adapter`): the motion's rows go out one by one, each answered by the
  observation after it;
- the runner renders the cameras only when asked for the next row: the rows of a motion come without
  pictures, and every robot call that moved the robot ends with one more row that holds the robot still
  (:meth:`Mind2ActHost.settle`), after which the cameras are rendered.  That row also ends the runner's
  chunk: a result task is checked there ("never in the middle of a motion");
- between pictures, a snapshot keeps the latest pictures with the arms as they were then
  (``pictured_arms``), as RoboDojo's own snapshots do when the pictures run behind;
- the gripper reading is where the fingers are (closed on nothing: 0.185), not the command;
- a picture larger than HexaShell's 640 x 480 with the same proportions (P2's head camera: 960 x 720) is
  shrunk to it: the lens and the view are the same, and the prompts' pixel coordinates are 640 x 480;
- when the runner ends the episode (the task complete, or its physics budget spent), the link closes and
  every call answers :class:`~hexashell.kernel.host.Stop`.
"""

from __future__ import annotations

from typing import Any, Callable

import cv2
import numpy as np

from ...kernel.host import Stop
from ...motion.chain import arm_chain
from ...motion.driver import EpisodeOver
from ...robot.host import MOTIONS, RobotHost
from ...state import ArmReading, Snapshot
from ...vision import cameras as C
from . import protocol as P
from .rig import table_area

ARMS = ("left", "right")


def picture(image) -> np.ndarray:
    """A colour picture as HexaShell works with it: uint8 RGB, 640 x 480 (a larger one of the same
    proportions is shrunk; other sizes stay as they are, and the session refuses them)."""
    out = np.ascontiguousarray(np.asarray(image)[..., :3], dtype=np.uint8)
    height, width = out.shape[:2]
    if width > C.WIDTH and height > C.HEIGHT and width * C.HEIGHT == height * C.WIDTH:
        out = np.ascontiguousarray(cv2.resize(out, (C.WIDTH, C.HEIGHT), interpolation=cv2.INTER_AREA))
    return out


def row_of(action: dict) -> dict:
    """The adapter's row from a driver action (``<arm>_arm_joint_state``, ``<arm>_ee_joint_state``)."""
    row: dict[str, Any] = {}
    for arm in ARMS:
        row[arm] = [float(v) for v in np.asarray(action[f"{arm}_arm_joint_state"], float).reshape(6)]
        grip = float(np.asarray(action[f"{arm}_ee_joint_state"], float).reshape(-1)[0])
        row[f"{arm}_gripper"] = min(1.0, max(0.0, grip))
    return row


class Snapshots:
    """Observations of the adapter (:func:`.adapter._obs_payload`) as snapshots: the flange from the
    joints (the rig's chains), the step from the tick, the pictures of the latest render."""

    def __init__(self, rig, *, physics_ticks: int, task: str, case: str, instruction: str, head_pose=None):
        self.rig = rig
        #: the station's head camera pose where it is not the model's (see session.station_head_pose)
        self.head_pose = None if head_pose is None else np.asarray(head_pose, float)
        self.chains = {arm: arm_chain(arm, rig) for arm in ARMS}
        self.step_limit = int(physics_ticks) // P.TICKS_PER_ROW
        self.info = {"task_name": task, "case": case}
        self.instruction = instruction

    def arms(self, obs: dict) -> dict[str, ArmReading]:
        out = {}
        for arm in ARMS:
            joints = np.asarray(obs[f"{arm}_arm"], float).reshape(6)
            out[arm] = ArmReading(joints=joints, flange=self.chains[arm].flange(joints),
                                  gripper=float(obs[f"{arm}_gripper"]))
        return out

    def snapshot(self, obs: dict, seq: int, previous: Snapshot | None = None) -> Snapshot:
        arms = self.arms(obs)
        images = {cam: picture(obs["rgb"][key]) for cam, key in P.CAMERAS.items() if key in (obs.get("rgb") or {})}
        snap = Snapshot(seq=seq, arms=arms, images=images, instruction=self.instruction,
                        step=int(obs["tick"]) // P.TICKS_PER_ROW, step_limit=self.step_limit,
                        info=dict(self.info, tick=int(obs["tick"])), head_pose=self.head_pose)
        if not images and previous is not None and previous.images:
            # no render this row: the latest pictures, with the arms as they were in them
            snap.images = previous.images
            snap.pictured_arms = previous.arms_in_pictures
            snap.pictures_behind = previous.pictures_behind + 1
            snap.info["pictured_tick"] = previous.info.get("pictured_tick", previous.info.get("tick"))
        else:
            snap.info["pictured_tick"] = int(obs["tick"])
        return snap


class Mind2ActHost(RobotHost):
    """``link``: the episode's :class:`.link.RowLink` (play, closed, over_reason, verdict)."""

    def __init__(self, link, snapshots: Snapshots, first: Snapshot, *, scene=None,
                 log: Callable[[dict], None] | None = None,
                 attach: Callable[[str, np.ndarray, str], None] | None = None,
                 on_step: Callable[[int, dict, Any], None] | None = None, speed=None, rig=None,
                 two_hands: bool = False):
        self.link = link
        self.snapshots = snapshots
        self.seq = first.seq
        #: the row last sent (held by settle): the start pose until the first motion
        self.sent: dict | None = None
        super().__init__(None, first, scene=scene, log=log, attach=attach, on_step=on_step, speed=speed, rig=rig,
                         two_hands=two_hands)

    # -- the episode ---------------------------------------------------------------------------------
    def over(self) -> bool:
        return self.verdict is not None or self.link.closed

    def over_reason(self) -> str:
        return self.link.over_reason()

    def _to_world(self, cam, xy, *, z=None, pair=None):
        """RobotHost's, checked against the episode's table (its top and area), not RoboDojo's."""
        from ...vision.spots import to_world

        return to_world(self, C.check_cam(cam), xy, z=z, pair=pair, table_z=self.rig.table_z,
                        area=table_area(self.rig))

    def dispatch(self, name: str, args: tuple, kwargs: dict) -> Any:
        start = self.seq
        try:
            result = super().dispatch(name, args, kwargs)
        finally:
            # also after a motion that failed part way: what it did is checked, and pictured
            if name in MOTIONS and self.seq != start and not self.over():
                self.settle()
        if name in MOTIONS and self.seq != start and self.over():
            # the runner ended the episode at the still row after the motion (a result task done)
            if self.verdict is None:
                self.verdict = self.link.verdict()
                self.log({"kind": "verdict", "during": name, "step": self.verdict.get("step"), "at_end": True})
            raise Stop(f"{self.over_reason()} (at the end of robot.{name}())")
        return result

    # -- the driver's link to the simulator ------------------------------------------------------
    def act(self, action: dict) -> Snapshot:
        if self.link.closed:
            raise EpisodeOver(self.link.verdict())
        row = row_of(action)
        return self._play(row, more=True, render=False, action=action)

    def settle(self) -> None:
        """One row that holds the robot where it was last sent, ends the runner's chunk (a result task is
        checked after it) and has the cameras rendered after it."""
        if self.link.closed:
            return
        row = self.sent or self._hold()
        try:
            self._play(row, more=False, render=True, action=None)
        except EpisodeOver:
            pass

    def refresh(self) -> None:
        """Pictures of the robot as it is now (one still row, when the latest pictures are older)."""
        if self.snap.pictures_behind and not self.link.closed:
            self.settle()

    def _hold(self) -> dict:
        arms = self.snap.arms
        row: dict[str, Any] = {}
        for arm in ARMS:
            row[arm] = [float(v) for v in arms[arm].joints]
            row[f"{arm}_gripper"] = float(self.driver.grip_goal[arm])
        return row

    def _play(self, row: dict, *, more: bool, render: bool, action) -> Snapshot:
        obs = self.link.play(row, more=more, render=render)
        if obs is None:
            raise EpisodeOver(self.link.verdict())
        self.sent = row
        self.seq += 1
        self.snap = self.snapshots.snapshot(obs, self.seq, previous=self.snap)
        self.on_step(self.seq, obs, row if action is not None else {"hold": row})
        return self.snap

    # -- pictures ----------------------------------------------------------------------------------
    def pictures_now(self, cams=None) -> dict[str, np.ndarray]:
        self.refresh()
        return self.snap.images
