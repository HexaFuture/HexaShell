"""Run HexaShell against the public Mind2Act Harbor HTTP device API.

    ROBOT_DEVICE_URL=http://simulator:8765 M2A_TOKEN=... \
      python -m hexashell.benches.mind2act.harbor --out /logs/agent/episodes

Only public HTTP observations and actions enter this process. Harbor owns the
simulator, finalization and scoring. Actions are never retried after a transport
error, since the simulator may already have executed them.
"""

from __future__ import annotations

import argparse
import dataclasses
import io
import json
import os
import time
from pathlib import Path

import httpx
import numpy as np
from PIL import Image

from ...errors import Refused
from ...geometry import pose_from_xyzwxyz
from ...motion.ik import speed_named
from ...runtime.episode import Episode
from ...runtime.session import Session
from ...state import ArmReading, Snapshot
from . import protocol as P
from .host import Mind2ActHost
from .link import settings_for
from .rig import rig_for, row_speed


class DeviceLink:
    """The row interface used by HexaShell, backed only by public device routes."""

    def __init__(self, url: str, token: str, *, transport=None):
        if not token:
            raise ValueError("M2A_TOKEN is required")
        self.client = httpx.Client(base_url=url.rstrip("/"), headers={"Authorization": f"Bearer {token}"},
                                   timeout=httpx.Timeout(660, connect=10), trust_env=False, transport=transport)
        self.closed = False
        self.finished = False
        self.finish_reason = None
        self.rows = 0
        self.seconds = 0.0
        self.spec = self.get("/spec")
        if (self.spec.get("protocol_version") != "m2a-device/1.0"
                or self.spec.get("control_hz") != 30 or self.spec.get("physics_hz") != 120):
            raise ValueError("expected m2a-device/1.0 with 30 Hz control and 120 Hz physics")
        self.state = self.get("/robot/state")

    def get(self, path):
        response = self.client.get(path)
        response.raise_for_status()
        return response.json()

    def observation(self, *, render=False):
        obs = {**self.state, "instruction": self.spec["instruction"], "submitted_rows": self.rows}
        if render:
            obs["rgb"] = {}
            for camera in P.CAMERAS:
                response = self.client.get(f"/camera/{camera}")
                response.raise_for_status()
                with Image.open(io.BytesIO(response.content)) as image:
                    obs["rgb"][camera] = np.array(image.convert("RGB"))
        return obs

    def read(self):
        self.state = self.get("/robot/state")
        return self.observation(render=True)

    def play(self, row, *, more=True, render=False):
        if self.closed or self.finished:
            return None
        body = {"arm": "both", "positions": [list(row["left"]) + list(row["right"])],
                "gripper": [[row["left_gripper"], row["right_gripper"]]]}
        started = time.monotonic()
        try:
            response = self.client.post("/robot/trajectory", json=body)
            if response.status_code == 409:
                detail = response.json()
                if detail.get("error") == "ended" and detail.get("done") is True:
                    self.closed = True
                    return None
            response.raise_for_status()
            self.state = response.json()
            self.rows += 1
            return self.observation(render=render)
        finally:
            self.seconds += time.monotonic() - started

    def finish(self, reason):
        self.finished = True
        self.finish_reason = reason

    def wait_close(self):
        self.client.close()

    def over_reason(self):
        return "your control has finished" if self.finished else "the device server ended the episode"

    def verdict(self):
        return {"success": None, "judged_by": "Harbor's official verifier after the agent exits",
                "step": self.rows, "step_limit": None,
                "ended_by": "ours" if self.finished else "server" if self.closed else None}

    def report(self):
        return {"submitted_rows": self.rows, "http_action_s": round(self.seconds, 3), "closed": self.closed,
                "finished": self.finished, "finish_reason": self.finish_reason,
                "count_note": "Accepted control rows; the server does not expose exact executed ticks or score."}


class DeviceSnapshots:
    """Measured flange poses and calibrated RGB; no private layout or budget data."""

    def __init__(self, calibration):
        self.calibration = calibration
        if set(P.CAMERAS) - set(calibration):
            raise ValueError("the device must publish calibration for all three cameras")

    def snapshot(self, obs, seq, previous=None):
        arms = {arm: ArmReading(np.asarray(obs[f"{arm}_arm"], float),
                                pose_from_xyzwxyz(obs[f"{arm}_ee_pose"]), float(obs[f"{arm}_gripper"]))
                for arm in ("left", "right")}
        snap = Snapshot(seq=seq, arms=arms, images=obs.get("rgb", {}), instruction=obs["instruction"],
                        step=obs["submitted_rows"], camera_calibration=self.calibration)
        if not snap.images and previous is not None:
            snap.images = previous.images
            snap.pictured_arms = previous.arms_in_pictures
            snap.pictures_behind = previous.pictures_behind + 1
        return snap


class DeviceHost(Mind2ActHost):
    """Refresh pictures without moving; retain HexaShell's motion and perception tools."""

    def settle(self):
        if not self.link.closed:
            obs = self.link.read()
            self.snap = self.snapshots.snapshot(obs, self.seq)
            self.on_step(self.seq, obs, None)

    def _to_world(self, cam, xy, *, z=None, pair=None):
        if z is None and pair is None and self.scene is None:
            raise Refused("Harbor does not publish table height; provide z from visual measurement or a camera pair")
        if not self.rig.table_known:
            from ...vision.spots import to_world

            return to_world(self, cam, xy, z=z, pair=pair, table_z=-float("inf"))
        return super()._to_world(cam, xy, z=z, pair=pair)


class HarborSession(Session):
    bench = "mind2act"
    deadline_budgets = 1

    def __init__(self, link, *, instruction=None):
        super().__init__({"task_name": "mind2act-harbor", "eval_seed": "single-episode"})
        self.link = link
        self.extra_instruction = instruction
        self.host = None
        self.first = None

    def prompt_variant(self):
        return "harbor"

    def open(self, settings, rec, attach):
        self.rec = rec
        station = {"bases": {arm: {"xyz": self.link.state[f"{arm}_base_pose"][:3],
                                   "wxyz": self.link.state[f"{arm}_base_pose"][3:]}
                             for arm in ("left", "right")}}
        rig = dataclasses.replace(rig_for(station), table_known=False)
        self.snapshots = DeviceSnapshots(self.link.spec["camera_calibration"])
        self.first = self.snapshots.snapshot(self.link.observation(render=True), 0)
        scene = None
        if settings.sam3_url:
            from .scene import Mind2ActScene
            scene = Mind2ActScene(settings.sam3_url, log=rec.event)
        self.host = DeviceHost(self.link, self.snapshots, self.first, scene=scene, log=rec.event, attach=attach,
                               on_step=self._log_state, speed=row_speed(speed_named(settings.motion)), rig=rig)
        self.perception = scene is not None
        rec.write_json("device-spec.json", self.link.spec)
        self._log_state(0, self.link.observation(), None)

    def _log_state(self, seq, obs, row):
        self.rec.state({"seq": seq, "submitted_rows": obs["submitted_rows"],
                        "state": {k: v for k, v in obs.items() if k != "rgb"}, "row": row})

    def conclude(self, timeout_s):
        if not self.link.closed:
            self.link.finish("done")
        return self.verdict

    def close(self):
        try:
            if self.host is not None and self.host.scene is not None:
                self.host.scene.close()
        finally:
            self.link.wait_close()

    @property
    def over(self):
        return self.link.closed

    @property
    def verdict(self):
        return self.link.verdict()

    @property
    def step(self):
        return self.link.rows

    @property
    def step_limit(self):
        return None

    @property
    def instruction(self):
        return self.link.spec["instruction"]

    def dispatch(self, name, args, kwargs):
        return self.host.dispatch(name, args, kwargs)

    def frames(self):
        return {} if self.host is None else dict(self.host.snap.images)

    def start_pictures(self):
        return list(self.first.images.items())

    def over_text(self):
        return f"The episode is over: {self.link.over_reason()}."

    def nudge_text(self):
        return ("Continue with the python tool, or call finish if your work is complete or further actions would risk "
                "the result. The device reports episode termination on an action, not on image reads.")

    def card(self, settings):
        from ...motion.driver import display_angles

        lines = ["# Task card", "", "Live task instruction from the benchmark:", self.instruction, "",
                 "The device publishes three RGB cameras, measured robot poses and camera calibration.",
                 "Only actions advance simulation, at 30 control rows per simulated second.",
                 "The server does not publish its remaining physical budget, score, object poses or table height.",
                 "Step counts shown by tools count submitted rows; the last row may be cut short by the server.",
                 "No measured table plane is available; motions do not enforce a fixed table height.",
                 "Use RGB and calibrated views to verify surface heights, including on raised or lower stations.",
                 "robot.camera() returns the actual calibration. Measured flange poses are link6, not fingertips.",
                 "Start grasp poses (robot.home returns here):"]
        for arm, pose in self.host.driver.start_pose.items():
            pitch, yaw, roll = display_angles(pose[:3, :3])
            lines.append(f"{arm}: xyz {pose[:3, 3].round(4).tolist()}, pitch {pitch:.1f}, yaw {yaw:.1f}, roll {roll:.1f}")
        if self.extra_instruction:
            lines += ["", "The Harbor description below also documents a generic shell/SDK interface.",
                      "In this HexaShell run, use robot tools instead: cells cannot read /opt/devices or call HTTP.",
                      "The adapter already handles device access, calibration and joint trajectory execution.",
                      "Harbor task instruction:", self.extra_instruction]
        return "\n".join(lines), {"task": "mind2act-harbor", "skill": False, "calibration": "public HTTP"}

    def report(self, finish):
        return {"mind2act_harbor": self.link.report()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--instruction", type=Path)
    parser.add_argument("--config")
    parser.add_argument("--set", action="append", default=[])
    args = parser.parse_args(argv)
    settings = settings_for(args.config, ["sam3_url=", "skills=false", "budget_s=1500", *args.set])
    if settings.skills:
        parser.error("this adapter does not load task-specific training notes")
    link = DeviceLink(os.environ.get("ROBOT_DEVICE_URL", "http://simulator:8765"), os.environ.get("M2A_TOKEN", ""))
    session = HarborSession(link, instruction=args.instruction.read_text() if args.instruction else None)
    episode = Episode(session, settings, args.out)
    episode.run()
    result = json.loads((episode.rec.dir / "result.json").read_text())
    summary = {"record": str(episode.rec.dir), "end": episode.end, "turns": episode.turns,
               "errors": result.get("errors"), "tokens": episode.tokens, **link.report()}
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary), flush=True)
    return 1 if result.get("errors") or episode.end in ("error", "gateway_error") else 0


if __name__ == "__main__":
    raise SystemExit(main())
