"""Public HTTP adapter behavior, calibrated geometry and the real HexaShell cell loop."""

import dataclasses
import io
import json
import math

import httpx
import numpy as np
import pytest
from PIL import Image

from hexashell.benches.mind2act.harbor import DeviceLink, DeviceSnapshots, HarborSession
from hexashell.benches.mind2act.rig import MIND2ACT
from hexashell.geometry import pose_from_xyzwxyz
from hexashell.motion import ik
from hexashell.motion.chain import arm_chain
from hexashell.motion.driver import Driver
from hexashell.motion.pose import rotation_of
from hexashell.runtime.episode import Episode, Settings
from hexashell.vision import cameras as C


class Devices:
    def __init__(self):
        self.requests = []
        self.error = None
        q = [0., 1.1344640255, 1.7453292608, -1.1344640255, 0., 0.]
        self.state = {}
        for arm in ("left", "right"):
            self.state.update({f"{arm}_arm": q[:], f"{arm}_gripper": 1.,
                               f"{arm}_base_pose": [*MIND2ACT.bases[arm][0], math.sqrt(.5), 0., 0., math.sqrt(.5)],
                               f"{arm}_ee_pose": [0., 0., 1., 1., 0., 0., 0.]})
        self.calibration = {}
        for name in ("head", "left_wrist", "right_wrist"):
            mount = {"type": "static"} if name == "head" else {
                "type": "link", "arm": name.split("_")[0], "parent_link": "link6",
                "link_T_cam_cv": (C.WRIST_MOUNT @ np.diag([1., -1., -1., 1.])).tolist()}
            self.calibration[name] = {"resolution": [640, 480],
                                      "intrinsic_cv": [[420., 0., 317.], [0., 430., 241.], [0., 0., 1.]],
                                      "cam2world_gl": C.HEAD_POSE.tolist(), "mount": mount}
        self.spec = {"protocol_version": "m2a-device/1.0", "control_hz": 30, "physics_hz": 120,
                     "instruction": "Observe the task and wait briefly.", "camera_calibration": self.calibration}
        buf = io.BytesIO()
        Image.fromarray(np.zeros((480, 640, 3), np.uint8)).save(buf, format="PNG")
        self.png = buf.getvalue()

    def handle(self, request):
        self.requests.append(request)
        assert request.headers["Authorization"] == "Bearer test-token"
        path = request.url.path
        if path == "/spec":
            return httpx.Response(200, json=self.spec)
        if path == "/robot/state":
            return httpx.Response(200, json=self.state)
        if path.startswith("/camera/"):
            return httpx.Response(200, content=self.png)
        assert path == "/robot/trajectory" and request.method == "POST"
        if self.error:
            return httpx.Response(409, json=self.error)
        body = json.loads(request.content)
        self.state["left_arm"] = body["positions"][-1][:6]
        self.state["right_arm"] = body["positions"][-1][6:]
        self.state["left_gripper"], self.state["right_gripper"] = body["gripper"][-1]
        return httpx.Response(200, json=self.state)

    def link(self):
        return DeviceLink("http://devices.test", "test-token", transport=httpx.MockTransport(self.handle))


def test_reads_and_finish_do_not_execute_actions():
    devices = Devices()
    link = devices.link()
    assert link.read()["rgb"]["head"].shape == (480, 640, 3)
    link.finish("done")
    link.wait_close()
    assert all(r.method == "GET" for r in devices.requests)
    assert link.rows == 0


def test_joint_order_grippers_and_end_are_distinct_from_failures():
    devices = Devices()
    link = devices.link()
    row = {"left": [0.1] * 6, "right": [-0.2] * 6, "left_gripper": .3, "right_gripper": .7}
    assert link.play(row)["left_arm"] == row["left"]
    assert json.loads(devices.requests[-1].content) == {
        "arm": "both", "positions": [[.1] * 6 + [-.2] * 6], "gripper": [[.3, .7]]}
    devices.error = {"error": "taken", "message": "another client owns the episode"}
    with pytest.raises(httpx.HTTPStatusError):
        link.play(row)
    assert not link.closed
    devices.error = {"error": "ended", "done": True}
    assert link.play(row) is None and link.closed
    assert link.rows == 1
    link.wait_close()


def test_transport_failure_is_not_retried():
    devices = Devices()
    link = devices.link()
    calls = []

    def fail(request):
        calls.append(request)
        raise httpx.ReadTimeout("response lost after action", request=request)

    link.client.close()
    link.client = httpx.Client(base_url="http://devices.test", transport=httpx.MockTransport(fail))
    with pytest.raises(httpx.ReadTimeout):
        link.play({"left": [0.] * 6, "right": [0.] * 6, "left_gripper": 0., "right_gripper": 1.})
    assert len(calls) == 1 and not link.closed
    link.wait_close()


def test_calibration_uses_measured_flange_and_image_time():
    devices = Devices()
    link = devices.link()
    snapshots = DeviceSnapshots(devices.calibration)
    first = snapshots.snapshot(link.observation(render=True), 0)
    cams = C.cameras_for(first)
    assert cams["head"].fx == 420 and cams["head"].fy == 430
    assert cams["head"].cx == 317 and cams["head"].cy == 241
    expected = pose_from_xyzwxyz(devices.state["left_ee_pose"]) @ C.WRIST_MOUNT
    np.testing.assert_allclose(cams["left_wrist"].pose, expected)
    obs = link.observation()
    obs["left_ee_pose"] = [0.2, 0., 1., 1., 0., 0., 0.]
    after = snapshots.snapshot(obs, 1, first)
    np.testing.assert_allclose(C.cameras_for(after)["left_wrist"].pose, expected)
    obs["rgb"] = first.images
    refreshed = snapshots.snapshot(obs, 1, after)
    assert C.cameras_for(refreshed)["left_wrist"].position[0] == pytest.approx(expected[0, 3] + .2)
    link.wait_close()


def test_scripted_episode_reads_moves_and_exits_without_extra_hold(tmp_path):
    devices = Devices()
    link = devices.link()
    cells = tmp_path / "cells.py"
    cells.write_text("# %%\nrobot.look('all', tile=True)\nprint(robot.camera('head'))\n"
                     "print(robot.to_world('head', (320, 240), z=0.8))\nrobot.wait(3)\nrobot.look('head')\n")
    settings = Settings(script=str(cells), sam3_url="", ladder=False, max_turns=4, budget_s=60)
    episode = Episode(HarborSession(link), settings, tmp_path / "episodes")
    episode.run()
    result = json.loads((episode.rec.dir / "result.json").read_text())
    assert not result["errors"], result["errors"]
    assert not episode.session.host.rig.table_known
    cells = [json.loads(line) for line in (episode.rec.dir / "cells.jsonl").read_text().splitlines()]
    assert not [cell["error"] for cell in cells if cell.get("error")]
    actions = [r for r in devices.requests if r.method == "POST"]
    assert len(actions) == 3
    assert link.finished and result["verdict"]["success"] is None
    prompt = (episode.rec.dir / "prompt.md").read_text()
    assert "No extra 30-second holding period" in prompt
    assert "task card's score table" not in prompt


def test_unknown_table_does_not_reject_lower_work_surface():
    devices = Devices()
    link = devices.link()
    snap = DeviceSnapshots(devices.calibration).snapshot(link.observation(), 0)
    rig = dataclasses.replace(MIND2ACT, table_known=False)
    for arm, reading in snap.arms.items():
        reading.flange = arm_chain(arm, rig).flange(reading.joints)
    driver = Driver(None, snap, rig=rig)
    move = driver.goto("right", (.32, -.012, .735), pitch=90, yaw=0, dry_run=True)
    assert move.reached, str(move)
    assert ik.lowest_z(rotation_of(90, 0, 0), rig) == -math.inf
    known = rig.on_table(.768)
    assert known.table_known
    guarded = Driver(None, snap, rig=known)
    refused = guarded.goto("right", (.32, -.012, .735), pitch=90, yaw=0, dry_run=True)
    assert not refused.reached and "table top" in str(refused)
    link.wait_close()
