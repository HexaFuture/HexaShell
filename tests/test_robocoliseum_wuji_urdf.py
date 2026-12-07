"""RoboColiseum Season II, the dexmanip board's Wuji hands: wuji.py's hand-copied model against GenieSim's own
description of the robot, ``G2_crsB_wuji.urdf``, read as XML data only (GenieSim's files are untrusted: parsed with
xml.etree, never imported or run).

The file is $HEXASHELL_WUJI_URDF, by default the one in the GenieSim checkout the bench runs (``protocol.PKG``; on
the team's machines genie_sim_main_20261117's); the tests on it skip where it is absent.  They pin what wuji.py
copied by hand: the hands' mount on the arms' end links (``_BASE``), the finger chains and their pad links
(``_CHAINS``), the joints' ranges (``LIMITS``), the joints' types and each hand's tree with no coupled (mimic)
joints, the joints' axes (finger_frames turns every joint about its link's +y but the left thumb's joint 2, about
-y: a flipped axis would break it silently) and, all of it at once, finger_frames against the URDF's own forward
kinematics.  The pads' faces (``_PATCH``, ``TIP_PATCH``, ``CLAMP_FACE``) were measured on the meshes and are not
checked here.

The same checks also run on a file written from wuji.py's own numbers in a tmp dir, as they are and with one thing
changed, so that what they report is tested on every machine.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import pytest

from hexashell.benches.robocoliseum import protocol as P
from hexashell.benches.robocoliseum import wuji

#: the environment variable that names the URDF to check
URDF_VARIABLE = "HEXASHELL_WUJI_URDF"
#: the robot's description in a geniesim_benchmark package (where wuji.py's numbers were read)
URDF_IN_PACKAGE = Path("app") / "robot_cfg" / "G2_crsB_wuji" / "G2_crsB_wuji.urdf"
#: the URDF's letter for each side in its names (hand_l_..., arm_r_end_link)
SIDE_LETTER = {"left": "l", "right": "r"}
#: how far (m, or a rotation's entry) finger_frames may be from the URDF's forward kinematics: the same numbers
#: multiplied another way, so only rounding while the copy is exact (4.4e-16 on genie_sim_main_20261117's file,
#: the copied numbers themselves are equal, the largest difference 0.0)
FK_TOLERANCE = 1e-9
#: random joint vectors per hand in that comparison (besides all joints at 0): every joint turned many times over
FK_SAMPLES = 20


@dataclass(frozen=True)
class Joint:
    """One URDF joint as data: its type, parent and child links, origin (xyz m, rpy rad), axis, range (lower, upper
    rad; None without a limit) and the joint it copies (mimic; '' none)."""

    name: str
    type: str
    parent: str
    child: str
    xyz: tuple = (0.0, 0.0, 0.0)
    rpy: tuple = (0.0, 0.0, 0.0)
    axis: tuple = (1.0, 0.0, 0.0)
    limit: tuple | None = None
    mimic: str = ""


def _urdf_path() -> Path:
    return Path(os.environ.get(URDF_VARIABLE) or P.PKG / URDF_IN_PACKAGE)


def _floats(text: str | None, default: tuple) -> tuple:
    return default if text is None else tuple(float(v) for v in text.split())


def _read_joints(path) -> dict[str, Joint]:
    """The URDF's joints by name, as data (xml.etree; nothing in the file is run).  A missing origin, axis or range
    bound takes URDF's default: zero, x, zero."""
    joints = {}
    for el in ET.parse(path).getroot().findall("joint"):
        origin, axis, limit, mimic = (el.find(tag) for tag in ("origin", "axis", "limit", "mimic"))
        name = el.get("name")
        assert name not in joints, f"the joint {name} is in the URDF twice"
        joints[name] = Joint(
            name=name, type=el.get("type"), parent=el.find("parent").get("link"), child=el.find("child").get("link"),
            xyz=_floats(None if origin is None else origin.get("xyz"), (0.0, 0.0, 0.0)),
            rpy=_floats(None if origin is None else origin.get("rpy"), (0.0, 0.0, 0.0)),
            axis=_floats(None if axis is None else axis.get("xyz"), (1.0, 0.0, 0.0)),
            limit=None if limit is None else (float(limit.get("lower", 0.0)), float(limit.get("upper", 0.0))),
            mimic="" if mimic is None else mimic.get("joint") or "?")
    return joints


def _end_link(side: str) -> str:
    """The arm's end link, the frame wuji's points are in."""
    return f"arm_{SIDE_LETTER[side]}_end_link"


def _mount(side: str) -> str:
    return f"hand_{SIDE_LETTER[side]}_base_joint"


def _finger_joint(side: str, finger: str, k: int) -> str:
    """The URDF's name of a finger's joint k + 1 (k 0..3, as in wuji's 20)."""
    return f"hand_{SIDE_LETTER[side]}_{finger}_joint{k + 1}"


def _pad_joint(side: str, finger: str) -> str:
    return f"hand_{SIDE_LETTER[side]}_{finger}_pad_joint"


def _axis_assumed(side: str, finger: str, k: int) -> tuple:
    """The axis wuji.finger_frames turns a finger's joint k + 1 about: its link's y, but the left thumb's joint 2
    the other way (finger_frames negates that angle)."""
    return (0.0, -1.0, 0.0) if (side, finger, k) == ("left", "thumb", 1) else (0.0, 1.0, 0.0)


def _wuji_joints() -> dict[str, Joint]:
    """The hands as wuji.py has them, as URDF joints with GenieSim's joint and link names."""
    out = {}
    for side in wuji.SIDES:
        s = SIDE_LETTER[side]
        base = f"hand_{s}_base_link"
        xyz, rpy = wuji._BASE[side]
        out[_mount(side)] = Joint(name=_mount(side), type="fixed", parent=_end_link(side), child=base, xyz=xyz,
                                  rpy=rpy)
        for finger in wuji.FINGERS:
            chain, parent = wuji._CHAINS[side][finger], base
            for k in range(4):
                name, child = _finger_joint(side, finger, k), f"hand_{s}_{finger}_link{k + 1}"
                out[name] = Joint(name=name, type="revolute", parent=parent, child=child, xyz=chain[k][0],
                                  rpy=chain[k][1], axis=_axis_assumed(side, finger, k),
                                  limit=tuple(float(v) for v in wuji.LIMITS[wuji.FIRST[finger] + k]))
                parent = child
            pad = _pad_joint(side, finger)
            out[pad] = Joint(name=pad, type="fixed", parent=parent, child=f"hand_{s}_{finger}_pad_link", xyz=chain[4])
    return out


# -- the checks: each lists how the URDF's hands differ from wuji.py's (empty: not at all) ----------------------
def _mount_mismatches(joints: dict[str, Joint]) -> list[str]:
    """The hands' mounts against _BASE: on the arm's end link, the origin exactly."""
    out = []
    for side in wuji.SIDES:
        j = joints.get(_mount(side))
        if j is None:
            out.append(f"no joint {_mount(side)}")
            continue
        if j.parent != _end_link(side):
            out.append(f"{j.name}: on {j.parent}, wuji's hand is on {_end_link(side)}")
        if (j.xyz, j.rpy) != wuji._BASE[side]:
            out.append(f"{j.name}: xyz {j.xyz} rpy {j.rpy}, wuji's _BASE {wuji._BASE[side]}")
    return out


def _chain_mismatches(joints: dict[str, Joint]) -> list[str]:
    """The fingers against _CHAINS: each a plain chain from the hand's base link (joint 1 on it, each next joint on
    the last one's link, the pad on link 4), the origins exactly, the pads' without a rotation (wuji puts none)."""
    out = []
    for side in wuji.SIDES:
        mount = joints.get(_mount(side))
        for finger in wuji.FINGERS:
            chain = wuji._CHAINS[side][finger]
            parent = None if mount is None else mount.child
            for k in range(4):
                name = _finger_joint(side, finger, k)
                j = joints.get(name)
                if j is None:
                    out.append(f"no joint {name}")
                    parent = None
                    continue
                if parent is not None and j.parent != parent:
                    out.append(f"{name}: on {j.parent}, not on {parent}")
                if (j.xyz, j.rpy) != chain[k]:
                    out.append(f"{name}: xyz {j.xyz} rpy {j.rpy}, wuji's {chain[k]}")
                parent = j.child
            pad = joints.get(_pad_joint(side, finger))
            if pad is None:
                out.append(f"no joint {_pad_joint(side, finger)}")
                continue
            if parent is not None and pad.parent != parent:
                out.append(f"{pad.name}: on {pad.parent}, not on {parent}")
            if (pad.xyz, pad.rpy) != (chain[4], (0.0, 0.0, 0.0)):
                out.append(f"{pad.name}: xyz {pad.xyz} rpy {pad.rpy}, wuji's xyz {chain[4]}, no rotation")
    return out


def _limit_mismatches(joints: dict[str, Joint]) -> list[str]:
    """The finger joints' ranges against LIMITS, exactly, on both hands."""
    out = []
    for side in wuji.SIDES:
        for finger in wuji.FINGERS:
            for k in range(4):
                j = joints.get(_finger_joint(side, finger, k))
                want = tuple(float(v) for v in wuji.LIMITS[wuji.FIRST[finger] + k])
                if j is not None and j.limit != want:
                    out.append(f"{j.name}: range {j.limit}, wuji's LIMITS {want}")
    return out


def _below(joints: dict[str, Joint], link: str) -> list[Joint]:
    """Every joint in the tree below a link."""
    children: dict[str, list[Joint]] = {}
    for j in joints.values():
        children.setdefault(j.parent, []).append(j)
    out, todo, seen = [], [link], {link}
    while todo:
        for j in children.get(todo.pop(), []):
            out.append(j)
            if j.child not in seen:
                seen.add(j.child)
                todo.append(j.child)
    return out


def _type_mismatches(joints: dict[str, Joint]) -> list[str]:
    """The joints' types and the hands' trees against wuji's: the 20 finger joints revolute, the mounts and the
    pads fixed; below each arm's end link no other joint that moves, and none that copies another (mimic): wuji
    drives every joint on its own."""
    out = []
    for side in wuji.SIDES:
        fingers = [_finger_joint(side, f, k) for f in wuji.FINGERS for k in range(4)]
        fixed = [_mount(side)] + [_pad_joint(side, f) for f in wuji.FINGERS]
        for names, kind in ((fingers, "revolute"), (fixed, "fixed")):
            for name in names:
                j = joints.get(name)
                if j is not None and j.type != kind:
                    out.append(f"{name}: {j.type}, wuji's is {kind}")
        below = _below(joints, _end_link(side))
        moving = {j.name for j in below if j.type != "fixed"}
        if moving != set(fingers):
            out.append(f"below {_end_link(side)}: joints that move but are not wuji's {sorted(moving - set(fingers))}, "
                       f"wuji's joints that do not {sorted(set(fingers) - moving)}")
        coupled = [f"{j.name} copies {j.mimic}" for j in below if j.mimic]
        if coupled:
            out.append(f"below {_end_link(side)}: mimic joints {coupled}")
    return out


def _axis_mismatches(joints: dict[str, Joint]) -> list[str]:
    """The finger joints' axes against the ones finger_frames turns them about, exactly."""
    out = []
    for side in wuji.SIDES:
        for finger in wuji.FINGERS:
            for k in range(4):
                j, want = joints.get(_finger_joint(side, finger, k)), _axis_assumed(side, finger, k)
                if j is not None and j.axis != want:
                    out.append(f"{j.name}: axis {j.axis}, finger_frames turns it about {want}")
    return out


CHECKS = (_mount_mismatches, _chain_mismatches, _limit_mismatches, _type_mismatches, _axis_mismatches)


# -- the URDF's forward kinematics, on its own (URDF's conventions, none of wuji's or geometry's code) ------------
def _turn(axis, angle: float) -> np.ndarray:
    """The rotation by angle (rad) about an axis (Rodrigues)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def _transform(rotation: np.ndarray, xyz) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = xyz
    return t


def _origin(j: Joint) -> np.ndarray:
    """A joint's origin: rpy turns about the fixed x, then y, then z."""
    roll, pitch, yaw = j.rpy
    return _transform(_turn((0, 0, 1), yaw) @ _turn((0, 1, 0), pitch) @ _turn((1, 0, 0), roll), j.xyz)


def _urdf_finger_frames(joints: dict[str, Joint], side: str, q) -> dict[str, list[np.ndarray]]:
    """wuji.finger_frames from the URDF alone: per finger, its frames in the arm's end link after each of joints
    1..4 turned to q (the joints' positions, as the wire carries them), then its pad."""
    q = np.asarray(q, float).reshape(20)
    mount = _origin(joints[_mount(side)])
    out = {}
    for i, finger in enumerate(wuji.FINGERS):
        t, frames = mount, []
        for k in range(4):
            j = joints[_finger_joint(side, finger, k)]
            t = t @ _origin(j) @ _transform(_turn(j.axis, q[4 * i + k]), (0.0, 0.0, 0.0))
            frames.append(t)
        frames.append(t @ _origin(joints[_pad_joint(side, finger)]))
        out[finger] = frames
    return out


def _frames_difference(joints: dict[str, Joint]) -> float:
    """The largest difference between wuji.finger_frames and the URDF's forward kinematics, over every frame of both
    hands, at all joints 0 and at FK_SAMPLES random joint vectors within LIMITS."""
    rng = np.random.default_rng(0)
    worst = 0.0
    for side in wuji.SIDES:
        for q in [np.zeros(20)] + [rng.uniform(wuji.LIMITS[:, 0], wuji.LIMITS[:, 1]) for _ in range(FK_SAMPLES)]:
            ours, theirs = wuji.finger_frames(side, q), _urdf_finger_frames(joints, side, q)
            for finger in wuji.FINGERS:
                worst = max(worst, max(float(np.abs(a - b).max()) for a, b in zip(ours[finger], theirs[finger])))
    return worst


# -- GenieSim's file ---------------------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def genie_sim_joints() -> dict[str, Joint]:
    path = _urdf_path()
    if not (path.is_file() and os.access(path, os.R_OK)):
        pytest.skip(f"no readable Wuji URDF at {path} (set {URDF_VARIABLE})")
    return _read_joints(path)


def _same(lines: list[str]) -> None:
    """Pass where a check found nothing; else fail listing every difference in full."""
    assert not lines, f"{_urdf_path()} differs from wuji.py:\n" + "\n".join(lines)


def test_the_hands_are_mounted_on_the_arms_end_links_as_wuji_has_them(genie_sim_joints):
    _same(_mount_mismatches(genie_sim_joints))


def test_the_finger_chains_and_their_pads_are_wujis(genie_sim_joints):
    _same(_chain_mismatches(genie_sim_joints))


def test_the_joint_ranges_are_wujis_limits_on_both_hands(genie_sim_joints):
    _same(_limit_mismatches(genie_sim_joints))


def test_each_hand_has_its_twenty_revolute_joints_and_no_mimic_joint(genie_sim_joints):
    _same(_type_mismatches(genie_sim_joints))


def test_every_finger_joint_turns_about_the_axis_finger_frames_assumes(genie_sim_joints):
    _same(_axis_mismatches(genie_sim_joints))


def test_finger_frames_is_the_urdfs_forward_kinematics(genie_sim_joints):
    _same([f"no joint {name}" for name in sorted(set(_wuji_joints()) - set(genie_sim_joints))])
    difference = _frames_difference(genie_sim_joints)
    assert difference < FK_TOLERANCE, f"finger_frames is up to {difference:.3g} off the URDF's forward kinematics"


# -- the checks on a file written from wuji.py's numbers ---------------------------------------------------------
def _text(values) -> str:
    return " ".join(repr(float(v)) for v in values)  # repr: the float back exactly


def _write_urdf(path: Path, joints) -> None:
    """A URDF of these joints and bare links, laid out as GenieSim's is."""
    robot = ET.Element("robot", name="wuji_hands")
    for link in sorted({j.parent for j in joints} | {j.child for j in joints}):
        ET.SubElement(robot, "link", name=link)
    for j in joints:
        el = ET.SubElement(robot, "joint", name=j.name, type=j.type)
        ET.SubElement(el, "origin", xyz=_text(j.xyz), rpy=_text(j.rpy))
        ET.SubElement(el, "parent", link=j.parent)
        ET.SubElement(el, "child", link=j.child)
        if j.type != "fixed":
            ET.SubElement(el, "axis", xyz=_text(j.axis))
        if j.limit is not None:
            ET.SubElement(el, "limit", lower=repr(float(j.limit[0])), upper=repr(float(j.limit[1])), effort="1",
                          velocity="1")
        if j.mimic:
            ET.SubElement(el, "mimic", joint=j.mimic)
    ET.ElementTree(robot).write(path)


def test_the_urdf_path_comes_from_the_environment_or_else_the_bench_checkout(monkeypatch, tmp_path):
    monkeypatch.setenv(URDF_VARIABLE, str(tmp_path / "hands.urdf"))
    assert _urdf_path() == tmp_path / "hands.urdf"
    monkeypatch.delenv(URDF_VARIABLE)
    assert _urdf_path() == P.PKG / "app" / "robot_cfg" / "G2_crsB_wuji" / "G2_crsB_wuji.urdf"


def test_a_urdf_written_from_wuji_passes_every_check(tmp_path):
    path = tmp_path / "hands.urdf"
    _write_urdf(path, _wuji_joints().values())
    joints = _read_joints(path)
    assert len(joints) == 2 * (1 + 5 * 5)
    assert {check.__name__: check(joints) for check in CHECKS} == {check.__name__: [] for check in CHECKS}
    # finger_frames turns the joints about the axes _axis_assumed gives
    assert _frames_difference(joints) < FK_TOLERANCE


@pytest.mark.parametrize("name, fields, checks, moves", [
    # the left thumb's joint 2 turned about +y as every other joint is: finger_frames would not follow it
    pytest.param("hand_l_thumb_joint2", {"axis": (0.0, 1.0, 0.0)}, (_axis_mismatches,), True,
                 id="left_thumb_joint2_axis_flipped"),
    pytest.param("hand_r_index_joint2", {"axis": (0.0, 0.0, 1.0)}, (_axis_mismatches,), True, id="index_joint2_axis_z"),
    pytest.param("hand_r_index_joint1", {"limit": (-0.1585, 1.5)}, (_limit_mismatches,), False,
                 id="index_joint1_range"),
    pytest.param("hand_r_middle_joint3", {"xyz": (0.0, 0.0049, 0.04361769)}, (_chain_mismatches,), True,
                 id="middle_joint3_origin"),
    pytest.param("hand_l_pinky_pad_joint", {"rpy": (0.0, 0.0, 0.1)}, (_chain_mismatches,), True,
                 id="pinky_pad_turned"),
    pytest.param("hand_l_ring_joint2", {"parent": "hand_l_base_link"}, (_chain_mismatches,), False,
                 id="ring_joint2_on_the_base_link"),
    pytest.param("hand_r_base_joint", {"rpy": (0.0, 0.0, math.pi / 2)}, (_mount_mismatches,), True,
                 id="right_mount_yaw"),
    # the left hand on another link: nothing of it below the left arm's end link any more
    pytest.param("hand_l_base_joint", {"parent": "arm_l_link7"}, (_mount_mismatches, _type_mismatches), False,
                 id="left_mount_elsewhere"),
    pytest.param("hand_r_ring_joint4", {"type": "continuous"}, (_type_mismatches,), False,
                 id="ring_joint4_continuous"),
    pytest.param("hand_l_index_joint3", {"mimic": "hand_l_index_joint4"}, (_type_mismatches,), False,
                 id="index_joint3_mimic"),
    pytest.param("hand_r_index_joint5", {"type": "revolute", "parent": "hand_r_index_link4",
                                         "child": "hand_r_index_link5", "axis": (0.0, 1.0, 0.0), "limit": (0.0, 1.0)},
                 (_type_mismatches,), False, id="an_extra_index_joint"),
])
def test_each_change_to_the_hands_is_reported_by_the_checks_it_concerns(tmp_path, name, fields, checks, moves):
    joints = _wuji_joints()
    joints[name] = replace(joints[name], **fields) if name in joints else Joint(name=name, **fields)
    path = tmp_path / "hands.urdf"
    _write_urdf(path, joints.values())
    read = _read_joints(path)
    reports = {c.__name__: c(read) for c in CHECKS}
    assert [c for c, lines in reports.items() if lines] == [c.__name__ for c in CHECKS if c in checks]
    assert any(name in line for line in reports[checks[0].__name__])
    # finger_frames differs from the URDF's forward kinematics only where the change moves a frame
    assert (_frames_difference(read) > FK_TOLERANCE) == moves
