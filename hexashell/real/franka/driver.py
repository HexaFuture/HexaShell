"""The FR3 and its hand through franky: the only module that imports it.

:class:`FrankyDriver` holds the FCI connection for as long as the service runs.  It follows the planner's joint
waypoints with franky's ``JointWaypointMotion``, each waypoint carrying its velocity and its leg's minimum time so
the arm passes through instead of stopping.  It never recovers from a reflex on its own: a fault ends the motion
and stays reported until an operator asks for :meth:`recover`.

The gripper's rules are those of the Franka Hand's ``grasp``: it closes until blocked and reports success only if
the width lies within the epsilons, so a closing command takes any width from the target up to the hand's maximum.
Opening is ``move``.  Waiting for the hand has a deadline: a future that never ends would hold the service.

Stop has a connection to the hand of its own.  On the one that a grasp or a move runs on it has to wait until libfranka
lets go of it for a moment, which can take more than a second.
"""

from __future__ import annotations

import threading
import time

import numpy as np

from .planner import TimedPath

#: One gripper command may take this long (s)
GRIPPER_DEADLINE_S = 10.0
#: What the service accepts for the hand's speed (m/s) and grasping force (N)
GRIPPER_SPEED_LIMIT_M_S = 0.05
GRIPPER_FORCE_LIMIT_N = 40.0
#: How long the fingers may take to stop once the deadline has passed (s)
GRIPPER_STOP_S = 2.0
#: The planner keeps to this share of the joint speeds that franky allows: franky breaks a motion off at the first
#: waypoint that is faster
SPEED_SHARE = 0.9
#: franky's joint speed limits for the FR3 (rad/s), at a dynamics factor of 1
JOINT_SPEED_LIMIT_RAD_S = (2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61)
#: After a motion every joint must be this close to its goal (rad)
GOAL_TOLERANCE_RAD = 0.02
#: A motion that franky broke off has arrived all the same when the arm was told to go this close to its goal (rad)
ARRIVED_RAD = 1e-3
POLL_S = 0.01


class RobotFault(RuntimeError):
    """The robot could not finish a command; the message is franky's or says what was found."""


def fault_types(franky) -> tuple[type, ...]:
    """What franky raises: GripperException stands beside franky.Exception, not under it."""
    return franky.Exception, franky.GripperException


def planned_joint_speed(dynamics_factor: float, limit=JOINT_SPEED_LIMIT_RAD_S) -> np.ndarray:
    """How fast the planner may move each joint (rad/s) for franky to take every waypoint."""
    return SPEED_SHARE * dynamics_factor * np.asarray(limit, float)


def joint_waypoint_motion(franky, path: TimedPath, *, relative_dynamics: float = 1.0):
    """franky's motion for a planned path (its first waypoint is where the arm already is)."""
    legs_ms = np.diff(path.t) * 1000.0
    waypoints = [franky.JointWaypoint(franky.JointState(q.tolist(), dq.tolist()),
                                      minimum_time=franky.Duration(max(1, int(round(leg)))))
                 for q, dq, leg in zip(path.q[1:], path.dq[1:], legs_ms)]
    return franky.JointWaypointMotion(waypoints,
                                      relative_dynamics_factor=franky.RelativeDynamicsFactor(relative_dynamics))


def grip_command(width_m: float, current_m: float, max_width_m: float, *, speed_m_s: float, force_n: float) -> dict:
    """What the hand does for an opening: ``move`` to open, ``grasp`` (any block up to its maximum) to close."""
    if not 0.0 <= width_m <= max_width_m:
        raise ValueError(f"gripper width {width_m} m is outside 0..{max_width_m}")
    if not 0.0 < speed_m_s <= GRIPPER_SPEED_LIMIT_M_S:
        raise ValueError(f"gripper speed {speed_m_s} m/s is outside (0, {GRIPPER_SPEED_LIMIT_M_S}]")
    if not 0.0 < force_n <= GRIPPER_FORCE_LIMIT_N:
        raise ValueError(f"grasp force {force_n} N is outside (0, {GRIPPER_FORCE_LIMIT_N}]")
    if width_m >= current_m:
        return {"kind": "move", "width": width_m, "speed": speed_m_s}
    return {"kind": "grasp", "width": width_m, "speed": speed_m_s, "force": force_n,
            "epsilon_inner": width_m, "epsilon_outer": max_width_m - width_m}


class FrankyDriver:
    def __init__(self, robot_ip: str, *, realtime: bool = True, dynamics_factor: float = 0.1,
                 gripper_speed_m_s: float = 0.05, grasp_force_n: float = 20.0):
        import franky

        self.franky = franky
        self.faults = fault_types(franky)
        self.name = "Franka FR3"
        self.mode = "real"
        self.robot = franky.Robot(
            robot_ip, relative_dynamics_factor=franky.RelativeDynamicsFactor(dynamics_factor),
            realtime_config=franky.RealtimeConfig.Enforce if realtime else franky.RealtimeConfig.Ignore)
        self.joint_speed_rad_s = planned_joint_speed(dynamics_factor, self.robot.joint_velocity_limit.get())
        self.gripper, self.stopper = self._hand(robot_ip)
        self.max_width_m = float(self.gripper.max_width)
        self.gripper_speed_m_s, self.grasp_force_n = float(gripper_speed_m_s), float(grasp_force_n)

    def _hand(self, robot_ip: str) -> tuple:
        """The connection to the hand and the one for Stop; the same one twice when the hand does not serve two."""
        gripper = self.franky.Gripper(robot_ip)
        try:
            stopper = self.franky.Gripper(robot_ip)
        except Exception:  # noqa: BLE001 - however it refuses, the first one is enough to work with
            stopper = None
        if stopper is not None and _tells_its_width(gripper):
            return gripper, stopper
        stopper = None  # closes it
        if not _tells_its_width(gripper):  # the hand had turned to the newer connection
            gripper = None
            gripper = self.franky.Gripper(robot_ip)
        print("the hand serves one connection only: Stop can reach closing fingers more than a second late", flush=True)
        return gripper, gripper

    # -- reading ---------------------------------------------------------------------------------
    def joints(self) -> np.ndarray:
        return np.asarray(self.robot.current_joint_state.position, float)

    def gripper_width_m(self) -> float:
        return float(self.gripper.width)

    def health(self) -> dict:
        state = self.robot.state
        mode = getattr(state.robot_mode, "name", str(state.robot_mode).split(".")[-1])
        return {"robot_mode": mode, "has_errors": bool(self.robot.has_errors), "errors": str(state.current_errors),
                "control_command_success_rate": float(state.control_command_success_rate)}

    # -- acting ----------------------------------------------------------------------------------
    def follow(self, path: TimedPath, cancel: threading.Event) -> None:
        """Run a path; returns when the arm has stopped, at its goal unless cancelled.

        Only ``join_motion`` says that a motion is over, or raises what ended it (``poll_motion`` returns the opposite
        of its docstring).  Until then a Stop is repeated, as one that comes before the motion has begun is lost.  While
        the robot does not obey it, this does not return, so that nobody takes the arm for standing still."""
        try:
            self.robot.move(joint_waypoint_motion(self.franky, path), asynchronous=True)
            while not self.robot.join_motion(POLL_S):
                if cancel.is_set():
                    try:
                        self.robot.stop()
                    except Exception:  # noqa: BLE001 - not begun yet, or over already: join_motion tells
                        pass
        except Exception as exc:  # noqa: BLE001 - franky's planner raises a plain RuntimeError
            if cancel.is_set():
                return
            if not self._arrived(path):
                raise RobotFault(str(exc)) from exc
        if cancel.is_set():
            return
        error = np.abs(self.joints() - path.q[-1])
        if float(error.max()) > GOAL_TOLERANCE_RAD:
            raise RobotFault(f"joint {int(error.argmax()) + 1} ended {float(error.max()):.3f} rad from its goal")

    def _arrived(self, path: TimedPath) -> bool:
        """Has the robot, without an error, been told to go all the way?  franky holds the last waypoint for a moment,
        and its planner can fail while it does.  The joints as they were told: the measured ones may lag a little."""
        told = np.asarray(self.robot.state.q_d, float)
        return not self.robot.has_errors and float(np.max(np.abs(told - path.q[-1]))) <= ARRIVED_RAD

    def grip(self, width_m: float, cancel: threading.Event) -> None:
        """Change the opening; closing on something is not a fault, the measured width tells what happened."""
        command = grip_command(width_m, self.gripper_width_m(), self.max_width_m, speed_m_s=self.gripper_speed_m_s,
                               force_n=self.grasp_force_n)
        kind = command.pop("kind")
        late = f"the hand did not finish its {kind} in {GRIPPER_DEADLINE_S:.0f} s"
        stopping: threading.Thread | None = None
        try:
            future = getattr(self.gripper, f"{kind}_async")(**command)
            deadline = time.monotonic() + GRIPPER_DEADLINE_S
            while not future.wait(POLL_S):
                over = time.monotonic() - deadline
                if (cancel.is_set() or over > 0.0) and (stopping is None or not stopping.is_alive()):
                    stopping = threading.Thread(target=self._stop_hand, daemon=True)
                    stopping.start()
                if over > GRIPPER_STOP_S:
                    raise RobotFault(f"{late}, nor did it stop")
            if cancel.is_set():
                return
            finished = bool(future.get())
        except self.faults as exc:
            raise RobotFault(late if stopping is not None else str(exc)) from exc
        if kind == "move" and not finished:
            raise RobotFault(f"the hand did not reach {width_m * 1000:.1f} mm")

    def _stop_hand(self) -> None:
        """Returns when the hand has answered, which it may never do."""
        for connection in (self.stopper, self.gripper):
            try:
                connection.stop()
                return
            except Exception:  # noqa: BLE001 - it is broken: the other one is tried
                pass

    def recover(self) -> bool:
        return bool(self.robot.recover_from_errors())

    def stop(self) -> None:
        self.robot.stop()


def _tells_its_width(gripper) -> bool:
    """Does the hand still send its state to this connection?  Asked three times, as something may be on its way."""
    try:
        return all(gripper.width is not None for _ in range(3))
    except Exception:  # noqa: BLE001 - whatever it is, this connection is of no use
        return False
