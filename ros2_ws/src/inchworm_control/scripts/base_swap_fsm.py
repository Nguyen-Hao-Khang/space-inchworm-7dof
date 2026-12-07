#!/usr/bin/env python3
"""Base-swapping Finite State Machine (FSM) for the 7-DOF space inchworm."""
from __future__ import annotations

import enum
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import WrenchStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectoryPoint

from inchworm_kinematics import InchwormModel

JOINT_NAMES = [f"joint_{i}" for i in range(1, 8)]


class FSMState(enum.Enum):
    INIT = "INIT"
    MOVE_STEP = "MOVE_STEP"
    SETTLE = "SETTLE"
    DUAL_LOCK = "DUAL_LOCK"
    RELEASE_OLD_BASE = "RELEASE_OLD_BASE"
    SWAP_STATE = "SWAP_STATE"
    DONE = "DONE"


class BaseSwapFSM(Node):
    """ROS 2 node managing JointTrajectoryController and DetachableJoint base swaps."""

    def __init__(self, settle_vel_tol: float = 1e-3, lock_delay_s: float = 0.25) -> None:
        super().__init__("base_swap_fsm")
        self.settle_vel_tol = settle_vel_tol
        self.lock_delay_s = lock_delay_s
        self.active_base: str = "A"  # "A" or "B"
        self.state: FSMState = FSMState.INIT

        self._q_hw = np.zeros(7, dtype=float)
        self._dq_hw = np.zeros(7, dtype=float)
        self._has_joint_state = False
        self._ft_a: Optional[WrenchStamped] = None
        self._ft_b: Optional[WrenchStamped] = None
        self.wrench_log: List[Tuple[float, str, np.ndarray]] = []

        self._pub_attach_a = self.create_publisher(Empty, "/inchworm/grapple_a/attach", 10)
        self._pub_detach_a = self.create_publisher(Empty, "/inchworm/grapple_a/detach", 10)
        self._pub_attach_b = self.create_publisher(Empty, "/inchworm/grapple_b/attach", 10)
        self._pub_detach_b = self.create_publisher(Empty, "/inchworm/grapple_b/detach", 10)
        self._pub_base_wrench = self.create_publisher(WrenchStamped, "/inchworm/base_wrench", 10)

        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 20)
        self.create_subscription(WrenchStamped, "/inchworm/ft_a", self._on_ft_a, 20)
        self.create_subscription(WrenchStamped, "/inchworm/ft_b", self._on_ft_b, 20)

        self._traj_client = ActionClient(
            self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory"
        )

    def _on_joint_state(self, msg: JointState) -> None:
        name_to_idx = {n: i for i, n in enumerate(msg.name)}
        if not all(n in name_to_idx for n in JOINT_NAMES):
            return
        for j, name in enumerate(JOINT_NAMES):
            idx = name_to_idx[name]
            self._q_hw[j] = msg.position[idx]
            if len(msg.velocity) > idx:
                self._dq_hw[j] = msg.velocity[idx]
        self._has_joint_state = True

    def _on_ft_a(self, msg: WrenchStamped) -> None:
        self._ft_a = msg
        if self.active_base == "A":
            self._record_base_wrench(msg)

    def _on_ft_b(self, msg: WrenchStamped) -> None:
        self._ft_b = msg
        if self.active_base == "B":
            self._record_base_wrench(msg)

    def _record_base_wrench(self, msg: WrenchStamped) -> None:
        w = np.array(
            [
                msg.wrench.force.x,
                msg.wrench.force.y,
                msg.wrench.force.z,
                msg.wrench.torque.x,
                msg.wrench.torque.y,
                msg.wrench.torque.z,
            ],
            dtype=float,
        )
        t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.wrench_log.append(
            (t_sec, self.active_base, w, self._q_hw.copy(), self._dq_hw.copy())
        )
        self._pub_base_wrench.publish(msg)

    def spin_wait(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_for_ready(self, timeout_s: float = 20.0) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._has_joint_state and self._traj_client.wait_for_server(timeout_sec=0.1):
                # Ensure End-A is attached and End-B is detached at startup
                self._pub_attach_a.publish(Empty())
                self._pub_detach_b.publish(Empty())
                self.spin_wait(0.2)
                return True
        return False

    def active_to_hw(self, q_active: np.ndarray) -> np.ndarray:
        """Map active-base joint vector to hardware joint_1..joint_7 order."""
        if self.active_base == "A":
            return q_active.copy()
        return InchwormModel.swap_base_state(q_active)[0]

    def execute_trajectory(
        self, q_waypoints_active: List[np.ndarray], dt: float = 0.05
    ) -> bool:
        """Send active-base joint trajectory to JointTrajectoryController and wait."""
        self.state = FSMState.MOVE_STEP
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES

        for k, q_act in enumerate(q_waypoints_active):
            q_hw = self.active_to_hw(q_act)
            pt = JointTrajectoryPoint()
            pt.positions = q_hw.tolist()
            t_ns = int(round((k + 1) * dt * 1e9))
            pt.time_from_start = Duration(
                sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000
            )
            goal.trajectory.points.append(pt)

        send_future = self._traj_client.send_goal_async(goal)
        while not send_future.done() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory goal rejected.")
            return False

        res_future = goal_handle.get_result_async()
        while not res_future.done() and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
        return True

    def wait_for_settle(self, timeout_s: float = 3.0) -> bool:
        """Wait until ||dq|| < settle_vel_tol before engaging dual-lock."""
        self.state = FSMState.SETTLE
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if float(np.linalg.norm(self._dq_hw)) < self.settle_vel_tol:
                return True
        self.get_logger().warn(
            f"Settle timeout with ||dq||={np.linalg.norm(self._dq_hw):.4e} rad/s"
        )
        return False

    def swap_base(self) -> None:
        """Execute dual-lock overlap -> release old base -> state permutation."""
        # 1. Dual-lock overlap
        self.state = FSMState.DUAL_LOCK
        if self.active_base == "A":
            self._pub_attach_b.publish(Empty())
        else:
            self._pub_attach_a.publish(Empty())
        self.spin_wait(self.lock_delay_s)

        # 2. Release old base
        self.state = FSMState.RELEASE_OLD_BASE
        if self.active_base == "A":
            self._pub_detach_a.publish(Empty())
        else:
            self._pub_detach_b.publish(Empty())
        self.spin_wait(0.15)

        # 3. Swap active base label
        self.state = FSMState.SWAP_STATE
        self.active_base = "B" if self.active_base == "A" else "A"
        self.get_logger().info(f"Base swapped; active_base is now {self.active_base}")
