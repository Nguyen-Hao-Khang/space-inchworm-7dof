# ADR 0001: Robotics simulation and kinematic-dynamic solver stack

Status: `accepted`

## Context

The project requires an industrial-standard robotics software stack capable of:
1. Representing a symmetric 7-DOF dual-grapple manipulator whose fixed base alternates dynamically between End-A and End-B.
2. Simulating zero-gravity ($g = 0$) rigid-body dynamics, dual anchor locking/unlocking, and reaction force/torque sensing on 3D truss structures.
3. Solving inverse kinematics, null-space gradients, and RNEA inverse dynamics fast enough for $\ge 100\text{ Hz}$ control and $\ge 50$-scenario automated benchmarks.

## Decision

- **Middleware & Control:** ROS 2 Jazzy (LTS) with `ros2_control`, `JointTrajectoryController`, and `tf2`.
- **Physics Simulation:** Gazebo Harmonic (`ros_gz`) configured with zero gravity, `DetachableJoint` plugins for alternating grapple-socket attachment, and 6-axis `force_torque` sensors at the grapple interfaces.
- **Kinematics & Dynamics Core:** Pinocchio (C++/Python bindings) to maintain dual-root kinematic trees (Base-A and Base-B) from a single URDF source and compute analytical Jacobians and RNEA wrenches in microseconds.
- **Optimization Solver:** OSQP (or ProxQP) for real-time convex Quadratic Programming (QP) in the null-space controller.
- **Visualization:** RViz2 and Foxglove Studio for live `tf2` tree inspection, manipulability ellipsoids, and wrench telemetry.

## Consequences

- Clean separation between the fast headless Pinocchio/OSQP benchmark core and the full-physics Gazebo Harmonic validation environment.
- Reproducible development and CI execution via a single `.devcontainer/Dockerfile` based on `osrf/ros:jazzy-desktop`.
