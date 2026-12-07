# space-inchworm-7dof

Base-swapping kinematics, reaction-aware null-space trajectory optimization, and 3D truss gait planning for a 7-DOF symmetric modular space inchworm robot.

## Objectives

1. **Literature survey & mathematical modeling:** Formulate bidirectional base-swapping kinematics and zero-gravity inverse dynamics (RNEA) for a symmetric 7-DOF dual-grapple manipulator.
2. **Symmetric 7-DOF robot model & simulation environment:** Build an industrial-standard ROS 2 Jazzy + Gazebo Harmonic zero-gravity simulation with dual detachable grapple end-effectors and force/torque sensing on 3D truss structures.
3. **Reaction-aware null-space optimization & gait planning:** Implement and benchmark three control/planning stacks (DLS baseline, manipulability-only null-space, and reaction-aware QP whole-body IK with manipulability-aware truss gait planning).
4. **Quantitative evaluation:** Execute automated multi-scenario benchmarks ($\ge 50$ seeded 3D truss scenarios) with reproducible logs, statistical analysis, and automated figure/table generation.
5. **Course research report:** Compile a complete Vietnamese LaTeX research report (30–70 pages) grounded strictly in logged experimental data and verified references.

## Repository layout

```text
space-inchworm-7dof/
├── .devcontainer/           # ROS 2 Jazzy + Gazebo Harmonic + Pinocchio container definition
├── configs/                 # Robot parameters, QP weights, and benchmark configurations
├── docs/                    # Project plan, frozen task spec, math spec, ADRs, literature matrix
├── experiments/             # Seeded 3D truss scenarios, benchmark runners, analysis scripts, results
├── report/                  # Complete Vietnamese LaTeX course report (Chapters 1–6, figures, tables)
├── web_demo/                # 1-click Web 3D Digital Twin & Industrial Teach Pendant (RUN_WEB_DEMO.bat)
├── ros2_ws/src/
│   ├── inchworm_description/  # Symmetric 7-DOF URDF/Xacro, meshes, truss fixtures
│   ├── inchworm_kinematics/   # Pinocchio FK/IK, base-swapping transform, RNEA wrench solver
│   ├── inchworm_planner/      # M1 (DLS), M2 (Null-space), M3 (Reaction-aware QP + Gait planner)
│   ├── inchworm_control/      # ros2_control config, base-swapping FSM, grapple controller
│   ├── inchworm_gazebo/       # Zero-G Gazebo Harmonic worlds, DetachableJoint & FT sensor plugins
│   └── inchworm_perception/   # Optional AprilTag fiducial visual servoing module
└── scripts/                 # Helper scripts for build, testing, and visualization
```

## Quick Start

- **1-Click Web 3D Digital Twin & Teach Pendant (no Docker required):** Run `web_demo/RUN_WEB_DEMO.bat` on Windows (or serve `web_demo/` via `python -m http.server 8080`). Includes 3 interactive scenes, 7-DOF mechanical CAD visualization, real-time 3D solid-body collision guard, physical grasp/hold/release state machine, and Teach/Dry-Run/Play workflow.
- **Full ROS 2 Jazzy + Gazebo Harmonic Stack & Benchmarks:** See [Getting started](docs/getting-started.md).

## Documentation

- [Project plan](docs/project-plan.md)
- [Task specification](docs/task-spec.md) (frozen, v1.0)
- [Mathematical specification](docs/math-spec.md); identities are checked by `python scripts/verify_math_spec.py`
- [Literature matrix](docs/literature-matrix.md)
- [Gazebo runtime notes](docs/gazebo-runtime-notes.md)
- [ADR 0001: Robotics simulation and solver stack](docs/adr/0001-robotics-stack.md)
