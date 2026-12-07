# Project plan

Status: `frozen` (v1.0, 2026-12-05, Checkpoint 1 passed — Phase 1 work items `1.1` to `1.5` completed; LaTeX PDF compilation verified via online compiler). Maximum duration: 4 weeks, tracked by work-item completion.

## 1. Scope

| Level | Content |
|---|---|
| Required | Symmetric 7-DOF dual-grapple space inchworm robot modeled in URDF/Xacro (anchored to GITAI IN2 specifications), unified bidirectional base-swapping kinematics and RNEA base-wrench dynamics in Pinocchio, ROS 2 Jazzy + Gazebo Harmonic zero-gravity simulation with `DetachableJoint` anchoring, comparative evaluation of three IK/planning methods (M1 DLS baseline, M2 manipulability null-space, M3 reaction-aware QP + manipulability-aware gait planner) plus two attribution variants of M3 (M3-R0 without the reaction term, M3-SH with the shortest-hop gait) across 60 seeded 3D truss scenarios, and a 30–70 page Vietnamese LaTeX course report. |
| Extension | Wrist-mounted camera simulation with AprilTag fiducial detection and visual servoing for final grapple docking alignment (closed-loop perception). |
| Out of scope | Physical hardware fabrication, flexible-joint / harmonic-drive structural elasticity modeling, free-flying base orbital mechanics (assumes rigid truss anchor), and multi-robot cooperative assembly. |

## 2. Phases

| Phase | Target Window | Exit state |
|---|---|---|
| 1. Specification, literature survey & environment | Week 1 | Reproducible ROS 2 Jazzy / Gazebo Harmonic / Pinocchio container builds cleanly; literature matrix (verified DOIs) and `docs/math-spec.md` complete; `docs/task-spec.md` frozen; report Chapters 1–2 drafted |
| 2. Kinematics, dynamics & control algorithms | Week 2 | Symmetric 7-DOF URDF validated; bidirectional base-swapping FK/IK/RNEA passes unit tests; M1, M2, and M3 (QP + truss gait planner) run headlessly on sample 3D truss paths |
| 3. Zero-G Gazebo simulation & ROS 2 integration | Week 2–3 | Robot executes $\ge 4$ consecutive inchworm steps including a $90^\circ$ plane transition in zero-G Gazebo with `DetachableJoint` switching, force/torque logging, and RViz2/Foxglove visualization; report Chapter 3 drafted |
| 4. Automated benchmarks & statistical analysis | Week 3 | 60 seeded 3D truss scenarios evaluated across M1, M2, M3, M3-R0, and M3-SH; raw CSV/JSONL logs frozen; statistical tests (paired Wilcoxon with Holm correction, McNemar), vector PDF plots, and LaTeX tables regenerated deterministically from logs; report Chapter 4 drafted |
| 5. Final report, validation & release | Week 4 | Report Chapters 5–6 and abstract complete (30–70 pages, zero citation/compile errors), demo video ($\le 3$ min) recorded, presentation ready, release `v1.0` tagged |

Phases 2 and 3 overlap once the symmetric URDF (`2.1`) and kinematic core (`2.2`) pass unit verification.

## 3. Checkpoints

At each checkpoint, verify the exit condition. If a condition fails, execute the fallback rather than slipping the final submission deadline.

| Checkpoint | Condition | Fallback |
|---|---|---|
| CP1: Spec & environment freeze | Container builds; `docs/task-spec.md` and `docs/math-spec.md` frozen; Chapters 1–2 compile | Lock baseline 3-1-3 symmetric 7-DOF geometry and proceed with default GITAI IN2 bounds |
| CP2: Kinematic & QP solver sign-off | Base-swapping FK error $< 10^{-6}\text{ m}$; QP solve time $< 10\text{ ms}$/step on sample path | Switch secondary obstacle term from full capsule distance to simplified link-midpoint spheres |
| CP3: Gazebo zero-G traversal demo | 4-step inchworm sequence + $90^\circ$ plane transition completes in Gazebo without instability | Decouple Gazebo full-physics validation to 10 representative scenarios while running all 50+ scenarios through Pinocchio kinematic-dynamic simulator |
| CP4: Results freeze | All E1–E3 tables and figures regenerate identically from committed logs | Drop AprilTag visual servoing extension (`3.5`); document unimplemented perception in Limitations |
| CP5: Submission | Report PDF compiles cleanly (0 errors, verified bibliography); release `v1.0` tagged | None |

## 4. Work items

### Phase 1. Specification, literature survey & environment

| ID | Area | Work item | Deliverable | Done when | Depends on |
|---|---|---|---|---|---|
| 1.1 | Environment | Reproducible ROS 2 Jazzy + Gazebo Harmonic + Pinocchio container | `.devcontainer/Dockerfile`, `docs/getting-started.md` | `colcon build` exits 0; `pinocchio`, `osqp`, `scipy` import cleanly (done, 2026-12-05) | None |
| 1.2 | Research | Systematic literature review on space inchworm robots, base-swapping kinematics, and reaction-aware null-space control | `docs/literature-matrix.md`, `report/references.bib` | $\ge 20$ verified peer-reviewed papers with DOIs/arXiv IDs. Result: 62 entries (58 DOI, 4 arXiv) verified against Crossref/arXiv, plus the IN2 datasheet | None |
| 1.3 | Spec | Freeze task, robot parameter, and benchmark specification | `docs/task-spec.md` | Status set to `frozen` (done, v1.0, 2026-12-04); all bounds and metrics defined | 1.2 |
| 1.4 | Theory | Formal mathematical specification (7-DOF symmetric DH/URDF, base-swapping transform, RNEA wrench, QP formulation) | `docs/math-spec.md`, `scripts/verify_math_spec.py` | Closed-form equations and QP constraints verified analytically (Propositions 1 to 4) and by numerical spot checks (all pass) | 1.3 |
| 1.5 | Report | Draft Chapter 1 (Introduction) and Chapter 2 (Background & Related Work) | `report/chapters/01-introduction.tex`, `02-background.tex` | Compiles cleanly with verified citations | 1.2, 1.3 |

### Phase 2. Kinematics, dynamics & control algorithms

| ID | Area | Work item | Deliverable | Done when | Depends on |
|---|---|---|---|---|---|
| 2.1 | Modeling | Symmetric 7-DOF URDF/Xacro model (GITAI IN2 scale: 2.0 m, dual grapple, inertial parameters) | `ros2_ws/src/inchworm_description/` | Visualized cleanly in RViz2; symmetric mass/link lengths verified | 1.1, 1.4 |
| 2.2 | Kinematics | Pinocchio bidirectional FK, Jacobian, manipulability, and RNEA base-wrench library | `ros2_ws/src/inchworm_kinematics/`, unit tests | `pytest` passes: Base-A vs Base-B FK error $< 10^{-6}\text{ m}$; Jacobian finite-difference error $< 10^{-5}$ | 2.1 |
| 2.3 | Planning | Implement M1 (DLS baseline) and M2 (manipulability null-space IK) | `ros2_ws/src/inchworm_planner/` | Both solvers converge within $\pm 1.0\text{ mm}$ on nominal 1-step targets | 2.2 |
| 2.4 | Planning | Implement M3 (reaction-aware QP whole-body IK + manipulability-aware 3D truss gait planner) | `ros2_ws/src/inchworm_planner/`, unit tests | Mean QP solve time $< 10\text{ ms}$; respects torque (368 Nm) and velocity (64.9 deg/s) bounds; matches the closed form of `docs/math-spec.md` Eq. (12) in the limit case (unit test); M3-R0 and M3-SH selectable by configuration | 2.2, 2.3 |

### Phase 3. Zero-G Gazebo simulation & ROS 2 integration

| ID | Area | Work item | Deliverable | Done when | Depends on |
|---|---|---|---|---|---|
| 3.1 | Simulation | Zero-gravity 3D truss world with anchor sockets, obstacles, and FT sensors | `ros2_ws/src/inchworm_gazebo/` | World launches cleanly in Gazebo Harmonic with $g = 0\text{ m/s}^2$ | 1.1, 2.1 |
| 3.2 | Control | `ros2_control` joint trajectory controller and `DetachableJoint` base-swapping FSM | `ros2_ws/src/inchworm_control/` | Robot completes $\ge 4$ consecutive steps including a $90^\circ$ plane transition without detachment drift | 2.4, 3.1 |
| 3.3 | Visualization | RViz2 and Foxglove layout (live `tf2` tree, manipulability ellipsoid, base wrench plots) | `configs/rviz/`, `configs/foxglove/` | Real-time visualization runs alongside Gazebo without frame drops | 3.2 |
| 3.4 | Verification | Cross-validate Pinocchio RNEA base wrench against Gazebo FT sensor readings | `experiments/validate_dynamics.py` | Recorded RMS discrepancy documented and within acceptable numerical tolerance | 2.2, 3.2 |
| 3.5 | Perception | Extension: wrist camera + AprilTag fiducial visual servoing for final docking | `ros2_ws/src/inchworm_perception/` | Reduces synthetic anchor pose perturbation (10 mm) to $< 1.0\text{ mm}$ docking error | 3.2 |
| 3.6 | Report | Draft Chapter 3 (System Architecture & Simulation Modeling) | `report/chapters/03-hardware.tex` (adapted) | Compiles cleanly with architecture diagrams and URDF parameter tables | 2.1, 3.2 |

### Phase 4. Automated benchmarks & statistical analysis

| ID | Area | Work item | Deliverable | Done when | Depends on |
|---|---|---|---|---|---|
| 4.1 | Evaluation | Seeded 3D truss scenario generator (planar, $90^\circ$ transition, cluttered obstacles) | `experiments/scenarios/`, generator script | 60 deterministic scenarios (20 per class, seeds 0 to 59) plus 20 tuning scenarios (seeds 100 to 119) regenerate identically from seeds | 1.3, 2.4 |
| 4.2 | Evaluation | E1 (Base-swapping accuracy & continuity) and E2 (M1 vs M2 vs M3 benchmark) | `experiments/run_benchmark.py`, `experiments/results/*.csv` | M1, M2, M3, M3-R0, and M3-SH evaluated across all 60 scenarios; raw logs saved in the format of `docs/task-spec.md` Section 6 | 2.4, 4.1 |
| 4.3 | Evaluation | E3 (Gazebo physics validation & failure mode analysis) | Gazebo telemetry logs, summary tables | Representative multi-step trajectories verified in Gazebo Harmonic | 3.2, 3.4, 4.2 |
| 4.4 | Analysis | Automated statistical tests, vector PDF figures, and LaTeX result tables | `experiments/analyze_results.py`, `experiments/results/figures/` | Every reported metric, confidence interval, and p-value regenerates from raw logs; tests per `docs/task-spec.md` Section 5 (paired Wilcoxon with Holm correction, exact McNemar, bootstrap intervals, effect sizes) | 4.2, 4.3 |
| 4.5 | Report | Draft Chapter 4 (Methodology) | `report/chapters/04-method.tex` | Compiles cleanly; equations match `docs/math-spec.md` and code | 1.4, 2.4 |

### Phase 5. Final report, validation & release

| ID | Area | Work item | Deliverable | Done when | Depends on |
|---|---|---|---|---|---|
| 5.1 | Report | Draft Chapter 5 (Experiments & Discussion) | `report/chapters/05-experiments.tex` | Compiles cleanly; all figures/tables linked directly to `4.4` outputs | 4.4 |
| 5.2 | Report | Draft Chapter 6 (Conclusion & Future Work), Abstract, and Appendices | `report/chapters/06-conclusion.tex`, `00-abstract.tex` | Full report (30–70 pages) compiles with 0 errors and passes citation/integrity audit | 5.1 |
| 5.3 | Demo | Record system demonstration video and prepare defense slides | Demo video ($\le 3$ min), presentation slides | Clear 3D Gazebo/RViz2 traversal clip + benchmark summary | 3.3, 4.4 |
| 5.4 | Release | Final repository cleanup and tagged release | Git tag `v1.0` | Fresh clone reproduces tests and analysis scripts cleanly | 5.2, 5.3 |

## 5. Requirement coverage

| Objective (README) | Work items |
|---|---|
| 1. Literature survey & mathematical modeling | 1.2, 1.3, 1.4, 1.5 |
| 2. Symmetric 7-DOF robot model & simulation environment | 1.1, 2.1, 3.1, 3.2, 3.3, 3.4, 3.6 |
| 3. Reaction-aware null-space optimization & gait planning | 2.2, 2.3, 2.4, 3.5, 4.5 |
| 4. Quantitative evaluation | 4.1, 4.2, 4.3, 4.4 |
| 5. Course research report | 1.5, 3.6, 4.5, 5.1, 5.2, 5.3, 5.4 |

## 6. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| `DetachableJoint` instability or impulse spikes during base-swapping in Gazebo Harmonic | Robot drifts or destabilizes when releasing anchor | Enforce zero-velocity settle window ($\|\dot{\mathbf{q}}\| < 10^{-3}\text{ rad/s}$) before unlocking; verify dual-lock overlap phase before releasing old base |
| QP solver infeasibility in tightly cluttered 3D truss transitions | Drops docking success rate or stalls real-time loop | Introduce slack variables with high penalty on soft collision/torque constraints and warm-start OSQP from the previous step |
| Gazebo batch simulation too slow for 50+ full multi-step scenarios | Delays Phase 4 results freeze | Run 50+ statistical scenarios in fast Pinocchio kinematic-dynamic batch mode, and cross-validate a stratified subset in Gazebo Harmonic |
| Scope creep from optional visual servoing module (`3.5`) | Threatens report writing time | Strictly gate `3.5` behind CP3; execute only if Phases 2–3 finish ahead of schedule |
| Gain of M3 cannot be attributed to a single element (QP form, reaction term, gait planner) | Weakens the conclusion of E2 | Run M3-R0 and M3-SH on the same scenarios; report the five-way comparison with paired tests |
| Nominal mass distribution differs from the real IN2 | Absolute wrench values are not transferable | State the allocation in the report; claims are limited to relative comparison between methods under identical parameters |

## 7. Revision log

| Version | Date | Change | Source |
|---|---|---|---|
| v0.2 | 2026-12-04 | Benchmark size fixed at 60 scenarios plus tuning seeds; M3 attribution variants added; statistical analysis and pre-specified primary endpoints defined; risks added; Phase 1 items 1.2 to 1.4 completed | `docs/literature-matrix.md` Section 4, `docs/task-spec.md` v1.0 |
