# Task specification

Status: `frozen` (v1.0, 2026-12-04, Work Item `1.3`). Any change after this point is recorded in Section 8 with a reason and the affected work items.

## 1. Robot reference parameters

Physical bounds are anchored to the published specifications of the [GITAI Inchworm IN2](https://gitai.tech/wp-content/uploads/2023/04/Inchworm-IN2-datasheet.pdf) space manipulator (datasheet "as of March 31, 2023", bibliography key `gitai2023in2`, values re-checked against the datasheet at freeze time) so that kinematic reach, actuation limits, and docking tolerances reflect an industrial orbital system.

### 1.1 Datasheet-derived parameters

| Parameter | Value | Source and notes |
|---|---|---|
| Degrees of freedom | 7-DOF symmetric revolute chain (2 end effectors) | Datasheet: "7 (2)". Identical kinematic topology from End-A to End-B and End-B to End-A |
| End-effectors | Dual grapple end-effectors (End-A, End-B) | Alternating fixed base and active tip (*base-swapping*) |
| Total extended length | $2.0\text{ m}$ | Datasheet: 2 m. Allocation in Section 1.2 |
| Total mass | $50\text{ kg}$ | Datasheet: 50 kg. Distribution in `docs/math-spec.md`, Section 2.3 |
| Continuous joint torque limit | $368\text{ Nm}$ | Datasheet: rated continuous joint torque at $25\,^\circ\text{C}$. Enforced as $\lvert\tau_i\rvert \le \tau_{\max}$ |
| Maximum joint velocity | $64.9^\circ/\text{s}$ ($1.133\text{ rad/s}$) | Datasheet, 48 V input. Low-speed docking mode $32.6^\circ/\text{s}$ (24 V input, $0.569\text{ rad/s}$) |
| Positioning accuracy | $\pm 1.0\text{ mm}$ | Datasheet: accuracy. Used as the position docking tolerance |

### 1.2 Project design parameters (assumptions not given by the datasheet)

The datasheet does not give link-level geometry, joint position limits, orientation tolerance, or peak torque. The values below are fixed by this specification and are the same for both ends so that the chain stays symmetric.

| Parameter | Value | Rationale |
|---|---|---|
| Kinematic structure | S-R-S, joint axis sequence roll-pitch-roll-pitch-roll-pitch-roll ($z,y,z,y,z,y,z$ at zero configuration) | Spherical shoulder (joints 1-3), single elbow (joint 4), spherical wrist (joints 5-7). Palindromic axis sequence makes the chain reversible. Fallback "3-1-3" of CP1 |
| Length allocation | $d_g = 0.10\text{ m}$ (grapple interface to spherical joint centre), $L_1 = L_2 = 0.90\text{ m}$ | $2d_g + L_1 + L_2 = 2.0\text{ m}$. $L_1 = L_2$ is required for exact base-swap symmetry (`docs/math-spec.md`, Proposition 1) |
| Joint position limits | $\lvert q_i\rvert \le 170^\circ$ for roll joints $i \in \{1,3,5,7\}$; $\lvert q_i\rvert \le 160^\circ$ for pitch joints $i \in \{2,4,6\}$ | Symmetric under $q_i \leftrightarrow q_{8-i}$ |
| Orientation docking tolerance | $\le 0.5^\circ$ | Project acceptance threshold (not in the datasheet) |
| Link collision model | Capsules of radius $0.07\text{ m}$ along each link axis | Used for obstacle clearance $d_{\min}$ |
| Control cycle | $100\text{ Hz}$ ($\Delta t = 10\text{ ms}$) | ADR 0001 |
| Gravity environment | $g = 0.0\text{ m/s}^2$ | Orbital zero-gravity simulation in Gazebo Harmonic |
| Anchor model | Rigid truss socket, fixed inertial frame | Out-of-scope: free-flying base, structural flexibility (project plan Section 1) |

## 2. Environment & truss workspace

- **Truss geometry:** Modular 3D cubic/orthogonal space truss with standardized grapple anchor sockets spaced at $0.8\text{ m}$ to $1.4\text{ m}$ pitch. Strut cross-section: cylinders of radius $0.02\text{ m}$.
- **Scenario classes ($60$ seeded benchmark cases, $20$ per class, seeds $0$ to $59$; class $c$ uses seeds $20(c-1)$ to $20c-1$):**
  1. **Planar traversal:** Multi-step locomotion ($\ge 4$ steps) across a single truss face with $0$ to $4$ scattered cylindrical/box obstacles.
  2. **$90^\circ$ plane transition:** Locomotion ($\ge 4$ steps) transitioning across an orthogonal corner between two perpendicular truss faces, with $0$ to $4$ obstacles.
  3. **Cluttered obstacle navigation:** Traversal ($\ge 4$ steps) requiring null-space posture reconfiguration to maintain clearance from $4$ to $8$ protruding truss struts or payload modules.
- **Scenario definition:** start anchor, goal anchor, anchor pitch, obstacle poses, and sizes are produced by a generator that depends only on the scenario seed; two runs with the same seed produce byte-identical scenario files.
- **Step definition:** one step is one grapple release, one tip motion to the next anchor, one grapple engagement, and one base swap. The tip must reach an anchor within the arm reach ($2.0\text{ m}$ minus the margin imposed by joint limits).

## 3. Compared methods

1. **M1 (Baseline):** Standard Damped Least Squares (DLS) inverse kinematics without null-space optimization, paired with a standard geometric shortest-hop anchor sequence (SH).
2. **M2 (Ablation):** DLS inverse kinematics with null-space projection maximizing Yoshikawa manipulability $w(\mathbf{q}) = \sqrt{\det(\mathbf{J}\mathbf{J}^T)}$, paired with SH.
3. **M3 (Proposed):** Reaction-aware Quadratic Programming (QP) whole-body inverse kinematics jointly optimizing manipulability, obstacle clearance, and base reaction wrench norm $\|\mathbf{w}_{\text{base}}\|$ under joint/torque constraints, paired with a manipulability-aware 3D truss gait planner.
4. **Attribution variants of M3 (added at freeze, from literature survey findings S2 and S3):** M3 combines three elements (QP form, reaction term, gait planner). To attribute differences correctly, two variants are run on the same scenarios:
   - **M3-R0:** M3 with the reaction weight set to zero (QP form and gait planner retained).
   - **M3-SH:** M3 solver with the SH gait instead of the manipulability-aware gait planner.

   Method definitions, weights, and constraints are given in `docs/math-spec.md`, Section 6. Weights are set on a separate tuning set of seeds $100$ to $119$ that is excluded from the benchmark.

## 4. Quantitative evaluation metrics

All benchmark runs must log per-timestep trajectories and compute the following metrics deterministically. Metrics marked **primary** are the pre-specified endpoints of the comparison; the others are secondary.

| Metric | Definition | Role |
|---|---|---|
| Docking Success Rate (%) | Percentage of scenarios completing all steps within $\le 1.0\text{ mm}$ position error, $\le 0.5^\circ$ orientation error, and zero collisions | **primary** |
| Peak Base Reaction Force and Torque ($\|\mathbf{F}_{\text{base}}\|_{\max}$ [N], $\|\mathbf{M}_{\text{base}}\|_{\max}$ [Nm]) | Maximum over the trajectory of the norm of the force and moment components of the anchor wrench (`docs/math-spec.md`, Section 4) | **primary** ($\|\mathbf{F}_{\text{base}}\|_{\max}$) |
| Minimum Manipulability ($\min w(\mathbf{q})$) | Worst-case proximity to kinematic singularities along the trajectory. $w$ is invariant under base swapping (`docs/math-spec.md`, Proposition 2) | secondary |
| Minimum singular value ($\min\sigma_{\min}(\mathbf{J}_s)$) | Smallest singular value of the unit-normalised Jacobian $\mathbf{J}_s = \mathrm{diag}(\mathbf{I}_3/\ell,\ \mathbf{I}_3)\,\mathbf{J}$ with $\ell = 1\text{ m}$ | secondary |
| Minimum Obstacle Clearance ($d_{\min}$ [mm]) | Closest approach between any robot link capsule surface and truss obstacles | secondary |
| Reaction impulse ($\int\|\mathbf{F}_{\text{base}}\|\,dt$ [N s], $\int\|\mathbf{M}_{\text{base}}\|\,dt$ [Nm s]) | Time integral over the full traversal | secondary |
| Torque utilisation ($\max_{i,t}\lvert\tau_i\rvert/\tau_{\max}$) | Largest fraction of the torque limit used. Must not exceed $1.0$ | secondary |
| Step count and Total Traversal Time (s) | Number of steps and simulated duration. Reported so that M3 is compared on the quantities prior truss planners optimise | secondary |
| Solver Runtime (ms/step) | Wall-clock time per control cycle (target $\le 10\text{ ms}$ per 100 Hz cycle), reported as mean, median, and 99th percentile | secondary |
| QP slack activation rate (%) | Fraction of control cycles in which any slack variable of the QP is positive (M3 variants only) | secondary |

### 4.1 Experiment definitions

- **E1 (Base-swapping accuracy and continuity):** On $10^4$ random configurations $\mathbf{q}$ inside the joint limits, report (a) $\max\|\mathbf{T}_{AB}(\mathbf{q})\,\mathbf{T}_{AB}(\mathbf{P}\mathbf{q}) - \mathbf{I}\|$ and (b) the residual of the Jacobian identity $\mathbf{J}_B(\mathbf{P}\mathbf{q})\mathbf{P} + \mathrm{Ad}_{\mathbf{T}_{AB}}\mathbf{J}_A(\mathbf{q})$ (`docs/math-spec.md`, Proposition 2). Pass: tip position error $< 10^{-6}\text{ m}$ and Jacobian residual $< 10^{-5}$. In every benchmark run, additionally report the tip position and joint-state discontinuity at each base swap (pass: $< 10^{-6}\text{ m}$ and exact permutation of $\mathbf{q}$).
- **E2 (M1 vs M2 vs M3 benchmark):** All methods and variants of Section 3 on all $60$ scenarios, with the same start state, anchors, and obstacle set.
- **E3 (Gazebo physics validation):** A stratified subset of $10$ scenarios ($\ge 3$ per class, including all $90^\circ$ transitions in the subset) executed in Gazebo Harmonic. Report the RMS discrepancy between the Pinocchio base wrench and the Gazebo force/torque sensor wrench, normalised by the peak Pinocchio wrench norm. Pass: normalised RMS $\le 10\%$ for the force and moment norms; larger values are reported with a failure-mode analysis.

## 5. Statistical analysis

- **Pairing:** Scenarios are paired across methods (same seed, same start/goal).
- **Continuous metrics:** Wilcoxon signed-rank test on per-scenario differences, two-sided, $\alpha = 0.05$ after Holm correction across the pre-specified comparisons: M1 vs M2, M2 vs M3, M1 vs M3, M3 vs M3-R0, M3 vs M3-SH. Effect size: rank-biserial correlation. Scenarios in which either method fails to complete are excluded from the paired continuous test of that metric, and their number is reported.
- **Binary metric (success):** exact McNemar test on paired outcomes; Wilson $95\%$ intervals for each method's success rate.
- **Intervals:** $95\%$ percentile bootstrap confidence intervals ($10^4$ resamples, fixed seed) for medians and paired median differences.
- **Reporting:** every p-value is reported together with its effect size and interval; the full set of comparisons run (including those not significant) appears in the results tables.

## 6. Logging and reproducibility

- One JSONL record per control cycle: scenario id, seed, method id, step index, time, joint state $\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}}$, commanded torque $\boldsymbol{\tau}$, anchor wrench $\mathbf{w}_{\text{base}}$, tip pose error, $w(\mathbf{q})$, $\sigma_{\min}$, $d_{\min}$, solver time, slack activation flag, active base (A or B).
- One summary CSV row per (scenario, method).
- Tables, figures, p-values, and intervals are regenerated from the logs by `experiments/analyze_results.py` without manual edits.
- Python, solver, and library versions are recorded with each result set.

## 7. Acceptance of this specification

This specification is considered satisfied when E1 to E3 are executed as defined, all metrics of Section 4 are computed for all scenarios, and the analysis of Section 5 is regenerated from raw logs.

## 8. Change log

| Date | Change | Reason | Affected items |
|---|---|---|---|
| 2026-12-04 | `draft` (v0.1) to `frozen` (v1.0). Added Section 1.2 design parameters, scenario counts, M3 attribution variants, additional metrics, E1 to E3 definitions, statistical analysis, logging | Findings S2 to S4 of `docs/literature-matrix.md` | 2.1, 2.4, 4.1, 4.2, 4.4 |
