# 7-DOF Symmetric Modular Space Inchworm Robot (`space-inchworm-7dof`)

Base-swapping kinematics, reaction-aware null-space trajectory optimization (OSQP), 3D truss gait planning, ROS 2 Jazzy + Gazebo Harmonic zero-gravity simulation, and a 1-click Web 3D Digital Twin & Industrial Teach Pendant for a symmetric 7-DOF dual-grapple space inchworm robot (anchored to GITAI IN2 specifications: 2.0 m reach, 50 kg mass, 368 Nm continuous torque).

- **Full Course Research Report (PDF):** [`report/report.pdf`](report/report.pdf) *(Vietnamese LaTeX source in [`report/`](report/))*
- **1-Click Web 3D Digital Twin & Teach Pendant:** [`web_demo/RUN_WEB_DEMO.bat`](web_demo/RUN_WEB_DEMO.bat) *(runs directly in any modern browser, no Docker required)*

---

## Key Features & Verified Results

1. **Bidirectional Base-Swapping Kinematics (`E1`):** Exact reversal identity ($\mathbf{q}' = \mathbf{P}\mathbf{q}$) verified across **10,000** random configurations at machine precision (`max_T_prod_err = 1.11e-15`, `max_tip_pos_err = 1.22e-15 m`, `max_jacobian_res = 1.54e-15`).
2. **Reaction-Aware Null-Space QP Control & 3D Truss Gait Planning (`E2`):** Automated benchmark across **60 seeded 3D truss scenarios × 5 methods (300 runs)** comparing `M1` (DLS baseline), `M2` (manipulability null-space), `M3` (reaction-aware QP + manipulability-aware Dijkstra gait), `M3-R0` ($w_R = 0$ ablation), and `M3-SH` (shortest-hop ablation):
   - **90.0%** overall docking success (**100%** cluttered, **95%** planar).
   - **55.1%–59.0%** reduction in median peak base reaction force on 90° corner transitions (`192.1 N → 78.8 N` vs `M1`, `175.3 N → 78.8 N` vs `M2`; paired Wilcoxon Holm $p < 3 \times 10^{-7}$).
   - **1.55 ms** mean QP solve time (< 10 ms budget for 100 Hz real-time control).
3. **Zero-G Physics Validation (`E3`):** Headless **Gazebo Harmonic** simulation with `DetachableJoint` dual grapples, `ros2_control`, and 6-axis force/torque sensors evaluated across **10 stratified scenarios** (`6.5%–18.4%` force nRMS, `6.1%–13.8%` moment nRMS).
4. **Web 3D Digital Twin & Industrial Teach Pendant (`web_demo/`):**
   - Articulated 7-DOF mechanical CAD visualization (all 7 roll/pitch revolute actuators).
   - **3 Interactive Scenes:** (1) *Orbital Solar Tower Assembly (0-G)*, (2) *Space Station Maintenance & Tool-Changing (0-G)*, and (3) *Industrial Teach & Calibration Cell (1-G Earth Lab)*.
   - **Real-Time 3D Solid-Body Collision Guard** (0 collisions verified across all 3 signature demo trajectories) and **Physical Grasp / Hold / Release** state machine (`< 80 mm` docking interlock).
   - Full industrial workflow: `TEACH` / `DRY-RUN` (Ghost Robot + Green/Red path preview) / `PLAY`, `JOINT` / `CARTESIAN` / `SWIVEL φ` (null-space) jogging, `SWAP BASE`, and JSON job export/import.

---

## Quick Start 1: Run the 3D Web Demo & Teach Pendant (1-Click, No Docker)

### Windows
Double-click **`web_demo/RUN_WEB_DEMO.bat`** — it starts a local Python HTTP server on port `8080` and automatically opens `http://localhost:8080` in your browser.

### macOS / Linux / Any Terminal
```bash
cd web_demo
python3 -m http.server 8080
```
Open **`http://localhost:8080`** in Chrome, Edge, or Firefox.

### How to Use the Demo
1. **Run Built-In Demos:** Select any of the 3 scenes in the top `SCENE` dropdown and click **`▶ RUN SIGNATURE DEMO`** (bottom-left).
2. **Manual 7-DOF Jogging & Null-Space Showcase:** In `TEACH` mode (right panel → `JOG & AXES`), switch between `JOINT (J1–J7)`, `CARTESIAN`, and `SWIVEL φ` (rotates the elbow while locking the free end-effector in 6-DOF).
3. **Teach & Program a Custom Job:** Open `TEACH / JOB` → click `CLR` → jog to waypoints and click `+ TEACH PT`, `+ GRASP`, `+ RELEASE`, or `+ SWAP` → switch to `DRY-RUN` to inspect the Ghost Robot & Green/Red collision preview → switch to `PLAY` and click `RUN`.
4. **Verify 3D Collision Engine (Optional, requires Node.js):**
   ```bash
   node web_demo/verify_collisions.mjs
   ```

---

## Quick Start 2: Full ROS 2 Jazzy + Gazebo Harmonic Stack & Benchmarks

### Prerequisites
- Docker Desktop (Windows 11 WSL2) or Docker Engine (Linux).
- *(Optional)* VS Code with the **Dev Containers** extension.

### 1. Build the Reproducible Container
```bash
docker build -t space-inchworm-7dof:jazzy -f .devcontainer/Dockerfile .
```

### 2. Launch Container & Build ROS 2 Workspace
```bash
docker run -it --rm -v "$(pwd)":/workspaces/space-inchworm-7dof space-inchworm-7dof:jazzy bash
```
Inside the container:
```bash
source /opt/ros/jazzy/setup.bash
cd /workspaces/space-inchworm-7dof/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Run Unit Tests & Mathematical Verification
```bash
python3 /workspaces/space-inchworm-7dof/scripts/verify_math_spec.py
pytest /workspaces/space-inchworm-7dof/ros2_ws/src/inchworm_kinematics /workspaces/space-inchworm-7dof/ros2_ws/src/inchworm_planner
```

### 4. Launch Gazebo Harmonic Zero-G Simulation
```bash
ros2 launch inchworm_gazebo sim_truss.launch.py headless:=true
```
*(Set `headless:=false` with X11/WSLg forwarding for the Gazebo GUI).*

### 5. Reproduce Benchmarks (E1–E3) & Report Figures/Tables
```bash
cd /workspaces/space-inchworm-7dof
python3 experiments/run_benchmark.py --only all --workers 8
python3 experiments/analyze_results.py
```

For detailed container, GUI passthrough, and troubleshooting notes, see [`docs/getting-started.md`](docs/getting-started.md).

---

## Repository Layout

```text
space-inchworm-7dof/
├── .devcontainer/           # ROS 2 Jazzy + Gazebo Harmonic + Pinocchio + OSQP Dockerfile
├── configs/                 # Frozen QP weights, RViz2 & Foxglove layouts
├── docs/                    # Project plan, task spec, math spec, literature matrix, Gazebo notes
├── experiments/             # 80 seeded 3D scenarios, E1–E3 runners, statistical analysis & results
├── report/                  # Complete Vietnamese LaTeX report + compiled report/report.pdf
├── ros2_ws/src/
│   ├── inchworm_description/  # Symmetric 7-DOF URDF/Xacro & RViz display launch
│   ├── inchworm_kinematics/   # Pinocchio FK/IK, base-swapping transform, RNEA wrench solver
│   ├── inchworm_planner/      # M1 (DLS), M2 (Null-space), M3 (Reaction-aware QP + Gait planner)
│   ├── inchworm_control/      # ros2_control config & base-swapping finite-state machine
│   ├── inchworm_gazebo/       # Zero-G Gazebo Harmonic worlds, DetachableJoint & FT sensors
│   └── inchworm_perception/   # Fiducial visual-servoing package scaffold
├── scripts/                 # Standalone math-spec numerical verifier
└── web_demo/                # 1-click Web 3D Digital Twin, 3-Scene Demo & Teach Pendant
```

## Documentation

- [Compiled Research Report (PDF)](report/report.pdf)
- [Getting Started Guide](docs/getting-started.md)
- [Project Plan](docs/project-plan.md)
- [Task Specification (v1.0)](docs/task-spec.md)
- [Mathematical Specification](docs/math-spec.md)
- [Literature Matrix](docs/literature-matrix.md)
- [Gazebo Runtime Notes](docs/gazebo-runtime-notes.md)
- [ADR 0001: Robotics Stack](docs/adr/0001-robotics-stack.md)
