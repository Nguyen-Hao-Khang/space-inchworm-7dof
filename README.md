# 7-DOF Symmetric Modular Space Inchworm Robot

A complete robotics engineering project implementing a **7-DOF symmetric dual-grapple space inchworm robot** (2.0 m reach, 50 kg mass, 368 Nm continuous torque, modeled after the GITAI IN2 platform).

The repository combines:
1. **Interactive Web 3D Digital Twin & Industrial Teach Pendant** (`web_demo/`) — runs in any browser with **1 click** (no Docker or ROS installation needed).
2. **Full Industrial Simulation & Control Stack** (`ros2_ws/`) — ROS 2 Jazzy, Gazebo Harmonic (zero-gravity physics with dual detachable grapples and 6-axis force/torque sensors), Pinocchio rigid-body dynamics, and real-time OSQP quadratic programming.
3. **Complete Technical Report (PDF)** — [`report/report.pdf`](report/report.pdf) *(Vietnamese LaTeX source in [`report/`](report/))*.

---

## Demo Video

Watch the 3D Digital Twin & Teach Pendant walkthrough covering all three scenes (orbital tower assembly, station tool-changing, 7-DOF null-space swivel, and interactive Teach/Dry-Run programming):

https://github.com/user-attachments/assets/c58304e0-5ee6-408d-902c-f8e7ba99da86

---

## Try the 3D Demo in 30 Seconds (No Docker Required)

Anyone can run the interactive 3D simulation and Teach Pendant directly on Windows, macOS, or Linux using only Python 3 and a web browser.

### Step 1: Download the Project
Clone with Git (or click **Code → Download ZIP** on GitHub and extract):
```bash
git clone https://github.com/Nguyen-Hao-Khang/space-inchworm-7dof.git
cd space-inchworm-7dof
```

### Step 2: Launch the 3D Digital Twin
- **Windows:** Double-click **`web_demo/RUN_WEB_DEMO.bat`**. Your default browser will open automatically at `http://localhost:8080`.
- **macOS / Linux / Terminal:**
  ```bash
  cd web_demo
  python3 -m http.server 8080
  ```
  Then open **`http://localhost:8080`** in Chrome, Edge, or Firefox.

### Step 3: Explore the 3 Interactive Demo Scenes
Use the **`SCENE`** selector in the top toolbar, then click **`▶ RUN SIGNATURE DEMO`** (bottom-left):
1. **Orbital Solar Tower Assembly (Zero-G):** The robot climbs a vertical modular solar tower by swapping its anchored base (`End-A ↔ End-B`), docks within 80 mm of a staged solar-panel module, latches it physically, lifts it clear of the tower, and mounts it onto the top bay.
2. **Station Maintenance & Automatic Tool-Changing (Zero-G):** Demonstrates single-arm productivity—the robot steps onto the truss, picks up a rotary **Nut-Runner Driver** from the tool rack, tightens panel fasteners, returns the driver to its bay, and switches to an **Optical Inspection Camera** to scan the completed work.
3. **Industrial Teach & Calibration Cell (Earth 1-G Workbench):** A precision laboratory bench with calibration datum cones, a safety obstacle post, and gravity enabled (releasing the calibration block in mid-air drops it naturally onto the bench). Ideal for hands-on jogging, teaching, and 7-DOF null-space testing.

### Step 4: Try Manual Control & Teaching (Teach Pendant)
- **Jog all 7 revolute joints:** In `TEACH` mode (`JOG & AXES` tab), use `JOINT (J1–J7)` sliders, `CARTESIAN` step buttons, or **`SWIVEL φ`** (rotates the elbow around the shoulder–wrist axis while keeping the free end-effector locked in 6-DOF).
- **3D Collision Guard & Physical Grasp Interlock:** Attempting to drive the arm into the floor, tower, bench, or obstacle post is automatically blocked with a red collision highlight. `GRASP` only engages when the free grapple is within 80 mm of a valid object port.
- **Teach & Run a Custom Program:** Open the `TEACH / JOB` tab → click `CLR` → jog to desired poses and record them with `+ TEACH PT`, `+ GRASP`, `+ RELEASE`, or `+ SWAP` → switch to **`DRY-RUN`** to preview the Ghost Robot and Green/Red collision-checked path → switch to **`PLAY`** and click **`RUN`** (programs can also be saved/loaded as JSON files).

*(Optional)* Verify the 3D collision engine from the command line (requires Node.js):
```bash
node web_demo/verify_collisions.mjs
```

---

## Key Engineering Highlights & Benchmark Results

- **Exact Base-Swapping Symmetry:** Reversing the active base (`End-A ↔ End-B`) reduces to exact joint-order reversal, verified across **10,000 random configurations** with numerical error on the order of `1e-15`.
- **Reaction-Aware Null-Space Optimization (300 Benchmark Runs):** Evaluated across **60 seeded 3D truss scenarios** (planar, 90-degree corner transitions, and cluttered obstacles) comparing standard damped least-squares IK, manipulability-only null-space control, and the proposed reaction-aware quadratic programming (QP) controller:
  - **90.0%** overall docking success rate (**100%** in cluttered scenes, **95%** in planar scenes).
  - **55%–59% reduction** in median peak base reaction force on 90-degree corner transitions (`192.1 N → 78.8 N` vs. standard IK baseline).
  - **1.55 ms** average QP solve time per cycle—well within the 10 ms budget for 100 Hz industrial control.
- **Zero-Gravity Physics Cross-Validation:** Evaluated across **10 distinct scenarios** in headless **Gazebo Harmonic** with 6-axis force/torque sensors and detachable grapple joints (`6.5%–18.4%` force nRMS and `6.1%–13.8%` moment nRMS against Pinocchio inverse dynamics).

---

## Full ROS 2 Jazzy + Gazebo Harmonic Setup (Docker)

If you want to run the ROS 2 packages, Gazebo physics simulation, unit tests, or reproduce the full benchmark suite, use the included Docker environment.

### Prerequisites
- [Docker Desktop](https://www.docker.com/products/docker-desktop/) (Windows 11 WSL2 / macOS) or Docker Engine (Linux).

### 1. Build the Container Image
From the repository root (`space-inchworm-7dof/`):
```bash
docker build -t space-inchworm-7dof:jazzy -f .devcontainer/Dockerfile .
```

### 2. Start the Container and Build the ROS 2 Workspace
Linux / macOS / WSL2:
```bash
docker run -it --rm -v "$(pwd)":/workspaces/space-inchworm-7dof space-inchworm-7dof:jazzy bash
```
Windows PowerShell:
```powershell
docker run -it --rm -v "${PWD}:/workspaces/space-inchworm-7dof" space-inchworm-7dof:jazzy bash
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

### 4. Launch Gazebo Harmonic Simulation
```bash
ros2 launch inchworm_gazebo sim_truss.launch.py headless:=true
```
*(Use `headless:=false` with X11/WSLg display forwarding to open the Gazebo GUI).*

### 5. Reproduce Benchmarks and Report Figures/Tables
```bash
cd /workspaces/space-inchworm-7dof
python3 experiments/run_benchmark.py --only all --workers 8
python3 experiments/analyze_results.py
```

For GUI forwarding (WSLg/X11) and VS Code Dev Container instructions, see [`docs/getting-started.md`](docs/getting-started.md).

---

## Repository Structure

```text
space-inchworm-7dof/
├── web_demo/                # 1-click Web 3D Digital Twin, 3 demo scenes & Teach Pendant
├── report/                  # Complete Vietnamese LaTeX report + compiled report/report.pdf
├── ros2_ws/src/
│   ├── inchworm_description/  # Symmetric 7-DOF URDF/Xacro model & RViz launch
│   ├── inchworm_kinematics/   # Pinocchio FK/IK, base-swapping transform & RNEA dynamics
│   ├── inchworm_planner/      # Baseline IK, null-space & reaction-aware QP + 3D gait planner
│   ├── inchworm_control/      # ros2_control configuration & base-swapping state machine
│   ├── inchworm_gazebo/       # Zero-G Gazebo Harmonic world, detachable joints & FT sensors
│   └── inchworm_perception/   # Fiducial visual-servoing package scaffold
├── experiments/             # 80 seeded 3D scenarios, benchmark runners, analysis scripts & CSV results
├── configs/                 # Tuned controller weights, RViz2 & Foxglove layouts
├── docs/                    # Architecture notes, math specification, literature review & setup guide
├── scripts/                 # Standalone kinematic/dynamic verification script
└── .devcontainer/           # Reproducible ROS 2 Jazzy + Gazebo Harmonic Dockerfile
```

## Additional Documentation

- **Compiled Research Report (PDF):** [`report/report.pdf`](report/report.pdf)
- **Detailed Installation & Container Guide:** [`docs/getting-started.md`](docs/getting-started.md)
- **Mathematical Formulation & Derivations:** [`docs/math-spec.md`](docs/math-spec.md)
- **Gazebo Simulation & Control Notes:** [`docs/gazebo-runtime-notes.md`](docs/gazebo-runtime-notes.md)
- **Literature Review Matrix:** [`docs/literature-matrix.md`](docs/literature-matrix.md)
