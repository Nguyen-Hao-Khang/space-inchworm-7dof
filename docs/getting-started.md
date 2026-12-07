# Getting Started

This guide describes how to build the reproducible ROS 2 Jazzy + Gazebo Harmonic + Pinocchio development container, compile the `ros2_ws` workspace, and verify the installation.

## Prerequisites

- **Windows 11 (WSL2) or Linux** with Docker Desktop / Docker Engine installed.
- **VS Code** with the **Dev Containers** extension (`ms-vscode-remote.remote-containers`) if opening via IDE.
- On Windows 11, WSLg is included with WSL2 and provides X11/Wayland GUI forwarding for Gazebo Harmonic and RViz2 out of the box.

## 1. Build and Open the Container

### Option A: VS Code Dev Containers (Recommended)

1. Open the `space-inchworm-7dof` folder in VS Code.
2. Run **Dev Containers: Reopen in Container** from the Command Palette (`Ctrl+Shift+P`).
3. VS Code builds `.devcontainer/Dockerfile` and automatically runs `colcon build --symlink-install` on first creation.

### Option B: Docker CLI

From the repository root:

```bash
docker build -t space-inchworm-7dof:jazzy -f .devcontainer/Dockerfile .
```

Run an interactive shell with the workspace mounted (Linux / WSL2 with X11 GUI passthrough):

```bash
docker run -it --rm \
  --network=host \
  --ipc=host \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$(pwd)":/workspaces/space-inchworm-7dof \
  space-inchworm-7dof:jazzy \
  bash
```

On Windows PowerShell (without X11 forwarding, or using WSLg via WSL2 terminal):

```powershell
docker run -it --rm `
  -v "${PWD}:/workspaces/space-inchworm-7dof" `
  space-inchworm-7dof:jazzy `
  bash
```

## 2. Build the ROS 2 Workspace

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
cd /workspaces/space-inchworm-7dof/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

To build a single package (for example, `inchworm_kinematics`):

```bash
colcon build --symlink-install --packages-select inchworm_kinematics
```

## 3. Verify Python & Solver Dependencies

Verify that Pinocchio, OSQP, and SciPy import cleanly:

```bash
python3 -c "import pinocchio, osqp, scipy; print('OK')"
```

Expected output:

```text
OK
```

Verify Gazebo Harmonic and `ros2_control` are available:

```bash
gz sim --version
ros2 pkg list | grep -E "inchworm|ros2_control|ros_gz"
```

## 4. Run Tests

Run `colcon test` across the workspace:

```bash
cd /workspaces/space-inchworm-7dof/ros2_ws
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

Run `pytest` directly on a Python package:

```bash
pytest /workspaces/space-inchworm-7dof/ros2_ws/src/inchworm_kinematics
```

## 5. Run the 1-Click Web 3D Digital Twin & Teach Pendant (No Docker Required)

On Windows, double-click `web_demo/RUN_WEB_DEMO.bat` (or run from any terminal):

```bash
cd web_demo
python3 -m http.server 8080
```

Then open `http://localhost:8080` in any modern browser. Run the automated 3D collision verification suite with:

```bash
node web_demo/verify_collisions.mjs
```

## 6. Reproduce Benchmarks (E1–E3) and Report Artifacts

Inside the Docker container (after sourcing `ros2_ws/install/setup.bash`):

```bash
# Run E1 (10^4 kinematics), E2 (300 benchmark runs), and E3 (10 Gazebo Harmonic runs)
python3 experiments/run_benchmark.py --only all --workers 8

# Regenerate all 6 PDF figures and 4 Vietnamese booktabs LaTeX tables
python3 experiments/analyze_results.py
```

To launch the headless or GUI Gazebo Harmonic simulation interactively:

```bash
ros2 launch inchworm_gazebo sim_truss.launch.py headless:=false
```
