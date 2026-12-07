# Gazebo Harmonic Runtime & Plugin Notes

This document records the exact Gazebo Harmonic (`gz-sim`) simulation architecture, plugin parameters, and sensor transport conventions used in `inchworm_gazebo` and `inchworm_control` (Work Items 3.1–3.4).

## 1. World & Physics Configuration

- **World file:** `ros2_ws/src/inchworm_gazebo/worlds/truss_zerog.sdf`
- **Gravity:** `<gravity>0 0 0</gravity>` ($g = 0\text{ m/s}^2$)
- **Physics step:** `max_step_size = 0.001 s` (`1 kHz`), `real_time_factor = 1.0`
- **System plugins:** `gz-sim-physics-system`, `gz-sim-user-commands-system`, `gz-sim-scene-broadcaster-system`, `gz-sim-sensors-system`, `gz-sim-forcetorque-system`

## 2. `DetachableJoint` Base-Swapping Plugins

Each grapple end-effector (`base_link` for End-A, `link_7` for End-B) is equipped with a `gz::sim::systems::DetachableJoint` plugin attaching to the static truss link `truss_structure::truss_link`:

| Grapple | Parent Link | Child Model / Link | Attach Topic | Detach Topic | State Topic |
|---|---|---|---|---|---|
| End-A | `base_link` | `truss_structure::truss_link` | `/inchworm/grapple_a/attach` | `/inchworm/grapple_a/detach` | `/inchworm/grapple_a/state` |
| End-B | `link_7` | `truss_structure::truss_link` | `/inchworm/grapple_b/attach` | `/inchworm/grapple_b/detach` | `/inchworm/grapple_b/state` |

- **Bridge types:** `std_msgs/msg/Empty` $\to$ `gz.msgs.Empty` for attach/detach; `std_msgs/msg/String` $\leftarrow$ `gz.msgs.StringMsg` for state.
- **Base-swap FSM (`base_swap_fsm.py`):**
  1. Wait for zero-velocity settle window: $\|\dot{\mathbf{q}}\|_2 < 10^{-3}\text{ rad/s}$.
  2. **Dual-lock overlap:** Publish `Empty` to the incoming grapple's `attach` topic and hold for `lock_delay_s = 0.25 s`.
  3. **Release old base:** Publish `Empty` to the outgoing grapple's `detach` topic and hold for `0.15 s`.
  4. **State permutation:** Swap `active_base` (`A` $\leftrightarrow$ `B`) and map active-base joint commands to hardware `joint_1..joint_7` via $\mathbf{P}\mathbf{q}$.

## 3. 6-Axis Force/Torque Sensors & Frame Transport

- **End-A sensor (`ft_sensor_a`):** Attached to `joint_1` (`<frame>parent</frame>`, `<measure_direction>parent_to_child</measure_direction>`), topic `/inchworm/ft_a`, sampling rate `100 Hz`.
- **End-B sensor (`ft_sensor_b`):** Attached to `joint_7` (`<frame>child</frame>`, `<measure_direction>child_to_parent</measure_direction>`), topic `/inchworm/ft_b`, sampling rate `100 Hz`.
- **Transport to `{A}` (`docs/math-spec.md` Eq. 7):**
  Because `joint_1` is located at $\mathbf{p}_{01} = (0, 0, d_g)^T$ ($d_g = 0.10\text{ m}$) from the grapple interface frame `{A}`, the measured sensor wrench $(\mathbf{f}_1, \mathbf{n}_1)$ is transported to `{A}` via:
  $$\mathbf{F}_{\text{base}} = {}^{0}\mathbf{R}_1 \mathbf{f}_1, \qquad \mathbf{M}_{\text{base}} = {}^{0}\mathbf{R}_1 \mathbf{n}_1 + \mathbf{p}_{01} \times ({}^{0}\mathbf{R}_1 \mathbf{f}_1).$$

## 4. `ros2_control` Configuration

- **Plugin:** `gz_ros2_control/GazeboSimSystem` (`gz_ros2_control::GazeboSimROS2ControlPlugin`)
- **Position Gain:** `<position_proportional_gain>0.5</position_proportional_gain>` (smoothly damped tracking without high-frequency joint oscillation)
- **Controllers (`inchworm_control/config/controllers.yaml`):**
  - `joint_state_broadcaster` (`100 Hz`)
  - `joint_trajectory_controller` (`position` command interface; `position`, `velocity` state interfaces on `joint_1..joint_7`)
