---
title: 02 - AMR Bringup & Simulation (amr_bringup)
tags: [amr-dev, ros2, jazzy, bringup, gazebo-harmonic, urdf, xacro, ekf, nav2, twist-mux, launch]
status: complete
---

# 02 — `workspace/src/amr_bringup` (URDF, Gazebo Harmonic, Configs & Unified Launch)

> **Back-links:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]  
> **Related notes:** [[URDF_and_EKF_Sensor_Fusion]] · [[Nav2_and_RPP_Tuning]] · [[SLAM_Toolbox_and_Maps]]

The `amr_bringup` package serves as the central integration and orchestration layer for the entire AMR stack. It defines the robot's physical and kinematic description, the simulated warehouse and maze environments, all runtime configuration parameters for control, state estimation, velocity multiplexing, and navigation, and the unified launch file that guarantees Sim-to-Real parity between Gazebo Harmonic and physical SocketCAN hardware.

---

## 2.1 `CMakeLists.txt` & `package.xml`

`CMakeLists.txt` uses `ament_cmake` to install the `config/`, `launch/`, `maps/`, `scripts/`, `urdf/`, and `worlds/` directories into `share/amr_bringup` (and installs Python executables such as `frontier_explorer_node.py` into `lib/amr_bringup`). Because `amr_bringup` is primarily a configuration, description, and launch package, this installation step ensures all downstream `get_package_share_directory('amr_bringup')` calls resolve cleanly at runtime without hardcoding workspace source paths.

`package.xml` declares the full runtime (`exec_depend`) dependency graph required to bring up the robot in both simulation and hardware modes:
- **Simulation & Bridging:** `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`
- **Control & Estimation:** `ros2_control`, `ros2_controllers`, `controller_manager`, `diff_drive_controller`, `joint_state_broadcaster`, `robot_localization`, `twist_mux`
- **Navigation & SLAM:** `nav2_bringup`, `slam_toolbox`
- **Description & Visualization:** `robot_state_publisher`, `xacro`, `rviz2`, `amr_hardware`, `amr_safety`

---

## 2.2 `urdf/amr.urdf.xacro`

The robot description is authored in Xacro (`amr.urdf.xacro`) so that kinematic constants, inertia tensors, sensor mounts, and hardware interfaces can be parameterized from a single source of truth.

### Launch-Time Xacro Arguments
- `use_sim` (default `true`): Toggles between Gazebo Harmonic (`gz_ros2_control`) and physical/virtual SocketCAN (`amr_hardware`).
- `can_interface` (default `can0`): Passed to `SocketCanSystemInterface` when `use_sim:=false`.
- `can_timeout_ms` (default `100`): CAN RX watchdog timeout in milliseconds.
- `controllers_yaml`: Path to `controllers.yaml` passed to `gz_ros2_control::GazeboSimROS2ControlPlugin`.

### Kinematic, Inertial & Geometry Constants
- **Chassis:** `chassis_length = 0.44 m`, `chassis_width = 0.28 m`, `chassis_height = 0.11 m`, `chassis_mass = 8.0 kg`.
- **Drive Wheels:** `wheel_radius = 0.065 m`, `wheel_width = 0.036 m`, `wheel_separation = 0.38 m` (mounted at `y = ±0.19 m`).
- **Passive Casters:** `caster_radius = 0.025 m`, `caster_x_offset = ±0.17 m` (front and rear support spheres with ultra-low friction `mu1 = 0.001, mu2 = 0.001` to prevent lateral scrub).
- **Coordinate Frames:** Root link `base_footprint` on the ground plane (`z = 0`), with `base_link` offset vertically by `wheel_radius` (`0.065 m`).
- **Xacro Macros:**
  - `box_inertia(m, x, y, z)`, `cylinder_inertia(m, r, h)`, `sphere_inertia(m, r)`: Computes analytical solid-body moments of inertia (`Ixx`, `Iyy`, `Izz`) so Gazebo physics remains stable during rapid turns and braking.
  - `drive_wheel(prefix, y_sign)`: Instantiates `left_wheel_link` / `right_wheel_link` and `continuous` joints (`left_wheel_joint`, `right_wheel_joint`) rotating about the Y-axis (`axis xyz="0 1 0"`).
  - `caster_wheel(prefix, x_sign)`: Instantiates `front_caster_link` / `rear_caster_link` fixed to `base_link`.

### Sensor Specifications
- **2D LiDAR (`lidar_link`):** Fixed at `x = 0.12 m`, `z = chassis_height + 0.025 m`. Uses Gazebo `gpu_lidar` at `10 Hz`, `360` samples spanning `-π` to `+π` (`1°` angular resolution), range `0.12 m–12.0 m`, Gaussian range noise `σ = 0.01 m`, Gazebo topic `scan`, and `gz_frame_id = lidar_link`.
- **6-Axis IMU (`imu_link`):** Fixed at `x = 0.0 m`, `z = chassis_height + 0.005 m`. Uses Gazebo `imu` at `100 Hz`, Gazebo topic `imu/data`, and `gz_frame_id = imu_link`.

### Sim-to-Real `<ros2_control>` Block
To guarantee that the exact same `controller_manager`, `diff_drive_controller`, and `joint_state_broadcaster` configurations run in both Gazebo and on physical hardware, the `<ros2_control>` tag branches on `use_sim`:
- **Simulation (`<xacro:if value="$(arg use_sim)">`):** Loads `<plugin>gz_ros2_control/GazeboSimSystem</plugin>` and attaches `<plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">` pointing to `$(arg controllers_yaml)`.
- **Physical Hardware (`<xacro:unless value="$(arg use_sim)">`):** Loads `<plugin>amr_hardware/SocketCanSystemInterface</plugin>` with `<param name="can_interface">`, `<param name="can_timeout_ms">`, `<param name="wheel_radius">`, and `<param name="wheel_separation">`.
- **Unified Joint Interfaces:** Both branches expose identical `velocity` command interfaces (`min = -20.0`, `max = 20.0` rad/s) and `position` / `velocity` state interfaces on `left_wheel_joint` and `right_wheel_joint`.

---

## 2.3 `worlds/amr_warehouse.sdf`

`amr_warehouse.sdf` defines the Stage 1 Gazebo Harmonic arena using a `1 ms` (`0.001 s`) maximum physics step size and `real_time_factor: 1.0` to keep `gz_ros2_control` (50 Hz) and sensor plugins synchronized with ROS 2 `/clock`. It loads five core Gazebo Harmonic system plugins: `gz::sim::systems::Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` (`<render_engine>ogre2</render_engine>`), and `Imu`.

The environment comprises a `40 m × 40 m` ground plane (`mu = 1.0`), a `10 m × 10 m` perimeter enclosure (`wall_north`, `wall_south`, `wall_east`, `wall_west`), and asymmetric interior structural obstacles (`rack_1`, `rack_2`, `pillar_1`, `pillar_2`) that provide geometric constraints for `slam_toolbox` scan matching/loop closure and Nav2 obstacle avoidance.

---

## 2.4 Configuration Files (`config/`)

### `controllers.yaml`
Configures `controller_manager` at `50 Hz` managing `joint_state_broadcaster` (`joint_state_broadcaster/JointStateBroadcaster`) and `diff_drive_controller` (`diff_drive_controller/DiffDriveController`):
- **Kinematics:** `left_wheel_names: ["left_wheel_joint"]`, `right_wheel_names: ["right_wheel_joint"]`, `wheel_separation: 0.38`, `wheel_radius: 0.065`, multipliers `1.0`.
- **Odometry & TF:** `publish_rate: 50.0`, `odom_frame_id: odom`, `base_frame_id: base_footprint`, `open_loop: false`, and crucially `enable_odom_tf: false` (leaving `odom -> base_footprint` TF ownership exclusively to `ekf_filter_node`).
- **Covariance Diagonals:** `pose_covariance_diagonal` & `twist_covariance_diagonal` = `[0.001, 0.001, 0.001, 0.001, 0.001, 0.01]`.
- **Safety & Limits:** `cmd_vel_timeout: 0.25` s (expecting `geometry_msgs/msg/TwistStamped` in ROS 2 Jazzy). Linear limits: `max_velocity: 1.2`, `min_velocity: -0.6` m/s, `max_acceleration: 1.5`, `min_acceleration: -2.0` m/s². Angular limits: `max_velocity: ±2.5` rad/s, `max_acceleration: ±3.0` rad/s².

### `ekf.yaml`
Configures `robot_localization`'s `ekf_filter_node` at `50.0 Hz` (`sensor_timeout: 0.2`, `two_d_mode: true`, `publish_tf: true`, `world_frame: odom`, `odom_frame: odom`, `base_link_frame: base_footprint`, `map_frame: map`):
- **`odom0` (`/diff_drive_controller/odom`):** `odom0_config` fuses `[vx, vy, vyaw]` (`[F,F,F, F,F,F, T,T,F, F,F,T, F,F,F]`), `odom0_queue_size: 10`, `odom0_differential: false`.
- **`imu0` (`/imu/data`):** `imu0_config` fuses `[vyaw, ax]` (`[F,F,F, F,F,F, F,F,F, F,F,T, T,F,F]`), `imu0_queue_size: 10`, `imu0_remove_gravitational_acceleration: true`.

### `twist_mux.yaml`
Configures `twist_mux` (`use_stamped: true`) outputting `TwistStamped` to `/diff_drive_controller/cmd_vel` across four prioritized channels and one lock:
- `safety` (`/cmd_vel_safety`, priority `255`, timeout `0.15 s`)
- `teleop` (`/cmd_vel_teleop`, priority `100`, timeout `0.15 s`)
- `navigation` (`/cmd_vel`, priority `50`, timeout `0.15 s`)
- `idle` (`/cmd_vel_idle`, priority `1`, timeout `0.5 s` — a `10 Hz` zero-velocity keepalive published by `amr_safety` so `diff_drive_controller`'s `0.25 s` `cmd_vel_timeout` never sees stale timestamps while stationary)
- `estop` lock (`/safety/estop`, priority `255`, timeout `0.0 s`)

### `gz_bridge.yaml`
Defines three `GZ_TO_ROS` bridges via `ros_gz_bridge/parameter_bridge`:
- `/clock`: `gz.msgs.Clock` → `rosgraph_msgs/msg/Clock`
- `/scan`: `gz.msgs.LaserScan` → `sensor_msgs/msg/LaserScan`
- `/imu/data`: `gz.msgs.IMU` → `sensor_msgs/msg/Imu`

### `nav2_params.yaml`
Configures the full Nav2 Jazzy stack with `enable_stamped_cmd_vel: true` across `controller_server`, `velocity_smoother` (`50 Hz`), `behavior_server`, `collision_monitor`, and `docking_server`:
- **Localization:** `amcl` with `set_initial_pose: true` at `(0, 0, 0)`, `map_server` loading `warehouse_map.yaml`.
- **Planning & Control:** `planner_server` (`NavfnPlanner`), `controller_server` (`RegulatedPurePursuitController`), `bt_navigator` consuming `/odometry/filtered`, `local_costmap` (voxel + inflation layers), and `global_costmap` (static + obstacle + inflation layers). See [[Nav2_and_RPP_Tuning]] for detailed parameter tuning.

### `amr.rviz`
Preconfigured RViz2 layout (`Fixed Frame: map`) displaying Grid, `RobotModel`, `TF`, `LaserScan` (`/scan`), `Odometry` (`/odometry/filtered`), `Map` (`/map`), and `Global Plan` (`/plan`).

---

## 2.5 `launch/amr.launch.py`

### Function: `generate_launch_description()`

#### 1. What the Function Is
`generate_launch_description() -> LaunchDescription` is the ROS 2 Python launch entry point in `workspace/src/amr_bringup/launch/amr.launch.py`. Evaluated at `ros2 launch` startup, it resolves the share directories of `amr_bringup`, `ros_gz_sim`, and `nav2_bringup` and declares the stack's launch arguments (`use_sim`, `can_interface`, `can_timeout_ms`, `slam`, `nav`, `explore`, `mode`, `world`, `map`, `rviz`, `headless`). It invokes `xacro` via a `Command` substitution to generate `robot_description` dynamically and feeds it to `robot_state_publisher`.

Depending on `use_sim`, it either launches Gazebo Harmonic (`GZ_IP=127.0.0.1`, `gz_sim.launch.py` with `-r` and optional `-s` headless flag, `ros_gz_sim/create` spawning the robot at the world-appropriate pose, and `ros_gz_bridge/parameter_bridge` with `gz_bridge.yaml`) or launches `controller_manager/ros2_control_node` for physical/virtual SocketCAN hardware. It then spawns `joint_state_broadcaster`, chains `diff_drive_controller` via `RegisterEventHandler(OnProcessExit)`, and starts `twist_mux` (remapped `cmd_vel_out -> /diff_drive_controller/cmd_vel`), `ekf_filter_node`, `amr_safety_supervisor`, optional `slam_toolbox`, optional `localization_launch.py`, optional `navigation_launch.py`, optional `frontier_explorer_node.py`, and optional `rviz2`.

#### 2. Role & Purpose
This function serves as the single unified entry point for the entire AMR software stack. It guarantees Sim-to-Real parity across Gazebo Harmonic and SocketCAN hardware by ensuring that `twist_mux`, `ekf_filter_node`, `amr_safety_supervisor`, SLAM, and Nav2 are wired with identical topic remappings, QoS, and parameter files regardless of whether the underlying actuators are simulated or physical.

#### 3. Why It Was Necessary
Without a unified conditional launch file, operators would be forced to maintain separate simulation and hardware launch files that inevitably drift out of sync over time. Furthermore, running Gazebo Harmonic inside host-networked Docker containers requires explicit `GZ_IP=127.0.0.1` loopback transport configuration so Gazebo Transport does not bind external Wi-Fi/VPN interfaces, and `diff_drive_controller` cannot be spawned reliably until `joint_state_broadcaster` and `/controller_manager` are active—problems that must be solved deterministically at launch time.

#### 4. Alternative Approaches Considered
We considered maintaining separate `sim.launch.py` and `real.launch.py` files that duplicate the EKF, Nav2, `twist_mux`, and safety node definitions, or delegating directly to Nav2's monolithic `bringup_launch.py` without custom `twist_mux` or `amr_safety` wiring. Separate launch files rapidly diverge when parameters or topic remappings are updated, and Nav2's stock `bringup_launch.py` bypasses `twist_mux` unless explicitly rewired.

#### 5. Why the Implemented Approach Was Chosen
Using `IfCondition`, `UnlessCondition`, and `PythonExpression` within a single launch file keeps 100% of the state estimation, navigation, and safety architecture identical between simulation and physical hardware. Chaining controller spawners with `RegisterEventHandler(OnProcessExit)` eliminates startup race conditions against `/controller_manager`, while explicit `twist_mux` remapping preserves the safety-critical velocity multiplexer pipeline.
