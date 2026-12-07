---
title: "Full Codebase Reference Index (Multi-File Notes)"
tags: [amr, ros2-jazzy, architecture, reference, index]
status: complete
source_files:
  - "docs/PROJECT_CODEBASE_REFERENCE.md"
---
 
# Full Codebase Reference Index

Back to [[00_Dashboard_MOC]].

> [!NOTE]
> The codebase documentation is organized as a **multi-file Obsidian knowledge base** under `Codebase_Notes/`, mirroring the repository's six core subsystems. Each note expands every file, configuration schema, protocol layout, and function into full engineering paragraphs (*What It Is*, *Role & Purpose*, *Why It Was Necessary*, *Alternative Approaches Considered*, *Why the Implemented Approach Was Chosen*) with enough detail to recreate the entire project from scratch.

---

## Part A: Annotated Repository File-System Tree

```text
amr-dev/
├── ARCHITECTURE.md                                 # [Docs] System architecture, CAN protocol spec, progress & roadmap
├── README.md                                       # [Docs] Project overview, Docker quick start, Gazebo & vcan0 demos
├── compose.yaml                                    # [Docker/Infra] Base Docker Compose service (host network/IPC, X11, volumes)
├── compose.hw.yaml                                 # [Docker/Infra] Hardware passthrough overlay (/dev, /run/udev, privileged)
├── compose.nvidia.yaml                             # [Docker/Infra] Linux NVIDIA GPU reservation & PRIME offload overlay
├── compose.wslg.yaml                               # [Docker/Infra] Windows 11 WSL2 WSLg + Mesa D3D12 GPU overlay
├── dev.sh                                          # [Docker/Infra] Cross-platform container launcher, overlay selector & doctor
├── dev.ps1                                         # [Docker/Infra] PowerShell wrapper forwarding commands into WSL2 dev.sh
├── .dockerignore                                   # [Docker/Infra] Excludes workspace build/install/log and .git from Docker build context
├── .env / .env.example                             # [Docker/Infra] Host UID/GID & hardware group IDs (video/render/dialout/input)
├── docker/
│   ├── Dockerfile                                  # [Docker/Infra] ROS 2 Jazzy + Gazebo Harmonic + Nav2 + CAN tooling image
│   ├── cyclonedds.xml                              # [Docker/Infra] CycloneDDS config pinning loopback (lo) for single-host discovery
│   ├── entrypoint.sh                               # [Docker/Infra] Container entrypoint sourcing /etc/amr/ros_env.sh before exec
│   ├── ros_env.sh                                  # [Docker/Infra] Bash environment setup (ROS Jazzy, workspace overlay, ccache, aliases)
│   └── selftest.sh                                 # [Docker/Infra] In-container toolchain, RMW, OpenGL & optional headless Gazebo check
├── host/
│   └── 99-amr-devices.rules.example                # [Docker/Infra] Host udev rules mapping USB-serial adapters to /dev/amr_mcu & /dev/amr_lidar
├── docs/
│   ├── PROJECT_CODEBASE_REFERENCE.md               # [Docs] Monolithic technical audit
│   ├── amr-vault/                                  # [Docs/Vault] Interlinked Obsidian knowledge vault
│   └── eval1/                                      # [Docs/Eval1] Stage 1 simulation verification logs, TF tree PDF, demo script
├── firmware/
│   └── esp32_amr_mcu/
│       ├── CMakeLists.txt                          # [ESP32 Firmware] Top-level ESP-IDF v5 project CMake build entry
│       ├── README.md                               # [ESP32 Firmware] Pinout, CAN frame table, and idf.py build/flash instructions
│       └── main/
│           ├── CMakeLists.txt                      # [ESP32 Firmware] Registers main.c with driver, esp_timer, esp_system
│           ├── can_protocol.h                      # [ESP32 Firmware] C CAN frame IDs (0x101/0x201/0x202) & encode/decode helpers
│           └── main.c                              # [ESP32 Firmware] FreeRTOS 200 Hz PID + PCNT encoders + 100 Hz TWAI + TWDT
└── workspace/
    └── src/
        ├── amr_bringup/
        │   ├── CMakeLists.txt                      # [Bringup/Sim] Installs config/, launch/, maps/, scripts/, urdf/, worlds/
        │   ├── package.xml                         # [Bringup/Sim] Package manifest & runtime dependencies (Nav2, EKF, gz_ros2_control)
        │   ├── config/
        │   │   ├── amr.rviz                        # [Bringup/Sim] RViz2 preset (Fixed Frame: map, Map, Global Plan /plan, RobotModel, LaserScan)
        │   │   ├── controllers.yaml                # [Bringup/Sim] controller_manager (50 Hz), joint_state_broadcaster, diff_drive_controller
        │   │   ├── ekf.yaml                        # [Bringup/Sim] robot_localization EKF fusing wheel odom + IMU -> /odometry/filtered
        │   │   ├── gz_bridge.yaml                  # [Bringup/Sim] ros_gz_bridge mappings for /clock, /scan, /imu/data
        │   │   ├── nav2_maze_params.yaml           # [Bringup/Sim] Maze-tuned Nav2 params (footprint polygon, 0.36m inflation, RPP 0.30 m/s)
        │   │   ├── nav2_params.yaml                # [Bringup/Sim] AMCL, map_server, BT navigator, RPP controller, costmaps, collision_monitor
        │   │   ├── slam_params.yaml                # [Bringup/Sim] slam_toolbox crisp-wall mapping params (do_loop_closing: false)
        │   │   └── twist_mux.yaml                  # [Bringup/Sim] Velocity multiplexer (/safety/estop lock, teleop, nav, idle -> cmd_vel)
        │   ├── launch/
        │   │   └── amr.launch.py                   # [Bringup/Sim] Unified Sim-to-Real launch (use_sim, slam, nav, explore, mode, world, map, rviz, headless)
        │   ├── maps/
        │   │   ├── maze_map.yaml / .pgm / .png     # [Bringup/Sim] Persisted SLAM-generated occupancy grid map of amr_maze.sdf
        │   │   ├── warehouse.yaml / .pgm           # [Bringup/Sim] Initial SLAM-generated occupancy grid map of amr_warehouse.sdf
        │   │   └── warehouse_map.yaml / .pgm       # [Bringup/Sim] Stage 1 evaluation occupancy grid map for AMCL + Nav2
        │   ├── scripts/
        │   │   ├── frontier_explorer_node.py       # [Bringup/Explore] Autonomous unknown-space NumPy/BFS frontier explorer -> NavigateToPose
        │   │   └── generate_maze_sdf.py            # [Bringup/Sim] Deterministic 8x8 maze SDF generator + 64/64 BFS connectivity verifier
        │   ├── urdf/
        │   │   └── amr.urdf.xacro                  # [Bringup/Sim] Diff-drive Xacro toggling gz_ros2_control vs SocketCanSystemInterface
        │   └── worlds/
        │       ├── amr_maze.sdf                    # [Bringup/Sim] 8x8 (12.8m x 12.8m, 1.6m cells) Gazebo Harmonic maze + entrance/exit bays
        │       └── amr_warehouse.sdf               # [Bringup/Sim] 10m x 10m Gazebo Harmonic warehouse arena with racks & pillars
        ├── amr_hardware/
        │   ├── CMakeLists.txt                      # [Hardware Abstraction] Builds libamr_hardware.so plugin & vcan_mcu_sim executable
        │   ├── package.xml                         # [Hardware Abstraction] Manifest (hardware_interface, pluginlib, diagnostic_msgs, rclcpp)
        │   ├── amr_hardware_plugins.xml            # [Hardware Abstraction] pluginlib descriptor exporting SocketCanSystemInterface
        │   ├── include/amr_hardware/
        │   │   ├── can_protocol.hpp                # [Hardware Abstraction] C++ CAN frame IDs, McuState enum & codec helpers
        │   │   ├── socketcan_interface.hpp         # [Hardware Abstraction] RAII Linux PF_CAN non-blocking socket wrapper header
        │   │   └── socketcan_system.hpp            # [Hardware Abstraction] ros2_control SystemInterface header & atomic telemetry
        │   └── src/
        │       ├── socketcan_interface.cpp         # [Hardware Abstraction] PF_CAN socket open/bind/O_NONBLOCK/send/read implementation
        │       ├── socketcan_system.cpp            # [Hardware Abstraction] SystemInterface lifecycle, RT read/write & /diagnostics thread
        │       └── vcan_mcu_sim.cpp                # [Hardware Abstraction] 100 Hz virtual ESP32 plant over vcan0 with fault injection
        └── amr_safety/
            ├── CMakeLists.txt                      # [Safety/Lifecycle] Builds safety_supervisor_node executable
            ├── package.xml                         # [Safety/Lifecycle] Manifest (rclcpp_lifecycle, diagnostic_msgs, sensor_msgs, std_srvs)
            └── src/
                └── safety_supervisor_node.cpp      # [Safety/Lifecycle] LifecycleNode monitoring LiDAR, EKF, wheel slip & CAN -> E-STOP
```

---

## Part B: Multi-File Codebase Notes (By Subsystem)

| #   | Codebase Note                         | Scope & Contents                                                                                                                                                                   | Related Topic Notes                                                                   |
| --- | ------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------- |
| 01  | [[01_Docker_and_Host_Infrastructure]] | `compose*.yaml` overlays, `Dockerfile`, `cyclonedds.xml`, `entrypoint.sh`, `ros_env.sh`, `selftest.sh`, `99-amr-devices.rules.example`, `dev.sh`, `dev.ps1`                        | [[Docker_and_Overlays]], [[CycloneDDS_and_Networking]], [[Dev_Workflow_and_Commands]] |
| 02  | [[02_AMR_Bringup_and_Simulation]]     | `amr.urdf.xacro` kinematics/sensors/`<ros2_control>`, `amr_warehouse.sdf`, `controllers.yaml`, `ekf.yaml`, `twist_mux.yaml`, `gz_bridge.yaml`, `nav2_params.yaml`, `amr.launch.py` | [[URDF_and_EKF_Sensor_Fusion]], [[Nav2_and_RPP_Tuning]], [[SLAM_Toolbox_and_Maps]]    |
| 03  | [[03_AMR_Hardware_SocketCAN]]         | `can_protocol.hpp` (`0x101`/`0x201`/`0x202` layouts), `SocketCanInterface` (`PF_CAN`), `SocketCanSystemInterface` (`ros2_control` RT + 5 Hz diagnostics), `VcanMcuSimNode`         | [[CAN_Bus_Protocol_Spec]], [[SocketCAN_ros2_control]]                                 |
| 04  | [[04_AMR_Safety_Supervisor]]          | `SafetySupervisorNode` (`LifecycleNode`), parameter thresholds, QoS profiles, 10 Hz fault checks (LiDAR, EKF twist variance, wheel slip, CAN), `/safety/reset`                     | [[Lifecycle_Safety_Supervisor]], [[Fault_Injection_Runbook]]                          |
| 05  | [[05_ESP32_FreeRTOS_Firmware]]        | ESP-IDF v5 project, GPIO pinout, `can_protocol.h`, hardware PCNT 4x quadrature, 20 kHz LEDC PWM, 200 Hz Core 1 PID + 150 ms watchdog, 100 Hz Core 0 TWAI, TWDT                     | [[ESP32_FreeRTOS_Architecture]], [[CAN_Bus_Protocol_Spec]]                            |
| 06  | [[06_Autonomous_Maze_Exploration]]    | `generate_maze_sdf.py` (`8 × 8` BFS-verified maze), `amr_maze.sdf`, `nav2_maze_params.yaml`, `slam_params.yaml`, `FrontierExplorerNode` state machine                              | [[Frontier_Exploration_Engine]], [[Eval_Stage2_Autonomous_Maze]]                      |




**Redacted**
## Part B: File-by-File & Function-by-Function Deep Dive
## Part B: Multi-File Codebase Notes (By Subsystem)

> [!TIP]
> Each subsystem below links to its dedicated Obsidian note for quick navigation:
> - **Docker & Host Infrastructure:** [[Docker_and_Overlays]], [[CycloneDDS_and_Networking]], [[Dev_Workflow_and_Commands]]
> - **Bringup, Simulation, EKF & Nav2:** [[URDF_and_EKF_Sensor_Fusion]], [[Nav2_and_RPP_Tuning]], [[SLAM_Toolbox_and_Maps]]
> - **SocketCAN `ros2_control` & Virtual MCU:** [[CAN_Bus_Protocol_Spec]], [[SocketCAN_ros2_control]]
> - **Safety Supervisor & Fault Injection:** [[Lifecycle_Safety_Supervisor]], [[Fault_Injection_Runbook]]
> - **ESP32 FreeRTOS + TWAI + PCNT:** [[ESP32_FreeRTOS_Architecture]]
> - **Autonomous Maze Exploration:** [[Frontier_Exploration_Engine]], [[Eval_Stage2_Autonomous_Maze]]

---

## 1. Docker & Host Infrastructure

> Related notes: [[Docker_and_Overlays]], [[CycloneDDS_and_Networking]], [[Dev_Workflow_and_Commands]]

### 1.1 `compose.yaml`, `compose.hw.yaml`, `compose.nvidia.yaml`, `compose.wslg.yaml`
- **`compose.yaml`**: Defines the base `amr` service (`image: amr-dev:jazzy`, `network_mode: host`, `ipc: host`, `init: true`). Forces `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `QT_QPA_PLATFORM=xcb`, and `QT_X11_NO_MITSHM=1` so Qt/RViz2/Gazebo work over X11/XWayland without MIT-SHM crashes. Bind-mounts `/tmp/.X11-unix`, `./workspace:/home/dev/ws`, `./docker/cyclonedds.xml:/etc/amr/cyclonedds.xml:ro`, and persistent named volumes `ccache` and `gz-cache`. Passes host `video`, `render`, `dialout/uucp`, and `input` GIDs via `.env` so non-root `dev` owns all build artifacts (`build/`, `install/`, `log/`).
- **`compose.hw.yaml`**: Sets `privileged: true` and mounts `/dev:/dev` and `/run/udev:/run/udev:ro` for USB-serial, SocketCAN, and hotplug support. Disabled via `AMR_HW=0` for sim-only runs.
- **`compose.nvidia.yaml`**: Exposes `NVIDIA_VISIBLE_DEVICES=all`, `NVIDIA_DRIVER_CAPABILITIES=all`, and `__NV_PRIME_RENDER_OFFLOAD=1` / `__GLX_VENDOR_LIBRARY_NAME=nvidia` for hybrid laptops, plus `deploy.resources.reservations.devices` for `nvidia-container-toolkit`.
- **`compose.wslg.yaml`**: Mounts `/dev/dxg`, `/mnt/wslg`, and `/usr/lib/wsl:ro` with `GALLIUM_DRIVER=d3d12` so Gazebo Ogre2 and RViz2 use hardware-accelerated D3D12 rendering under Windows 11 WSL2.

### 1.2 `docker/Dockerfile`, `docker/cyclonedds.xml`, `docker/entrypoint.sh`, `docker/ros_env.sh`, `docker/selftest.sh`, `host/99-amr-devices.rules.example`
- **`docker/Dockerfile`**: Multi-stage-like single-image build atop `osrf/ros:jazzy-desktop`. Installs `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-control(lers)`, `ros-jazzy-robot-localization`, `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-twist-mux`, `ros-jazzy-rmw-cyclonedds-cpp`, `ros-jazzy-diagnostic-updater`, `can-utils`, `iproute2`, `ccache`, `gdb`, `valgrind`. Creates non-root user `dev` matching `USER_UID`/`USER_GID` and runs `rosdep update`.
- **`docker/cyclonedds.xml`**: Pins `<NetworkInterface name="lo"/>` in `<General><Interfaces>` so CycloneDDS discovery works deterministically on single-host setups regardless of Wi-Fi/VPN multicast policies (commented instructions explain switching to e.g. `enp3s0` for PC ↔ Jetson DDS).
- **`docker/entrypoint.sh`**: Sources `/etc/amr/ros_env.sh` and `exec "$@"` so non-interactive `docker exec` commands inherit ROS 2 Jazzy and `~/ws/install/setup.bash`.
- **`docker/ros_env.sh`**: Sources `/opt/ros/jazzy/setup.bash` and `~/ws/install/setup.bash`, configures `CMAKE_C/CXX_COMPILER_LAUNCHER=ccache`, and defines interactive aliases (`cb`, `cbs`, `ct`, `rdi`, `src`).
- **`docker/selftest.sh`**: Defines `ok()`, `bad()`, and `chk()` bash helpers to verify 19 ROS packages, `rmw_cyclonedds_cpp`, CLI tools (`gz`, `colcon`, `candump`, `cansend`), OpenGL hardware acceleration via `glxinfo`, device nodes, and optional 300-iteration headless `gz sim` (`--sim`).
- **`host/99-amr-devices.rules.example`**: Template udev rules mapping CP2102 USB-serial adapters by `ATTRS{serial}` to persistent `/dev/amr_mcu` and `/dev/amr_lidar` symlinks with `MODE="0666"`.

### 1.3 `dev.sh` & `dev.ps1`
- **`dev.sh`**: Bash launcher script with helper functions:
  - `is_wsl()`: Checks `/proc/version` for `microsoft` to select WSLg vs Linux X11/NVIDIA overlays.
  - `gid_of(name)`: Queries `getent group` to populate `.env` with host `HOST_UID`, `HOST_GID`, `GID_VIDEO`, `GID_RENDER`, `GID_SERIAL`, `GID_INPUT`.
  - `die(msg)`: Prints error to stderr and exits `1`.
  - `dc(...)`: Wrapper invoking `docker compose` with the selected `-f` overlay array.
  - `allow_x11()`: Runs `xhost +local:docker` on Linux X11/XWayland sessions.
  - `ensure_image()` / `ensure_up()`: Builds `amr-dev:jazzy` if missing and runs `dc up -d`.
- **`dev.ps1`**: PowerShell wrapper converting the Windows working directory via `wsl wslpath -a` and forwarding arguments to `./dev.sh` inside WSL2.

---
## 2. `workspace/src/amr_bringup` (Bringup, Simulation, EKF & Nav2)

> Related notes: [[URDF_and_EKF_Sensor_Fusion]], [[Nav2_and_RPP_Tuning]], [[SLAM_Toolbox_and_Maps]]

### 2.1 `CMakeLists.txt` & `package.xml`
- **`CMakeLists.txt`**: `ament_cmake` package installing `config/`, `launch/`, `maps/`, `urdf/`, and `worlds/` into `share/amr_bringup`.
- **`package.xml`**: Declares runtime (`exec_depend`) dependencies on `amr_hardware`, `amr_safety`, `controller_manager`, `diff_drive_controller`, `gz_ros2_control`, `joint_state_broadcaster`, `nav2_bringup`, `robot_localization`, `robot_state_publisher`, `ros_gz_bridge`, `ros_gz_sim`, `slam_toolbox`, `twist_mux`, and `xacro`.

### 2.2 `urdf/amr.urdf.xacro`
- **Launch-time Xacro arguments**: `use_sim` (`true`), `can_interface` (`can0`), `can_timeout_ms` (`100`), `controllers_yaml`.
- **Kinematic & inertial properties**: `chassis_length=0.44m`, `chassis_width=0.28m`, `chassis_height=0.11m`, `chassis_mass=8.0kg`, `wheel_radius=0.065m`, `wheel_width=0.036m`, `wheel_separation=0.38m`, `caster_radius=0.025m`, `caster_x_offset=0.17m`.
- **Xacro macros**:
  - `box_inertia(m, x, y, z)`, `cylinder_inertia(m, r, h)`, `sphere_inertia(m, r)` for physically accurate Gazebo rigid-body inertia tensors.
  - `drive_wheel(prefix, y_sign)` creating `left_wheel_link` / `right_wheel_link` and `continuous` joints rotating about the Y-axis.
  - `caster_wheel(prefix, x_sign)` creating passive low-friction (`mu1=0.001, mu2=0.001`) front/rear support spheres.
- **Sensors**:
  - `lidar_link` (fixed at `x=0.12m, z=chassis_height+0.025m`): Gazebo `gpu_lidar` (10 Hz, 360 samples, `-π` to `+π`, range `0.12m–12.0m`, Gaussian noise `σ=0.01m`, topic `scan`, `gz_frame_id=lidar_link`).
  - `imu_link` (fixed at `x=0, z=chassis_height+0.005m`): Gazebo `imu` (100 Hz, topic `imu/data`, `gz_frame_id=imu_link`).
- **Sim-to-Real `<ros2_control>` block**:
  - `<xacro:if value="$(arg use_sim)">` loads `gz_ros2_control/GazeboSimSystem` and the `gz_ros2_control::GazeboSimROS2ControlPlugin` system plugin.
  - `<xacro:unless value="$(arg use_sim)">` loads `amr_hardware/SocketCanSystemInterface` with `can_interface`, `can_timeout_ms`, `wheel_radius`, and `wheel_separation`.
  - Both expose identical `velocity` command interfaces (`[-20.0, 20.0]` rad/s) and `position`/`velocity` state interfaces on `left_wheel_joint` and `right_wheel_joint`.

### 2.3 `worlds/amr_warehouse.sdf`
- **World & Physics**: `1ms` max step size (`real_time_factor: 1.0`) with Gazebo Harmonic system plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` using `ogre2`, `Imu`).
- **Environment**: `40m × 40m` ground plane (`mu=1.0`), `10m × 10m` perimeter walls (`wall_north/south/east/west`), and interior obstacles (`rack_1`, `rack_2`, `pillar_1`, `pillar_2`) for SLAM loop closure and Nav2 obstacle avoidance.

### 2.4 Configuration Files (`config/`)
- **`controllers.yaml`**: Runs `controller_manager` at `50 Hz` with `joint_state_broadcaster` and `diff_drive_controller` (`wheel_separation: 0.38`, `wheel_radius: 0.065`, `enable_odom_tf: false` so `ekf_filter_node` owns the `odom -> base_footprint` TF, `cmd_vel_timeout: 0.25s`, `TwistStamped` input, linear/angular velocity & acceleration limits).
- **`ekf.yaml`**: Configures `ekf_filter_node` at `50 Hz` (`two_d_mode: true`, `publish_tf: true`, `world_frame: odom`, `base_link_frame: base_footprint`). Fuses `odom0` (`/diff_drive_controller/odom`: `vx`, `vy`, `vyaw`) and `imu0` (`/imu/data`: `vyaw`, `ax`, gravity removed).
- **`twist_mux.yaml`**: Priority multiplexer (`use_stamped: true`) outputting `TwistStamped` to `/diff_drive_controller/cmd_vel`:
  - `safety` (`/cmd_vel_safety`, priority `255`, timeout `0.5s`)
  - `teleop` (`/cmd_vel_teleop`, priority `100`, timeout `0.5s`)
  - `navigation` (`/cmd_vel`, priority `50`, timeout `0.5s`)
  - `idle` (`/cmd_vel_idle`, priority `1`, timeout `0.5s` — 10 Hz keepalive from `amr_safety` preventing stale `diff_drive_controller` timestamps when idle)
  - `estop` lock (`/safety/estop`, priority `255`, timeout `0.0s`)
- **`gz_bridge.yaml`**: Maps `/clock` (`gz.msgs.Clock`), `/scan` (`gz.msgs.LaserScan`), and `/imu/data` (`gz.msgs.IMU`) from Gazebo Transport to ROS 2 (`GZ_TO_ROS`).
- **`nav2_params.yaml`**: Full Nav2 Jazzy stack (`amcl` with `set_initial_pose: true` at `(0,0,0)`, `bt_navigator` using `/odometry/filtered`, `controller_server` with `RegulatedPurePursuitController`, `local_costmap` voxel+inflation layers, `global_costmap` static+obstacle+inflation layers, `planner_server` Navfn, `behavior_server`, `velocity_smoother` at `50 Hz`, `collision_monitor`, and `docking_server`, all with `enable_stamped_cmd_vel: true`).
- **`amr.rviz`**: Preconfigured RViz2 layout (`Fixed Frame: map`) displaying Grid, `RobotModel`, `TF`, `LaserScan` (`/scan`), `Odometry` (`/odometry/filtered`), and `Map` (`/map`).

### 2.5 `launch/amr.launch.py`

#### Function: `generate_launch_description()`
1. **What the Function Is:**
   - **Signature:** `def generate_launch_description() -> LaunchDescription` in `workspace/src/amr_bringup/launch/amr.launch.py`.
   - **Execution Context:** Evaluated at `ros2 launch` startup to construct the static/conditional ROS 2 launch graph.
   - **Internal Logic:** Resolves `amr_bringup`, `ros_gz_sim`, and `nav2_bringup` share directories; declares `use_sim`, `can_interface`, `can_timeout_ms`, `slam`, `nav`, `map`, `rviz`, and `headless` arguments; runs `xacro` via `Command` to generate `robot_description`; conditionally spawns Gazebo (`GZ_IP=127.0.0.1`, `gz_sim.launch.py`, `create`, `parameter_bridge`) when `use_sim:=true` or `ros2_control_node` when `use_sim:=false`; spawns `joint_state_broadcaster` and chains `diff_drive_controller` via `OnProcessExit`; starts `twist_mux`, `ekf_filter_node`, `amr_safety_supervisor`, optional `slam_toolbox` (`slam:=true`), optional `localization_launch.py` (`nav:=true and slam:=false`), optional `navigation_launch.py` (`nav:=true`), and optional `rviz2` (`rviz:=true`).
2. **Role & Purpose:**
   - Single entry point guaranteeing Sim-to-Real parity across Gazebo Harmonic and SocketCAN hardware, wiring `twist_mux` (`cmd_vel_out -> /diff_drive_controller/cmd_vel`), EKF, safety supervision, SLAM, and Nav2.
3. **Why It Was Necessary:**
   - Without a unified conditional launch file, operators would maintain separate sim and real launch files that drift out of sync, miss `GZ_IP=127.0.0.1` loopback transport in host-networked Docker, or spawn `diff_drive_controller` before `joint_state_broadcaster` / `/controller_manager` is ready.
4. **Alternative Approaches Considered:**
   - Separate `sim.launch.py` and `real.launch.py` files duplicating EKF/Nav2/safety nodes.
   - Launching Nav2's monolithic `bringup_launch.py` without custom `twist_mux` or `amr_safety` wiring.
5. **Why the Implemented Approach Was Chosen:**
   - Conditional `IfCondition`/`UnlessCondition` + `PythonExpression` keeps 100% of estimation, navigation, and safety parameters identical between sim and hardware, while `RegisterEventHandler(OnProcessExit)` eliminates controller-spawner race conditions.

---
## 3. `workspace/src/amr_hardware` (SocketCAN `ros2_control` Hardware & Virtual MCU)

> Related notes: [[CAN_Bus_Protocol_Spec]], [[SocketCAN_ros2_control]]

### 3.1 `CMakeLists.txt`, `package.xml`, `amr_hardware_plugins.xml`
- **`CMakeLists.txt`**: Compiles `libamr_hardware.so` (`socketcan_interface.cpp`, `socketcan_system.cpp`), exports it via `pluginlib_export_plugin_description_file(hardware_interface amr_hardware_plugins.xml)`, and builds the standalone `vcan_mcu_sim` executable.
- **`package.xml`**: Declares dependencies on `diagnostic_msgs`, `hardware_interface`, `pluginlib`, `rclcpp`, and `rclcpp_lifecycle`.
- **`amr_hardware_plugins.xml`**: Registers `amr_hardware/SocketCanSystemInterface` (`amr_hardware::SocketCanSystemInterface`) implementing `hardware_interface::SystemInterface`.

### 3.2 `include/amr_hardware/can_protocol.hpp`

#### `mcu_state_to_str(McuState s)`
1. **What the Function Is:** `inline const char * mcu_state_to_str(McuState s)` — pure `switch` mapping `McuState` enum (`IDLE`, `ACTIVE`, `ESTOP`, `FAULT_WDT`, `FAULT_CAN_TIMEOUT`, `FAULT_OVERCURRENT`) to string literals.
2. **Role & Purpose:** Formats MCU state codes into human-readable strings for `/diagnostics` key-value pairs and error logs.
3. **Why It Was Necessary:** Raw numeric state codes (`0–5`) in `/diagnostics` obscure fault triage during live demos.
4. **Alternative Approaches Considered:** (a) `std::unordered_map<McuState, std::string>` lookup; (b) logging raw integers only.
5. **Why the Implemented Approach Was Chosen:** `switch` returning `const char *` has zero heap allocation and compile-time exhaustiveness.

#### `encode_cmd_wheel_vel(const CmdWheelVel & cmd, uint8_t out[8])` & `decode_cmd_wheel_vel(const uint8_t data[8])`
1. **What the Functions Are:** Serialize/deserialize `CmdWheelVel` (`int16_t left_vel_mrad_s`, `int16_t right_vel_mrad_s`, `uint8_t flags`, `uint8_t seq`) into/from an 8-byte CAN `0x101` payload using `std::memset` and `std::memcpy`.
2. **Role & Purpose:** Encodes host `ros2_control` velocity commands and `ENABLE`/`ESTOP` flags onto the CAN bus.
3. **Why It Was Necessary:** Prevents strict-aliasing violations and struct-padding mismatches between x86_64/ARM64 Linux and Xtensa/ESP32.
4. **Alternative Approaches Considered:** (a) `__attribute__((packed))` struct pointer casting (UB on unaligned access); (b) ASCII UART strings (`"L1200,R1200\n"`).
5. **Why the Implemented Approach Was Chosen:** Fixed-offset `memcpy` is standard-compliant, endianness-explicit (little-endian), and fits in a single deterministic 8-byte CAN frame.

#### `encode_fb_wheel_vel_status(...)` & `decode_fb_wheel_vel_status(...)`
1. **What the Functions Are:** Pack/unpack `FbWheelVelStatus` (`int16_t` left/right velocities in `mrad/s`, `uint8_t mcu_state`, `fault_flags`, `heartbeat_seq`, `bus_load_pct`) into/from CAN `0x201`.
2. **Role & Purpose:** Carries closed-loop wheel velocities and MCU health telemetry from MCU to `SocketCanSystemInterface`.
3. **Why It Was Necessary:** Combines velocity feedback and MCU fault status in one 8-byte frame to halve bus overhead.
4. **Alternative Approaches Considered:** (a) Separate frames for velocity and status; (b) floating-point `float` payloads (loses room for status bytes).
5. **Why the Implemented Approach Was Chosen:** `int16_t` `mrad/s` (`±32.767 rad/s`, `0.001 rad/s` resolution) leaves 4 bytes for MCU state, fault flags, heartbeat, and bus load.

#### `encode_fb_wheel_pos(...)` & `decode_fb_wheel_pos(...)`
1. **What the Functions Are:** Pack/unpack `FbWheelPos` (`int32_t left_pos_mrad`, `int32_t right_pos_mrad`) into/from CAN `0x202`.
2. **Role & Purpose:** Delivers cumulative 32-bit wheel position (`±2.14×10^6 rad`) to `diff_drive_controller` for odometry integration.
3. **Why It Was Necessary:** 16-bit incremental deltas would lose counts if a frame is dropped, whereas 32-bit cumulative positions are drift-free.
4. **Alternative Approaches Considered:** (a) 16-bit delta counts per frame; (b) 64-bit doubles across two frames.
5. **Why the Implemented Approach Was Chosen:** Two `int32_t` values fit exactly in one 8-byte frame with zero wraparound risk over months of operation.

### 3.3 `src/socketcan_interface.cpp` (`SocketCanInterface`)

#### `SocketCanInterface::~SocketCanInterface()`
1. **What the Function Is:** Destructor calling `close()` to release `fd_`.
2. **Role & Purpose:** RAII cleanup of the Linux `PF_CAN` socket descriptor.
3. **Why It Was Necessary:** Prevents file-descriptor leaks on `ros2_control` reload or node shutdown.
4. **Alternative Approaches Considered:** (a) Manual `close()` in callers only; (b) `std::unique_ptr<int, Deleter>`.
5. **Why the Implemented Approach Was Chosen:** Standard C++ RAII class encapsulation is idiomatic and exception-safe.

#### `SocketCanInterface::open(const std::string & interface_name, std::string & error_out)`
1. **What the Function Is:** Opens `socket(PF_CAN, SOCK_RAW, CAN_RAW)`, resolves `ifindex` via `ioctl(SIOCGIFINDEX)`, binds `sockaddr_can`, and sets `O_NONBLOCK` via `fcntl`.
2. **Role & Purpose:** Establishes the kernel SocketCAN raw socket for `can0` or `vcan0`.
3. **Why It Was Necessary:** Without `O_NONBLOCK`, `read_frame()` would block the real-time `ros2_control` loop whenever the bus is idle or unplugged.
4. **Alternative Approaches Considered:** (a) Blocking socket with `SO_RCVTIMEO`; (b) `libusb`/serial SLAN daemon.
5. **Why the Implemented Approach Was Chosen:** Kernel `PF_CAN` + `O_NONBLOCK` gives sub-millisecond non-blocking reads and native `candump`/`ip link` compatibility.

#### `SocketCanInterface::close()`
1. **What the Function Is:** Closes `fd_` if `>= 0` and resets `fd_ = -1`.
2. **Role & Purpose:** Idempotent socket teardown during `on_deactivate` or re-open.
3. **Why It Was Necessary:** Prevents double-close bugs and stale FD reuse.
4. **Alternative Approaches Considered:** Calling `::close(fd_)` directly in destructor only.
5. **Why the Implemented Approach Was Chosen:** Explicit `close()` allows `on_deactivate()` to release the CAN socket cleanly without destroying the plugin.

#### `SocketCanInterface::send_frame(uint32_t can_id, const uint8_t data[8], uint8_t dlc)`
1. **What the Function Is:** Populates `struct can_frame` (masked with `CAN_SFF_MASK`, clamped `dlc <= 8`) and calls `::write(fd_, ...)`.
2. **Role & Purpose:** Transmits `0x101` wheel velocity commands onto the CAN bus.
3. **Why It Was Necessary:** Encapsulates raw `can_frame` layout and length checks in one place.
4. **Alternative Approaches Considered:** (a) `sendto()` per frame; (b) `libsocketcan` wrapper.
5. **Why the Implemented Approach Was Chosen:** Direct `::write()` on a bound `PF_CAN` socket is minimal, zero-dependency, and real-time safe.

#### `SocketCanInterface::read_frame(struct can_frame & frame_out)`
1. **What the Function Is:** Calls `::read(fd_, ...)`, returning `1` on full frame, `0` on `EAGAIN`/`EWOULDBLOCK`/partial read, `-1` on hard socket error.
2. **Role & Purpose:** Non-blocking RX drain called inside `SocketCanSystemInterface::read()` and `VcanMcuSimNode::tick()`.
3. **Why It Was Necessary:** Distinguishes "no frame yet" (`0`) from "interface down / socket error" (`-1`) so the RT loop can fault immediately on interface loss.
4. **Alternative Approaches Considered:** (a) `poll()`/`epoll()` in a separate RX thread; (b) ignoring `errno`.
5. **Why the Implemented Approach Was Chosen:** Non-blocking `read()` directly in the `ros2_control` loop avoids mutex contention while still detecting bus errors.

### 3.4 `src/socketcan_system.cpp` (`SocketCanSystemInterface`)

#### `now_steady_ns()` & `rad_s_to_mrad_s(double rad_s)` (anonymous namespace)
1. **What the Functions Are:** `now_steady_ns()` returns monotonic nanoseconds from `std::chrono::steady_clock`; `rad_s_to_mrad_s()` rounds `rad/s * 1000.0` and clamps to `[-32767, 32767]`.
2. **Role & Purpose:** Monotonic watchdog timing immune to NTP/wall-clock jumps, and overflow-safe `int16_t` conversion.
3. **Why They Were Necessary:** Wall-clock jumps would cause false CAN timeouts; unclamped floats would wrap `int16_t` and invert motor direction.
4. **Alternative Approaches Considered:** (a) `rclcpp::Clock::now()` (affected by sim/system clock); (b) raw `static_cast<int16_t>`.
5. **Why the Implemented Approach Was Chosen:** `steady_clock` is monotonic and RT-safe; `std::clamp` prevents integer overflow.

#### `SocketCanSystemInterface::~SocketCanSystemInterface()`
1. **What the Function Is:** Calls `stop_diag_thread()` and `can_.close()`.
2. **Role & Purpose:** Ensures clean shutdown of the background diagnostics thread and SocketCAN FD.
3. **Why It Was Necessary:** Joining `diag_thread_` before destruction avoids `std::terminate` on process exit.
4. **Alternative Approaches Considered:** Detached diagnostics thread (`detach()`).
5. **Why the Implemented Approach Was Chosen:** Joinable thread shutdown prevents use-after-free of atomic members during teardown.

#### `SocketCanSystemInterface::on_init(const hardware_interface::HardwareInfo & info)`
1. **What the Function Is:** Lifecycle init validating 2 joints, 1 `velocity` command interface and 2 state interfaces (`position`, `velocity`) per joint, and reading `can_interface` and `can_timeout_ms` from URDF `<hardware><param>`.
2. **Role & Purpose:** Parses URDF hardware configuration and allocates `hw_positions_`, `hw_velocities_`, `hw_commands_`.
3. **Why It Was Necessary:** Catches misconfigured URDF joints/interfaces at load time instead of crashing in `read()`/`write()`.
4. **Alternative Approaches Considered:** (a) Hardcoding `can0` and `100ms`; (b) reading ROS parameters separately.
5. **Why the Implemented Approach Was Chosen:** Reading `<ros2_control>` `<param>` tags allows `amr.launch.py` to pass `can_interface:=vcan0` via Xacro with zero code changes.

#### `export_state_interfaces()` & `export_command_interfaces()`
1. **What the Functions Are:** Bind `hw_positions_`, `hw_velocities_`, and `hw_commands_` pointers to `ros2_control` `StateInterface` and `CommandInterface` handles.
2. **Role & Purpose:** Exposes `left_wheel_joint` and `right_wheel_joint` to `joint_state_broadcaster` and `diff_drive_controller`.
3. **Why They Were Necessary:** Required `SystemInterface` contract for `controller_manager` resource claiming.
4. **Alternative Approaches Considered:** Custom topic-based hardware bridge outside `ros2_control`.
5. **Why the Implemented Approach Was Chosen:** Native `ros2_control` interfaces give exact parity with `gz_ros2_control/GazeboSimSystem`.

#### `on_configure(const rclcpp_lifecycle::State &)`
1. **What the Function Is:** Opens `can_` on `can_interface_` and calls `start_diag_thread()`.
2. **Role & Purpose:** Transitions hardware from Unconfigured to Inactive, returning `ERROR` if the CAN interface does not exist.
3. **Why It Was Necessary:** Separates socket opening from `on_init` so `controller_manager` can report hardware connection failures cleanly.
4. **Alternative Approaches Considered:** Opening SocketCAN in `on_init()`.
5. **Why the Implemented Approach Was Chosen:** Follows `ros2_control` lifecycle semantics (`on_configure` acquires I/O, `on_activate` enables motion).

#### `on_activate(const rclcpp_lifecycle::State &)`
1. **What the Function Is:** Zeroes `hw_commands_`, resets `rx_seen_` and `can_timeout_fault_`, records `activate_steady_ns_`/`last_rx_steady_ns_`, and sets `active_ = true`.
2. **Role & Purpose:** Arms the CAN command output and starts the RX heartbeat watchdog timer.
3. **Why It Was Necessary:** Prevents stale commands or immediate false-positive timeouts before the first MCU frame arrives.
4. **Alternative Approaches Considered:** Enabling `active_` immediately in `on_configure()`.
5. **Why the Implemented Approach Was Chosen:** Ensures motors remain disabled until controllers are ready.

#### `on_deactivate(const rclcpp_lifecycle::State &)`
1. **What the Function Is:** Sets `active_ = false`, transmits a `0x101` frame with `CMD_FLAG_ESTOP` and zero velocities, calls `stop_diag_thread()`, and closes `can_`.
2. **Role & Purpose:** Commands the MCU into `ESTOP` before releasing the CAN bus.
3. **Why It Was Necessary:** Leaves the physical robot safely braked if `ros2_control` shuts down cleanly.
4. **Alternative Approaches Considered:** Simply closing the socket and waiting for MCU 150 ms timeout.
5. **Why the Implemented Approach Was Chosen:** Explicit `CMD_FLAG_ESTOP` achieves immediate braking rather than waiting 150 ms.

#### `read(const rclcpp::Time &, const rclcpp::Duration &)`
1. **What the Function Is:** Drains all pending CAN frames in a `while` loop (`0x201` updates `hw_velocities_`, `mcu_state_`, `mcu_fault_flags_`; `0x202` updates `hw_positions_`), updates `last_rx_steady_ns_`, checks `age_ms > can_timeout_ms_` (or 500 ms startup grace), and latches `can_timeout_fault_` + zeroes `hw_velocities_` on timeout.
2. **Role & Purpose:** Feeds encoder states to `diff_drive_controller` and detects physical CAN disconnection in real time.
3. **Why It Was Necessary:** Draining the socket in a `while` loop prevents stale buffered frames from lagging behind the 50 Hz control rate.
4. **Alternative Approaches Considered:** (a) Reading 1 frame per cycle (causes queue buildup); (b) returning `ERROR` on timeout without latching `ESTOP` in `write()`.
5. **Why the Implemented Approach Was Chosen:** Returning `OK` while latching `can_timeout_fault_` keeps `write()` transmitting `CMD_FLAG_ESTOP` and keeps `/diagnostics` alive to report the fault to `amr_safety`.

#### `write(const rclcpp::Time &, const rclcpp::Duration &)`
1. **What the Function Is:** Encodes `hw_commands_` (or `0` + `CMD_FLAG_ESTOP` if `!active_ || can_timeout_fault_`) into `0x101` and sends via `can_.send_frame()`.
2. **Role & Purpose:** Streams 50 Hz wheel velocity setpoints to the ESP32.
3. **Why It Was Necessary:** Enforces hardware-level E-STOP even if higher-level controllers still hold non-zero commands during a fault.
4. **Alternative Approaches Considered:** Sending commands only on velocity change (breaks MCU 150 ms heartbeat watchdog).
5. **Why the Implemented Approach Was Chosen:** Continuous 50 Hz transmission acts as an implicit host heartbeat for the MCU watchdog.

#### `start_diag_thread()`, `stop_diag_thread()`, & diagnostics lambda
1. **What the Functions Are:** Spawns a `std::thread` running an `rclcpp::Node("amr_can_diagnostics")` at 5 Hz publishing `diagnostic_msgs::msg::DiagnosticArray` on `/diagnostics` from atomic telemetry (`can_interface_`, `mcu_state_`, `last_rx_steady_ns_`, `tx_count_`, `rx_count_`, `can_timeout_fault_`).
2. **Role & Purpose:** Bridges real-time hardware state to ROS 2 `/diagnostics` without allocating or publishing inside the RT `read()`/`write()` loop.
3. **Why They Were Necessary:** `rclcpp::Publisher::publish()` is not real-time safe and can block on DDS locks.
4. **Alternative Approaches Considered:** (a) Publishing directly inside `read()`; (b) `realtime_tools::RealtimePublisher` inside `SystemInterface`.
5. **Why the Implemented Approach Was Chosen:** Dedicated 5 Hz thread reading `std::atomic` fields guarantees zero RT jitter and decouples `amr_hardware` from `realtime_tools`.

### 3.5 `src/vcan_mcu_sim.cpp` (`VcanMcuSimNode`)

#### `VcanMcuSimNode::VcanMcuSimNode()`
1. **What the Function Is:** Constructor declaring `can_interface` (`vcan0`), `inject_can_drop`, `inject_wheel_slip`, `inject_wdt_fault`, and `slip_factor`, opening SocketCAN, and creating a 10 ms (`100 Hz`) wall timer.
2. **Role & Purpose:** Simulates the ESP32 MCU on `vcan0` for hardware-in-the-loop and fault-injection testing without physical hardware.
3. **Why It Was Necessary:** Enables full SocketCAN protocol (`0x101`/`0x201`/`0x202`) and fault-injection verification inside Docker on any laptop.
4. **Alternative Approaches Considered:** (a) Mocking `SocketCanSystemInterface` in software; (b) requiring physical ESP32 for all CAN tests.
5. **Why the Implemented Approach Was Chosen:** Exercising real Linux `PF_CAN` frames on `vcan0` tests the exact production `SocketCanSystemInterface` binary.

#### `VcanMcuSimNode::steady_now()` & `VcanMcuSimNode::tick()`
1. **What the Functions Are:** `steady_now()` returns monotonic ns; `tick()` runs at 100 Hz: drains `0x101` commands, evaluates `wdt_fault`/`ESTOP`/`150ms cmd_age` timeout/`ENABLE`, integrates first-order motor dynamics (`alpha=0.25`, `dt=0.01s`), applies `slip_factor` to right wheel if `inject_wheel_slip` is true, and transmits `0x201` + `0x202` unless `inject_can_drop` is true.
2. **Role & Purpose:** Replicates ESP32 PID dynamics, watchdog, and fault modes over `vcan0`.
3. **Why They Were Necessary:** Allows live runtime fault injection via `ros2 param set /vcan_mcu_sim ...` to test `amr_hardware` and `amr_safety` end-to-end.
4. **Alternative Approaches Considered:** (a) Static `cansend` replay scripts; (b) compile-time fault flags.
5. **Why the Implemented Approach Was Chosen:** Dynamic ROS 2 parameters allow interactive, repeatable fault injection and recovery during live demos.

#### `main(int argc, char ** argv)`
1. **What the Function Is:** Initializes `rclcpp`, spins `VcanMcuSimNode`, and shuts down cleanly.
2. **Role & Purpose:** Process entry point for `vcan_mcu_sim`.
3. **Why It Was Necessary:** Standard ROS 2 C++ executable entry point.
4. **Alternative Approaches Considered:** Composable nodelet registration.
5. **Why the Implemented Approach Was Chosen:** Standalone executable is simpler to launch independently in Terminal 1 alongside `candump vcan0`.

---
## 4. `workspace/src/amr_safety` (Lifecycle Safety Supervisor & Diagnostics)

> Related notes: [[Lifecycle_Safety_Supervisor]], [[Fault_Injection_Runbook]]

### 4.1 `CMakeLists.txt` & `package.xml`
- Builds `safety_supervisor_node` linking `diagnostic_msgs`, `geometry_msgs`, `lifecycle_msgs`, `nav_msgs`, `rclcpp`, `rclcpp_lifecycle`, `sensor_msgs`, `std_msgs`, and `std_srvs`.

### 4.2 `src/safety_supervisor_node.cpp` (`SafetySupervisorNode`)

#### `SafetySupervisorNode::SafetySupervisorNode(const rclcpp::NodeOptions & options)`
1. **What the Function Is:** Constructor initializing `rclcpp_lifecycle::LifecycleNode("amr_safety_supervisor")` and declaring parameters: `use_sim`, `lidar_timeout_sec`, `odom_timeout_sec`, `can_diag_timeout_sec`, `max_odom_cov_xx`, `wheel_slip_vel_diff_thresh`, and `startup_grace_sec`.
2. **Role & Purpose:** Exposes all safety thresholds as launch-configurable ROS 2 parameters.
3. **Why It Was Necessary:** Different environments (sim vs physical warehouse floor) need tunable timeout and slip thresholds without recompiling.
4. **Alternative Approaches Considered:** (a) Compile-time `constexpr` thresholds; (b) standard `rclcpp::Node`.
5. **Why the Implemented Approach Was Chosen:** `LifecycleNode` gives managed `on_configure`/`on_activate`/`on_deactivate` publisher gating and explicit state transitions.

#### `SafetySupervisorNode::on_configure(const rclcpp_lifecycle::State &)`
1. **What the Function Is:** Reads all parameters; creates lifecycle publishers `/safety/estop` (`Bool`), `/cmd_vel_safety` (`TwistStamped`), `/cmd_vel_idle` (`TwistStamped`), and `/diagnostics` (`DiagnosticArray`); creates subscriptions `/scan` (`SensorDataQoS`), `/odometry/filtered`, `/diff_drive_controller/odom`, `/imu/data` (`SensorDataQoS`), and `/diagnostics`; registers `/safety/reset` (`std_srvs::srv::Trigger`) service.
   - *Inline subscription callbacks*:
     - `/scan` callback: updates `last_scan_time_` and `scan_seen_`.
     - `/odometry/filtered` callback: updates `last_odom_time_`, `odom_seen_`, and `last_odom_cov_xx_` from `msg->twist.covariance[0]`.
     - `/diff_drive_controller/odom` callback: updates `last_wheel_wz_` and `wheel_odom_seen_`.
     - `/imu/data` callback: updates `last_imu_wz_` and `imu_seen_`.
     - `/diagnostics` callback: filters statuses containing `"amr_hardware"`, updating `last_can_diag_time_`, `can_diag_seen_`, `can_diag_error_`, and `can_diag_msg_`.
     - `/safety/reset` service callback: clears `fault_latched_`, `fault_reason_`, and `slip_consec_count_`.
2. **Role & Purpose:** Allocates all ROS 2 communication endpoints and binds sensor/diagnostic callbacks before activation.
3. **Why It Was Necessary:** Monitoring `msg->twist.covariance[0]` instead of `pose.covariance[0]` prevents false E-STOPs from normal dead-reckoning position covariance growth in `odom` frame; `SensorDataQoS` matches Gazebo/LiDAR BestEffort publishers.
4. **Alternative Approaches Considered:** (a) Monitoring `pose.covariance[0]` (fails after ~10 min of dead-reckoning); (b) reliable QoS on `/scan` (incompatible with hardware/sim BestEffort LiDAR drivers).
5. **Why the Implemented Approach Was Chosen:** Twist variance remains bounded during healthy operation and spikes on sensor divergence; `SensorDataQoS` ensures interoperability with both Gazebo and physical LiDARs.

#### `SafetySupervisorNode::on_activate(const rclcpp_lifecycle::State &)` & `on_deactivate(...)`
1. **What the Functions Are:** `on_activate` activates all 4 lifecycle publishers (`/safety/estop`, `/cmd_vel_safety`, `/cmd_vel_idle`, `/diagnostics`), initializes `activate_time_`/`last_*_time_`, and starts a `100ms` (`10 Hz`) wall timer bound to `evaluate_health()`. `on_deactivate` cancels `timer_` and deactivates publishers.
2. **Role & Purpose:** Ensures `/safety/estop` and `/cmd_vel_safety` only publish while the supervisor is `ACTIVE`.
3. **Why They Were Necessary:** Prevents stale/uninitialized fault checks from firing before sensor timestamps are initialized.
4. **Alternative Approaches Considered:** Starting the timer in the constructor.
5. **Why the Implemented Approach Was Chosen:** Lifecycle gating guarantees clean startup/shutdown ordering.

#### `SafetySupervisorNode::latch_fault(const std::string & reason)`
1. **What the Function Is:** Sets `fault_latched_ = true` and `fault_reason_ = reason` on the first fault transition and logs `RCLCPP_ERROR`.
2. **Role & Purpose:** Latches the E-STOP state so transient glitches cannot auto-clear without operator intervention.
3. **Why It Was Necessary:** Auto-clearing a LiDAR or CAN drop could cause the robot to lurch forward unexpectedly if a loose cable reconnects intermittently.
4. **Alternative Approaches Considered:** Non-latched level-triggered E-STOP.
5. **Why the Implemented Approach Was Chosen:** Industrial safety requires latched faults with explicit `/safety/reset` acknowledgment.

#### `SafetySupervisorNode::evaluate_health()`
1. **What the Function Is:** 10 Hz timer callback checking: (1) `/scan` timeout (`> lidar_timeout_sec_`), (2) `/odometry/filtered` timeout (`> odom_timeout_sec_`) and non-finite/`> max_odom_cov_xx_` twist variance, (3) sustained wheel slip (`|last_wheel_wz_ - last_imu_wz_| > slip_thresh_` for `>= 4` ticks = 400 ms), and (4) CAN `/diagnostics` error/heartbeat loss when `!use_sim_`. Publishes `Bool` on `/safety/estop`, zero `TwistStamped` (stamped with `this->now()`) on `/cmd_vel_safety` when latched or on `/cmd_vel_idle` (priority `1` keepalive) when healthy, and `DiagnosticArray` on `/diagnostics`.
2. **Role & Purpose:** Central fault-detection and safe-halt enforcement loop.
3. **Why It Was Necessary:** `diff_drive_controller` and `Nav2` do not natively halt on LiDAR loss, wheel slip, or EKF divergence.
4. **Alternative Approaches Considered:** (a) Relying solely on Nav2 `collision_monitor` (does not cover teleop or wheel slip); (b) shutting down `controller_manager` on fault (loses `/diagnostics` visibility).
5. **Why the Implemented Approach Was Chosen:** Locking `twist_mux` at priority `255` via `/safety/estop` overrides both Nav2 and teleop instantaneously while keeping diagnostics and `/safety/reset` online.

#### `main(int argc, char ** argv)`
1. **What the Function Is:** Initializes `rclcpp`, instantiates `SafetySupervisorNode`, auto-transitions `configure()` -> `activate()`, and spins `node->get_node_base_interface()`.
2. **Role & Purpose:** Executable entry point with automatic lifecycle bringup.
3. **Why It Was Necessary:** Avoids requiring an external `nav2_lifecycle_manager` just to activate the safety node.
4. **Alternative Approaches Considered:** Manual `ros2 lifecycle set` CLI calls.
5. **Why the Implemented Approach Was Chosen:** Auto-activation ensures safety monitoring is active from boot in both sim and real-robot launches.

---

## 5. `firmware/esp32_amr_mcu` (ESP32 FreeRTOS + TWAI + PCNT Firmware)

> Related notes: [[ESP32_FreeRTOS_Architecture]], [[CAN_Bus_Protocol_Spec]]

### 5.1 `CMakeLists.txt`, `main/CMakeLists.txt`, `README.md`
- Standard ESP-IDF v5.x project structure registering `main.c` with `driver`, `esp_timer`, and `esp_system` components.

### 5.2 `main/can_protocol.h`
- **`decode_cmd_wheel_vel(const uint8_t data[8], cmd_wheel_vel_t *out)`**: Unpacks `0x101` (`left_vel_mrad_s`, `right_vel_mrad_s`, `flags`, `seq`) via `memcpy`.
- **`encode_fb_wheel_vel_status(...)`**: Packs `0x201` (`left_vel_mrad_s`, `right_vel_mrad_s`, `mcu_state`, `fault_flags`, `heartbeat_seq`, `bus_load_pct`).
- **`encode_fb_wheel_pos(...)`**: Packs `0x202` (`left_pos_mrad`, `right_pos_mrad`).
- *Justification*: Matches `amr_hardware/can_protocol.hpp` byte-for-byte with zero struct-packing UB.

### 5.3 `main/main.c`

#### `clampf(float v, float lo, float hi)`
1. **What the Function Is:** `static float clampf(...)` clamping a float to `[lo, hi]`.
2. **Role & Purpose:** Bounds PID integral anti-windup (`[-2.0, 2.0]`) and normalized motor PWM output (`[-1.0, 1.0]`).
3. **Why It Was Necessary:** Prevents integrator windup during wheel stall and out-of-range LEDC duty cycles.
4. **Alternative Approaches Considered:** Inline ternary expressions at each call site.
5. **Why the Implemented Approach Was Chosen:** Single reusable helper improves readability and prevents duplicated bounds logic.

#### `init_quad_encoder(gpio_num_t gpio_a, gpio_num_t gpio_b)`
1. **What the Function Is:** Configures an ESP32 hardware `pcnt_unit_handle_t` (`[-32768, 32767]`, `1000 ns` glitch filter, dual-channel A/B quadrature edge/level actions) and starts counting.
2. **Role & Purpose:** Offloads 4x quadrature encoder decoding from CPU interrupts to dedicated ESP32 PCNT silicon.
3. **Why It Was Necessary:** GPIO ISR-based decoding drops edges at high wheel RPM and starves the TWAI CAN task.
4. **Alternative Approaches Considered:** (a) GPIO `attachInterrupt` ISR per encoder edge; (b) external LS7366R SPI counter IC.
5. **Why the Implemented Approach Was Chosen:** On-chip PCNT hardware has zero CPU overhead, built-in glitch filtering, and no extra BOM cost.

#### `init_motors(void)` & `set_motor_output(ledc_channel_t ch, gpio_num_t dir_gpio, float norm_cmd)`
1. **What the Functions Are:** `init_motors()` configures direction GPIOs and a 20 kHz, 10-bit (`PWM_MAX_DUTY=1023`) LEDC timer/channels; `set_motor_output()` clamps `norm_cmd` to `[-1, 1]`, sets direction GPIO, and updates LEDC duty.
2. **Role & Purpose:** Generates ultrasonic 20 kHz PWM + sign-magnitude direction signals for H-bridge motor drivers.
3. **Why They Were Necessary:** Frequencies below 16 kHz cause audible motor whine; clamping prevents duty overflow.
4. **Alternative Approaches Considered:** (a) Software bit-banged PWM; (b) MCPWM peripheral.
5. **Why the Implemented Approach Was Chosen:** `ledc` hardware PWM is simple, jitter-free, and universal across ESP32 variants.

#### `pid_step(pid_state_t *pid, float target, float meas, float dt)`
1. **What the Function Is:** Discrete PID velocity controller with clamped integral anti-windup (`PID_KP=0.12`, `PID_KI=0.80`, `PID_KD=0.002`) returning normalized `[-1.0, 1.0]` command.
2. **Role & Purpose:** Tracks host wheel velocity setpoints under varying floor friction and battery voltage.
3. **Why It Was Necessary:** Open-loop PWM cannot hold constant speed on ramps or carpets.
4. **Alternative Approaches Considered:** (a) Open-loop voltage feedforward; (b) running PID on the Linux host over CAN.
5. **Why the Implemented Approach Was Chosen:** Local 200 Hz MCU PID eliminates CAN transport delay from the inner velocity loop.

#### `pid_control_task(void *arg)`
1. **What the Function Is:** FreeRTOS task pinned to Core 1 (priority `10`, `200 Hz` via `vTaskDelayUntil`), registered with `esp_task_wdt_add(NULL)`. Reads & clears PCNT counts, computes `meas_left`/`meas_right` (`rad/s`), reads shared target/flags under `portENTER_CRITICAL(&g_state_mux)`, enforces `CMD_FLAG_ESTOP` and `150 ms` `CAN_CMD_TIMEOUT_US`, runs `pid_step()`, updates motors, and writes feedback states under spinlock.
2. **Role & Purpose:** Deterministic hard-real-time inner motor control loop and local CAN watchdog.
3. **Why It Was Necessary:** If the host crashes or the CAN cable is cut, the MCU must brake within 150 ms without waiting for host intervention.
4. **Alternative Approaches Considered:** (a) Single-loop polling `delay(5)` (drifts with execution time); (b) `esp_timer` callback without TWDT.
5. **Why the Implemented Approach Was Chosen:** `vTaskDelayUntil` + Core 1 pinning + TWDT ensures deterministic 5 ms period and automatic hardware reset on task hang.

#### `can_comm_task(void *arg)`
1. **What the Function Is:** FreeRTOS task pinned to Core 0 (priority `8`, `100 Hz` via `vTaskDelayUntil`), registered with TWDT. Drains TWAI RX queue for `0x101` commands (updating targets and `g_last_cmd_us` under `g_state_mux`), then transmits `0x201` (`FB_WHEEL_VEL_STATUS`) and `0x202` (`FB_WHEEL_POS`).
2. **Role & Purpose:** Isolates CAN bus I/O onto Core 0 so bus traffic never jitters the Core 1 PID loop.
3. **Why It Was Necessary:** Sharing one core/task for blocking CAN I/O and PID would introduce control jitter.
4. **Alternative Approaches Considered:** (a) Single task doing both CAN and PID; (b) TWAI RX ISR updating floats directly.
5. **Why the Implemented Approach Was Chosen:** Dual-core FreeRTOS separation with `portMUX_TYPE` spinlocks gives lock-free deterministic timing on both cores.

#### `app_main(void)`
1. **What the Function Is:** Reconfigures ESP32 Task Watchdog (`500 ms`, `trigger_panic = true`), initializes PCNT encoders, LEDC motors, and TWAI at 500 kbps (`TWAI_TIMING_CONFIG_500KBITS()`), and spawns `pid_control_task` (Core 1) and `can_comm_task` (Core 0).
2. **Role & Purpose:** ESP-IDF system initialization and FreeRTOS scheduler bringup.
3. **Why It Was Necessary:** Hardware peripherals and TWDT must be configured before tasks start polling encoders or CAN frames.
4. **Alternative Approaches Considered:** Arduino `setup()`/`loop()` framework.
5. **Why the Implemented Approach Was Chosen:** Native ESP-IDF v5 exposes TWAI, PCNT hardware quadrature, dual-core pinning, and TWDT directly.

---

## 6. Autonomous Maze Exploration Extensions (`amr_bringup`)

> Related notes: [[Frontier_Exploration_Engine]], [[Eval_Stage2_Autonomous_Maze]]

### 6.1 `worlds/amr_maze.sdf`, `scripts/generate_maze_sdf.py`, `config/nav2_maze_params.yaml`, & `config/slam_params.yaml`
- **`scripts/generate_maze_sdf.py`**: Deterministic generator (`neighbors`, `verify_connectivity`, `build_sdf`, `main`) that constructs the exact `8 × 8` cell (`1.6m × 1.6m`, `12.8m × 12.8m`, `0.15m` wall thickness) maze, runs a BFS flood-fill from `(0, 3)` asserting `len(visited) == 64` (all 64 cells reachable, 20-cell solution path to `(7, 3)`), and writes `worlds/amr_maze.sdf`.
- **`worlds/amr_maze.sdf`**: Uses the identical `1ms` physics step and Gazebo Harmonic system plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` with `ogre2`, `Imu`) as `amr_warehouse.sdf`, with a `3.2m × 2.4m` South entrance bay (`col 3`, `x = -1.6..0.0, y = -6.4`) and a `3.2m × 2.4m` North exit bay (`col 3`, `x = -1.6..0.0, y = +6.4`).
- **`config/nav2_maze_params.yaml`**: Automatically selected by `amr.launch.py` when `slam:=true` or `world:=maze`. Uses rectangular `footprint: "[[0.24, 0.21], [0.24, -0.21], [-0.24, -0.21], [-0.24, 0.21]]"`, `xy_goal_tolerance: 0.18`, `yaw_goal_tolerance: 3.14`, `inflation_radius: 0.36`, `cost_scaling_factor: 6.5`, `desired_linear_vel: 0.30`, `use_velocity_scaled_lookahead_dist: true`, `use_rotate_to_heading: true`, `rotate_to_heading_angular_vel: 0.85`, `allow_reversing: false`, `enable_stamped_cmd_vel: true` (`velocity_smoother` at `50.0 Hz`, `velocity_timeout: 0.1`, `collision_monitor.stop_pub_timeout: 0.1`).
- **`config/slam_params.yaml`**: Configures `slam_toolbox` (`minimum_travel_distance: 0.20`, `minimum_travel_heading: 0.25`, `map_update_interval: 1.0`, `scan_buffer_size: 10`, `use_scan_barycenter: true`, `do_loop_closing: false`) so symmetrical `1.6m` hallways never trigger false loop-closure rotations.
- **`config/amr.rviz`**: Sets `Fixed Frame: map`, disables `EKF Odometry` `Covariance` (`Shaft Length: 0.15`, `Head Length: 0.08`), and enables `Map` (`/map`) and `Global Plan` (`/plan`).
- **`launch/amr.launch.py` (Maze & Exploration Updates)**: Adds `world` (`warehouse` | `maze`), `explore` (`true` | `false`), spawns at `(-0.8, -7.0, 0.05, yaw=1.5708)` when `world:=maze`, passes `slam_params_file` to `slam_toolbox`, launches `FrontierExplorerNode` saving to `maps/maze_map`, and gates `localization_launch.py` on `nav == 'true' and slam == 'false'`.

### 6.2 `scripts/frontier_explorer_node.py` (`FrontierExplorerNode`)

#### `FrontierExplorerNode.__init__(self)`
1. **What the Function Is:** Constructor initializing `Node('frontier_explorer_node')`, declaring 13 parameters (`min_cluster_size: 10`, `obstacle_clearance_cells: 6`, `snap_clearance_cells: 7`, `w_gain: 0.4`, `w_dist: 2.5`, `min_frontier_dist: 0.45`, `visited_radius: 0.65`, `blacklist_radius: 0.6`, `progress_timeout_sec: 12.0`, `min_progress_m: 0.12`, `map_save_path`, `post_exit_x: -0.8`, `post_exit_y: 7.2`), creating `tf2_ros.Buffer` + `TransformListener`, subscribing to `/map` (`OccupancyGrid`), creating `ActionClient` for `/navigate_to_pose` and `GetState` client for `/bt_navigator/get_state`, and starting a `1.0s` timer (`_explore_tick`).
2. **Role & Purpose:** Initializes pure unknown-space exploration state, TF listener, and Nav2 clients.
3. **Why It Was Necessary:** Removes exit-bias shortcuts so the robot explores all branches of the unknown maze before exiting.
4. **Alternative Approaches Considered:** (a) Hardcoded exit-attraction weights; (b) blocking `while` loop in `main()`.
5. **Why the Implemented Approach Was Chosen:** Parameterized timer-driven state machine keeps TF, lifecycle checks, and action callbacks non-blocking.

#### `FrontierExplorerNode._map_callback(self, msg: OccupancyGrid)`
1. **What the Function Is:** Subscription callback storing `self._latest_map = msg`.
2. **Role & Purpose:** Caches the latest `slam_toolbox` occupancy grid for periodic evaluation.
3. **Why It Was Necessary:** Decouples `/map` bursts from NumPy/BFS clustering.
4. **Alternative Approaches Considered:** Running BFS directly inside `_map_callback`.
5. **Why the Implemented Approach Was Chosen:** Caching + 1 Hz timer evaluation prevents CPU spikes.

#### `FrontierExplorerNode._get_robot_pose(self)`
1. **What the Function Is:** Calls `self._tf_buffer.lookup_transform('map', 'base_footprint', ...)` and returns `(x, y)` or `None`.
2. **Role & Purpose:** Provides the robot's current `map`-frame position for frontier scoring and stall detection.
3. **Why It Was Necessary:** `slam_toolbox` corrects `map -> odom` on loop closure; TF lookup stays consistent with Nav2's `global_costmap`.
4. **Alternative Approaches Considered:** Subscribing to `/odometry/filtered` (`odom` frame).
5. **Why the Implemented Approach Was Chosen:** Direct `map -> base_footprint` TF lookup avoids drift mismatch.

#### `FrontierExplorerNode._is_blacklisted(self, x, y)`, `_is_visited(self, x, y, cluster_size)`, `_record_failure(self, x, y)`, `_is_goal_lethal(self, grid_msg, wx, wy)`, & `_in_maze_bounds(self, mx, my)`
1. **What the Functions Are:** `_is_blacklisted` checks Euclidean distance against `_blacklist` (`<= 0.6m`); `_is_visited` checks `_visited_goals` (`<= 0.65m`, allowing re-visit only if `cluster_size > max(1.5 * prev_size, prev_size + 15)`); `_record_failure` blacklists after 2 failures; `_is_goal_lethal` checks `grid >= 90` at the active goal cell; `_in_maze_bounds` transforms `map`-frame `(mx, my)` to Gazebo world `(gx, gy)` and checks `[-6.1, 6.1] × [-6.1, 6.1]`.
2. **Role & Purpose:** Prunes unreachable dead-end frontiers, prevents infinite re-visitation of corner slivers after `Goal succeeded`, aborts goals that become occupied, and ignores exterior/bay unknown space outside the maze interior.
3. **Why They Were Necessary:** Without maze-bounds filtering, open entrance/exit bays would generate frontiers outside the arena; without lethal checks, the robot could push into newly mapped walls.
4. **Alternative Approaches Considered:** (a) Unbounded frontier search; (b) canceling goals on every map update.
5. **Why the Implemented Approach Was Chosen:** Bounds filtering + lethal/stall-only cancellation prevents `status 5` thrashing while guaranteeing full interior coverage.

#### `FrontierExplorerNode._detect_frontiers(self, grid_msg: OccupancyGrid)`
1. **What the Function Is:** Converts `OccupancyGrid` to 2D `np.int16`; computes 8-connected unknown adjacency (`pad_u`) and `3`-cell obstacle clearance (`pad_o`); runs `collections.deque` BFS; filters `< 5` cells; snaps centroids to nearest free cell in each cluster; filters by `_in_maze_bounds` and `_is_blacklisted`.
2. **Role & Purpose:** Identifies safe, reachable exploration targets along the free/unknown boundary.
3. **Why It Was Necessary:** Raw centroids of concave frontiers can fall in unknown/obstacle cells and be rejected by Nav2.
4. **Alternative Approaches Considered:** (a) Pure Python nested loops; (b) raw geometric centroids.
5. **Why the Implemented Approach Was Chosen:** Vectorized NumPy masking + BFS + free-cell snapping is fast and guarantees Nav2-valid goals.

#### `FrontierExplorerNode._send_nav_goal(self, x, y)`, `_goal_response_cb(self, future)`, & `_goal_result_cb(self, future)`
1. **What the Functions Are:** Dispatches `NavigateToPose` asynchronously (`_goals_dispatched += 1`), ignores intentional `status == 5` (chaining) cancellations, records other failures via `_record_failure`, and resets `_goal_active`.
2. **Role & Purpose:** Non-blocking Nav2 goal lifecycle management.
3. **Why They Were Necessary:** Treating `status 5` smooth-chaining cancellations as failures would falsely blacklist valid frontiers.
4. **Alternative Approaches Considered:** Synchronous `BasicNavigator.goToPose()` polling.
5. **Why the Implemented Approach Was Chosen:** Native `ActionClient` callbacks integrate cleanly with smooth chaining and stall detection.

#### `FrontierExplorerNode._finish_exploration(self)`
1. **What the Function Is:** Sets `_exploration_finished = True`, logs completion, invokes `map_saver_cli` to save `maze_map.{pgm,yaml}`, converts `.pgm` to `.png` via `PIL.Image`, and dispatches `_send_nav_goal(_post_exit_x, _post_exit_y)` to exit the North bay `(-0.8, 7.2)`.
2. **Role & Purpose:** Persists the full discovered maze map and drives out the North exit once zero interior frontiers remain.
3. **Why It Was Necessary:** Ensures the entire maze is mapped before exiting.
4. **Alternative Approaches Considered:** Exiting immediately when the exit becomes visible.
5. **Why the Implemented Approach Was Chosen:** Waiting for zero interior frontiers produces a complete, loop-closed map of all corridors and branches.

#### `FrontierExplorerNode._check_bt_active(self)`, `_bt_state_cb(self, future)`, `_explore_tick(self)` & `main(args=None)`
1. **What the Functions Are:** `_check_bt_active` / `_bt_state_cb` wait for `bt_navigator` `ACTIVE` (`state.id == 3`). `_explore_tick` checks active goal chaining (`<= 0.45m`), lethal goal, or true stall (`< 0.12m` in `12.0s`); otherwise selects the highest-scoring frontier `(0.4 * size) - (2.5 * dist)` (`>= 0.45m` away) or calls `_finish_exploration()` when empty. `main()` spins `FrontierExplorerNode`.
2. **Role & Purpose:** Core nearest-branch-first unknown-space exploration loop and process entry point.
3. **Why They Were Necessary:** Nearest-branch scoring (`w_dist = 2.5, w_gain = 0.4`) clears nearby dead ends systematically without backtracking across the maze, and lifecycle gating prevents startup rejections.
4. **Alternative Approaches Considered:** Exit-biased scoring or fixed-interval goal cancellation.
5. **Why the Implemented Approach Was Chosen:** Produces smooth, complete maze mapping without `status 5` thrashing.