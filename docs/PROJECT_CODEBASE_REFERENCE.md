# Project Codebase Reference: Fault-Tolerant, CAN-Bus Autonomous Mobile Robot (AMR)

> **Obsidian Knowledge Vault:** For the interlinked, visual Obsidian vault of this project, open [`docs/amr-vault/00_Dashboard_MOC.md`](amr-vault/00_Dashboard_MOC.md).

This document provides a complete, file-by-file and function-by-function technical audit of the repository. Every symbol, parameter, topic, CAN frame, and architectural decision documented here is derived directly from the repository source files.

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
│   ├── PROJECT_CODEBASE_REFERENCE.md               # [Docs] This exhaustive file-by-file and function-by-function technical audit
│   ├── amr-vault/                                  # [Docs/Vault] Interlinked Obsidian knowledge vault (MOC + 5 subsystems + assets)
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

## Part B: File-by-File & Function-by-Function Deep Dive

## 1. Docker & Host Infrastructure
- **`compose.yaml`**, **`compose.hw.yaml`**, **`compose.nvidia.yaml`**, **`compose.wslg.yaml`**: Base `amr-dev:jazzy` service (`network_mode: host`, `ipc: host`, `rmw_cyclonedds_cpp`, `QT_QPA_PLATFORM=xcb`) + overlays for `/dev` passthrough, NVIDIA PRIME offload, and WSLg D3D12.
- **`docker/Dockerfile`**, **`docker/cyclonedds.xml`**, **`docker/entrypoint.sh`**, **`docker/ros_env.sh`**, **`docker/selftest.sh`**, **`host/99-amr-devices.rules.example`**: ROS 2 Jazzy + Gazebo Harmonic image, `lo` loopback CycloneDDS config, `ccache`/aliases (`cb`, `cbs`, `ct`, `rdi`, `src`), and `amr-selftest`.
- **`dev.sh` & `dev.ps1`**: Cross-platform launcher (`is_wsl()`, `gid_of()`, `die()`, `dc()`, `allow_x11()`, `ensure_image()`, `ensure_up()`).

## 2. `workspace/src/amr_bringup` (Bringup, Simulation, EKF & Nav2)
- **`urdf/amr.urdf.xacro`**: `0.44m × 0.28m × 0.11m` diff-drive (`r=0.065m`, `wheel_separation=0.38m`), `gpu_lidar` (10 Hz), `imu` (100 Hz), toggling `gz_ros2_control/GazeboSimSystem` (`use_sim:=true`) vs `amr_hardware/SocketCanSystemInterface` (`use_sim:=false`).
- **`config/`**: `controllers.yaml` (`50 Hz`, `cmd_vel_timeout: 0.25`), `ekf.yaml` (`50 Hz` `odom -> base_footprint`), `twist_mux.yaml` (`use_stamped: true`, `0.15s` timeouts, `idle` priority `1`), `gz_bridge.yaml`, `nav2_params.yaml`, `nav2_maze_params.yaml` (`0.36m` inflation, `xy_goal_tolerance: 0.18`, `yaw_goal_tolerance: 3.14`), `slam_params.yaml` (`do_loop_closing: false`), `amr.rviz`.

### `launch/amr.launch.py` — `generate_launch_description()`
1. **What the Function Is:** `def generate_launch_description() -> LaunchDescription` in `workspace/src/amr_bringup/launch/amr.launch.py`; declares `use_sim`, `can_interface`, `can_timeout_ms`, `slam`, `nav`, `explore`, `mode` (`explore | navigate | hybrid`), `world` (`warehouse | maze`), `map`, `rviz`, `headless`; runs `xacro`; spawns Gazebo (`GZ_IP=127.0.0.1`) or `ros2_control_node`; chains `diff_drive_controller` after `joint_state_broadcaster`; launches `twist_mux`, `ekf_filter_node`, `amr_safety_supervisor`, `slam_toolbox` (`slam_params.yaml`), `localization_launch.py` (`nav and not slam`), `navigation_launch.py`, `rviz2`, and `frontier_explorer_node.py`.
2. **Role & Purpose:** Single entry point guaranteeing Sim-to-Real parity and 3-mode operation (`explore | navigate | hybrid`).
3. **Why It Was Necessary:** Prevents sim/real config drift, sets `GZ_IP=127.0.0.1` for Docker host networking, and orders controller spawners deterministically.
4. **Alternative Approaches Considered:** Separate `sim.launch.py` / `real.launch.py` files.
5. **Why the Implemented Approach Was Chosen:** Conditional launch graph keeps 100% of estimation, navigation, and safety parameters identical.

---

## 3. `workspace/src/amr_hardware` (SocketCAN `ros2_control` & Virtual MCU)
- **`can_protocol.hpp`**: `mcu_state_to_str()`, `encode/decode_cmd_wheel_vel()` (`0x101`), `encode/decode_fb_wheel_vel_status()` (`0x201`), `encode/decode_fb_wheel_pos()` (`0x202`) — 5-point audit: fixed-offset `memcpy` avoids struct-packing UB across x86_64/ARM64/ESP32.
- **`socketcan_interface.cpp`**: `~SocketCanInterface()`, `open()` (`PF_CAN`, `SIOCGIFINDEX`, `O_NONBLOCK`), `close()`, `send_frame()`, `read_frame()`.
- **`socketcan_system.cpp`**: `now_steady_ns()`, `rad_s_to_mrad_s()`, `~SocketCanSystemInterface()`, `on_init()`, `export_state_interfaces()`, `export_command_interfaces()`, `on_configure()`, `on_activate()`, `on_deactivate()`, `read()` (drains RX, `can_timeout_ms` watchdog), `write()` (`0x101` + `CMD_FLAG_ESTOP` on fault), `start_diag_thread()` / `stop_diag_thread()` (5 Hz `/diagnostics` thread).
- **`vcan_mcu_sim.cpp`**: `VcanMcuSimNode()`, `steady_now()`, `tick()` (100 Hz plant + `inject_can_drop`, `inject_wdt_fault`, `inject_wheel_slip`), `main()`.

---

## 4. `workspace/src/amr_safety` (`safety_supervisor_node.cpp`)
- **`SafetySupervisorNode` (`rclcpp_lifecycle::LifecycleNode`)**:
  - `SafetySupervisorNode()`: Declares `use_sim`, `lidar_timeout_sec`, `odom_timeout_sec`, `can_diag_timeout_sec`, `max_odom_cov_xx`, `wheel_slip_vel_diff_thresh`, `startup_grace_sec`.
  - `on_configure()`: Creates `/safety/estop`, `/cmd_vel_safety` (`TwistStamped`), `/cmd_vel_idle` (`TwistStamped`), `/diagnostics`; subscribes to `/scan`, `/odometry/filtered` (`twist.covariance[0]`), `/diff_drive_controller/odom`, `/imu/data`, `/diagnostics`; registers `/safety/reset`.
  - `on_activate()` / `on_deactivate()`: Gates lifecycle publishers and 10 Hz `evaluate_health()` timer.
  - `latch_fault()` & `evaluate_health()`: Latches `/safety/estop = true` on LiDAR/EKF/slip/CAN fault; publishes 10 Hz `/cmd_vel_idle` keepalive when healthy so `diff_drive_controller` never sees stale timestamps.
  - `main()`: Auto-transitions `configure() -> activate()` and spins.

---

## 5. `firmware/esp32_amr_mcu` (ESP32 FreeRTOS + TWAI + PCNT)
- **`main/can_protocol.h`**: `decode_cmd_wheel_vel()`, `encode_fb_wheel_vel_status()`, `encode_fb_wheel_pos()`.
- **`main/main.c`**: `clampf()`, `init_quad_encoder()` (PCNT hardware quadrature), `init_motors()` / `set_motor_output()` (20 kHz LEDC PWM), `pid_step()` (anti-windup PID), `pid_control_task()` (Core 1, 200 Hz, 150 ms CAN timeout + TWDT), `can_comm_task()` (Core 0, 100 Hz TWAI + TWDT), `app_main()`.

---

## 6. Autonomous Maze Exploration (`amr_bringup`)
- **`scripts/generate_maze_sdf.py`**: `neighbors()`, `verify_connectivity()` (asserts `64/64` BFS reachability), `build_sdf()`, `main()` -> `worlds/amr_maze.sdf`.
- **`scripts/frontier_explorer_node.py` (`FrontierExplorerNode`)**:
  - `__init__()`: Declares `min_cluster_size: 10`, `obstacle_clearance_cells: 6`, `snap_clearance_cells: 7`, `w_gain: 0.4`, `w_dist: 2.5`, `min_frontier_dist: 0.45`, `visited_radius: 0.65`, `blacklist_radius: 0.6`, `progress_timeout_sec: 12.0`, `min_progress_m: 0.12`, `map_save_path`, `post_exit_x: -0.8`, `post_exit_y: 7.2`; supports `/explore/enable` (`std_srvs/srv/SetBool`) and `/goal_pose` manual preemption in `hybrid`/`navigate` modes.
  - `_map_callback()`, `_get_robot_pose()`, `_is_blacklisted()`, `_is_visited()`, `_record_failure()`, `_is_goal_lethal()`, `_in_maze_bounds()` (`[-6.1, 6.1] × [-6.1, 6.1]`), `_detect_frontiers()`, `_send_nav_goal()`, `_goal_response_cb()`, `_goal_result_cb()`, `_finish_exploration()` (saves `maze_map.{pgm,yaml,png}` & exits to `(-0.8, 7.2)`), `_check_bt_active()`, `_bt_state_cb()`, `_explore_tick()`, `main()`.
