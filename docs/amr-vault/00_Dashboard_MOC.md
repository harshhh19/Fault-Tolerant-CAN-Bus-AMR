---
title: "Fault-Tolerant CAN-Bus AMR — Master Dashboard (MOC)"
tags: [amr, ros2-jazzy, moc, dashboard]
status: active
source_files:
  - "ARCHITECTURE.md"
  - "README.md"
  - "docs/PROJECT_CODEBASE_REFERENCE.md"
  - "workspace/src/amr_bringup/launch/amr.launch.py"
---

# Fault-Tolerant, CAN-Bus Autonomous Mobile Robot (AMR)

> [!IMPORTANT]
> **Sim-to-Real Parity:** One launch command (`use_sim:=true/false`) toggles between Gazebo Harmonic (`gz_ros2_control/GazeboSimSystem`) and physical SocketCAN hardware (`amr_hardware/SocketCanSystemInterface`) while keeping EKF, `twist_mux`, Nav2, and `amr_safety` identical.

## System Architecture

```mermaid
flowchart LR
    NAV["Nav2 / Teleop"] -->|/cmd_vel, /cmd_vel_teleop| TMUX["twist_mux"]
    SAFE["amr_safety\n(Lifecycle Supervisor)"] -->|/safety/estop, /cmd_vel_safety, /cmd_vel_idle| TMUX
    TMUX -->|/diff_drive_controller/cmd_vel| DDC["diff_drive_controller"]
    DDC <-->|ros2_control| CM["controller_manager"]
    CM -->|use_sim:=true| GZ["Gazebo Harmonic\ngz_ros2_control"]
    CM -->|use_sim:=false| CAN["SocketCanSystemInterface\n(0x101 / 0x201 / 0x202)"]
    CAN <-->|500 kbps CAN / vcan0| MCU["ESP32 FreeRTOS\n200Hz PID + PCNT + TWDT"]
    DDC -->|/diff_drive_controller/odom| EKF["robot_localization EKF"]
    GZ -->|/scan, /imu/data| EKF
    EKF -->|/odometry/filtered| NAV
    EKF --> SAFE
```

## Vault Navigation (Maps of Content)

- [[00_Full_Codebase_Audit]] — Complete annotated repository tree & function-by-function audit index

### 01 — Infrastructure & Container
- [[Docker_and_Overlays]] — `compose.yaml`, `compose.hw.yaml`, `compose.nvidia.yaml`, `compose.wslg.yaml`, `Dockerfile`
- [[CycloneDDS_and_Networking]] — `cyclonedds.xml` (`lo`), `GZ_IP=127.0.0.1`, host udev rules
- [[Dev_Workflow_and_Commands]] — `dev.sh`, `colcon build`, launch matrix
- [[Troubleshooting_and_Lessons_Learned]] — ROS 2 Jazzy, Gazebo Harmonic & Nav2 debugging log

### 02 — Firmware & SocketCAN Hardware
- [[CAN_Bus_Protocol_Spec]] — `0x101`, `0x201`, `0x202` frame bit-layouts & little-endian codec
- [[ESP32_FreeRTOS_Architecture]] — Core 0 TWAI (100 Hz) + Core 1 PID (200 Hz) + PCNT + TWDT
- [[SocketCAN_ros2_control]] — `SocketCanInterface`, `SocketCanSystemInterface`, `vcan_mcu_sim`

### 03 — Navigation, Estimation & Exploration
- [[URDF_and_EKF_Sensor_Fusion]] — `amr.urdf.xacro`, `controllers.yaml`, `ekf.yaml`, `twist_mux.yaml`
- [[Nav2_and_RPP_Tuning]] — `nav2_params.yaml` vs `nav2_maze_params.yaml`, inflation & RPP tuning
- [[SLAM_Toolbox_and_Maps]] — `slam_params.yaml` (`do_loop_closing: false`), `warehouse_map`, `maze_map`
- [[Frontier_Exploration_Engine]] — `frontier_explorer_node.py`, `visited_goals`, strict interior bounds

### 04 — Safety & Fault Injection
- [[Lifecycle_Safety_Supervisor]] — `safety_supervisor_node.cpp`, LiDAR/EKF/slip/CAN watchdogs, `/safety/reset`
- [[Fault_Injection_Runbook]] — Reproducible tests (CAN drop, WDT fault, `/scan` timeout, wheel slip)

### 05 — Verification & Evaluation Logs
- [[Eval_Stage1_Warehouse]] — Stage 1 simulation, TF tree, Nav2 `NavigateToPose`, `/scan` fault test
- [[Eval_Stage2_Autonomous_Maze]] — `8 × 8` maze (`generate_maze_sdf.py`), 64/64 BFS, orthogonal `maze_map`

## Quick Launch Commands (Inside Container)

```bash
# Build workspace
cd /home/dev/ws && cb && source install/setup.bash

# Warehouse: SLAM + Nav2
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=true nav:=true world:=warehouse

# Warehouse: AMCL Localization + Nav2
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=false nav:=true world:=warehouse

# 8x8 Maze: Autonomous Frontier Exploration + SLAM + Nav2
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=true nav:=true explore:=true world:=maze

# 3-Mode Operation (explore | navigate | hybrid)
ros2 launch amr_bringup amr.launch.py use_sim:=true mode:=explore world:=maze
ros2 launch amr_bringup amr.launch.py use_sim:=true mode:=navigate world:=maze
ros2 launch amr_bringup amr.launch.py use_sim:=true mode:=hybrid world:=maze

# SocketCAN Virtual Hardware (vcan0)
ros2 launch amr_bringup amr.launch.py use_sim:=false can_interface:=vcan0
```
