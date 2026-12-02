# Fault-Tolerant, CAN-Bus Autonomous Mobile Robot (AMR)

## 1. Project Overview

This project implements a **Fault-Tolerant, CAN-Bus Autonomous Mobile Robot** with **Sim-to-Real parity** using a single launch command (`use_sim:=true/false`).

Instead of hobbyist UART string protocols between the onboard computer (Jetson / Laptop in Docker) and the motor-control MCU, the robot communicates over **SocketCAN** (Linux `PF_CAN`) to an **ESP32** running **FreeRTOS** and **TWAI (CAN 2.0B)**. A dedicated safety supervisor monitors sensor, state-estimation, and CAN-bus health in real time, latching an E-STOP via `twist_mux` and `/diagnostics` whenever a fault is detected (e.g., CAN bus drop, LiDAR disconnect, EKF divergence, or wheel slip).

---

## 2. Detailed System Architecture

### 2.1 High-Level Data & Control Flow

```mermaid
flowchart LR
    subgraph Host["Host / Jetson (Docker: ROS 2 Jazzy)"]
        NAV["Nav2 / Teleop"] -->|/cmd_vel_nav, /cmd_vel_teleop| TMUX["twist_mux"]
        SAFE["amr_safety\n(Lifecycle Supervisor)"] -->|/safety/estop, /cmd_vel_safety| TMUX
        TMUX -->|/diff_drive_controller/cmd_vel| DDC["diff_drive_controller"]
        DDC <-->|"ros2_control\n(velocity / pos, vel)"| CM["controller_manager"]

        CM -->|"use_sim:=true"| GZ["Gazebo Harmonic\n(gz_ros2_control)"]
        CM -->|"use_sim:=false"| CANIF["amr_hardware\nSocketCanSystemInterface"]

        GZ -->|"/scan, /imu/data"| BRIDGE["ros_gz_bridge"]
        BRIDGE -->|"/scan, /imu/data"| EKF["robot_localization\n(ekf_node)"]
        DDC -->|"/diff_drive_controller/odom"| EKF
        EKF -->|"/odometry/filtered + odom->base_footprint TF"| NAV
        EKF --> SAFE
        CANIF -->|"/diagnostics"| SAFE
    end

    subgraph Bus["CAN Bus (500 kbps / vcan0)"]
        CANIF <-->|"0x101 Cmd\n0x201, 0x202 Fb"| MCU["ESP32 (FreeRTOS + TWAI)\nor vcan_mcu_sim"]
    end
```

### 2.2 Sim-to-Real Parity (`use_sim:=true/false`)

Both modes share the exact same URDF ([amr.urdf.xacro](workspace/src/amr_bringup/urdf/amr.urdf.xacro)), controllers ([controllers.yaml](workspace/src/amr_bringup/config/controllers.yaml)), EKF ([ekf.yaml](workspace/src/amr_bringup/config/ekf.yaml)), `twist_mux` ([twist_mux.yaml](workspace/src/amr_bringup/config/twist_mux.yaml)), and safety supervisor:

- **`use_sim:=true`**: Loads `gz_ros2_control/GazeboSimSystem` in Gazebo Harmonic ([amr_warehouse.sdf](workspace/src/amr_bringup/worlds/amr_warehouse.sdf)) and bridges `/clock`, `/scan`, and `/imu/data` via `ros_gz_bridge`.
- **`use_sim:=false`**: Loads `amr_hardware/SocketCanSystemInterface` inside `ros2_control_node`, communicating over `can0` (physical transceiver) or `vcan0` (virtual CAN for host-only fault-injection testing).

### 2.3 SocketCAN Protocol (`0x101`, `0x201`, `0x202`)

Defined identically in [can_protocol.hpp](workspace/src/amr_hardware/include/amr_hardware/can_protocol.hpp) (C++ host) and [can_protocol.h](firmware/esp32_amr_mcu/main/can_protocol.h) (ESP32 C):

| CAN ID | Direction | Rate | Payload (8 bytes, little-endian) |
|---|---|---|---|
| `0x101` (`CMD_WHEEL_VEL`) | Host → MCU | 50 Hz | `int16 left_vel_mrad_s`, `int16 right_vel_mrad_s`, `uint8 flags` (`0x01`=ENABLE, `0x02`=ESTOP), `uint8 seq`, `uint16 reserved` |
| `0x201` (`FB_WHEEL_VEL_STATUS`) | MCU → Host | 100 Hz | `int16 left_vel_mrad_s`, `int16 right_vel_mrad_s`, `uint8 mcu_state`, `uint8 fault_flags`, `uint8 heartbeat_seq`, `uint8 bus_load_pct` |
| `0x202` (`FB_WHEEL_POS`) | MCU → Host | 100 Hz | `int32 left_pos_mrad`, `int32 right_pos_mrad` |

**`mcu_state` enum**: `0=IDLE`, `1=ACTIVE`, `2=ESTOP`, `3=FAULT_WDT`, `4=FAULT_CAN_TIMEOUT`, `5=FAULT_OVERCURRENT`.

### 2.4 Fault-Tolerance & Safety Architecture

1. **Host `ros2_control` Hardware Layer (`amr_hardware`)**:
   - Non-blocking SocketCAN reads (`O_NONBLOCK`) in `read()`.
   - Tracks RX heartbeat age; if no feedback arrives within `can_timeout_ms` (default `100 ms`), `write()` forces `CMD_FLAG_ESTOP` with zero wheel velocities and `/diagnostics` reports `ERROR`.
2. **Lifecycle Safety Supervisor (`amr_safety`)**:
   - `SafetySupervisorNode` (`rclcpp_lifecycle::LifecycleNode`) auto-configures and activates at startup.
   - Monitors four fault domains at 10 Hz:
     - **LiDAR timeout**: `/scan` age > `lidar_timeout_sec` (default `0.5 s`).
     - **EKF odometry health**: `/odometry/filtered` age > `odom_timeout_sec` or `pose.covariance[0] > max_odom_cov_xx`.
     - **Wheel slip detection**: sustained `|wheel_odom_wz - imu_wz| > wheel_slip_vel_diff_thresh` (`0.35 rad/s` for ≥ 400 ms).
     - **CAN bus health**: `/diagnostics` `ERROR` from `amr_hardware` or heartbeat loss in `use_sim:=false` mode.
   - On any fault, latches `/safety/estop = true` (locking `twist_mux` at priority 255), publishes zero `Twist` on `/cmd_vel_safety`, and reports the fault reason on `/diagnostics`.
   - Operator clears latched faults via `ros2 service call /safety/reset std_srvs/srv/Trigger {}` after resolving the root cause.
3. **ESP32 Low-Level Firmware (`firmware/esp32_amr_mcu`)**:
   - **200 Hz PID velocity loop** (`pid_control_task`, Core 1) reading hardware quadrature encoders (`pulse_cnt` PCNT) and driving 20 kHz `ledc` PWM + direction GPIOs.
   - **100 Hz TWAI CAN task** (`can_comm_task`, Core 0) receiving `0x101` and transmitting `0x201`/`0x202`.
   - **150 ms CAN command watchdog**: zeroes PWM and resets PID integrators (`MCU_STATE_FAULT_CAN_TIMEOUT`) if host commands stop.
   - **Hardware Task Watchdog Timer (TWDT)**: 500 ms timeout with panic reset if either FreeRTOS task stalls.

---

## 3. What Has Been Done So Far

### Workspace & Docker Environment
- Verified ROS 2 Jazzy + Gazebo Harmonic + Nav2 + `robot_localization` + `ros2_control` + `can-utils` Docker environment ([compose.yaml](compose.yaml), [docker/Dockerfile](docker/Dockerfile)).

### `workspace/src/amr_bringup`
- Created differential-drive robot description [urdf/amr.urdf.xacro](workspace/src/amr_bringup/urdf/amr.urdf.xacro) with `use_sim` hardware plugin switching, LiDAR, and IMU.
- Created Gazebo Harmonic warehouse world [worlds/amr_warehouse.sdf](workspace/src/amr_bringup/worlds/amr_warehouse.sdf).
- Added configurations:
  - [config/controllers.yaml](workspace/src/amr_bringup/config/controllers.yaml) (`joint_state_broadcaster`, `diff_drive_controller`)
  - [config/ekf.yaml](workspace/src/amr_bringup/config/ekf.yaml) (`robot_localization` wheel odom + IMU fusion)
  - [config/twist_mux.yaml](workspace/src/amr_bringup/config/twist_mux.yaml) (priority multiplexing + `/safety/estop` lock)
  - [config/nav2_params.yaml](workspace/src/amr_bringup/config/nav2_params.yaml) (Nav2 stack)
  - [config/gz_bridge.yaml](workspace/src/amr_bringup/config/gz_bridge.yaml) (`ros_gz_bridge` topics)
  - [config/amr.rviz](workspace/src/amr_bringup/config/amr.rviz) (RViz2 display preset)
- Created unified launch file [launch/amr.launch.py](workspace/src/amr_bringup/launch/amr.launch.py) supporting `use_sim`, `can_interface`, `can_timeout_ms`, `slam`, `nav`, and `rviz`.

### `workspace/src/amr_hardware`
- Implemented [can_protocol.hpp](workspace/src/amr_hardware/include/amr_hardware/can_protocol.hpp) and [socketcan_interface.cpp](workspace/src/amr_hardware/src/socketcan_interface.cpp).
- Implemented `SocketCanSystemInterface` plugin ([socketcan_system.cpp](workspace/src/amr_hardware/src/socketcan_system.cpp), [amr_hardware_plugins.xml](workspace/src/amr_hardware/amr_hardware_plugins.xml)).
- Implemented `vcan_mcu_sim` ([vcan_mcu_sim.cpp](workspace/src/amr_hardware/src/vcan_mcu_sim.cpp)) for virtual CAN (`vcan0`) testing and live fault injection (`inject_can_drop`, `inject_wheel_slip`, `inject_wdt_fault`), verified running at 100 Hz on `vcan0`.

### `workspace/src/amr_safety`
- Implemented `SafetySupervisorNode` ([safety_supervisor_node.cpp](workspace/src/amr_safety/src/safety_supervisor_node.cpp)) with `/diagnostics` publishing, `/safety/estop` locking, and `/safety/reset` service.

### `firmware/esp32_amr_mcu`
- Created ESP-IDF FreeRTOS project ([main.c](firmware/esp32_amr_mcu/main/main.c), [can_protocol.h](firmware/esp32_amr_mcu/main/can_protocol.h), [README.md](firmware/esp32_amr_mcu/README.md)) with PCNT quadrature decoding, 200 Hz PID, 100 Hz TWAI CAN, and TWDT.

---

## 4. What Is Left To Do

1. **End-to-End Simulation & Navigation Verification (`use_sim:=true`)**
   - Launch `amr.launch.py use_sim:=true slam:=true nav:=true`, drive with `teleop_twist_keyboard` on `/cmd_vel_teleop`, build a map of `amr_warehouse.sdf`, save the map, and verify autonomous Nav2 goal navigation.
2. **End-to-End `vcan0` Fault-Injection Demo (`use_sim:=false`)**
   - Verify `SocketCanSystemInterface` + `vcan_mcu_sim` + `SafetySupervisorNode` together:
     - Drive via `/cmd_vel_teleop` and confirm `candump vcan0` shows `0x101`/`0x201`/`0x202`.
     - Trigger `inject_can_drop:=true`, `inject_wdt_fault:=true`, and `inject_wheel_slip:=true` and verify E-STOP latching + `/diagnostics` + `/safety/reset` recovery.
3. **Physical Hardware Bringup (ESP32 + CAN Transceiver + Sensors)**
   - Update GPIO pins and `ENCODER_TICKS_PER_REV` in `firmware/esp32_amr_mcu/main/main.c` to match your motor driver, encoders, and SN65HVD230/TJA1050 CAN transceiver.
   - Build and flash the ESP32 (`idf.py set-target esp32 && idf.py build flash monitor`).
   - Bring up physical `can0` (`sudo ip link set can0 up type can bitrate 500000`) and configure `host/99-amr-devices.rules.example` for LiDAR/IMU udev symlinks.
   - Add a hardware LiDAR + IMU driver launch include in `amr.launch.py` under `UnlessCondition(use_sim)`.
4. **Control & Estimation Tuning**
   - Tune ESP32 PID gains (`PID_KP`, `PID_KI`, `PID_KD`) on real motors under load.
   - Tune `ekf.yaml` process/measurement noise covariances and `amr_safety` thresholds (`wheel_slip_vel_diff_thresh`, `max_odom_cov_xx`) for your physical surface.
5. **Automated Tests**
   - Add C++ GTest unit tests for `can_protocol.hpp` encode/decode round-trips and `SafetySupervisorNode` fault-latching logic.
