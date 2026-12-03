# Fault-Tolerant, CAN-Bus Autonomous Mobile Robot (AMR)

A ROS 2 Jazzy Autonomous Mobile Robot stack with **Sim-to-Real parity** (`use_sim:=true/false`), a custom **C++ `ros2_control` SocketCAN `SystemInterface`**, **`robot_localization` EKF + Nav2**, a **lifecycle safety supervisor (`/diagnostics`)**, and **ESP32 FreeRTOS + TWAI (CAN 2.0B)** motor-controller firmware.

For a deep dive into the system architecture, CAN protocol, and roadmap, see [ARCHITECTURE.md](ARCHITECTURE.md).

---

## Highlights

- **Sim-to-Real Parity (`use_sim:=true/false`)**: One launch file ([`amr.launch.py`](workspace/src/amr_bringup/launch/amr.launch.py)) toggles between Gazebo Harmonic (`gz_ros2_control`) and physical SocketCAN hardware (`amr_hardware/SocketCanSystemInterface`).
- **SocketCAN Hardware Interface (`amr_hardware`)**: Non-blocking Linux `PF_CAN` `SystemInterface` (`0x101` velocity command + E-STOP, `0x201` wheel velocity + MCU state/heartbeat, `0x202` 32-bit encoder positions) with RX timeout fault latching and `/diagnostics` reporting.
- **Fault-Injection & Lifecycle Safety (`amr_safety`)**: Monitors `/scan` timeout, `/odometry/filtered` timeout & EKF covariance, wheel slip (`|odom_wz - imu_wz|`), and CAN bus health—engaging `/safety/estop` via `twist_mux` on any fault. Includes `vcan_mcu_sim` for host-only fault-injection demos over `vcan0`.
- **ESP32 FreeRTOS + TWAI Firmware (`firmware/esp32_amr_mcu`)**: 200 Hz PID velocity loop, hardware quadrature encoder decoding (`pulse_cnt`), 100 Hz TWAI CAN communication, 150 ms CAN command watchdog, and ESP32 Task Watchdog Timer (TWDT).

---

## Repository Layout

```text
├── ARCHITECTURE.md                  # Detailed architecture, CAN protocol & roadmap
├── firmware/esp32_amr_mcu/          # ESP-IDF FreeRTOS + TWAI + PCNT motor firmware
├── workspace/src/
│   ├── amr_bringup/                 # URDF/Xacro, Gazebo Harmonic world, EKF, Nav2, RViz2, launch
│   ├── amr_hardware/                # C++ SocketCAN SystemInterface + vcan_mcu_sim
│   └── amr_safety/                  # Lifecycle safety supervisor + /diagnostics monitor
├── compose.yaml / dev.sh / dev.ps1  # Reproducible ROS 2 Jazzy + Gazebo Harmonic Docker dev env
└── docker/                          # Dockerfile, CycloneDDS config, container entrypoint
```

---

## Quick Start (Docker Dev Environment)

```bash
./dev.sh            # builds image on first run, then drops you into /home/dev/ws
```

Inside the container:

```bash
cb                  # colcon build --symlink-install (ccache enabled)
source install/setup.bash
```

### 1. Run in Gazebo Harmonic (`use_sim:=true`)

```bash
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=true nav:=true
```

### 2. Run the SocketCAN Fault-Injection Demo (`vcan0`, no physical hardware required)

```bash
# Terminal 1: bring up virtual CAN and start the virtual MCU plant
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
ros2 run amr_hardware vcan_mcu_sim --ros-args -p can_interface:=vcan0

# Terminal 2: launch ROS 2 control + EKF + safety + RViz2 over SocketCAN
ros2 launch amr_bringup amr.launch.py use_sim:=false can_interface:=vcan0

# Terminal 3: inspect CAN frames, /diagnostics, and inject live faults
candump vcan0
ros2 topic echo /diagnostics
ros2 param set /vcan_mcu_sim inject_can_drop true     # triggers CAN timeout + E-STOP
ros2 param set /vcan_mcu_sim inject_can_drop false
ros2 service call /safety/reset std_srvs/srv/Trigger {}
```

### 3. Flash the ESP32 MCU (`firmware/esp32_amr_mcu`)

```bash
cd firmware/esp32_amr_mcu
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

---

## Container Setup Notes (Linux & Windows WSL2)

- **Linux (Arch/CachyOS/Ubuntu)**: Install `docker`, `docker-compose`, `nvidia-container-toolkit`, and `xorg-xhost`. `./dev.sh` auto-detects NVIDIA GPUs and runs `xhost +local:docker`. Force GPU mode with `AMR_GPU=none ./dev.sh` or `AMR_GPU=nvidia ./dev.sh`.
- **Windows 11 (WSL2)**: Clone inside WSL (`~/...`), run `./dev.sh` from WSL or `.\dev.ps1` from PowerShell. GUI runs via WSLg.
- **Physical Hardware**: Copy `host/99-amr-devices.rules.example` to `/etc/udev/rules.d/` on the host and bring up `can0` (`sudo ip link set can0 up type can bitrate 500000`).
- **Helper commands**: `./dev.sh [shell|build [--no-cache]|up|down|status|exec <cmd>|doctor [--sim]]`
