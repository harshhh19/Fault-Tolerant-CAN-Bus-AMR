---
title: "Fault Injection Runbook (Sim & vcan0)"
tags: [amr, ros2-jazzy, fault-injection, testing]
status: active
source_files:
  - "workspace/src/amr_hardware/src/vcan_mcu_sim.cpp"
  - "workspace/src/amr_safety/src/safety_supervisor_node.cpp"
  - "docs/eval1/EVALUATION_DEMO_SCRIPT.md"
---

# Fault Injection Runbook (Sim & `vcan0`)

Back to [[00_Dashboard_MOC]].

## Test Matrix

| Test | Mode | Trigger | Expected E-STOP Latency | Recovery |
|---|---|---|---|---|
| LiDAR Disconnect | `use_sim:=true` | Drop `/scan` bridge | `<= 0.5 s` | Restore `/scan` + `/safety/reset` |
| CAN Bus Drop | `use_sim:=false` (`vcan0`) | `inject_can_drop = true` | `<= 100 ms` (`can_timeout_ms`) | `inject_can_drop = false` + `/safety/reset` |
| MCU Watchdog Fault | `use_sim:=false` (`vcan0`) | `inject_wdt_fault = true` | `<= 100 ms` (`0x201` `FAULT_WDT`) | `inject_wdt_fault = false` + `/safety/reset` |
| Wheel Slip | `use_sim:=false` + IMU | `inject_wheel_slip = true` | `>= 400 ms` (`4` ticks) | `inject_wheel_slip = false` + `/safety/reset` |

---

## 1. Gazebo Simulation — LiDAR `/scan` Timeout
While driving (`use_sim:=true`):
```bash
# Terminal 2: Monitor diagnostics & estop
ros2 topic echo /diagnostics
ros2 topic echo /safety/estop

# Drop /scan while keeping /clock & /imu/data alive
pkill -9 -f '/opt/ros/jazzy/lib/ros_gz_bridge/[p]arameter_bridge'
GZ_IP=127.0.0.1 ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU &
```
**Verified Result:** Within `0.5 s`, `/safety/estop == true`, `/diagnostics` reports `ERROR: LiDAR /scan timeout (> 0.500000 s)`, and robot velocity drops to `3.17e-5 m/s` even under continuous `0.35 m/s` teleop.

**Recover:**
```bash
pkill -9 -f '/opt/ros/jazzy/lib/ros_gz_bridge/[p]arameter_bridge'
GZ_IP=127.0.0.1 ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU &
ros2 service call /safety/reset std_srvs/srv/Trigger {}
```

---

## 2. SocketCAN (`vcan0`) — CAN Drop & MCU Watchdog Fault
```bash
# Terminal 1: Virtual CAN + Virtual ESP32
sudo ip link add dev vcan0 type vcan 2>/dev/null || true
sudo ip link set up vcan0
ros2 run amr_hardware vcan_mcu_sim --ros-args -p can_interface:=vcan0

# Terminal 2: Real-hardware ros2_control stack
ros2 launch amr_bringup amr.launch.py use_sim:=false can_interface:=vcan0

# Terminal 3: Watch live CAN frames & inject faults
candump vcan0
ros2 param set /vcan_mcu_sim inject_can_drop true    # CAN RX timeout -> E-STOP + 0x101 ESTOP
ros2 param set /vcan_mcu_sim inject_can_drop false
ros2 service call /safety/reset std_srvs/srv/Trigger {}

ros2 param set /vcan_mcu_sim inject_wdt_fault true   # MCU FAULT_WDT -> E-STOP
ros2 param set /vcan_mcu_sim inject_wdt_fault false
ros2 service call /safety/reset std_srvs/srv/Trigger {}
```

Related: [[Lifecycle_Safety_Supervisor]], [[SocketCAN_ros2_control]], [[CAN_Bus_Protocol_Spec]].
