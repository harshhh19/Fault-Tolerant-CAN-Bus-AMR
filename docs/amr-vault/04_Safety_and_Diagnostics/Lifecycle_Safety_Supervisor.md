---
title: "Lifecycle Safety Supervisor & Diagnostics"
tags: [amr, ros2-jazzy, safety, lifecycle, diagnostics]
status: active
source_files:
  - "workspace/src/amr_safety/src/safety_supervisor_node.cpp"
  - "workspace/src/amr_bringup/config/twist_mux.yaml"
---

# Lifecycle Safety Supervisor & Diagnostics

Back to [[00_Dashboard_MOC]].

Implemented in `workspace/src/amr_safety/src/safety_supervisor_node.cpp` (`SafetySupervisorNode`, `rclcpp_lifecycle::LifecycleNode`), auto-transitioned `configure() -> activate()` on startup.

## Monitored Fault Domains (10 Hz `evaluate_health`)

| Fault | Source Topic | Condition | Action |
|---|---|---|---|
| LiDAR Timeout | `/scan` (`SensorDataQoS`) | `age > lidar_timeout_sec` (`0.5s`) | Latch `FAULT` |
| EKF Divergence / Timeout | `/odometry/filtered` | `age > odom_timeout_sec` (`0.5s`) or `!isfinite(twist.cov[0])` or `twist.cov[0] > 0.5` | Latch `FAULT` |
| Wheel Slip | `/diff_drive_controller/odom` vs `/imu/data` | `\|odom_wz - imu_wz\| > 0.35 rad/s` for `>= 4` ticks (`400 ms`) | Latch `FAULT` |
| CAN Bus Fault (`use_sim:=false`) | `/diagnostics` (`amr_hardware`) | `level >= ERROR` or heartbeat age `> 0.5s` | Latch `FAULT` |

> [!IMPORTANT]
> **Why `twist.covariance[0]` instead of `pose.covariance[0]`?** An `odom`-frame EKF only fuses velocities, so `pose.covariance[0]` grows unboundedly over distance and causes false-positive E-STOPs after ~10 minutes. `twist.covariance[0]` stays bounded while sensors are healthy.

## Outputs & Operator Recovery
- **Fault Latched:** Publishes `/safety/estop = true` (locking `twist_mux` at priority `255`), zero `TwistStamped` on `/cmd_vel_safety`, and `ERROR` (`level=2`) on `/diagnostics`.
- **Healthy:** Publishes `/safety/estop = false`, `Nominal` on `/diagnostics`, and 10 Hz zero `TwistStamped` on `/cmd_vel_idle` (priority `1`) so `diff_drive_controller` never sees stale timestamps.
- **Reset:** `ros2 service call /safety/reset std_srvs/srv/Trigger {}` clears `fault_latched_`.

Related: [[Fault_Injection_Runbook]], [[SocketCAN_ros2_control]].
