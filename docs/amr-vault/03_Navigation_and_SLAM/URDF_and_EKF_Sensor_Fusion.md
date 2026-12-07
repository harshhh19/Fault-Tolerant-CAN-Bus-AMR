---
title: "URDF, Controllers, Twist Mux & EKF Sensor Fusion"
tags: [amr, ros2-jazzy, urdf, ekf, twist-mux]
status: active
source_files:
  - "workspace/src/amr_bringup/urdf/amr.urdf.xacro"
  - "workspace/src/amr_bringup/config/controllers.yaml"
  - "workspace/src/amr_bringup/config/ekf.yaml"
  - "workspace/src/amr_bringup/config/twist_mux.yaml"
  - "workspace/src/amr_bringup/config/gz_bridge.yaml"
---

# URDF, Controllers, Twist Mux & EKF Sensor Fusion

Back to [[00_Dashboard_MOC]].

## Robot Description (`amr.urdf.xacro`)

### TF Link Hierarchy
```text
map (AMCL or slam_toolbox)
 └── odom (ekf_filter_node @ 50 Hz)
      └── base_footprint (ground plane, z = 0)
           └── base_link (z = +0.065m = wheel_radius)
                ├── left_wheel_link  (continuous, y = +0.19m)
                ├── right_wheel_link (continuous, y = -0.19m)
                ├── front_caster_link (fixed, x = +0.17m, mu1=mu2=0.001)
                ├── rear_caster_link  (fixed, x = -0.17m, mu1=mu2=0.001)
                ├── lidar_link (fixed, x = +0.12m, z = +0.135m)
                └── imu_link   (fixed, x =  0.00m, z = +0.115m)
```

### Physical & Sensor Specs
- **Chassis:** `0.44m × 0.28m × 0.11m`, `8.0 kg` (`box_inertia`).
- **Drive Wheels:** `r = 0.065m`, `w = 0.036m`, `0.6 kg`, `wheel_separation = 0.38m`, `mu1 = mu2 = 1.2`, `damping = 0.05`, `friction = 0.05`.
- **2D LiDAR (`gpu_lidar`):** `10 Hz`, `360` samples (`-π` to `+π`), `0.12m–12.0m`, Gaussian noise `σ = 0.01m`, topic `/scan`.
- **IMU (`imu`):** `100 Hz`, Gaussian noise (`wz: σ=0.005`, `ax: σ=0.02`), topic `/imu/data`.
- **Sim-to-Real `<ros2_control>`:** `use_sim:=true` loads `gz_ros2_control/GazeboSimSystem`; `use_sim:=false` loads `amr_hardware/SocketCanSystemInterface`.

---

## Stamped Velocity Pipeline (`controllers.yaml` + `twist_mux.yaml`)

> [!IMPORTANT]
> In ROS 2 Jazzy, `diff_drive_controller` removed `use_stamped_vel` and **always** subscribes to `geometry_msgs/msg/TwistStamped`. If `header.stamp` lags behind `/clock` by `> cmd_vel_timeout` (`0.25s`), commands are rejected with `Ignoring the received message`.

```text
Nav2 collision_monitor (/cmd_vel, TwistStamped, 50 Hz) ──┐
Teleop (/cmd_vel_teleop, TwistStamped, prio 100)        ──┼──▶ twist_mux (0.15s timeout) ──▶ /diff_drive_controller/cmd_vel
amr_safety (/cmd_vel_safety, TwistStamped, prio 255)    ──┤
amr_safety (/cmd_vel_idle, TwistStamped, prio 1, 10 Hz) ──┘
```

- **Why `0.15s` timeouts in `twist_mux.yaml`?** When Nav2 stops publishing at goal completion, `0.15s < 0.25s` ensures `twist_mux` falls back to `/cmd_vel_idle` (`10 Hz` fresh `this->now()`) before `diff_drive_controller` hits its `0.25s` timeout.

---

## EKF Sensor Fusion (`ekf.yaml`)
- **Node:** `ekf_filter_node` (`50 Hz`, `two_d_mode: true`, `publish_tf: true`, `world_frame: odom`, `base_link_frame: base_footprint`).
- **`diff_drive_controller`:** `enable_odom_tf: false` (prevents two nodes from fighting over `odom -> base_footprint`).
- **Measurement Vectors:**
  - `odom0` (`/diff_drive_controller/odom`): `[vx, vy, vyaw]` fused (`false` on `x, y, z, r, p, y`).
  - `imu0` (`/imu/data`): `[vyaw, ax]` fused (`imu0_remove_gravitational_acceleration: true`).

Related: [[Nav2_and_RPP_Tuning]], [[Lifecycle_Safety_Supervisor]], [[SocketCAN_ros2_control]].
