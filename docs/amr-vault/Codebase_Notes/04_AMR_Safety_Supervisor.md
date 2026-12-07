---
title: 04 AMR Safety Supervisor
tags:
  - amr-dev
  - safety
  - lifecycle-node
  - diagnostics
  - codebase-note
status: complete
---

# 04 — `workspace/src/amr_safety` (Lifecycle Safety Supervisor & Diagnostics)

> **Back-links:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]  
> **Related notes:** [[Lifecycle_Safety_Supervisor]] · [[Fault_Injection_Runbook]]

The `amr_safety` package implements the autonomous mobile robot's centralized fault-detection, diagnostics, and emergency-stop (`E-STOP`) supervisor. Designed as a ROS 2 `LifecycleNode`, it continuously monitors sensor freshness, EKF health, wheel-slip divergence, and CAN hardware status at 10 Hz, overriding `twist_mux` at maximum priority (`255`) whenever a safety violation occurs.

---

## 4.1 `CMakeLists.txt` & `package.xml`

`CMakeLists.txt` compiles `src/safety_supervisor_node.cpp` into the `safety_supervisor_node` executable (installed under `lib/amr_safety`) using `ament_cmake`, linking against `diagnostic_msgs`, `geometry_msgs`, `lifecycle_msgs`, `nav_msgs`, `rclcpp`, `rclcpp_lifecycle`, `sensor_msgs`, `std_msgs`, and `std_srvs`. `package.xml` declares these same nine packages as `depend` entries so `rosdep` resolves both C++ headers and runtime shared libraries cleanly.

---

## 4.2 `src/safety_supervisor_node.cpp` (`SafetySupervisorNode`)

### Parameter & Topic Interface Summary

| Parameter | Default | Description |
|---|---|---|
| `use_sim` | `true` | Disables CAN `/diagnostics` check during Gazebo-only simulation |
| `lidar_timeout_sec` | `0.5` | Max allowed age of `/scan` before latching `LIDAR_TIMEOUT` |
| `odom_timeout_sec` | `0.5` | Max allowed age of `/odometry/filtered` before latching `ODOM_TIMEOUT` |
| `can_diag_timeout_sec` | `1.0` | Max allowed age of `amr_hardware` `/diagnostics` when `!use_sim` |
| `max_odom_cov_xx` | `0.5` | Upper bound on `msg->twist.covariance[0]` before latching EKF divergence |
| `wheel_slip_vel_diff_thresh` | `0.35` | Max `|wheel_wz - imu_wz|` (`rad/s`) before incrementing slip counter |
| `startup_grace_sec` | `5.0` | Grace window after `on_activate` while Gazebo/Nav2/CAN finish booting |

- **Lifecycle Publishers:** `/safety/estop` (`std_msgs/msg/Bool`), `/cmd_vel_safety` (`geometry_msgs/msg/TwistStamped`), `/cmd_vel_idle` (`geometry_msgs/msg/TwistStamped`), `/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`).
- **Subscriptions:** `/scan` (`SensorDataQoS`), `/odometry/filtered` (`10`), `/diff_drive_controller/odom` (`10`), `/imu/data` (`SensorDataQoS`), `/diagnostics` (`10`).
- **Service Server:** `/safety/reset` (`std_srvs/srv/Trigger`).

---

### `SafetySupervisorNode::SafetySupervisorNode(const rclcpp::NodeOptions & options)`

1. **What the Function Is:**
   The constructor initializes the base `rclcpp_lifecycle::LifecycleNode` with the node name `"amr_safety_supervisor"` (forwarding `options` for composable or parameter-overridden launches) and declares all seven configurable safety parameters (`use_sim`, `lidar_timeout_sec`, `odom_timeout_sec`, `can_diag_timeout_sec`, `max_odom_cov_xx`, `wheel_slip_vel_diff_thresh`, and `startup_grace_sec`) with their production defaults.
2. **Role & Purpose:**
   It serves as the configuration entry point for the safety supervisor, exposing every timeout, variance limit, slip threshold, and simulation-mode toggle so they can be overridden from `amr.launch.py` or a YAML file without modifying source code.
3. **Why It Was Necessary:**
   Safety thresholds vary meaningfully across operating environments: Gazebo simulation exhibits different startup latencies than physical hardware, and CAN diagnostics (`amr_hardware`) are only present when running against real or virtual SocketCAN (`use_sim:=false`). Hardcoding these thresholds in C++ would force a full recompilation for every tuning pass.
4. **Alternative Approaches Considered:**
   We considered defining compile-time `constexpr` thresholds directly in `safety_supervisor_node.cpp`, or inheriting from a standard `rclcpp::Node` instead of `rclcpp_lifecycle::LifecycleNode`. Compile-time constants prevent launch-time overrides, while a plain `rclcpp::Node` lacks managed `on_configure`/`on_activate`/`on_deactivate` publisher gating.
5. **Why the Implemented Approach Was Chosen:**
   Using `LifecycleNode` provides explicit state-machine control and automatic lifecycle publisher gating, while ROS 2 parameters allow seamless per-environment tuning between Gazebo simulation (`use_sim:=true`) and SocketCAN hardware (`use_sim:=false`).

---

### `SafetySupervisorNode::on_configure(const rclcpp_lifecycle::State &)`

1. **What the Function Is:**
   `on_configure` reads all seven declared parameters into member variables and allocates every ROS 2 communication endpoint before the node enters `ACTIVE`:
   - Creates the four lifecycle publishers (`/safety/estop`, `/cmd_vel_safety`, `/cmd_vel_idle`, `/diagnostics`).
   - Creates the five subscriptions with inline lambdas: `/scan` (`SensorDataQoS`, updating `last_scan_time_` and `scan_seen_`), `/odometry/filtered` (updating `last_odom_time_`, `odom_seen_`, and `last_odom_cov_xx_` from `msg->twist.covariance[0]`), `/diff_drive_controller/odom` (updating `last_wheel_wz_` and `wheel_odom_seen_`), `/imu/data` (`SensorDataQoS`, updating `last_imu_wz_` and `imu_seen_`), and `/diagnostics` (filtering `DiagnosticStatus` entries whose `name` contains `"amr_hardware"` to update `last_can_diag_time_`, `can_diag_seen_`, `can_diag_error_`, and `can_diag_msg_`).
   - Registers the `/safety/reset` (`std_srvs::srv::Trigger`) service server, which clears `fault_latched_`, `fault_reason_`, and `slip_consec_count_`.
2. **Role & Purpose:**
   It allocates and wires all ROS 2 publishers, subscriptions, and reset services during the `UNCONFIGURED -> INACTIVE` transition so that no messages are published until `on_activate` completes.
3. **Why It Was Necessary:**
   Monitoring `msg->twist.covariance[0]` rather than `pose.covariance[0]` is essential because an `odom`-frame EKF fuses velocities without global position corrections, meaning `pose.covariance[0]` grows monotonically over time even during healthy driving and would trigger false E-STOPs after ~10 minutes. Equally important, `SensorDataQoS` (`BestEffort`, `Volatile`) is required on `/scan` and `/imu/data` to match the QoS profiles emitted by Gazebo bridges and physical LiDAR/IMU drivers.
4. **Alternative Approaches Considered:**
   We considered monitoring `pose.covariance[0]` on `/odometry/filtered`, or using default `Reliable` QoS (`depth=10`) on `/scan` and `/imu/data`. Monitoring `pose.covariance[0]` fails during extended runs, and `Reliable` QoS fails silently against `BestEffort` LiDAR/IMU publishers due to ROS 2 QoS incompatibility.
5. **Why the Implemented Approach Was Chosen:**
   Twist velocity variance stays bounded during normal operation and spikes sharply when sensors drop or the EKF diverges, making `twist.covariance[0]` a reliable health metric. Pairing it with `SensorDataQoS` guarantees interoperability across both Gazebo and physical sensors.

---

### `SafetySupervisorNode::on_activate(const rclcpp_lifecycle::State &)` & `on_deactivate(const rclcpp_lifecycle::State &)`

1. **What the Functions Are:**
   `on_activate` activates all four lifecycle publishers (`/safety/estop`, `/cmd_vel_safety`, `/cmd_vel_idle`, `/diagnostics`), initializes `activate_time_` and all `last_*_time_` timestamps to `now()`, and starts a `100 ms` (`10 Hz`) wall timer bound to `evaluate_health()`. Conversely, `on_deactivate` cancels `timer_` (`timer_.reset()`) and deactivates all four lifecycle publishers.
2. **Role & Purpose:**
   These lifecycle hooks ensure that safety commands (`/safety/estop`, `/cmd_vel_safety`, `/cmd_vel_idle`) and supervisor diagnostics are only emitted while the node is in the `ACTIVE` state.
3. **Why They Were Necessary:**
   Running `evaluate_health()` before `activate_time_` and sensor timestamps are seeded—or while lifecycle publishers are inactive—would trigger spurious timeout faults during startup or emit uncoordinated E-STOP messages during shutdown.
4. **Alternative Approaches Considered:**
   Starting the `100 ms` wall timer directly inside the `SafetySupervisorNode` constructor and guarding inside the callback with an `is_active` boolean.
5. **Why the Implemented Approach Was Chosen:**
   Using native `rclcpp_lifecycle` transitions guarantees deterministic startup/shutdown ordering and aligns `amr_safety` with ROS 2 lifecycle management conventions.

---

### `SafetySupervisorNode::latch_fault(const std::string & reason)`

1. **What the Function Is:**
   `latch_fault` checks whether `fault_latched_` is already `true`; on the first fault transition, it sets `fault_latched_ = true`, stores `fault_reason_ = reason`, and logs an `RCLCPP_ERROR` message identifying the exact fault trigger.
2. **Role & Purpose:**
   It enforces a sticky (latched) E-STOP state so transient sensor dropouts or intermittent CAN bus errors cannot silently auto-clear and re-enable robot motion without operator acknowledgment.
3. **Why It Was Necessary:**
   If a loose LiDAR USB cable or CAN twisted-pair wire reconnects momentarily after causing a fault, a non-latched E-STOP would immediately release `twist_mux`'s lock and allow Nav2 or a joystick command to lurch the robot forward unexpectedly.
4. **Alternative Approaches Considered:**
   Implementing a level-triggered (auto-clearing) E-STOP that releases as soon as `/scan` or `/diagnostics` resumes publishing.
5. **Why the Implemented Approach Was Chosen:**
   Industrial mobile robotics safety requires latched faults with explicit human recovery via `ros2 service call /safety/reset std_srvs/srv/Trigger`, ensuring the operator verifies physical clearance before resuming motion.

---

### `SafetySupervisorNode::evaluate_health()`

1. **What the Function Is:**
   Executed at `10 Hz` by the wall timer, `evaluate_health()` first checks if elapsed time since `activate_time_` exceeds `startup_grace_sec_` (`5.0 s`). Once past grace (or once sensors are seen), it evaluates four fault conditions:
   1. **LiDAR Timeout:** `!scan_seen_` or `(now() - last_scan_time_).seconds() > lidar_timeout_sec_`.
   2. **Odometry Timeout & Divergence:** `!odom_seen_`, `(now() - last_odom_time_).seconds() > odom_timeout_sec_`, `!std::isfinite(last_odom_cov_xx_)`, or `last_odom_cov_xx_ > max_odom_cov_xx_`.
   3. **Sustained Wheel Slip:** When both `wheel_odom_seen_` and `imu_seen_` are true, computes `|last_wheel_wz_ - last_imu_wz_|`. If it exceeds `slip_thresh_` (`0.35 rad/s`), increments `slip_consec_count_`; if `slip_consec_count_ >= 4` (`400 ms`), latches `WHEEL_SLIP`. Otherwise resets `slip_consec_count_ = 0`.
   4. **CAN Hardware Fault (`!use_sim_`):** Latches fault if `can_diag_error_` is true, `!can_diag_seen_`, or `(now() - last_can_diag_time_).seconds() > can_diag_timeout_sec_`.
   Finally, it publishes `std_msgs::msg::Bool` (`data = fault_latched_`) on `/safety/estop`, publishes a zero `TwistStamped` (stamped with `this->now()`) on `/cmd_vel_safety` if latched (or on `/cmd_vel_idle` if healthy), and publishes a `DiagnosticArray` status on `/diagnostics`.
2. **Role & Purpose:**
   It is the core real-time fault-detection and safe-halt enforcement loop of the AMR stack, keeping `diff_drive_controller` fed with fresh `TwistStamped` keepalives when healthy and locking `twist_mux` instantaneously when faulted.
3. **Why It Was Necessary:**
   Neither `diff_drive_controller` nor Nav2 natively halts the robot when a LiDAR disconnects, wheels spin on slick flooring (`|wheel_wz - imu_wz|`), or the EKF diverges. Moreover, ROS 2 Jazzy's `diff_drive_controller` enforces `cmd_vel_timeout` (`0.25 s`); without the priority-1 `/cmd_vel_idle` keepalive, stationary periods would trigger stale-command warnings.
4. **Alternative Approaches Considered:**
   We considered relying solely on Nav2's `collision_monitor` (which does not supervise manual teleoperation or wheel slip) or killing `controller_manager` on fault (which destroys `/diagnostics` visibility and prevents `/safety/reset` recovery).
5. **Why the Implemented Approach Was Chosen:**
   Locking `twist_mux` at priority `255` via `/safety/estop` and publishing zero `TwistStamped` on `/cmd_vel_safety` overrides both Nav2 and teleop within `100 ms`, while keeping `controller_manager`, `/diagnostics`, and `/safety/reset` online for inspection and recovery.

---

### `main(int argc, char ** argv)`

1. **What the Function Is:**
   `main()` calls `rclcpp::init`, instantiates `SafetySupervisorNode`, automatically invokes `node->configure()` and `node->activate()` (logging and returning non-zero if either transition fails), spins `node->get_node_base_interface()` in a `SingleThreadedExecutor`, and calls `rclcpp::shutdown()`.
2. **Role & Purpose:**
   It serves as the executable entry point with automatic lifecycle bringup so the safety supervisor becomes `ACTIVE` immediately at launch.
3. **Why It Was Necessary:**
   Requiring an external `nav2_lifecycle_manager` or manual `ros2 lifecycle set` CLI calls just to arm the safety supervisor would leave the robot unmonitored during teleop-only or CAN-bringup runs where Nav2 is not launched.
4. **Alternative Approaches Considered:**
   Managing `amr_safety_supervisor` through `nav2_lifecycle_manager` or requiring manual `ros2 lifecycle set` invocations from the terminal.
5. **Why the Implemented Approach Was Chosen:**
   Self-activating inside `main()` guarantees that safety monitoring is always active from boot across simulation, teleop, SLAM, Nav2, and physical hardware launches, while still preserving full `LifecycleNode` state transitions.
