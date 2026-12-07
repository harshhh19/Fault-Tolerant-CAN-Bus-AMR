# Stage 1 Evaluation: Simulation Verification Log (`use_sim:=true`)

**Environment:** `amr-dev:jazzy` Docker container (ROS 2 Jazzy, Gazebo Harmonic, CycloneDDS loopback `lo`, `GZ_IP=127.0.0.1`)

---

## 1. Workspace Build (`colcon build --symlink-install`)

```bash
cd /home/dev/ws && colcon build --symlink-install --event-handlers console_cohesion+
```

**Result:** All 3 packages (`amr_safety`, `amr_hardware`, `amr_bringup`) compiled cleanly with zero errors.

---

## 2. Launch, Nodes & `ros2_control` Controllers

Launched headless localization + navigation mode:
```bash
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=false nav:=true rviz:=false headless:=true
```

### Active Nodes (`ros2 node list --no-daemon`)
- Simulation & Bridge: `/gz_ros_control`, `/ros_gz_bridge`, `/robot_state_publisher`
- Control & Estimation: `/controller_manager`, `/joint_state_broadcaster`, `/diff_drive_controller`, `/twist_mux`, `/ekf_filter_node`
- Safety: `/amr_safety_supervisor`
- Localization & Nav2: `/map_server`, `/amcl`, `/lifecycle_manager_localization`, `/bt_navigator`, `/controller_server`, `/planner_server`, `/behavior_server`, `/smoother_server`, `/route_server`, `/velocity_smoother`, `/collision_monitor`, `/waypoint_follower`, `/docking_server`, `/lifecycle_manager_navigation`

### `ros2 control list_controllers`
```text
diff_drive_controller   diff_drive_controller/DiffDriveController      active
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster  active
```

### Lifecycle States (`ros2 lifecycle get`)
- `/amcl`: `active [3]`
- `/bt_navigator`: `active [3]`
- `map_server`: loaded `/home/dev/ws/install/amr_bringup/share/amr_bringup/maps/warehouse_map.pgm` (`197 X 197 map @ 0.05 m/cell`)

---

## 3. Sensor & Odometry Topic Rates (`ros2 topic hz`)

| Topic | Message Type | Measured Rate | Period (`min` / `max`) |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `1007.175 Hz` | `0.001s` / `0.001s` |
| `/scan` | `sensor_msgs/msg/LaserScan` | `10.000 Hz` | `0.099s` / `0.101s` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `99.960 Hz` | `0.010s` / `0.010s` |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `50.053 Hz` | `0.020s` / `0.020s` |

### TF Tree (`ros2 run tf2_tools view_frames`)
Saved to [tf_tree.pdf](tf_tree.pdf):
- `map -> odom` (`10.204 Hz`, AMCL)
- `odom -> base_footprint` (`50.199 Hz`, `ekf_filter_node`)
- `base_footprint -> base_link -> {left_wheel_link, right_wheel_link, lidar_link, imu_link, front_caster_link, rear_caster_link}`

---

## 4. SLAM Map & Autonomous Nav2 Goal Execution

- **Map artifacts:** `workspace/src/amr_bringup/maps/warehouse_map.yaml` and `workspace/src/amr_bringup/maps/warehouse_map.pgm` (`197 × 197` at `0.05 m/cell`, origin `[-4.925, -4.925, 0]`).
- **Command:**
  ```bash
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.2, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
  ```
- **Observed Result:**
  ```text
  Goal accepted with ID: 8e545d8c011d40a7a681b97018c5670e
  Result:
      error_code: 0
  error_msg: ''
  Goal finished with status: SUCCEEDED
  ```
  Final `/odometry/filtered` position: `x: 1.0613, y: -0.0113, z: 0.0` (within `xy_goal_tolerance: 0.15 m`).

---

## 5. Fault-Tolerance & Safety Supervisor Verification (`/scan` Timeout)

1. **Active motion before fault:** Published `TwistStamped` (`linear.x = 0.35 m/s`) on `/cmd_vel_teleop`; `/odometry/filtered` confirmed `linear.x = 0.3302 m/s`.
2. **Fault injection:** Killed `parameter_bridge` and restarted it bridging only `/clock` and `/imu/data` (dropping `/scan` for `> 0.5 s`).
3. **Observed Fault State:**
   - `/safety/estop`: `data: true`
   - `/diagnostics`:
     ```yaml
     level: "\x02"
     name: 'amr_safety: Supervisor'
     message: LiDAR /scan timeout (> 0.500000 s)
     hardware_id: amr_supervisor
     ```
   - `/odometry/filtered` `twist.twist.linear.x`: `3.172e-05 m/s` (robot halted despite continuous `0.35 m/s` teleop commands).
4. **Recovery:** Restored `/scan` bridge and called:
   ```bash
   ros2 service call /safety/reset std_srvs/srv/Trigger {}
   ```
   - Response: `success=True, message='Safety fault latch cleared.'`
   - `/safety/estop`: `data: false`
   - `/diagnostics`: `level: "\0"`, `message: Nominal (all sensors & bus healthy)`
   - `/odometry/filtered` `twist.twist.linear.x`: `0.3506 m/s` (motion resumed).
