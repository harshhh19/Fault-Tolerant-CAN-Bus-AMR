# Stage 1 Evaluation: 5-Minute Live Demo Script

## 0:00 – 1:00 | Launch Sim-to-Real Stack in Gazebo Harmonic
Enter the container (`./dev.sh`) and launch localization + Nav2 + RViz2 on the saved warehouse map:
```bash
source /home/dev/ws/install/setup.bash
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=false nav:=true rviz:=true
```
- **Talking point:** One launch file (`use_sim:=true/false`) toggles between `gz_ros2_control` and `amr_hardware/SocketCanSystemInterface` while keeping the exact same `diff_drive_controller`, `twist_mux`, `ekf_filter_node`, `Nav2`, and `amr_safety` stack.

## 1:00 – 2:00 | Inspect Controllers, Sensors & TF Tree
In a second container shell (`./dev.sh shell`):
```bash
ros2 control list_controllers
ros2 topic hz /scan /odometry/filtered
```
- **Talking point:** `ekf_filter_node` fuses 50 Hz wheel odometry with 100 Hz IMU (`odom -> base_footprint`), while `amcl` localizes on `warehouse_map.yaml` (`map -> odom`).

## 2:00 – 3:30 | Autonomous Nav2 Navigation
In **RViz2**, click **2D Goal Pose** and send the robot across the warehouse behind a rack/pillar.
- **Talking point:** `bt_navigator` plans via Navfn, `RegulatedPurePursuitController` tracks the path, `velocity_smoother` + `collision_monitor` publish `TwistStamped` on `/cmd_vel`, and `twist_mux` routes it to `/diff_drive_controller/cmd_vel`.

## 3:30 – 5:00 | Live Fault Injection (`/scan` Timeout) & Safe Recovery
While the robot is driving (via Nav2 or `teleop_twist_keyboard` on `/cmd_vel_teleop`):
1. Watch diagnostics in Terminal 2:
   ```bash
   ros2 topic echo /diagnostics
   ```
2. Simulate a LiDAR disconnect by replacing `parameter_bridge` without `/scan`:
   ```bash
   pkill -9 -f '/opt/ros/jazzy/lib/ros_gz_bridge/[p]arameter_bridge'
   GZ_IP=127.0.0.1 ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU &
   ```
   - **Observe:** Within `0.5 s`, `SafetySupervisorNode` latches `/safety/estop = true` (priority 255 on `twist_mux`), halts the robot immediately, and emits `ERROR` on `/diagnostics`.
3. Restore `/scan` and clear the latched E-STOP:
   ```bash
   pkill -9 -f '/opt/ros/jazzy/lib/ros_gz_bridge/[p]arameter_bridge'
   GZ_IP=127.0.0.1 ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU &
   ros2 service call /safety/reset std_srvs/srv/Trigger {}
   ```
   - **Observe:** `/safety/estop` clears to `false`, `/diagnostics` returns to `Nominal`, and motion resumes.
