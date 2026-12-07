---
title: "Troubleshooting & Engineering Lessons Learned (ROS 2 Jazzy)"
tags: [amr, ros2-jazzy, troubleshooting, debugging]
status: active
source_files:
  - "docker/cyclonedds.xml"
  - "workspace/src/amr_bringup/launch/amr.launch.py"
  - "workspace/src/amr_bringup/config/twist_mux.yaml"
  - "workspace/src/amr_bringup/config/nav2_maze_params.yaml"
  - "workspace/src/amr_safety/src/safety_supervisor_node.cpp"
---

# Troubleshooting & Engineering Lessons Learned

Back to [[00_Dashboard_MOC]].

A curated log of real integration issues encountered and resolved during Stage 1 & Stage 2:

| Symptom | Root Cause | Fix Applied |
|---|---|---|
| `ros2 node list` empty; `lifecycle_manager` hangs | `cyclonedds.xml` `autodetermine="true"` picked a NIC without multicast loopback | Pinned `<NetworkInterface name="lo"/>` in `docker/cyclonedds.xml` |
| `ros_gz_sim create` hangs on `Requesting list of world names.` | `gz-transport` UDP multicast blocked under `network_mode: host` | Set `GZ_IP=127.0.0.1` in `amr.launch.py` (`use_sim:=true`) |
| `Detected jump back in time. Clearing TF buffer.` | Orphan `gz sim` / `parameter_bridge` publishing a second `/clock` | Kill leftover processes before relaunching |
| Nav2 `FollowPath` succeeds or runs, but robot never moves | Jazzy `diff_drive_controller` & `twist_mux` require `TwistStamped`; Nav2 defaulted to `Twist` | Set `enable_stamped_cmd_vel: true` across Nav2 + `TwistStamped` in `amr_safety` |
| `diff_drive_controller: Ignoring the received message (... exceeds 0.2500)` | When Nav2 stops publishing, `diff_drive_controller` re-reads its last cached `TwistStamped` | Added 10 Hz `/cmd_vel_idle` keepalive (`priority: 1`) + `0.15s` `twist_mux` timeouts |
| `lifecycle_manager_navigation` aborts on `docking_server` | Jazzy `navigation_launch.py` includes `docking_server`, which requires `dock_plugins` | Added `opennav_docking::SimpleChargingDock` to `nav2_params.yaml` / `nav2_maze_params.yaml` |
| `map_server` reports `yaml-filename parameter is empty` | Empty `yaml_filename: ""` in `nav2_params.yaml` overrode `localization_launch.py` | Removed `map_server.yaml_filename` from YAML so launch arg `map:=...` applies |
| False `EKF covariance exceeded threshold` after ~10 min | `odom`-frame EKF only fuses velocities, so `pose.covariance[0]` grows unboundedly | Switched `SafetySupervisorNode` to monitor `twist.covariance[0]` |
| Upper half of `/map` tilted ~15° in `8×8` maze | False `slam_toolbox` loop-closure snap in symmetrical `1.6m` hallways | Set `do_loop_closing: false` in `slam_params.yaml` |
| Infinite repeat-goal loop at dead-end alcoves | Nav2 returned `SUCCEEDED` (`xy_goal_tolerance`) while small corner `-1` cells remained | Added `visited_goals` (`0.65m` radius) + `min_cluster_size: 10` + `yaw_goal_tolerance: 3.14` |

Related: [[CycloneDDS_and_Networking]], [[URDF_and_EKF_Sensor_Fusion]], [[Frontier_Exploration_Engine]].
