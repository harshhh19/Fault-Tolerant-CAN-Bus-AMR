---
title: "Nav2 Stack & Regulated Pure Pursuit Tuning"
tags: [amr, ros2-jazzy, nav2, rpp, costmap]
status: active
source_files:
  - "workspace/src/amr_bringup/config/nav2_params.yaml"
  - "workspace/src/amr_bringup/config/nav2_maze_params.yaml"
  - "workspace/src/amr_bringup/config/amr.rviz"
---

# Nav2 Stack & Regulated Pure Pursuit Tuning

Back to [[00_Dashboard_MOC]].

## Profile Selection (`amr.launch.py`)
- **`nav2_params.yaml`**: Used when `world:=warehouse` and `slam:=false` (AMCL + `warehouse_map.yaml`).
- **`nav2_maze_params.yaml`**: Automatically selected whenever `slam:=true` or `world:=maze`.

## Side-by-Side Comparison

| Setting | `nav2_params.yaml` (Warehouse) | `nav2_maze_params.yaml` (Maze / SLAM) | Engineering Reason |
|---|---|---|---|
| Robot Footprint | `robot_radius: 0.26` | `[[0.24, 0.21], [0.24, -0.21], [-0.24, -0.21], [-0.24, 0.21]]` | Exact rectangular clearance in `1.6m` corridors |
| `inflation_radius` / `cost_scaling_factor` | `0.45` / `3.0` | `0.36` / `6.5` | Leaves `0.88m` zero-cost center lane while preventing corner clipping |
| `desired_linear_vel` | `0.50 m/s` | `0.30 m/s` | Prevents wheel slip during tight 90°/180° turns |
| `use_velocity_scaled_lookahead_dist` | `false` (`0.60m`) | `true` (`0.35m–0.85m`) | Shorter lookahead at low speed tracks sharp maze turns |
| `use_rotate_to_heading` / `angular_vel` | `true` / `1.5 rad/s` | `true` / `0.85 rad/s` | Smooth in-place alignment without scan blur |
| `xy_goal_tolerance` / `yaw_goal_tolerance` | `0.15m` / `0.15 rad` | `0.18m` / `3.14 rad` | Eliminates end-of-goal heading spins at frontiers |
| `use_astar` (`NavfnPlanner`) | `false` | `true` | Faster corridor planning in large unknown maps |
| `velocity_timeout` / `stop_pub_timeout` | `0.1s` / `0.1s` | `0.1s` / `0.1s` | Prevents stale `TwistStamped` re-broadcasting |

## Jazzy-Specific Nav2 Requirements
1. **`docking_server` (`opennav_docking::SimpleChargingDock`):** Jazzy's `navigation_launch.py` includes `docking_server` in `lifecycle_manager_navigation`; omitting `dock_plugins` aborts bringup.
2. **`collision_monitor` (`enable_stamped_cmd_vel: true`):** Required so `collision_monitor` emits `TwistStamped` to `twist_mux`; `source_timeout: 1.0` accommodates `10 Hz` `/scan`.
3. **`amcl` (`set_initial_pose: true`):** Initializes `(0, 0, 0)` automatically for headless/automated runs; `map_server.yaml_filename` is omitted from YAML so `localization_launch.py` injects `map:=...` cleanly.

Related: [[URDF_and_EKF_Sensor_Fusion]], [[Frontier_Exploration_Engine]], [[SLAM_Toolbox_and_Maps]].
