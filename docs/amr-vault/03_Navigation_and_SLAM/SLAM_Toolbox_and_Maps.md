---
title: "SLAM Toolbox Configuration & Generated Maps"
tags: [amr, ros2-jazzy, slam-toolbox, mapping]
status: active
source_files:
  - "workspace/src/amr_bringup/config/slam_params.yaml"
  - "workspace/src/amr_bringup/maps/warehouse_map.yaml"
  - "workspace/src/amr_bringup/maps/maze_map.yaml"
---

# SLAM Toolbox Configuration & Generated Maps

Back to [[00_Dashboard_MOC]].

## Preventing Symmetrical Maze Skew (`slam_params.yaml`)
> [!WARNING]
> In symmetrical `1.6m` orthogonal corridors, enabling `do_loop_closing: true` can cause `slam_toolbox` to snap two visually similar hallways together, rotating the upper half of `/map` by ~15°.

Key parameters in `workspace/src/amr_bringup/config/slam_params.yaml`:
- `do_loop_closing: false` — relies on 50 Hz EKF odometry (`/odometry/filtered`) + local scan matching (`use_scan_matching: true`, `use_scan_barycenter: true`) to keep all maze walls strictly orthogonal (`90°`).
- `minimum_travel_distance: 0.20` m & `minimum_travel_heading: 0.25` rad — avoids redundant keyframes during slow turns.
- `map_update_interval: 1.0` s & `scan_buffer_size: 10` — keeps `/map` responsive for `frontier_explorer_node.py` without CPU spikes.
- `resolution: 0.05` m/cell, `max_laser_range: 12.0` m, `transform_publish_period: 0.02` s (`50 Hz`).

## Persisted Map Artifacts (`workspace/src/amr_bringup/maps/`)

### 1. Warehouse Map (`warehouse_map.{yaml,pgm,png}`)
- **Dimensions:** `197 × 197` cells @ `0.05 m/cell` (`9.85 m × 9.85 m`), origin `[-4.925, -4.925, 0]`.
- **Usage:** Static localization via `amcl` + `map_server` (`slam:=false nav:=true world:=warehouse`).
![[warehouse_map.png]]

### 2. 8×8 Maze Map (`maze_map.{yaml,pgm,png}`)
- **Dimensions:** `351 × 255` cells @ `0.05 m/cell` (`17.55 m × 12.75 m`), generated autonomously by [[Frontier_Exploration_Engine]].
- **Quality:** Strictly orthogonal (`90°`) walls, zero skew, full `8 × 8` interior + South entry bay + North exit bay.
![[maze_map.png]]

Related: [[Eval_Stage1_Warehouse]], [[Eval_Stage2_Autonomous_Maze]], [[Frontier_Exploration_Engine]].
