---
title: "Autonomous Frontier Exploration Engine"
tags: [amr, ros2-jazzy, frontier-exploration, nav2, python]
status: active
source_files:
  - "workspace/src/amr_bringup/scripts/frontier_explorer_node.py"
---

# Autonomous Frontier Exploration Engine

Back to [[00_Dashboard_MOC]].

Implemented in `workspace/src/amr_bringup/scripts/frontier_explorer_node.py` (`FrontierExplorerNode`), launched when `explore:=true`.

## Exploration State Machine

```mermaid
stateDiagram-v2
    [*] --> WaitNav2: /bt_navigator/get_state == ACTIVE (3)
    WaitNav2 --> DetectFrontiers: /map + TF ready
    DetectFrontiers --> ScoreAndDispatch: score = 0.4*size - 2.5*dist
    ScoreAndDispatch --> DetectFrontiers: dist <= 0.45m (chain) OR Goal Done
    ScoreAndDispatch --> BlacklistGoal: Lethal (>=90) OR Stall (<0.12m/12s) x2
    BlacklistGoal --> DetectFrontiers
    DetectFrontiers --> Exiting: 0 interior frontiers OR y_world >= 6.2
    Exiting --> EXPLORATION_DONE: Save maze_map.{pgm,yaml,png} + reach (-0.8, 7.2)
    EXPLORATION_DONE --> [*]
```

## Coordinate Frame Mapping (Gazebo World ↔ `slam_toolbox` `map`)
Because the AMR spawns in `amr_maze.sdf` at `(-0.8, -7.0, yaw=+π/2)` facing North (`+Y_gz`), `slam_toolbox`'s `map` frame origin is at spawn with `+X_map = +Y_gz` and `+Y_map = -X_gz`:
$$x_{\text{gz}} = -0.8 - y_{\text{map}}, \qquad y_{\text{gz}} = -7.0 + x_{\text{map}}$$
- `_in_maze_bounds()` restricts frontier candidates strictly to `x_gz in [-6.1, 6.1]` and `y_gz in [-6.1, 6.1]` (ignoring South/North bays and exterior space).
- Post-exploration exit `(-0.8, 7.2)` (`post_exit_x: -0.8`, `post_exit_y: 7.2`).

## 3-Mode Control & Manual Preemption
- **Launch Modes:** `mode:=explore` (autonomous frontier), `mode:=navigate` (manual `/goal_pose` only), `mode:=hybrid` (autonomous exploration with `/explore/enable` `std_srvs/srv/SetBool` toggle and `/goal_pose` manual preemption).

## Key Anti-Stuck & Anti-Thrashing Mechanisms
1. **Lifecycle Gating (`_check_bt_active`):** Waits for `bt_navigator` `PRIMARY_STATE_ACTIVE (3)` before dispatching any goal (preventing startup rejections).
2. **Vectorized Frontier Detection & Safe Snapping (`_detect_frontiers`):**
   - Free cells (`0`) 8-connected to unknown (`-1`) and `>= 6` cells (`0.30m`) from occupied (`>= 90`).
   - BFS connected components filtered by `min_cluster_size: 10` (`0.50m`, ignoring tiny wall-corner shadows).
   - Centroids snapped to the nearest free cell with `snap_clearance_cells: 7` (`0.35m`).
3. **Visited-Goal Deduplication (`_visited_goals`):** Records `(x, y, cluster_size, t)` for **every** dispatched goal (including `SUCCEEDED`). Filters out any candidate within `0.65m` unless `cluster_size > max(1.5 * prev_size, prev_size + 15)`.
4. **No `status 5` Mid-Transit Thrashing:** Never cancels an active goal while making progress; only cancels on smooth chaining (`<= 0.45m`), lethal goal cell (`>= 90`), or true stall (`< 0.12m` over `12.0s`).

Related: [[Nav2_and_RPP_Tuning]], [[SLAM_Toolbox_and_Maps]], [[Eval_Stage2_Autonomous_Maze]].
