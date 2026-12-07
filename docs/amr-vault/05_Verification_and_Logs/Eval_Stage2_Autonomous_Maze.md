---
title: "Evaluation Stage 2: 8x8 Connected Maze & Frontier Exploration"
tags: [amr, ros2-jazzy, evaluation, maze, slam, exploration]
status: active
source_files:
  - "workspace/src/amr_bringup/scripts/generate_maze_sdf.py"
  - "workspace/src/amr_bringup/worlds/amr_maze.sdf"
  - "workspace/src/amr_bringup/scripts/frontier_explorer_node.py"
  - "workspace/src/amr_bringup/maps/maze_map.yaml"
---

# Evaluation Stage 2: 8×8 Connected Maze & Frontier Exploration

Back to [[00_Dashboard_MOC]].

## Maze Geometry & BFS Verification (`generate_maze_sdf.py`)
- **Grid:** `8 × 8` cells (`1.6m × 1.6m` per cell, `12.8m × 12.8m` outer arena, `0.15m` wall thickness, `1.0m` height, `67` wall segments).
- **Entrances:**
  - **South Entrance (`↑`):** `col 3` (`x = -1.6..0.0, y = -6.4`) + `3.2m × 2.4m` entry bay (`spawn: (-0.8, -7.0, 0.05, yaw=1.5708)`).
  - **North Exit (`↑`):** `col 3` (`x = -1.6..0.0, y = +6.4`) + `3.2m × 2.4m` exit bay (`(-0.8, 7.2)`).
- **BFS Connectivity Proof:** `64/64` cells reachable from `(0, 3)`, `20`-cell solution path:
  `(0,3) -> (1,3) -> (1,4) -> (1,5) -> (1,6) -> (2,6) -> (2,7) -> (3,7) -> (4,7) -> (5,7) -> (6,7) -> (7,7) -> (7,6) -> (6,6) -> (6,5) -> (6,4) -> (6,3) -> (6,2) -> (7,2) -> (7,3)`.

## Headless Exploration Verification (`task-657`)
```bash
ros2 launch amr_bringup amr.launch.py use_sim:=true slam:=true nav:=true explore:=true world:=maze headless:=true
```
- **Timestamp Stability:** **Zero** `diff_drive_controller` `Ignoring the received message` warnings over `300 s`.
- **Exploration Progress:** Dispatched `18` distinct frontier goals across the maze interior with **`blacklisted=0`** and zero repeat-goal loops.
- **Map Output (`maze_map.{pgm,yaml,png}`):** `351 × 255 @ 0.05 m/pix` (`88 KB` `.pgm`, `3.6 KB` `.png`), strictly orthogonal (`90°`) walls with zero `15°` loop-closure skew.

![[maze_map.png]]

Related: [[Frontier_Exploration_Engine]], [[SLAM_Toolbox_and_Maps]], [[Nav2_and_RPP_Tuning]].
