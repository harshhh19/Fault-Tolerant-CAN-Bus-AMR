---
title: "Developer Workflow, Aliases & Launch Matrix"
tags: [amr, ros2-jazzy, workflow, cli]
status: active
source_files:
  - "dev.sh"
  - "dev.ps1"
  - "docker/ros_env.sh"
  - "docker/selftest.sh"
  - "workspace/src/amr_bringup/launch/amr.launch.py"
---

# Developer Workflow, Aliases & Launch Matrix

Back to [[00_Dashboard_MOC]].

## Container Entry (`dev.sh` / `dev.ps1`)
`dev.sh` detects WSL2 vs. Linux, populates `.env` with host UID/GIDs, runs `xhost +local:docker`, and composes overlays:
- `./dev.sh` / `./dev.sh shell`: Build if needed, start container, open `bash` at `/home/dev/ws`.
- `./dev.sh up | down | status`: Manage container lifecycle.
- `./dev.sh exec <cmd...>`: Run a one-shot command inside `amr-dev`.
- `./dev.sh doctor [--sim]`: Runs `amr-selftest` (`docker/selftest.sh`) verifying 19 ROS packages, `rmw_cyclonedds_cpp`, CLI tools, OpenGL renderer, and optional 300-iteration headless `gz sim`.

## Container Shell Aliases (`docker/ros_env.sh`)
- `cb`: `colcon build --symlink-install --event-handlers console_cohesion+`
- `cbs <pkg>`: `colcon build --symlink-install --packages-select <pkg>`
- `ct`: `colcon test && colcon test-result --verbose`
- `rdi`: `rosdep install --from-paths src --ignore-src -r -y`
- `src`: `. ~/ws/install/setup.bash`

## `amr.launch.py` Arguments & Matrix

| Argument | Default | Description |
|---|---|---|
| `use_sim` | `true` | `true`: Gazebo Harmonic; `false`: SocketCAN hardware |
| `world` | `warehouse` | `warehouse` (`amr_warehouse.sdf`) or `maze` (`amr_maze.sdf`) |
| `slam` | `false` | `true`: `slam_toolbox` (`slam_params.yaml`); `false`: `localization_launch.py` (`amcl`) when `nav:=true` |
| `nav` | `false` | Launch Nav2 stack (`nav2_maze_params.yaml` if `slam:=true` or `world:=maze`, else `nav2_params.yaml`) |
| `explore` | `false` | Launch `frontier_explorer_node.py` |
| `mode` | `explore` | 3-mode switch: `explore` (autonomous frontier), `navigate` (manual `/goal_pose`), `hybrid` (auto + `/explore/enable` & `/goal_pose` preemption) |
| `rviz` | `true` | Launch RViz2 (`config/amr.rviz`) |
| `headless` | `false` | `true`: Gazebo server-only (`-s -r`) |
| `can_interface` | `can0` | SocketCAN device when `use_sim:=false` (`can0` or `vcan0`) |
| `can_timeout_ms` | `100` | CAN RX heartbeat timeout before `SocketCanSystemInterface` faults |

Related: [[Docker_and_Overlays]], [[Eval_Stage1_Warehouse]], [[Eval_Stage2_Autonomous_Maze]].
