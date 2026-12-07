---
title: "Evaluation Stage 1: Warehouse Sim, Nav2 & Safety Verification"
tags: [amr, ros2-jazzy, evaluation, verification, warehouse]
status: active
source_files:
  - "docs/eval1/sim_verification.md"
  - "docs/eval1/EVALUATION_DEMO_SCRIPT.md"
  - "docs/eval1/tf_tree.pdf"
---

# Evaluation Stage 1: Warehouse Sim, Nav2 & Safety Verification

Back to [[00_Dashboard_MOC]].

## Verified Metrics (`use_sim:=true slam:=false nav:=true`)
- **Build:** `colcon build --symlink-install` passed across `amr_safety`, `amr_hardware`, `amr_bringup` (0 errors).
- **Controllers:** `joint_state_broadcaster` (`active`), `diff_drive_controller` (`active`).
- **Lifecycle:** `/amcl` (`active [3]`), `/bt_navigator` (`active [3]`), `map_server` loaded `warehouse_map.pgm` (`197 × 197 @ 0.05 m/cell`).
- **Topic Rates (`ros2 topic hz`):**
  - `/clock`: `1007.175 Hz`
  - `/scan`: `10.000 Hz`
  - `/imu/data`: `99.960 Hz`
  - `/odometry/filtered`: `50.053 Hz`
- **TF Tree:** `map -> odom` (`10.204 Hz`), `odom -> base_footprint` (`50.199 Hz`). See `assets/tf_tree.pdf`.
- **Autonomous Nav2 Goal (`NavigateToPose` to `(1.2, 0.0)`):** `SUCCEEDED` (`error_code: 0`, final odom `(1.0613, -0.0113)`).
- **Fault Injection (`/scan` drop while driving at `0.35 m/s`):**
  - `/safety/estop = true`, robot halted (`linear.x = 3.17e-5 m/s`), `/diagnostics = ERROR (LiDAR /scan timeout)`.
  - Restored `/scan` + `/safety/reset` → `/safety/estop = false`, motion resumed (`0.3506 m/s`).

![[warehouse_map.png]]

Related: [[Eval_Stage2_Autonomous_Maze]], [[Fault_Injection_Runbook]].
