---
title: "06 - Autonomous Maze Exploration Extensions (amr_bringup)"
tags:
  - amr-dev
  - codebase-audit
  - amr_bringup
  - slam_toolbox
  - nav2
  - frontier-exploration
  - gazebo-harmonic
status: complete
---

# 06 — Autonomous Maze Exploration Extensions (`amr_bringup`)

> [!info] Navigation & Context
> - **Back-links:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]
> - **Related Notes:** [[Frontier_Exploration_Engine]] · [[Eval_Stage2_Autonomous_Maze]]

This note documents the autonomous maze exploration subsystem in `amr_bringup`, covering the deterministic `8 × 8` maze world generator, Gazebo Harmonic SDF arena, maze-tuned Nav2 and `slam_toolbox` parameter profiles, RViz visualization updates, launch orchestration, and the `FrontierExplorerNode` autonomous exploration engine.

---

## 6.1 Maze World, Configuration, RViz & Launch Updates

### `scripts/generate_maze_sdf.py` & `worlds/amr_maze.sdf`
`generate_maze_sdf.py` (`neighbors`, `verify_connectivity`, `build_sdf`, `main`) deterministically constructs an `8 × 8` cell maze (`1.6 m × 1.6 m` cells, `12.8 m × 12.8 m` interior spanning `x, y ∈ [-6.4, +6.4]`, `0.15 m` wall thickness, `1.0 m` wall height):
- **Connectivity Verification:** Before writing `worlds/amr_maze.sdf`, `verify_connectivity` runs a BFS flood-fill from `(row=0, col=3)` and asserts `len(visited) == 64`, guaranteeing all 64 cells are reachable and a 20-cell solution path exists to `(row=7, col=3)`.
- **Entrance & Exit Bays:** The South outer wall (`y = -6.4`) has a `1.6 m` opening at `col 3` (`x = -1.6..0.0`) leading into a `3.2 m × 2.4 m` South entry bay (`y = -6.4..-8.8`), where the robot spawns at `(-0.8, -7.0, 0.05, yaw=1.5708)` facing North (`+Y`). The North outer wall (`y = +6.4`) has a matching `1.6 m` opening at `col 3` into a `3.2 m × 2.4 m` North exit bay (`y = +6.4..+8.8`).
- **Physics & Plugins:** `amr_maze.sdf` shares the identical `1 ms` max physics step (`real_time_factor: 1.0`) and Gazebo Harmonic system plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` with `ogre2`, `Imu`) as `amr_warehouse.sdf`.

### `config/nav2_maze_params.yaml` & `config/slam_params.yaml`
- **`config/nav2_maze_params.yaml`:** Automatically selected by `amr.launch.py` when `slam:=true` or `world:=maze`. Key parameters tuned for `1.6 m` corridors include:
  - Rectangular footprint: `footprint: "[[0.24, 0.21], [0.24, -0.21], [-0.24, -0.21], [-0.24, 0.21]]"`
  - Goal tolerances: `xy_goal_tolerance: 0.18`, `yaw_goal_tolerance: 3.14`
  - Costmap inflation: `inflation_radius: 0.36`, `cost_scaling_factor: 6.5`
  - Regulated Pure Pursuit (`RPP`): `desired_linear_vel: 0.30`, `use_velocity_scaled_lookahead_dist: true`, `use_rotate_to_heading: true`, `rotate_to_heading_angular_vel: 0.85`, `allow_reversing: false`
  - Velocity & collision pipeline: `enable_stamped_cmd_vel: true`, `velocity_smoother` at `50.0 Hz` (`velocity_timeout: 0.1`), `collision_monitor.stop_pub_timeout: 0.1`.
- **`config/slam_params.yaml`:** Configures `slam_toolbox` (`minimum_travel_distance: 0.20`, `minimum_travel_heading: 0.25`, `map_update_interval: 1.0`, `scan_buffer_size: 10`, `use_scan_barycenter: true`, `do_loop_closing: false`). Disabling loop closing prevents symmetrical `1.6 m` hallways from triggering false pose-graph rotations, relying on EKF odometry to keep maze walls orthogonal (`90°`).

### `config/amr.rviz` & `launch/amr.launch.py`
- **`config/amr.rviz`:** Sets `Fixed Frame: map`, disables `EKF Odometry` `Covariance` (`Shaft Length: 0.15`, `Head Length: 0.08`), and enables `Map` (`/map`) and `Global Plan` (`/plan`).
- **`launch/amr.launch.py` (Maze & Exploration Extensions):** Adds `world` (`warehouse` | `maze`), `explore` (`true` | `false`), and `mode` (`explore` | `navigate` | `hybrid`) launch arguments. When `world:=maze`, `ros_gz_sim/create` spawns the robot at `(-0.8, -7.0, 0.05, Y=1.5708)`. It passes `slam_params.yaml` to `slam_toolbox`, launches `frontier_explorer_node.py` saving to `maps/maze_map`, and gates `localization_launch.py` on `nav == 'true' and slam == 'false'`.

---

## 6.2 `scripts/frontier_explorer_node.py` (`FrontierExplorerNode`)

### Parameter Reference Table

| Parameter | Default | Purpose |
|---|---|---|
| `min_cluster_size` | `10` | Minimum 8-connected frontier cells (`0.50 m` at `0.05 m/cell`) to ignore tiny corner slivers |
| `obstacle_clearance_cells` | `6` | Wall clearance (`0.30 m`) for frontier cell detection |
| `snap_clearance_cells` | `7` | Wall clearance (`0.35 m`) when snapping centroid to nearest free cell |
| `w_gain` / `w_dist` | `0.4` / `2.5` | Frontier score `= (w_gain * size) - (w_dist * dist)` (nearest-branch-first) |
| `min_frontier_dist` | `0.45` | Minimum distance (`m`) from robot to consider or chain a frontier |
| `visited_radius` | `0.65` | Radius (`m`) around previously dispatched goals to suppress re-picking |
| `blacklist_radius` | `0.6` | Radius (`m`) around repeatedly failed goals to permanently skip |
| `progress_timeout_sec` / `min_progress_m` | `12.0` / `0.12` | Stall detector: cancel goal if robot moves `< 0.12 m` in `12.0 s` |
| `map_save_path` | `/home/dev/ws/src/amr_bringup/maps/maze_map` | Output prefix for `map_saver_cli` (`.pgm`, `.yaml`, `.png`) |
| `post_exit_x` / `post_exit_y` | `-0.8` / `7.2` | North exit bay waypoint dispatched once zero interior frontiers remain |

---

### `FrontierExplorerNode.__init__(self)`

1. **What the Function Is:**
   The constructor initializes `Node('frontier_explorer_node')`, declares all 13 exploration, clearance, scoring, stall-detection, and map-saving parameters listed above, and caches them into private instance attributes. It creates a `tf2_ros.Buffer` and `TransformListener` for `map -> base_footprint` pose lookups, subscribes to `/map` (`OccupancyGrid`, queue depth `5`), instantiates an `ActionClient` for `/navigate_to_pose` (`NavigateToPose`) and a `GetState` service client for `/bt_navigator/get_state`, initializes goal-tracking/visited/blacklist state lists, and starts a `1.0 s` periodic timer bound to `_explore_tick`.
2. **Role & Purpose:**
   It establishes the non-blocking, pure unknown-space exploration state machine and wires the TF2, lifecycle, and Nav2 action interfaces needed to autonomously map an unknown maze from start to exit.
3. **Why It Was Necessary:**
   Earlier iterations that used exit-attraction weights caused the robot to rush through the shortest corridor to the exit without mapping side branches. Parameterizing pure unknown-space weights (`w_gain`, `w_dist`), clearances, and visited/blacklist radii in `__init__` ensures complete coverage and easy launch-time tuning without editing Python code.
4. **Alternative Approaches Considered:**
   We considered hardcoding exit-attraction heuristics or running a blocking `while rclpy.ok()` loop inside `main()` with synchronous sleep calls. Blocking loops stall TF buffer updates and Nav2 action feedback callbacks in single-threaded executors.
5. **Why the Implemented Approach Was Chosen:**
   A parameterized, `1 Hz` timer-driven state machine keeps TF2 transform buffering, `bt_navigator` lifecycle polling, and asynchronous Nav2 action callbacks responsive inside a single `rclpy` executor.

---

### `FrontierExplorerNode._map_callback(self, msg: OccupancyGrid)`

1. **What the Function Is:**
   `_map_callback` is a lightweight subscription callback on `/map` that simply assigns `self._latest_map = msg`.
2. **Role & Purpose:**
   It caches the latest occupancy grid emitted by `slam_toolbox` so that `_explore_tick` can run frontier extraction on a deterministic `1 Hz` cadence.
3. **Why It Was Necessary:**
   `slam_toolbox` publishes `/map` asynchronously and sometimes in rapid bursts during turns; executing NumPy array conversions and BFS clustering directly inside `_map_callback` would couple map publication frequency to heavy CPU work.
4. **Alternative Approaches Considered:**
   Running `_detect_frontiers` and goal dispatch synchronously inside `_map_callback` every time a grid arrives.
5. **Why the Implemented Approach Was Chosen:**
   Decoupling `/map` ingestion (pointer assignment) from `1 Hz` timer evaluation eliminates CPU spikes and guarantees predictable executor responsiveness for TF and Nav2 callbacks.

---

### `FrontierExplorerNode._get_robot_pose(self)`

1. **What the Function Is:**
   `_get_robot_pose` queries `self._tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2))` and returns `(x, y)` in the `map` frame, returning `None` if a `tf2_ros.TransformException` is raised during startup.
2. **Role & Purpose:**
   It provides the robot's authoritative global `(x, y)` position in `map` coordinates for frontier distance scoring, arrival chaining, and stall detection.
3. **Why It Was Necessary:**
   `slam_toolbox` continuously updates the `map -> odom` transform to correct odometry drift; reading raw `/odometry/filtered` (`odom` frame) would diverge from the `map`-frame coordinates of `/map` frontier cells and Nav2's `global_costmap`.
4. **Alternative Approaches Considered:**
   Subscribing directly to `/odometry/filtered` and using `odom`-frame poses for distance checks.
5. **Why the Implemented Approach Was Chosen:**
   Direct `map -> base_footprint` TF2 lookup stays 100% consistent with `slam_toolbox` and Nav2's `NavigateToPose` goal frame.

---

### `_is_blacklisted`, `_is_visited`, `_record_failure`, `_is_goal_lethal`, & `_in_maze_bounds`

1. **What the Functions Are:**
   These five geometric and state-tracking predicates filter candidate frontiers and monitor active goals:
   - `_is_blacklisted(x, y)`: Returns `True` if `(x, y)` lies within `blacklist_radius` (`0.6 m`) of any permanently blacklisted coordinate.
   - `_is_visited(x, y, cluster_size)`: Checks Euclidean distance against `_visited_goals` (`<= 0.65 m`), suppressing re-selection unless `cluster_size` grew substantially (`cluster_size > max(1.5 * prev_size, prev_size + 15)`).
   - `_record_failure(x, y)`: Increments failure count near `(x, y)` and moves the coordinate to `_blacklist` after 2 failures.
   - `_is_goal_lethal(grid_msg, wx, wy)`: Converts `(wx, wy)` to grid indices and returns `True` if the occupancy value is `>= 90` (wall/obstacle).
   - `_in_maze_bounds(mx, my)`: Transforms `map`-frame `(mx, my)` into Gazebo world coordinates `(gx, gy)` (accounting for spawn offset) and checks `gx ∈ [-6.1, 6.1]` and `gy ∈ [-6.1, 6.1]`.
2. **Role & Purpose:**
   Together, they prevent infinite dead-end loops where Nav2 reports `STATUS_SUCCEEDED` near a tiny occluded corner sliver, prune unreachable frontiers, abort goals that turn out to lie inside newly mapped walls, and keep exploration strictly inside the `8 × 8` maze interior.
3. **Why They Were Necessary:**
   Without `_is_visited`, Nav2 reaching `xy_goal_tolerance` (`0.18 m`) before a tiny occluded `-1` corner shadow would return `STATUS_SUCCEEDED` (never blacklisting the goal) and re-pick the exact same corner infinitely. Without `_in_maze_bounds`, the open South entrance bay (`y < -6.1`) and North exit bay (`y > +6.1`) would generate infinite exterior frontiers outside the arena.
4. **Alternative Approaches Considered:**
   We considered blacklisting only on `STATUS_ABORTED`, running unbounded frontier search across the entire `OccupancyGrid`, or canceling active goals on every map update.
5. **Why the Implemented Approach Was Chosen:**
   Recording every dispatched goal in `_visited_goals`, clamping candidates to `[-6.1, 6.1]²`, and canceling active goals *only* on lethal cells or true stalls (`12 s`) eliminates both infinite corner circling and `status 5` goal-cancellation thrashing.

---

### `FrontierExplorerNode._detect_frontiers(self, grid_msg: OccupancyGrid)`

1. **What the Function Is:**
   `_detect_frontiers` reshapes `grid_msg.data` into a 2D `np.int16` array `(height, width)`, creates boolean masks for `free (0 <= grid < 50)`, `unknown (grid == -1)`, and `occupied (grid >= 50)`, dilates `unknown` across an 8-connected neighborhood to find free cells bordering unknown space, and dilates `occupied` by `obstacle_clearance_cells` (`6` cells = `0.30 m`) to exclude wall-hugging cells. It then clusters contiguous frontier cells via `collections.deque` BFS, discards clusters smaller than `min_cluster_size` (`10` cells), computes each cluster's centroid, snaps it to the nearest safe free cell (`snap_clearance_cells = 7`), and filters by `_in_maze_bounds`, `_is_blacklisted`, and `_is_visited`.
2. **Role & Purpose:**
   It extracts safe, Nav2-reachable exploration targets along the free/unknown boundary of the evolving SLAM map.
3. **Why It Was Necessary:**
   Raw geometric centroids of L-shaped or concave frontier clusters frequently land inside unknown (`-1`) or occupied (`100`) wall cells, causing Nav2's `NavfnPlanner` to reject the goal immediately.
4. **Alternative Approaches Considered:**
   We considered pure Python nested `for`-loops over every grid cell (too slow on large maps) or dispatching raw cluster centroids without free-cell snapping.
5. **Why the Implemented Approach Was Chosen:**
   Vectorized NumPy slicing runs in milliseconds even on high-resolution grids, while BFS clustering + `snap_clearance_cells` free-cell snapping guarantees every candidate goal lies in traversable free space.

---

### `FrontierExplorerNode._send_nav_goal`, `_goal_response_cb`, & `_goal_result_cb`

1. **What the Functions Are:**
   `_send_nav_goal(x, y)` constructs a `NavigateToPose.Goal` in frame `"map"`, records `(x, y)` in `_visited_goals`, increments `_goals_dispatched`, resets the stall-detection anchor, and calls `self._nav_client.send_goal_async(...)` with `_goal_response_cb`. `_goal_response_cb` stores `_goal_handle` if accepted (or calls `_record_failure` if rejected) and attaches `_goal_result_cb`. `_goal_result_cb` resets `_goal_active = False` and ignores intentional `status == 5` (`STATUS_CANCELED`) results from smooth goal chaining while calling `_record_failure` on aborts (`status != 4 and status != 5`).
2. **Role & Purpose:**
   They manage the full asynchronous Nav2 `NavigateToPose` action lifecycle without blocking the `1 Hz` exploration timer.
3. **Why They Were Necessary:**
   Treating intentional `status == 5` cancellations (used when chaining to a closer frontier within `0.45 m` of the current goal) as navigation failures would falsely blacklist valid corridors and leave portions of the maze unexplored.
4. **Alternative Approaches Considered:**
   Using Nav2 Simple Commander's synchronous `BasicNavigator.goToPose()` polling loop.
5. **Why the Implemented Approach Was Chosen:**
   Native `rclpy.action.ActionClient` callbacks integrate cleanly with non-blocking `1 Hz` stall monitoring, lethal-cell checks, and smooth goal chaining.

---

### `FrontierExplorerNode._finish_exploration(self)`

1. **What the Function Is:**
   Called once `_detect_frontiers` returns an empty list inside `[-6.1, 6.1]²`, `_finish_exploration` sets `_exploration_finished = True` and `_exiting_maze = True`, logs summary metrics, runs `ros2 run nav2_map_server map_saver_cli -f <map_save_path>` via `subprocess.run` to persist `maze_map.pgm` and `maze_map.yaml`, converts `.pgm` to `.png` using `PIL.Image`, and dispatches `_send_nav_goal(_post_exit_x, _post_exit_y)` (`-0.8, 7.2`) to drive the robot out through the North exit bay.
2. **Role & Purpose:**
   It persists the completed SLAM occupancy grid to disk and executes the final autonomous exit maneuver once the entire interior maze has been mapped.
3. **Why It Was Necessary:**
   Waiting until zero interior frontiers remain before saving and exiting guarantees a complete, fully explored map of all 64 maze cells rather than a partial single-corridor trace.
4. **Alternative Approaches Considered:**
   Saving the map on a fixed timer or exiting immediately as soon as the North exit bay becomes visible on LiDAR.
5. **Why the Implemented Approach Was Chosen:**
   Triggering `map_saver_cli` + North exit dispatch on frontier exhaustion produces a deterministic, repeatable completion criterion and preserves both ROS-compatible `.pgm/.yaml` and human-viewable `.png` artifacts.

---

### `_check_bt_active`, `_bt_state_cb`, `_explore_tick`, & `main`

1. **What the Functions Are:**
   `_check_bt_active` and `_bt_state_cb` asynchronously poll `/bt_navigator/get_state` until Nav2 reports `state.id == 3` (`ACTIVE`). Once active, `_explore_tick` runs at `1 Hz`: if `_goal_active`, it checks whether the robot is within `0.45 m` of the active goal (allowing smooth chaining), whether the goal became lethal (`_is_goal_lethal`), or whether the robot has stalled (`< 0.12 m` progress over `12.0 s`), canceling and blacklisting on stall/lethal. When idle, it scores all interior frontiers via `(w_gain * size) - (w_dist * dist)` (`dist >= 0.45 m`), dispatches the top candidate, or calls `_finish_exploration()` when none remain. `main()` initializes `rclpy`, spins `FrontierExplorerNode`, and cleans up on shutdown.
2. **Role & Purpose:**
   They form the core nearest-branch-first autonomous exploration loop and ROS 2 process entry point.
3. **Why They Were Necessary:**
   Dispatching `NavigateToPose` before `bt_navigator` finishes lifecycle activation causes startup goal rejections. Meanwhile, nearest-branch scoring (`w_dist = 2.5, w_gain = 0.4`) clears nearby dead ends systematically without costly cross-maze backtracking.
4. **Alternative Approaches Considered:**
   Fixed-interval goal preemption (canceling every few seconds) or global largest-frontier-first (`w_gain >> w_dist`) scoring.
5. **Why the Implemented Approach Was Chosen:**
   Lifecycle-gated nearest-branch-first exploration with `12 s` stall recovery delivers smooth, complete `8 × 8` maze coverage without `status 5` thrashing.
