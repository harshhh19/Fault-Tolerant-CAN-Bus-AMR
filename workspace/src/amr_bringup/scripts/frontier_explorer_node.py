#!/usr/bin/env python3
"""Autonomous unknown-space frontier explorer for ROS 2 Jazzy + Nav2."""

from collections import deque
import math
import subprocess
from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
from PIL import Image
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
import tf2_ros


class FrontierExplorerNode(Node):
    """Explores unknown maze frontiers via /map and dispatches NavigateToPose goals."""

    def __init__(self) -> None:
        super().__init__('frontier_explorer_node')

        self.declare_parameter('min_cluster_size', 10)
        self.declare_parameter('obstacle_clearance_cells', 6)
        self.declare_parameter('snap_clearance_cells', 7)
        self.declare_parameter('w_gain', 0.4)
        self.declare_parameter('w_dist', 2.5)
        self.declare_parameter('min_frontier_dist', 0.45)
        self.declare_parameter('visited_radius', 0.65)
        self.declare_parameter('blacklist_radius', 0.6)
        self.declare_parameter('progress_timeout_sec', 12.0)
        self.declare_parameter('min_progress_m', 0.12)
        self.declare_parameter('map_save_path', '/home/dev/ws/src/amr_bringup/maps/maze_map')
        self.declare_parameter('post_exit_x', -0.8)
        self.declare_parameter('post_exit_y', 7.2)

        self._min_cluster = int(self.get_parameter('min_cluster_size').value)
        self._clearance = int(self.get_parameter('obstacle_clearance_cells').value)
        self._snap_clearance = int(self.get_parameter('snap_clearance_cells').value)
        self._w_gain = float(self.get_parameter('w_gain').value)
        self._w_dist = float(self.get_parameter('w_dist').value)
        self._min_dist = float(self.get_parameter('min_frontier_dist').value)
        self._visited_r = float(self.get_parameter('visited_radius').value)
        self._blacklist_r = float(self.get_parameter('blacklist_radius').value)
        self._prog_timeout = float(self.get_parameter('progress_timeout_sec').value)
        self._min_prog = float(self.get_parameter('min_progress_m').value)
        self._map_save_path = str(self.get_parameter('map_save_path').value)
        self._post_exit_x = float(self.get_parameter('post_exit_x').value)
        self._post_exit_y = float(self.get_parameter('post_exit_y').value)

        self._latest_map: Optional[OccupancyGrid] = None
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._map_sub = self.create_subscription(
            OccupancyGrid, '/map', self._map_callback, 5
        )
        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self._bt_active = False
        self._bt_check_pending = False

        self._goal_active = False
        self._goal_handle = None
        self._current_goal_xy: Optional[Tuple[float, float]] = None
        self._progress_anchor_xy: Optional[Tuple[float, float]] = None
        self._progress_anchor_time = None

        self._failure_counts: List[Tuple[float, float, int]] = []
        self._blacklist: List[Tuple[float, float]] = []
        self._visited_goals: List[Tuple[float, float, int, float]] = []
        self._current_goal_size: int = 0
        self._goals_dispatched = 0
        self._exploration_finished = False
        self._exiting_maze = False

        self._timer = self.create_timer(1.0, self._explore_tick)
        self.get_logger().info('FrontierExplorerNode initialized (full unknown-space exploration).')

    def _map_callback(self, msg: OccupancyGrid) -> None:
        self._latest_map = msg

    def _get_robot_pose(self) -> Optional[Tuple[float, float]]:
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(),
                timeout=Duration(seconds=0.2),
            )
            return (tf.transform.translation.x, tf.transform.translation.y)
        except tf2_ros.TransformException:
            return None

    def _is_blacklisted(self, x: float, y: float) -> bool:
        return any(math.hypot(x - bx, y - by) <= self._blacklist_r for bx, by in self._blacklist)

    def _is_visited(self, x: float, y: float, cluster_size: int) -> bool:
        for vx, vy, prev_size, _ in self._visited_goals:
            if math.hypot(x - vx, y - vy) <= self._visited_r:
                # Allow re-visiting only if cluster grew significantly (> 1.5x)
                if cluster_size <= max(int(prev_size * 1.5), prev_size + 15):
                    return True
        return False

    def _record_failure(self, x: float, y: float) -> None:
        for i, (fx, fy, cnt) in enumerate(self._failure_counts):
            if math.hypot(x - fx, y - fy) <= self._blacklist_r:
                new_cnt = cnt + 1
                self._failure_counts[i] = (fx, fy, new_cnt)
                if new_cnt >= 2:
                    self._blacklist.append((fx, fy))
                    self.get_logger().warn(
                        f'Blacklisted frontier ({fx:.2f}, {fy:.2f}) after {new_cnt} failures.'
                    )
                return
        self._failure_counts.append((x, y, 1))

    def _is_goal_lethal(self, grid_msg: OccupancyGrid, wx: float, wy: float) -> bool:
        res = grid_msg.info.resolution
        col = int((wx - grid_msg.info.origin.position.x) / res)
        row = int((wy - grid_msg.info.origin.position.y) / res)
        if 0 <= col < grid_msg.info.width and 0 <= row < grid_msg.info.height:
            return grid_msg.data[row * grid_msg.info.width + col] >= 90
        return False

    def _in_maze_bounds(self, mx: float, my: float) -> bool:
        # Map origin is at Gazebo (-0.8, -7.0, yaw=+pi/2): gx = -0.8 - my, gy = -7.0 + mx
        gx = -0.8 - my
        gy = -7.0 + mx
        return (-6.1 <= gx <= 6.1) and (-6.1 <= gy <= 6.1)

    def _detect_frontiers(
        self, grid_msg: OccupancyGrid
    ) -> List[Tuple[float, float, int]]:
        w = grid_msg.info.width
        h = grid_msg.info.height
        res = grid_msg.info.resolution
        ox = grid_msg.info.origin.position.x
        oy = grid_msg.info.origin.position.y

        grid = np.asarray(grid_msg.data, dtype=np.int16).reshape((h, w))
        free = grid == 0
        unknown = grid == -1
        occupied = grid >= 90

        pad_u = np.pad(unknown, 1, mode='constant', constant_values=False)
        adj_unknown = (
            pad_u[0:h, 0:w] | pad_u[0:h, 1:w + 1] | pad_u[0:h, 2:w + 2]
            | pad_u[1:h + 1, 0:w] | pad_u[1:h + 1, 2:w + 2]
            | pad_u[2:h + 2, 0:w] | pad_u[2:h + 2, 1:w + 1] | pad_u[2:h + 2, 2:w + 2]
        )

        c = self._clearance
        pad_o = np.pad(occupied, c, mode='constant', constant_values=False)
        near_obstacle = np.zeros((h, w), dtype=bool)
        for dr in range(2 * c + 1):
            for dc in range(2 * c + 1):
                near_obstacle |= pad_o[dr:dr + h, dc:dc + w]

        sc_c = self._snap_clearance
        pad_so = np.pad(occupied, sc_c, mode='constant', constant_values=False)
        near_snap_obstacle = np.zeros((h, w), dtype=bool)
        for dr in range(2 * sc_c + 1):
            for dc in range(2 * sc_c + 1):
                near_snap_obstacle |= pad_so[dr:dr + h, dc:dc + w]
        safe_snap_free = free & (~near_snap_obstacle)

        frontier_mask = free & adj_unknown & (~near_obstacle)
        visited = np.zeros((h, w), dtype=bool)
        clusters: List[Tuple[float, float, int]] = []

        ys, xs = np.nonzero(frontier_mask)
        for sr, sc in zip(ys.tolist(), xs.tolist()):
            if visited[sr, sc]:
                continue
            queue = deque([(sr, sc)])
            visited[sr, sc] = True
            cells: List[Tuple[int, int]] = []

            while queue:
                r, col = queue.popleft()
                cells.append((r, col))
                for nr in range(max(0, r - 1), min(h, r + 2)):
                    for nc in range(max(0, col - 1), min(w, col + 2)):
                        if not visited[nr, nc] and frontier_mask[nr, nc]:
                            visited[nr, nc] = True
                            queue.append((nr, nc))

            if len(cells) < self._min_cluster:
                continue

            mean_r = sum(p[0] for p in cells) / len(cells)
            mean_c = sum(p[1] for p in cells) / len(cells)
            safe_cells = [p for p in cells if safe_snap_free[p[0], p[1]]]
            snap_pool = safe_cells if safe_cells else cells
            best_r, best_c = min(
                snap_pool, key=lambda p: (p[0] - mean_r) ** 2 + (p[1] - mean_c) ** 2
            )
            wx = ox + (best_c + 0.5) * res
            wy = oy + (best_r + 0.5) * res
            csize = len(cells)
            if (
                self._in_maze_bounds(wx, wy)
                and not self._is_blacklisted(wx, wy)
                and not self._is_visited(wx, wy, csize)
            ):
                clusters.append((wx, wy, csize))

        return clusters

    def _send_nav_goal(self, x: float, y: float, cluster_size: int = 0) -> None:
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0

        self._goal_active = True
        self._goals_dispatched += 1
        self._current_goal_xy = (x, y)
        self._current_goal_size = cluster_size
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if not self._exiting_maze:
            self._visited_goals.append((x, y, cluster_size, now_sec))
        self._progress_anchor_time = self.get_clock().now()
        self._progress_anchor_xy = self._get_robot_pose()

        future = self._nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(f'Goal rejected: {self._current_goal_xy}')
            if self._current_goal_xy and not self._exiting_maze:
                self._record_failure(*self._current_goal_xy)
            self._goal_active = False
            self._goal_handle = None
            return

        self._goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._goal_result_cb)

    def _goal_result_cb(self, future) -> None:
        status = future.result().status
        # status 4 = SUCCEEDED, 5 = CANCELED (smooth chaining)
        if status not in (4, 5) and self._current_goal_xy and not self._exiting_maze:
            self.get_logger().warn(
                f'Goal {self._current_goal_xy} failed with status {status}'
            )
            self._record_failure(*self._current_goal_xy)
        elif self._exiting_maze and status == 4:
            self.get_logger().info('EXPLORATION_DONE: Maze exit bay reached; halting permanently.')
            self._timer.cancel()
        self._goal_active = False
        self._goal_handle = None

    def _finish_exploration(self) -> None:
        self._exploration_finished = True
        self.get_logger().info('Maze exploration complete; saving map and exiting North bay.')
        try:
            subprocess.run(
                [
                    'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                    '-f', self._map_save_path,
                    '--ros-args', '-p', 'use_sim_time:=true',
                ],
                timeout=10.0,
                check=False,
            )
            Image.open(f'{self._map_save_path}.pgm').save(f'{self._map_save_path}.png')
            self.get_logger().info(f'Saved {self._map_save_path}.{{pgm,yaml,png}}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Map save failed: {exc}')

        self._exiting_maze = True
        self._send_nav_goal(self._post_exit_x, self._post_exit_y)

    def _check_bt_active(self) -> None:
        if self._bt_active or self._bt_check_pending:
            return
        if not self._bt_state_client.service_is_ready():
            return
        self._bt_check_pending = True
        fut = self._bt_state_client.call_async(GetState.Request())
        fut.add_done_callback(self._bt_state_cb)

    def _bt_state_cb(self, future) -> None:
        self._bt_check_pending = False
        try:
            res = future.result()
            if res and res.current_state.id == 3:
                self._bt_active = True
                self.get_logger().info('bt_navigator is ACTIVE; starting full-maze exploration.')
        except Exception:  # noqa: BLE001
            pass

    def _explore_tick(self) -> None:
        if self._exploration_finished:
            return
        if not self._bt_active:
            self._check_bt_active()
            return
        if self._latest_map is None or not self._nav_client.server_is_ready():
            return
        pose = self._get_robot_pose()
        if pose is None:
            return

        rx, ry = pose
        # If robot crossed y_world >= 6.2 (rx >= 13.2 in map frame), exit & halt permanently
        if (-7.0 + rx) >= 6.2 and self._goals_dispatched > 0:
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
            self._goal_active = False
            self._goal_handle = None
            self._finish_exploration()
            return

        if self._goal_active and self._current_goal_xy is not None:
            gx, gy = self._current_goal_xy
            dist_to_goal = math.hypot(gx - rx, gy - ry)

            # (a) Smoothly chain when within 0.45m of current frontier
            if dist_to_goal <= 0.45:
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async()
                self._goal_active = False
                self._goal_handle = None
            # (b) Cancel if goal cell became lethal in /map
            elif self._is_goal_lethal(self._latest_map, gx, gy):
                self.get_logger().warn(f'Goal ({gx:.2f}, {gy:.2f}) became lethal; blacklisting & replanning.')
                self._record_failure(gx, gy)
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async()
                self._goal_active = False
                self._goal_handle = None
            # (c) Only cancel on true stall (<0.12m net displacement over 12.0s)
            elif self._progress_anchor_xy is not None and self._progress_anchor_time is not None:
                moved = math.hypot(
                    rx - self._progress_anchor_xy[0],
                    ry - self._progress_anchor_xy[1],
                )
                elapsed = (self.get_clock().now() - self._progress_anchor_time).nanoseconds / 1e9
                if moved >= self._min_prog:
                    self._progress_anchor_xy = pose
                    self._progress_anchor_time = self.get_clock().now()
                elif elapsed > self._prog_timeout:
                    self.get_logger().warn(
                        f'True stall on ({gx:.2f}, {gy:.2f}) (<{self._min_prog}m in {elapsed:.1f}s); blacklisting.'
                    )
                    self._record_failure(gx, gy)
                    if self._goal_handle is not None:
                        self._goal_handle.cancel_goal_async()
                    self._goal_active = False
                    self._goal_handle = None
            return

        frontiers = [
            f for f in self._detect_frontiers(self._latest_map)
            if math.hypot(f[0] - rx, f[1] - ry) >= self._min_dist
        ]
        if not frontiers:
            if self._goals_dispatched > 0:
                self._finish_exploration()
            return

        best_x, best_y, best_size = max(
            frontiers,
            key=lambda f: (self._w_gain * f[2]) - (self._w_dist * math.hypot(f[0] - rx, f[1] - ry)),
        )
        dist = math.hypot(best_x - rx, best_y - ry)
        self.get_logger().info(
            f'Frontiers={len(frontiers)} | goal=({best_x:.2f}, {best_y:.2f}) '
            f'[size={best_size}, dist={dist:.2f}m, visited={len(self._visited_goals)}, '
            f'blacklisted={len(self._blacklist)}]'
        )
        self._send_nav_goal(best_x, best_y, best_size)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
