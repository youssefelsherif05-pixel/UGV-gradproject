#!/usr/bin/env python3

from collections import deque
import math
import os
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DriveOnHeading, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, TransformException


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('clearance_m', 0.30)
        self.declare_parameter('coverage_spacing_m', 0.85)

        self.grid = None
        self.info = None
        self.busy = False
        self.done = False
        self.mode = (
            'entry' if os.environ.get('UGV_AUTO_ENTRY') == '1' else 'frontier'
        )
        self.entry_origin = None
        self.entry_yaw = None
        self.indoor_mask = None
        self.entry_waiting = False
        self.entry_creeping = False
        self.entry_creep_failed = False
        self.entry_step_grid = None
        self.quiet_checks = 0
        self.attempts = []       # (world_x, world_y, unknown_cells_at_attempt)
        self.visited = []        # positions the robot actually passed
        self.coverage_start_unknown = None
        self.goal_handle = None
        self.paused = False
        self.inspection_hold = False
        self.cancel_requested = False
        self.best_distance = float('inf')
        self.last_progress = time.monotonic()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.drive = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(
            Bool, '/manual_mode', self.on_manual_mode, 10)
        self.create_subscription(Bool, '/mission_view/hold', self.on_inspection_hold, 1)
        self.timer = self.create_timer(2.0, self.tick)

    def on_manual_mode(self, msg):
        if msg.data == self.paused:
            return
        self.paused = msg.data
        if self.paused:
            self.get_logger().info('Paused for PS5 manual control')
            if self.goal_handle is not None and not self.cancel_requested:
                self.cancel_requested = True
                self.goal_handle.cancel_goal_async()
        else:
            self.get_logger().info('Exploration resumed')

    def on_inspection_hold(self, msg):
        if msg.data == self.inspection_hold:
            return
        self.inspection_hold = msg.data
        if msg.data and self.goal_handle is not None and not self.cancel_requested:
            self.cancel_requested = True
            if self.attempts and not self.entry_creeping:
                self.attempts.pop()
            self.goal_handle.cancel_goal_async()

    def map_callback(self, msg):
        self.grid = np.asarray(msg.data, dtype=np.int16).reshape(
            msg.info.height, msg.info.width)
        self.info = msg.info

    def robot_xy(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            p = transform.transform.translation
            if self.mode == 'entry' and self.entry_origin is None:
                q = transform.transform.rotation
                self.entry_origin = (p.x, p.y)
                self.entry_yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y),
                    1 - 2 * (q.y * q.y + q.z * q.z),
                )
            return (p.x, p.y)
        except TransformException:
            return None

    def world(self, x, y):
        return (
            self.info.origin.position.x + (x + 0.5) * self.info.resolution,
            self.info.origin.position.y + (y + 0.5) * self.info.resolution,
        )

    def cell(self, xy):
        return (
            int((xy[0] - self.info.origin.position.x) / self.info.resolution),
            int((xy[1] - self.info.origin.position.y) / self.info.resolution),
        )

    @staticmethod
    def inflate(blocked, radius):
        """Mark cells within radius grid cells of a blocked cell."""
        h, w = blocked.shape
        result = np.zeros_like(blocked)
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy > radius * radius:
                    continue
                destination_y = slice(max(0, dy), min(h, h + dy))
                destination_x = slice(max(0, dx), min(w, w + dx))
                source_y = slice(max(0, -dy), min(h, h - dy))
                source_x = slice(max(0, -dx), min(w, w - dx))
                result[destination_y, destination_x] |= blocked[
                    source_y, source_x]
        return result

    def reachable(self, safe, robot):
        h, w = safe.shape
        distances = np.full((h, w), -1, dtype=np.int32)
        rx, ry = self.cell(robot)
        in_map = 0 <= rx < w and 0 <= ry < h
        if not in_map and self.mode != 'entry':
            return distances

        # The LiDAR can be inside the map before the robot center is.
        if not in_map or not safe[ry, rx]:
            ys, xs = np.nonzero(safe)
            if not len(xs):
                return distances
            nearest = np.argmin((xs - rx) ** 2 + (ys - ry) ** 2)
            if math.hypot(int(xs[nearest]) - rx, int(ys[nearest]) - ry) * \
                    self.info.resolution > 0.65:
                return distances
            rx, ry = int(xs[nearest]), int(ys[nearest])

        queue = deque([(rx, ry)])
        distances[ry, rx] = 0
        while queue:
            x, y = queue.popleft()
            for nx, ny in ((x - 1, y), (x + 1, y),
                           (x, y - 1), (x, y + 1)):
                if (0 <= nx < w and 0 <= ny < h
                        and safe[ny, nx] and distances[ny, nx] < 0):
                    distances[ny, nx] = distances[y, x] + 1
                    queue.append((nx, ny))
        return distances

    def frontier_groups(self):
        free = (self.grid >= 0) & (self.grid <= 20)
        unknown_cells = self.grid == -1
        if self.indoor_mask is not None:
            free &= self.indoor_mask
            unknown_cells &= self.indoor_mask
        unknown = np.pad(unknown_cells, 1, constant_values=False)
        h, w = free.shape
        edge = np.zeros_like(free)
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1),
                       (-1, -1), (-1, 1), (1, -1), (1, 1)):
            edge |= unknown[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
        edge &= free

        groups = []
        seen = np.zeros_like(edge)
        for y, x in zip(*np.nonzero(edge)):
            if seen[y, x]:
                continue
            queue = deque([(int(x), int(y))])
            seen[y, x] = True
            group = []
            while queue:
                px, py = queue.popleft()
                group.append((px, py))
                for nx, ny in ((px - 1, py), (px + 1, py),
                               (px, py - 1), (px, py + 1),
                               (px - 1, py - 1), (px + 1, py - 1),
                               (px - 1, py + 1), (px + 1, py + 1)):
                    if (0 <= nx < w and 0 <= ny < h
                            and edge[ny, nx] and not seen[ny, nx]):
                        seen[ny, nx] = True
                        queue.append((nx, ny))
            if len(group) >= 3:
                groups.append(group)
        return groups

    def already_tried(self, xy, unknown_count, spacing):
        return any(
            math.hypot(xy[0] - x, xy[1] - y) < spacing
            and previous_unknown - unknown_count < 100
            for x, y, previous_unknown in self.attempts
        )

    def choose_frontier(self, distances, robot, unknown_count):
        h, w = distances.shape
        radius = max(1, math.ceil(0.45 / self.info.resolution))
        offsets = [
            (dx, dy)
            for dy in range(-radius, radius + 1)
            for dx in range(-radius, radius + 1)
            if dx * dx + dy * dy <= radius * radius
        ]

        best = None
        best_score = float('inf')
        groups = self.frontier_groups()

        for group in groups:
            candidate = None
            candidate_distance = float('inf')
            # Cap the work for a very long frontier edge.
            sample_step = max(1, len(group) // 120)
            for x, y in group[::sample_step]:
                for dx, dy in offsets:
                    nx, ny = x + dx, y + dy
                    if not (0 <= nx < w and 0 <= ny < h):
                        continue
                    steps = distances[ny, nx]
                    if steps < 0 or steps >= candidate_distance:
                        continue
                    xy = self.world(nx, ny)
                    if math.dist(xy, robot) < 0.55:
                        continue
                    if self.already_tried(xy, unknown_count, 0.80):
                        continue
                    candidate = xy
                    candidate_distance = int(steps)

            if candidate is not None:
                score = (candidate_distance * self.info.resolution
                         - 0.01 * min(len(group), 100))
                if score < best_score:
                    best, best_score = candidate, score

        return best, len(groups)

    def choose_coverage(self, distances, robot, unknown_count):
        h, w = distances.shape
        spacing = self.get_parameter(
            'coverage_spacing_m').value
        stride = max(1, round(spacing / self.info.resolution))
        options = []

        for y in range(stride // 2, h, stride):
            for x in range(stride // 2, w, stride):
                if distances[y, x] < 0:
                    continue
                xy = self.world(x, y)
                if any(math.dist(xy, passed) < 0.60
                       for passed in self.visited):
                    continue
                if self.already_tried(xy, unknown_count, 0.65):
                    continue
                options.append((distances[y, x], xy))

        return min(options, default=(None, None))[1]

    def entry_coordinates(self, x, y):
        """Use the starting pose to express positions relative to the approach."""
        dx, dy = x - self.entry_origin[0], y - self.entry_origin[1]
        c, s = math.cos(self.entry_yaw), math.sin(self.entry_yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def entry_grid(self):
        h, w = self.grid.shape
        origin = self.info.origin.position
        step = self.info.resolution
        xs = origin.x + (np.arange(w) + 0.5) * step
        ys = origin.y + (np.arange(h) + 0.5) * step
        return self.entry_coordinates(xs[None, :], ys[:, None])

    def creep_toward_facade(self, robot):
        if self.entry_creep_failed or self.grid is self.entry_step_grid:
            return
        depth, _ = self.entry_coordinates(*robot)
        distance = min(0.4, 3.05 - depth)
        if distance < 0.05 or not self.drive.server_is_ready():
            if not self.entry_waiting:
                self.get_logger().warn(
                    'ENTRY: reached forward scan limit or DriveOnHeading is unavailable')
                self.entry_waiting = True
            return

        goal = DriveOnHeading.Goal()
        goal.target.x = distance
        goal.speed = 0.12
        goal.time_allowance.sec = 10
        self.entry_step_grid = self.grid
        self.entry_creeping = True
        self.busy = True
        self.cancel_requested = False
        self.goal_handle = None
        self.get_logger().info(f'ENTRY: driving straight ahead {distance:.2f} m')
        self.drive.send_goal_async(goal).add_done_callback(self.goal_response)

    def tick(self):
        if self.paused or self.inspection_hold or self.done or self.grid is None:
            return

        robot = self.robot_xy()
        if robot is None:
            return

        if not self.visited or math.dist(robot, self.visited[-1]) >= 0.20:
            self.visited.append(robot)

        if self.busy:
            if self.entry_creeping:
                return
            distance = math.dist(robot, self.target)
            if distance < self.best_distance - 0.10:
                self.best_distance = distance
                self.last_progress = time.monotonic()
            if (self.goal_handle is not None and not self.cancel_requested
                    and time.monotonic() - self.last_progress > 45.0):
                self.cancel_requested = True
                self.get_logger().warn('No progress for 45 s; cancelling goal')
                self.goal_handle.cancel_goal_async()
            return

        if not self.nav.wait_for_server(timeout_sec=0.0):
            return

        clearance = self.get_parameter('clearance_m').value
        occupied = self.grid > 20
        free = (self.grid >= 0) & (self.grid <= 20)
        safe = free & ~self.inflate(
            occupied,
            max(1, math.ceil(clearance / self.info.resolution)))
        if self.mode == 'entry':
            depth, sideways = self.entry_coordinates(*robot)
            if depth < 2.95 or abs(sideways) > 0.70:
                if abs(sideways) <= 0.70:
                    self.creep_toward_facade(robot)
                elif not self.entry_waiting:
                    self.get_logger().warn('ENTRY: robot is outside the doorway corridor')
                    self.entry_waiting = True
                return

            self.mode = 'frontier'
            self.attempts.clear()
            self.visited.clear()
            self.get_logger().info(
                'ENTRY complete: starting indoor frontier exploration')

        if self.entry_origin is not None:
            forward, sideways = self.entry_grid()
            self.indoor_mask = ((forward >= 2.40) & (forward <= 19.8)
                                & (np.abs(sideways + 2.25) <= 8.8))
            safe &= self.indoor_mask

        distances = self.reachable(safe, robot)
        unknown = self.grid == -1
        if self.indoor_mask is not None:
            unknown &= self.indoor_mask
        unknown_count = int(np.count_nonzero(unknown))

        if self.mode == 'coverage':
            if (self.coverage_start_unknown is not None
                    and self.coverage_start_unknown - unknown_count >= 100):
                self.mode = 'frontier'
                self.quiet_checks = 0
                self.get_logger().info('Map grew; rechecking frontiers')

        if self.mode == 'frontier':
            target, group_count = self.choose_frontier(
                distances, robot, unknown_count)
            if target is None:
                self.quiet_checks += 1
                if self.quiet_checks < 3:
                    return
                self.mode = 'coverage'
                self.coverage_start_unknown = unknown_count
                self.get_logger().info(
                    f'No reachable new frontier; {group_count} frontier '
                    'regions remain on the map. Starting floor coverage.')
                return
            self.quiet_checks = 0
        else:
            target = self.choose_coverage(
                distances, robot, unknown_count)
            if target is None:
                self.done = True
                self.get_logger().info(
                    'DONE: no reachable unvisited coverage samples remain.')
                return

        self.target = target
        self.best_distance = math.dist(robot, target)
        self.last_progress = time.monotonic()
        self.cancel_requested = False
        self.busy = True
        self.goal_handle = None
        self.attempts.append((*target, unknown_count))

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = target
        pose.pose.orientation.w = 1.0

        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.get_logger().info(
            f'{self.mode.upper()}: goal ({target[0]:.2f}, '
            f'{target[1]:.2f})')
        self.nav.send_goal_async(goal).add_done_callback(
            self.goal_response)

    def goal_response(self, future):
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.get_logger().warn('Goal rejected')
                self.finish_entry_creep(False)
                self.busy = False
                self.goal_handle = None
                return
            if (self.paused or self.inspection_hold) and not self.cancel_requested:
                if self.inspection_hold and self.attempts and not self.entry_creeping:
                    self.attempts.pop()
                self.cancel_requested = True
                self.goal_handle.cancel_goal_async()
            self.goal_handle.get_result_async().add_done_callback(
                self.goal_result)
        except Exception as exc:
            self.get_logger().error(f'Goal response error: {exc}')
            self.finish_entry_creep(False)
            self.busy = False
            self.goal_handle = None

    def finish_entry_creep(self, succeeded):
        if self.entry_creeping:
            self.entry_creeping = False
            if not succeeded and not self.paused and not self.cancel_requested:
                self.entry_creep_failed = True
                self.get_logger().warn('ENTRY: forward scan stopped; no automatic retry')

    def goal_result(self, future):
        succeeded = False
        try:
            status = future.result().status
            succeeded = status == GoalStatus.STATUS_SUCCEEDED
            if succeeded:
                self.get_logger().info('Goal reached')
            else:
                self.get_logger().warn(f'Goal ended with status {status}')
        except Exception as exc:
            self.get_logger().error(f'Goal result error: {exc}')
        finally:
            self.finish_entry_creep(succeeded)
            self.busy = False
            self.goal_handle = None


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
