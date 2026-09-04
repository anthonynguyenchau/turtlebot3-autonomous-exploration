#!/usr/bin/env python3

import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, String
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from tb3_interfaces.srv import ReportGoalResult
from tb3_exploration.frontier_clusterer import cluster_frontiers
from tb3_exploration.frontier_detector import frontier_cells
from tb3_exploration.frontier_scorer import score_frontiers


class ExplorationManager(Node):
    def __init__(self):
        super().__init__('exploration_manager')

        self.declare_parameter('target_successful_goals', 3)
        self.declare_parameter('maximum_attempts', 8)

        self.declare_parameter('run_duration_sec', 0.0)
        self.declare_parameter('empty_candidate_limit', 3)
        self.declare_parameter('empty_retry_interval_sec', 2.0)
        self.declare_parameter(
            'no_frontier_growth_timeout_sec',
            30.0
        )
        self.declare_parameter(
            'map_growth_epsilon_m2',
            0.01
        )
        self.declare_parameter(
            'frontier_sample_spacing_m',
            0.75
        )
        self.declare_parameter(
            'max_frontier_samples',
            24
        )
        self.declare_parameter(
            'near_goal_exemption_m',
            0.30
        )
        self.declare_parameter(
            'map_boundary_margin_m',
            0.60
        )
        self.declare_parameter(
            'productive_goal_growth_m2',
            0.05
        )
        self.declare_parameter(
            'unproductive_blacklist_radius_m',
            1.00
        )

        self.declare_parameter('min_cluster_size', 5)
        self.declare_parameter('min_information_gain', 12)

        self.declare_parameter('min_goal_distance_m', 0.45)
        self.declare_parameter('max_goal_distance_m', 3.0)
        self.declare_parameter('blacklist_radius_m', 0.45)

        self.declare_parameter(
            'safe_goal_search_radius_m',
            0.35
        )
        self.declare_parameter(
            'safe_goal_clearance_m',
            0.12
        )

        self.declare_parameter(
            'goal_progress_delta_m',
            0.10
        )
        self.declare_parameter(
            'goal_stall_timeout_sec',
            30.0
        )
        self.declare_parameter(
            'first_feedback_timeout_sec',
            15.0
        )
        self.declare_parameter(
            'maximum_goal_duration_sec',
            180.0
        )

        self.target_successful_goals = int(
            self.get_parameter(
                'target_successful_goals'
            ).value
        )
        self.maximum_attempts = int(
            self.get_parameter(
                'maximum_attempts'
            ).value
        )

        self.run_duration_sec = float(
            self.get_parameter(
                'run_duration_sec'
            ).value
        )
        self.empty_candidate_limit = int(
            self.get_parameter(
                'empty_candidate_limit'
            ).value
        )
        self.empty_retry_interval = float(
            self.get_parameter(
                'empty_retry_interval_sec'
            ).value
        )
        self.no_frontier_growth_timeout = float(
            self.get_parameter(
                'no_frontier_growth_timeout_sec'
            ).value
        )
        self.map_growth_epsilon = float(
            self.get_parameter(
                'map_growth_epsilon_m2'
            ).value
        )
        self.frontier_sample_spacing = float(
            self.get_parameter(
                'frontier_sample_spacing_m'
            ).value
        )
        self.max_frontier_samples = int(
            self.get_parameter(
                'max_frontier_samples'
            ).value
        )
        self.near_goal_exemption = float(
            self.get_parameter(
                'near_goal_exemption_m'
            ).value
        )
        self.map_boundary_margin = float(
            self.get_parameter(
                'map_boundary_margin_m'
            ).value
        )
        self.productive_goal_growth = float(
            self.get_parameter(
                'productive_goal_growth_m2'
            ).value
        )
        self.unproductive_blacklist_radius = float(
            self.get_parameter(
                'unproductive_blacklist_radius_m'
            ).value
        )

        self.min_cluster_size = int(
            self.get_parameter(
                'min_cluster_size'
            ).value
        )
        self.min_information_gain = int(
            self.get_parameter(
                'min_information_gain'
            ).value
        )

        self.min_goal_distance = float(
            self.get_parameter(
                'min_goal_distance_m'
            ).value
        )
        self.max_goal_distance = float(
            self.get_parameter(
                'max_goal_distance_m'
            ).value
        )
        self.blacklist_radius = float(
            self.get_parameter(
                'blacklist_radius_m'
            ).value
        )

        self.safe_goal_search_radius = float(
            self.get_parameter(
                'safe_goal_search_radius_m'
            ).value
        )
        self.safe_goal_clearance = float(
            self.get_parameter(
                'safe_goal_clearance_m'
            ).value
        )

        self.goal_progress_delta = float(
            self.get_parameter(
                'goal_progress_delta_m'
            ).value
        )
        self.goal_stall_timeout = float(
            self.get_parameter(
                'goal_stall_timeout_sec'
            ).value
        )
        self.first_feedback_timeout = float(
            self.get_parameter(
                'first_feedback_timeout_sec'
            ).value
        )
        self.maximum_goal_duration = float(
            self.get_parameter(
                'maximum_goal_duration_sec'
            ).value
        )

        self.map_msg = None
        self.blacklist = []

        self.map_growth_reference_area = None
        self.map_high_water_area = 0.0
        self.last_map_growth_time = time.monotonic()

        # MISSION STOP INTERFACE
        self.stop_requested = False
        self.active_goal_handle = None
        self.last_nonzero_nav_cmd_time = 0.0

        self.last_feedback_print_time = 0.0
        self.goal_feedback_seen = False
        self.goal_best_distance = math.inf
        self.goal_last_distance = math.inf
        self.goal_last_progress_time = 0.0

        self.navigator = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

        self.supervisor_client = self.create_client(
            ReportGoalResult,
            '/recovery_supervisor/report_goal_result'
        )

        self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.cmd_vel_nav_callback,
            20
        )

        self.status_publisher = self.create_publisher(
            String, '/exploration/status', 10
        )
        self.create_subscription(
            Bool,
            '/mission/stop_requested',
            self.mission_stop_callback,
            10,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

    def map_callback(self, msg):
        self.map_msg = msg

        data = np.asarray(
            msg.data,
            dtype=np.int16
        )

        free_cells = int(
            np.count_nonzero(data == 0)
        )

        area = (
            free_cells
            * msg.info.resolution
            * msg.info.resolution
        )

        now = time.monotonic()

        if self.map_growth_reference_area is None:
            self.map_growth_reference_area = area
            self.map_high_water_area = area
            self.last_map_growth_time = now
            return

        self.map_high_water_area = max(
            self.map_high_water_area,
            area
        )

        accumulated_growth = (
            self.map_high_water_area
            - self.map_growth_reference_area
        )

        if accumulated_growth >= self.map_growth_epsilon:
            self.map_growth_reference_area = (
                self.map_high_water_area
            )
            self.last_map_growth_time = now

    def mission_stop_callback(self, msg):
        if msg.data:
            self.stop_requested = True
            self.status_publisher.publish(
                String(data='STOP_REQUESTED')
            )

    def cmd_vel_nav_callback(self, msg):
        moving = (
            abs(msg.linear.x) > 0.005
            or abs(msg.angular.z) > 0.01
        )

        if moving:
            self.last_nonzero_nav_cmd_time = (
                time.monotonic()
            )

    def wait_for_map(self, timeout=10.0):
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.map_msg is not None:
                return True

        return False

    def lookup_robot_pose_once(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            q = transform.transform.rotation

            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (
                    q.y * q.y + q.z * q.z
                )
            )

            return x, y, yaw

        except TransformException:
            return None

    def get_robot_pose(self):
        deadline = time.monotonic() + 10.0

        while (
            rclpy.ok()
            and time.monotonic() < deadline
        ):
            pose = self.lookup_robot_pose_once()

            if pose is not None:
                return pose

            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

        raise RuntimeError(
            'Could not obtain the map → base_footprint transform'
        )

    @staticmethod
    def origin_yaw(origin):
        q = origin.orientation

        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (
                q.y * q.y + q.z * q.z
            )
        )

    def world_to_grid(
        self,
        world_x,
        world_y,
        origin,
        resolution
    ):
        yaw = self.origin_yaw(origin)

        dx = world_x - origin.position.x
        dy = world_y - origin.position.y

        local_x = (
            math.cos(yaw) * dx
            + math.sin(yaw) * dy
        )
        local_y = (
            -math.sin(yaw) * dx
            + math.cos(yaw) * dy
        )

        return (
            local_y / resolution,
            local_x / resolution
        )

    def grid_to_world(
        self,
        row,
        col,
        origin,
        resolution
    ):
        yaw = self.origin_yaw(origin)

        local_x = (col + 0.5) * resolution
        local_y = (row + 0.5) * resolution

        world_x = (
            origin.position.x
            + math.cos(yaw) * local_x
            - math.sin(yaw) * local_y
        )
        world_y = (
            origin.position.y
            + math.sin(yaw) * local_x
            + math.cos(yaw) * local_y
        )

        return world_x, world_y

    def is_blacklisted(self, x, y):
        for entry in self.blacklist:
            if len(entry) == 3:
                blocked_x, blocked_y, radius = entry
            else:
                blocked_x, blocked_y = entry
                radius = self.blacklist_radius

            if math.hypot(
                x - blocked_x,
                y - blocked_y
            ) < radius:
                return True

        return False

    @staticmethod
    def cell_is_clear(
        grid,
        row,
        col,
        clearance_cells
    ):
        height, width = grid.shape

        row_min = row - clearance_cells
        row_max = row + clearance_cells + 1
        col_min = col - clearance_cells
        col_max = col + clearance_cells + 1

        if (
            row_min < 0
            or col_min < 0
            or row_max > height
            or col_max > width
        ):
            return False

        window = grid[
            row_min:row_max,
            col_min:col_max
        ]

        return bool(np.all(window == 0))

    def find_safe_goal_cell(
        self,
        grid,
        frontier_row,
        frontier_col,
        resolution,
        search_radius=None,
    ):
        effective_search_radius = (
            self.safe_goal_search_radius
            if search_radius is None
            else float(search_radius)
        )
        search_cells = max(
            1,
            int(math.ceil(
                effective_search_radius / resolution
            ))
        )

        clearance_cells = max(
            1,
            int(math.ceil(
                self.safe_goal_clearance
                / resolution
            ))
        )

        center_row = int(round(frontier_row))
        center_col = int(round(frontier_col))

        height, width = grid.shape
        best_cell = None
        best_distance = math.inf

        for row in range(
            center_row - search_cells,
            center_row + search_cells + 1
        ):
            for col in range(
                center_col - search_cells,
                center_col + search_cells + 1
            ):
                if (
                    row < 0
                    or row >= height
                    or col < 0
                    or col >= width
                ):
                    continue

                offset = math.hypot(
                    row - frontier_row,
                    col - frontier_col
                )

                if offset > search_cells:
                    continue

                if grid[row, col] != 0:
                    continue

                if not self.cell_is_clear(
                    grid,
                    row,
                    col,
                    clearance_cells
                ):
                    continue

                if offset < best_distance:
                    best_distance = offset
                    best_cell = (
                        float(row),
                        float(col)
                    )

        if best_cell is None:
            return None

        return (
            best_cell[0],
            best_cell[1],
            best_distance * resolution
        )

    def build_frontier_seeds(
        self,
        cells,
        ranked,
        robot_row,
        robot_col,
        resolution
    ):
        seeds = []

        for frontier in ranked:
            row, col = frontier['centroid']

            seeds.append({
                'row': float(row),
                'col': float(col),
                'gain': int(
                    frontier['information_gain']
                ),
                'score': float(
                    frontier['score']
                ),
                'source': 'cluster_centroid',
            })

        cell_array = np.asarray(
            list(cells),
            dtype=np.float64
        )

        if cell_array.size == 0:
            return seeds

        cell_array = cell_array.reshape((-1, 2))

        spacing_cells = max(
            1.0,
            self.frontier_sample_spacing
            / resolution
        )

        local_radius_cells = max(
            4.0,
            spacing_cells * 1.25
        )

        angles = np.arctan2(
            cell_array[:, 0] - robot_row,
            cell_array[:, 1] - robot_col
        )

        order = np.argsort(angles)
        selected = []

        for index in order:
            row = float(cell_array[index, 0])
            col = float(cell_array[index, 1])

            too_close = any(
                math.hypot(
                    row - selected_row,
                    col - selected_col
                ) < spacing_cells
                for selected_row, selected_col
                in selected
            )

            if too_close:
                continue

            delta_row = cell_array[:, 0] - row
            delta_col = cell_array[:, 1] - col

            local_gain = int(
                np.count_nonzero(
                    (
                        delta_row * delta_row
                        + delta_col * delta_col
                    )
                    <= local_radius_cells
                    * local_radius_cells
                )
            )

            robot_distance_cells = math.hypot(
                row - robot_row,
                col - robot_col
            )

            sample_score = (
                2.0 * local_gain
                - 0.1 * robot_distance_cells
            )

            seeds.append({
                'row': row,
                'col': col,
                'gain': local_gain,
                'score': sample_score,
                'source': 'frontier_sample',
            })

            selected.append((row, col))

            if (
                len(selected)
                >= self.max_frontier_samples
            ):
                break

        return seeds

    def compute_candidates(self, relaxed=False):
        # ADAPTIVE BOOTSTRAP CANDIDATE:
        # after repeated empty rounds, search farther inward
        # for a known free cell. Clearance is never reduced.
        if self.map_msg is None:
            return []

        robot_x, robot_y, robot_yaw = (
            self.get_robot_pose()
        )

        msg = self.map_msg
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution
        origin = msg.info.origin

        grid = np.asarray(
            msg.data,
            dtype=np.int16
        ).reshape((height, width))

        robot_row, robot_col = self.world_to_grid(
            robot_x,
            robot_y,
            origin,
            resolution
        )

        cells = frontier_cells(grid)

        clusters = cluster_frontiers(
            cells,
            min_cluster_size=self.min_cluster_size
        )

        ranked = score_frontiers(
            clusters,
            robot_xy=(robot_row, robot_col),
            robot_yaw=(
                robot_yaw
                - self.origin_yaw(origin)
            ),
            gain_weight=2.0,
            distance_weight=0.1,
            heading_weight=0.0,
        )

        seeds = self.build_frontier_seeds(
            cells,
            ranked,
            robot_row,
            robot_col,
            resolution
        )

        candidates = []

        rejected_gain = 0
        rejected_unsafe = 0
        rejected_distance = 0
        rejected_blacklist = 0
        rejected_duplicate = 0
        rejected_boundary = 0

        for seed in seeds:
            gain = int(seed['gain'])

            if gain < self.min_information_gain:
                rejected_gain += 1
                continue

            safe_cell = self.find_safe_goal_cell(
                grid,
                seed['row'],
                seed['col'],
                resolution,
                search_radius=(
                    max(self.safe_goal_search_radius, 0.70)
                    if relaxed
                    else None
                ),
            )

            if safe_cell is None:
                rejected_unsafe += 1
                continue

            goal_row, goal_col, offset_m = safe_cell

            effective_boundary_margin = (
                min(self.map_boundary_margin, 0.25)
                if relaxed
                else self.map_boundary_margin
            )
            boundary_cells = max(
                1,
                int(math.ceil(
                    effective_boundary_margin / resolution
                ))
            )

            if (
                goal_row < boundary_cells
                or goal_col < boundary_cells
                or goal_row >= height - boundary_cells
                or goal_col >= width - boundary_cells
            ):
                rejected_boundary += 1
                continue

            goal_x, goal_y = self.grid_to_world(
                goal_row,
                goal_col,
                origin,
                resolution
            )

            distance = math.hypot(
                goal_x - robot_x,
                goal_y - robot_y
            )

            effective_min_goal_distance = (
                min(self.min_goal_distance, 0.20)
                if relaxed
                else self.min_goal_distance
            )
            if (
                distance < effective_min_goal_distance
                or distance > self.max_goal_distance
            ):
                rejected_distance += 1
                continue

            if self.is_blacklisted(
                goal_x,
                goal_y
            ):
                rejected_blacklist += 1
                continue

            duplicate = any(
                math.hypot(
                    goal_x - item['x'],
                    goal_y - item['y']
                ) < 0.45
                for item in candidates
            )

            if duplicate:
                rejected_duplicate += 1
                continue

            goal_yaw = math.atan2(
                goal_y - robot_y,
                goal_x - robot_x
            )

            candidates.append({
                'x': goal_x,
                'y': goal_y,
                'yaw': goal_yaw,
                'distance': distance,
                'gain': gain,
                'score': float(seed['score']),
                'safe_offset': offset_m,
                'source': seed['source'],
            })

        candidates.sort(
            key=lambda item: item['score'],
            reverse=True
        )

        print(
            f'Frontier: relaxed={relaxed}, '
            f'cells={len(cells)}, '
            f'clusters={len(clusters)}, '
            f'seeds={len(seeds)}, '
            f'candidates={len(candidates)}, '
            f'reject_gain={rejected_gain}, '
            f'reject_unsafe={rejected_unsafe}, '
            f'reject_distance={rejected_distance}, '
            f'reject_blacklist={rejected_blacklist}, '
            f'reject_duplicate={rejected_duplicate}, '
            f'reject_boundary={rejected_boundary}',
            flush=True
        )

        return candidates

    def reset_goal_progress(
        self,
        initial_distance
    ):
        now = time.monotonic()

        self.last_feedback_print_time = 0.0
        self.goal_feedback_seen = False
        self.goal_best_distance = math.inf
        self.goal_last_distance = math.inf
        self.goal_last_progress_time = now

        self.goal_best_pose_distance = (
            initial_distance
        )
        self.goal_last_pose_distance = (
            initial_distance
        )
        self.goal_last_pose_progress_time = now

    def feedback_callback(self, feedback_msg):
        now = time.monotonic()

        distance = float(
            feedback_msg.feedback.distance_remaining
        )

        self.goal_last_distance = distance

        if math.isfinite(distance):
            if not self.goal_feedback_seen:
                if distance > 0.05:
                    self.goal_feedback_seen = True
                    self.goal_best_distance = distance
                    self.goal_last_progress_time = now

            elif (
                distance
                <= self.goal_best_distance
                - self.goal_progress_delta
            ):
                self.goal_best_distance = distance
                self.goal_last_progress_time = now

        if (
            now - self.last_feedback_print_time
            >= 1.0
        ):
            self.last_feedback_print_time = now

            print(
                f'  distance_remaining={distance:.2f} m',
                flush=True
            )

    def cancel_goal(self, goal_handle):
        cancel_future = (
            goal_handle.cancel_goal_async()
        )

        rclpy.spin_until_future_complete(
            self,
            cancel_future,
            timeout_sec=5.0
        )

        if not cancel_future.done():
            print(
                'WARN: Timed out while sending the goal cancellation.',
                flush=True
            )
            return False

        response = cancel_future.result()

        if (
            response is None
            or len(response.goals_canceling) == 0
        ):
            print(
                'WARN: Nav2 did not confirm the goal cancellation.',
                flush=True
            )
            return False

        return True

    def cancel_active_goal(self):
        """Cancel an accepted Nav2 goal during process shutdown."""
        goal_handle = self.active_goal_handle

        if goal_handle is None:
            return

        self.stop_requested = True

        try:
            self.cancel_goal(goal_handle)
        except Exception as error:
            print(
                f'WARN: Failed to cancel active goal during shutdown: '
                f'{error}',
                flush=True,
            )
        finally:
            self.active_goal_handle = None

    def send_goal(self, number, candidate):
        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal.pose.pose.position.x = candidate['x']
        goal.pose.pose.position.y = candidate['y']

        goal.pose.pose.orientation.z = math.sin(
            candidate['yaw'] / 2.0
        )
        goal.pose.pose.orientation.w = math.cos(
            candidate['yaw'] / 2.0
        )

        print(
            f'\nFRONTIER GOAL {number}: '
            f'x={candidate["x"]:.2f}, '
            f'y={candidate["y"]:.2f}, '
            f'distance={candidate["distance"]:.2f} m, '
            f'gain={candidate["gain"]}, '
            f'safe_offset={candidate["safe_offset"]:.2f} m, '
            f'source={candidate["source"]}, '
            f'score={candidate["score"]:.3f}',
            flush=True
        )

        self.reset_goal_progress(
            candidate['distance']
        )

        send_future = self.navigator.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        rclpy.spin_until_future_complete(
            self,
            send_future,
            timeout_sec=10.0
        )

        if not send_future.done():
            print(
                f'FRONTIER GOAL {number}: '
                'SEND TIMEOUT',
                flush=True
            )
            return False, 'goal_send_timeout'

        goal_handle = send_future.result()

        if (
            goal_handle is None
            or not goal_handle.accepted
        ):
            print(
                f'FRONTIER GOAL {number}: REJECTED',
                flush=True
            )
            return False, 'goal_rejected'

        print(
            f'FRONTIER GOAL {number}: ACCEPTED',
            flush=True
        )
        self.active_goal_handle = goal_handle

        result_future = (
            goal_handle.get_result_async()
        )

        started = time.monotonic()
        last_pose_check = 0.0
        last_pose_log = 0.0

        while (
            rclpy.ok()
            and not result_future.done()
        ):
            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

            now = time.monotonic()
            elapsed = now - started

            if now - last_pose_check >= 0.5:
                last_pose_check = now

                pose = self.lookup_robot_pose_once()

                if pose is not None:
                    robot_x, robot_y, _ = pose

                    pose_distance = math.hypot(
                        candidate['x'] - robot_x,
                        candidate['y'] - robot_y
                    )

                    self.goal_last_pose_distance = (
                        pose_distance
                    )

                    if (
                        pose_distance
                        <= self.goal_best_pose_distance
                        - self.goal_progress_delta
                    ):
                        self.goal_best_pose_distance = (
                            pose_distance
                        )
                        self.goal_last_pose_progress_time = (
                            now
                        )

            if now - last_pose_log >= 5.0:
                last_pose_log = now

                cmd_age = (
                    now
                    - self.last_nonzero_nav_cmd_time
                    if self.last_nonzero_nav_cmd_time > 0.0
                    else math.inf
                )

                print(
                    f'  pose_distance='
                    f'{self.goal_last_pose_distance:.2f} m, '
                    f'cmd_vel_nav_age={cmd_age:.1f}s',
                    flush=True
                )

            cancel_reason = None

            if self.stop_requested:
                cancel_reason = 'mission_stop_requested'

            elif elapsed >= self.maximum_goal_duration:
                cancel_reason = (
                    'maximum_goal_duration_reached'
                )

            elif (
                not self.goal_feedback_seen
                and elapsed
                >= self.first_feedback_timeout
                and now
                - self.goal_last_pose_progress_time
                >= self.first_feedback_timeout
                and (
                    self.last_nonzero_nav_cmd_time <= 0.0
                    or now
                    - self.last_nonzero_nav_cmd_time
                    >= self.first_feedback_timeout
                )
            ):
                cancel_reason = (
                    'no_motion_timeout'
                )

            elif (
                self.goal_last_pose_distance
                > self.near_goal_exemption
                and (
                    not self.goal_feedback_seen
                    or now
                    - self.goal_last_progress_time
                    >= self.goal_stall_timeout
                )
                and now
                - self.goal_last_pose_progress_time
                >= self.goal_stall_timeout
            ):
                cancel_reason = (
                    'goal_stagnation_timeout'
                )

            if cancel_reason is None:
                continue

            print(
                f'FRONTIER GOAL {number}: '
                f'CANCEL reason={cancel_reason}, '
                f'feedback_distance='
                f'{self.goal_last_distance:.2f} m, '
                f'pose_distance='
                f'{self.goal_last_pose_distance:.2f} m',
                flush=True
            )

            self.cancel_goal(goal_handle)
            self.active_goal_handle = None

            cancel_deadline = (
                time.monotonic() + 5.0
            )

            while (
                rclpy.ok()
                and not result_future.done()
                and time.monotonic()
                < cancel_deadline
            ):
                rclpy.spin_once(
                    self,
                    timeout_sec=0.1
                )

            return False, cancel_reason

        result = result_future.result()

        if (
            result is not None
            and result.status
            == GoalStatus.STATUS_SUCCEEDED
        ):
            self.active_goal_handle = None
            print(
                f'FRONTIER GOAL {number}: SUCCEEDED',
                flush=True
            )
            return (
                True,
                'navigate_to_pose_succeeded'
            )

        status = (
            result.status
            if result is not None
            else 'NO_RESULT'
        )

        print(
            f'FRONTIER GOAL {number}: '
            f'FAILED, status={status}',
            flush=True
        )
        self.active_goal_handle = None

        return (
            False,
            f'navigate_to_pose_failed_status_{status}'
        )

    def current_map_area_m2(self):
        if self.map_msg is None:
            return 0.0

        data = np.asarray(
            self.map_msg.data,
            dtype=np.int16
        )

        free_cells = int(
            np.count_nonzero(data == 0)
        )

        resolution = (
            self.map_msg.info.resolution
        )

        return (
            free_cells
            * resolution
            * resolution
        )

    def report_goal_result(
        self,
        success,
        candidate,
        reason
    ):
        if not self.supervisor_client.wait_for_service(
            timeout_sec=5.0
        ):
            print(
                'FAIL: Recovery Supervisor '
                'service unavailable.',
                flush=True
            )
            return None

        request = ReportGoalResult.Request()
        request.success = success
        request.goal_x = candidate['x']
        request.goal_y = candidate['y']
        request.map_area_m2 = (
            self.current_map_area_m2()
        )
        request.reason = reason

        future = self.supervisor_client.call_async(
            request
        )

        rclpy.spin_until_future_complete(
            self,
            future,
            timeout_sec=5.0
        )

        if not future.done():
            print(
                'FAIL: Recovery Supervisor '
                'service timeout.',
                flush=True
            )
            return None

        response = future.result()

        if response is None:
            print(
                'FAIL: Recovery Supervisor '
                'returned no response.',
                flush=True
            )
            return None

        print(
            'SUPERVISOR: '
            f'blacklist={response.blacklist_goal}, '
            f'escalate={response.escalate}, '
            f'failures='
            f'{response.consecutive_failures}, '
            f'map_area='
            f'{request.map_area_m2:.3f} m², '
            f'message="{response.message}"',
            flush=True
        )

        return response

    def wait_for_map_update(self, duration):
        deadline = time.monotonic() + duration

        while (
            rclpy.ok()
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(
                self,
                timeout_sec=0.1
            )

    def run(self):
        print(
            'Waiting for the NavigateToPose server...',
            flush=True
        )

        if not self.navigator.wait_for_server(
            timeout_sec=60.0
        ):
            print(
                'FAIL: Could not find '
                '/navigate_to_pose'
            )
            return

        print(
            'Waiting for /map...',
            flush=True
        )

        if not self.wait_for_map():
            print(
                'FAIL: Did not receive /map'
            )
            return

        print(
            'Waiting for the Recovery Supervisor service...',
            flush=True
        )

        if not self.supervisor_client.wait_for_service(
            timeout_sec=10.0
        ):
            print(
                'FAIL: Could not find the '
                'Recovery Supervisor service.'
            )
            return

        successful_goals = 0
        attempts = 0
        empty_rounds = 0
        escalated = False
        terminal_state = 'RUNNING'
        self.status_publisher.publish(
            String(data='RUNNING')
        )

        run_started = time.monotonic()

        print(
            'Exploration mode: '
            f'run_duration={self.run_duration_sec:.1f}s, '
            f'target_goals={self.target_successful_goals}, '
            f'maximum_attempts={self.maximum_attempts}',
            flush=True
        )

        while (
            rclpy.ok()
            and not self.stop_requested
            and attempts < self.maximum_attempts
        ):
            now = time.monotonic()
            elapsed = now - run_started

            if (
                self.run_duration_sec > 0.0
                and elapsed >= self.run_duration_sec
            ):
                terminal_state = 'RUNTIME_REACHED'
                break

            if (
                self.target_successful_goals > 0
                and successful_goals
                >= self.target_successful_goals
            ):
                terminal_state = 'TARGET_REACHED'
                break

            candidates = self.compute_candidates(
                relaxed=(empty_rounds >= 3)
            )

            if not candidates:
                empty_rounds += 1

                no_growth_duration = max(
                    0.0,
                    time.monotonic()
                    - self.last_map_growth_time
                )

                retry_allowed = (
                    empty_rounds
                    < self.empty_candidate_limit
                    or no_growth_duration
                    < self.no_frontier_growth_timeout
                )

                if retry_allowed:
                    print(
                        'NO CANDIDATE RETRY: '
                        f'round={empty_rounds}/'
                        f'{self.empty_candidate_limit}, '
                        f'no_growth='
                        f'{no_growth_duration:.1f}s',
                        flush=True
                    )

                    self.wait_for_map_update(
                        self.empty_retry_interval
                    )
                    continue

                if self.run_duration_sec > 0.0:
                    print(
                        'TIMED COMPLETION HOLD: '
                        'No candidate is currently available; '
                        'keeping the robot safe and continuing '
                        'to check until the runtime ends.',
                        flush=True
                    )

                    self.wait_for_map_update(
                        self.empty_retry_interval
                    )
                    continue

                terminal_state = (
                    'NO_REACHABLE_FRONTIERS'
                )

                print(
                    'NO_REACHABLE_FRONTIERS: '
                    'No candidate was found for several consecutive '
                    'rounds and the map did not grow.',
                    flush=True
                )
                break

            empty_rounds = 0
            candidate = candidates[0]
            attempts += 1

            area_before_goal = self.map_high_water_area

            success, reason = self.send_goal(
                successful_goals + 1,
                candidate
            )

            navigation_success = success

            if navigation_success:
                self.wait_for_map_update(2.0)

            map_growth = max(
                0.0,
                self.map_high_water_area
                - area_before_goal
            )

            # Reaching the Nav2 goal is a successful navigation attempt.
            # Map growth is useful mission telemetry, but it can legitimately
            # be zero when SLAM already observed the frontier while the robot
            # was approaching it. Treating that case as a failure caused a
            # large blacklist around valid goals and premature completion.
            success = navigation_success

            if (
                navigation_success
                and map_growth < self.productive_goal_growth
            ):
                print(
                    'GOAL REACHED WITHOUT NEW MAP AREA: '
                    f'map_growth={map_growth:.3f} m² '
                    f'< {self.productive_goal_growth:.3f} m²; '
                    'counting the Nav2 result as success.',
                    flush=True
                )

            supervisor = self.report_goal_result(
                success,
                candidate,
                reason
            )

            if supervisor is None:
                terminal_state = (
                    'SUPERVISOR_UNAVAILABLE'
                )
                break

            if success:
                successful_goals += 1

                self.blacklist.append(
                    (
                        candidate['x'],
                        candidate['y']
                    )
                )

                print(
                    f'Completed '
                    f'{successful_goals} frontier goal, '
                    f'map_growth={map_growth:.3f} m².',
                    flush=True
                )

            else:
                if supervisor.blacklist_goal:
                    radius = self.blacklist_radius

                    if navigation_success:
                        radius = (
                            self.unproductive_blacklist_radius
                        )

                    self.blacklist.append(
                        (
                            candidate['x'],
                            candidate['y'],
                            radius
                        )
                    )

                    print(
                        'BLACKLIST REGION: '
                        f'radius={radius:.2f} m, '
                        f'reason={reason}',
                        flush=True
                    )

                    print(
                        'The supervisor recommended blacklisting '
                        f'the failed frontier: {reason}',
                        flush=True
                    )

                self.wait_for_map_update(1.0)

            if supervisor.escalate:
                escalated = True
                terminal_state = (
                    'SUPERVISOR_ESCALATED'
                )

                print(
                    'ESCALATE: Recovery Supervisor '
                    'requested that exploration stop.',
                    flush=True
                )
                break

        if self.stop_requested:
            terminal_state = 'MISSION_STOP_REQUESTED'

        if (
            terminal_state == 'RUNNING'
            and attempts >= self.maximum_attempts
        ):
            terminal_state = (
                'MAXIMUM_ATTEMPTS_REACHED'
            )

        elapsed = time.monotonic() - run_started

        print(
            '\n=== LIVE FRONTIER '
            'EXPLORATION SUMMARY ==='
        )
        print(f'runtime_sec={elapsed:.1f}')
        print(f'attempts={attempts}')
        print(
            f'terminal_state={terminal_state}'
        )
        self.status_publisher.publish(
            String(data=terminal_state)
        )
        print(
            f'supervisor_escalated={escalated}'
        )
        print(
            f'frontier_goals_succeeded='
            f'{successful_goals}'
        )

        if terminal_state == 'RUNTIME_REACHED':
            print(
                'PASS: Exploration completed the configured '
                f'{self.run_duration_sec:.0f}-second runtime.'
            )

        elif terminal_state == 'TARGET_REACHED':
            print(
                'PASS: The robot completed '
                f'{self.target_successful_goals} '
                'frontier goal.'
            )

        elif terminal_state == 'NO_REACHABLE_FRONTIERS':
            print(
                'STOP GUARD: Exploration stopped safely because '
                'no reachable frontiers remain.'
            )

        else:
            print(
                'FAIL: Exploration ended before reaching '
                'the checkpoint.'
            )


def main():
    rclpy.init()
    node = ExplorationManager()

    try:
        node.run()

    except KeyboardInterrupt:
        print(
            'Exploration Manager stopped.'
        )

    except Exception as error:
        print(f'FAIL: {error}')

    finally:
        try:
            node.cancel_active_goal()
            node.destroy_node()
        except KeyboardInterrupt:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
