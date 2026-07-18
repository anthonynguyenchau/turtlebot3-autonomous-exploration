#!/usr/bin/env python3

import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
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

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

    def map_callback(self, msg):
        self.map_msg = msg

    def wait_for_map(self, timeout=10.0):
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.map_msg is not None:
                return True

        return False

    def get_robot_pose(self):
        deadline = time.monotonic() + 10.0

        while rclpy.ok() and time.monotonic() < deadline:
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
                rclpy.spin_once(
                    self,
                    timeout_sec=0.1
                )

        raise RuntimeError(
            'Không lấy được TF map → base_footprint'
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
        for blocked_x, blocked_y in self.blacklist:
            if math.hypot(
                x - blocked_x,
                y - blocked_y
            ) < self.blacklist_radius:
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
        resolution
    ):
        search_cells = max(
            1,
            int(math.ceil(
                self.safe_goal_search_radius
                / resolution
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

    def compute_candidates(self):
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

        candidates = []

        rejected_gain = 0
        rejected_unsafe = 0
        rejected_distance = 0
        rejected_blacklist = 0

        for frontier in ranked:
            gain = int(
                frontier['information_gain']
            )

            if gain < self.min_information_gain:
                rejected_gain += 1
                continue

            frontier_row, frontier_col = (
                frontier['centroid']
            )

            safe_cell = self.find_safe_goal_cell(
                grid,
                frontier_row,
                frontier_col,
                resolution
            )

            if safe_cell is None:
                rejected_unsafe += 1
                continue

            goal_row, goal_col, offset_m = safe_cell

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

            if (
                distance < self.min_goal_distance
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
                'score': float(frontier['score']),
                'safe_offset': offset_m,
            })

        print(
            f'Frontier: cells={len(cells)}, '
            f'clusters={len(clusters)}, '
            f'candidates={len(candidates)}, '
            f'reject_gain={rejected_gain}, '
            f'reject_unsafe={rejected_unsafe}, '
            f'reject_distance={rejected_distance}, '
            f'reject_blacklist={rejected_blacklist}',
            flush=True
        )

        return candidates

    def reset_goal_progress(self):
        now = time.monotonic()

        self.last_feedback_print_time = 0.0
        self.goal_feedback_seen = False
        self.goal_best_distance = math.inf
        self.goal_last_distance = math.inf
        self.goal_last_progress_time = now

    def feedback_callback(self, feedback_msg):
        now = time.monotonic()

        distance = float(
            feedback_msg.feedback.distance_remaining
        )

        self.goal_last_distance = distance

        if math.isfinite(distance):
            if not self.goal_feedback_seen:
                # Nav2 đôi khi gửi 0.00 trước feedback thật.
                if distance > 0.05:
                    self.goal_feedback_seen = True
                    self.goal_best_distance = distance
                    self.goal_last_progress_time = now

            else:
                enough_progress = (
                    distance
                    <= self.goal_best_distance
                    - self.goal_progress_delta
                )

                reached_near_goal = (
                    distance <= 0.05
                    and distance
                    < self.goal_best_distance
                )

                if (
                    enough_progress
                    or reached_near_goal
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
                'WARN: Timeout khi gửi cancel goal.',
                flush=True
            )
            return False

        response = cancel_future.result()

        if (
            response is None
            or len(response.goals_canceling) == 0
        ):
            print(
                'WARN: Nav2 không xác nhận cancel goal.',
                flush=True
            )
            return False

        return True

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
            f'score={candidate["score"]:.3f}',
            flush=True
        )

        self.reset_goal_progress()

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

        result_future = (
            goal_handle.get_result_async()
        )

        started = time.monotonic()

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

            cancel_reason = None

            if (
                not self.goal_feedback_seen
                and elapsed
                >= self.first_feedback_timeout
            ):
                cancel_reason = (
                    'no_valid_feedback_timeout'
                )

            elif (
                self.goal_feedback_seen
                and now
                - self.goal_last_progress_time
                >= self.goal_stall_timeout
            ):
                cancel_reason = (
                    'goal_stagnation_timeout'
                )

            elif elapsed >= self.maximum_goal_duration:
                cancel_reason = (
                    'maximum_goal_duration_reached'
                )

            if cancel_reason is None:
                continue

            print(
                f'FRONTIER GOAL {number}: '
                f'CANCEL reason={cancel_reason}, '
                f'last_distance='
                f'{self.goal_last_distance:.2f} m',
                flush=True
            )

            self.cancel_goal(goal_handle)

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
            print(
                f'FRONTIER GOAL {number}: SUCCEEDED',
                flush=True
            )
            return True, 'navigate_to_pose_succeeded'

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
            'Đang chờ NavigateToPose server...',
            flush=True
        )

        if not self.navigator.wait_for_server(
            timeout_sec=10.0
        ):
            print(
                'FAIL: Không tìm thấy '
                '/navigate_to_pose'
            )
            return

        print(
            'Đang chờ /map...',
            flush=True
        )

        if not self.wait_for_map():
            print(
                'FAIL: Không nhận được /map'
            )
            return

        print(
            'Đang chờ Recovery Supervisor service...',
            flush=True
        )

        if not self.supervisor_client.wait_for_service(
            timeout_sec=10.0
        ):
            print(
                'FAIL: Không tìm thấy '
                'Recovery Supervisor service.'
            )
            return

        successful_goals = 0
        attempts = 0
        escalated = False
        terminal_state = 'RUNNING'

        while (
            rclpy.ok()
            and successful_goals
            < self.target_successful_goals
            and attempts < self.maximum_attempts
        ):
            candidates = self.compute_candidates()

            if not candidates:
                terminal_state = (
                    'NO_REACHABLE_FRONTIERS'
                )

                print(
                    'NO_REACHABLE_FRONTIERS: '
                    'Không còn frontier đủ lớn, '
                    'an toàn và chưa bị blacklist.',
                    flush=True
                )
                break

            candidate = candidates[0]
            attempts += 1

            success, reason = self.send_goal(
                successful_goals + 1,
                candidate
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
                    f'Đã hoàn thành '
                    f'{successful_goals}/'
                    f'{self.target_successful_goals} '
                    'frontier.',
                    flush=True
                )

                self.wait_for_map_update(2.0)

            else:
                if supervisor.blacklist_goal:
                    self.blacklist.append(
                        (
                            candidate['x'],
                            candidate['y']
                        )
                    )

                    print(
                        'Supervisor đã blacklist '
                        f'frontier lỗi: {reason}',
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
                    'yêu cầu dừng exploration.',
                    flush=True
                )
                break

        if (
            successful_goals
            >= self.target_successful_goals
            and not escalated
        ):
            terminal_state = 'TARGET_REACHED'

        elif (
            attempts >= self.maximum_attempts
            and terminal_state == 'RUNNING'
        ):
            terminal_state = (
                'MAXIMUM_ATTEMPTS_REACHED'
            )

        print(
            '\n=== LIVE FRONTIER '
            'EXPLORATION SUMMARY ==='
        )
        print(f'attempts={attempts}')
        print(
            f'terminal_state={terminal_state}'
        )
        print(
            f'supervisor_escalated={escalated}'
        )
        print(
            f'frontier_goals_succeeded='
            f'{successful_goals}/'
            f'{self.target_successful_goals}'
        )

        if terminal_state == 'TARGET_REACHED':
            print(
                'PASS: Robot tự chọn và hoàn thành '
                f'{self.target_successful_goals} '
                'frontier goal.'
            )

        elif terminal_state == 'NO_REACHABLE_FRONTIERS':
            print(
                'STOP GUARD: Exploration đã dừng '
                'an toàn thay vì gửi frontier '
                'nhỏ hoặc không thể tiếp cận.'
            )

        else:
            print(
                'FAIL: Exploration kết thúc trước '
                'khi đạt mục tiêu.'
            )


def main():
    rclpy.init()
    node = ExplorationManager()

    try:
        node.run()

    except KeyboardInterrupt:
        print(
            'Đã dừng Exploration Manager.'
        )

    except Exception as error:
        print(f'FAIL: {error}')

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
