#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from tb3_interfaces.srv import ReportGoalResult


class RecoverySupervisor(Node):
    def __init__(self):
        super().__init__('recovery_supervisor')

        self.declare_parameter(
            'max_consecutive_failures',
            -1
        )
        self.declare_parameter(
            'no_map_growth_timeout_sec',
            -1.0
        )
        self.declare_parameter(
            'map_growth_epsilon_m2',
            -1.0
        )

        self.max_failures = int(
            self.get_parameter(
                'max_consecutive_failures'
            ).value
        )

        self.no_growth_timeout = float(
            self.get_parameter(
                'no_map_growth_timeout_sec'
            ).value
        )

        self.growth_epsilon = float(
            self.get_parameter(
                'map_growth_epsilon_m2'
            ).value
        )

        if self.max_failures <= 0:
            raise RuntimeError(
                'max_consecutive_failures must be supplied'
            )

        if self.no_growth_timeout <= 0.0:
            raise RuntimeError(
                'no_map_growth_timeout_sec must be supplied'
            )

        if self.growth_epsilon <= 0.0:
            raise RuntimeError(
                'map_growth_epsilon_m2 must be supplied'
            )

        self.consecutive_failures = 0
        self.last_map_area = None
        self.last_growth_time = self.now_sec()

        self.service = self.create_service(
            ReportGoalResult,
            '/recovery_supervisor/report_goal_result',
            self.report_callback
        )

        self.get_logger().info(
            'Recovery Supervisor ready: '
            f'max_failures={self.max_failures}, '
            f'no_growth_timeout='
            f'{self.no_growth_timeout:.1f}s, '
            f'growth_epsilon='
            f'{self.growth_epsilon:.3f}m²'
        )

    def now_sec(self):
        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    def update_map_growth(self, map_area, now):
        if self.last_map_area is None:
            self.last_map_area = map_area
            self.last_growth_time = now

            # First report only establishes the baseline.
            return False, 0.0

        growth = map_area - self.last_map_area

        if growth >= self.growth_epsilon:
            self.last_map_area = map_area
            self.last_growth_time = now
            return True, growth

        # Do not update the reference for tiny increases.
        # This allows small increases to accumulate.
        return False, growth

    def report_callback(self, request, response):
        now = self.now_sec()

        growth_detected, growth = (
            self.update_map_growth(
                request.map_area_m2,
                now
            )
        )

        productive_failure = (
            not request.success
            and growth_detected
        )

        if request.success:
            self.consecutive_failures = 0
            response.blacklist_goal = False

        elif productive_failure:
            # Navigation failed, but useful map growth
            # occurred. Blacklist this goal but do not
            # increase the unproductive failure streak.
            self.consecutive_failures = 0
            response.blacklist_goal = True

        else:
            self.consecutive_failures += 1
            response.blacklist_goal = True

        no_growth_duration = (
            now - self.last_growth_time
        )

        failure_escalation = (
            self.consecutive_failures
            >= self.max_failures
        )

        no_growth_escalation = (
            no_growth_duration
            >= self.no_growth_timeout
        )

        response.escalate = (
            failure_escalation
            or no_growth_escalation
        )

        response.consecutive_failures = (
            self.consecutive_failures
        )

        reasons = []

        if growth_detected:
            reasons.append(
                'map growth detected '
                f'({growth:.3f} m²)'
            )

        if productive_failure:
            reasons.append(
                'productive navigation failure; '
                'failure streak reset'
            )

        if failure_escalation:
            reasons.append(
                'consecutive failure threshold reached'
            )

        if no_growth_escalation:
            reasons.append(
                'map growth timeout reached'
            )

        if not reasons:
            reasons.append('continue exploration')

        response.message = '; '.join(reasons)

        self.get_logger().info(
            f'goal=({request.goal_x:.2f}, '
            f'{request.goal_y:.2f}), '
            f'success={request.success}, '
            f'failures={self.consecutive_failures}, '
            f'map_area={request.map_area_m2:.3f}m², '
            f'growth={growth:.3f}m², '
            f'productive_failure='
            f'{productive_failure}, '
            f'no_growth={no_growth_duration:.1f}s, '
            f'blacklist={response.blacklist_goal}, '
            f'escalate={response.escalate}'
        )

        return response


def main():
    rclpy.init()

    node = None

    try:
        node = RecoverySupervisor()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f'FAIL: {error}')

    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
