#!/usr/bin/env python3

import math
import time

import rclpy
from action_msgs.srv import CancelGoal
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String


TERMINAL_EXPLORATION_STATES = {
    'RUNTIME_REACHED',
    'TARGET_REACHED',
    'NO_REACHABLE_FRONTIERS',
    'MAXIMUM_ATTEMPTS_REACHED',
    'SUPERVISOR_ESCALATED',
    'SUPERVISOR_UNAVAILABLE',
}


class MissionManager(Node):
    """Coordinate mission state without publishing velocity commands."""

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('mission_timeout_sec', 900.0)
        self.declare_parameter('low_battery_threshold', 0.20)
        self.declare_parameter('coverage_target', 0.0)
        self.declare_parameter('coverage_hold_sec', 20.0)
        self.declare_parameter(
            'no_map_growth_completion_sec', 90.0
        )
        self.declare_parameter('map_growth_epsilon_m2', 0.02)
        self.declare_parameter('save_map', True)
        self.declare_parameter(
            'map_url', 'maps/tb3_mission_map'
        )
        self.declare_parameter('startup_timeout_sec', 30.0)

        self.mission_timeout = float(
            self.get_parameter('mission_timeout_sec').value
        )
        self.low_battery = float(
            self.get_parameter('low_battery_threshold').value
        )
        self.coverage_target = float(
            self.get_parameter('coverage_target').value
        )
        self.coverage_hold = float(
            self.get_parameter('coverage_hold_sec').value
        )
        self.no_growth_completion = float(
            self.get_parameter(
                'no_map_growth_completion_sec'
            ).value
        )
        self.growth_epsilon = float(
            self.get_parameter('map_growth_epsilon_m2').value
        )
        self.should_save_map = bool(
            self.get_parameter('save_map').value
        )
        self.map_url = str(
            self.get_parameter('map_url').value
        )
        self.startup_timeout = float(
            self.get_parameter('startup_timeout_sec').value
        )

        self.state = 'IDLE'
        self.started_wall = time.monotonic()
        self.exploring_started = None
        self.map_received = False
        self.battery_percentage = math.nan
        self.exploration_status = 'NOT_STARTED'
        self.known_area = 0.0
        self.high_water_area = 0.0
        self.last_growth_wall = time.monotonic()
        self.coverage = 0.0
        self.coverage_reached_wall = None
        self.stop_sent = False
        self.cancel_sent = False
        self.save_requested = False
        self.save_future = None
        self.initial_known_area = None
        self.odom_previous = None
        self.travel_distance = 0.0
        self.summary_printed = False

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.state_pub = self.create_publisher(
            String, '/mission/state', latched_qos
        )
        self.stop_pub = self.create_publisher(
            Bool, '/mission/stop_requested', latched_qos
        )

        self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10
        )
        self.create_subscription(
            Odometry, '/odom', self.odom_callback, 20
        )
        self.create_subscription(
            BatteryState,
            '/battery_state',
            self.battery_callback,
            10,
        )
        self.create_subscription(
            String,
            '/exploration/status',
            self.exploration_callback,
            10,
        )

        self.cancel_client = self.create_client(
            CancelGoal,
            '/navigate_to_pose/_action/cancel_goal',
        )
        self.save_client = self.create_client(
            SaveMap, '/map_saver/save_map'
        )
        self.timer = self.create_timer(0.5, self.tick)

        self.transition('SYSTEM_CHECK', 'mission manager started')

    def transition(self, new_state, reason):
        if new_state == self.state:
            return
        old_state = self.state
        self.state = new_state
        self.state_pub.publish(String(data=new_state))
        self.get_logger().info(
            f'STATE {old_state} -> {new_state}: {reason}'
        )

    def map_callback(self, message):
        self.map_received = True
        resolution_area = (
            message.info.resolution * message.info.resolution
        )
        known = sum(value >= 0 for value in message.data)
        free = sum(value == 0 for value in message.data)
        occupied = sum(value >= 65 for value in message.data)
        total = max(1, len(message.data))

        self.coverage = known / total
        self.known_area = (free + occupied) * resolution_area
        if self.initial_known_area is None:
            self.initial_known_area = self.known_area

        if (
            self.known_area
            >= self.high_water_area + self.growth_epsilon
        ):
            self.high_water_area = self.known_area
            self.last_growth_wall = time.monotonic()

    def odom_callback(self, message):
        point = message.pose.pose.position
        pose = (float(point.x), float(point.y))

        if self.odom_previous is not None:
            segment = math.hypot(
                pose[0] - self.odom_previous[0],
                pose[1] - self.odom_previous[1],
            )
            if segment <= 0.50:
                self.travel_distance += segment

        self.odom_previous = pose

    def print_summary(self):
        if self.summary_printed:
            return
        self.summary_printed = True
        initial_area = self.initial_known_area or 0.0
        growth = max(0.0, self.known_area - initial_area)
        runtime = (
            time.monotonic() - self.exploring_started
            if self.exploring_started is not None
            else 0.0
        )
        print('\n===== MISSION FINAL REPORT =====', flush=True)
        print(f'runtime_sec={runtime:.1f}', flush=True)
        print(
            f'explored_area_m2={self.known_area:.3f}',
            flush=True,
        )
        print(f'map_growth_m2={growth:.3f}', flush=True)
        print(
            f'travel_distance_m={self.travel_distance:.3f}',
            flush=True,
        )
        print(f'coverage_ratio={self.coverage:.4f}', flush=True)
        print(f'terminal_state={self.state}', flush=True)

    def battery_callback(self, message):
        if math.isfinite(message.percentage):
            self.battery_percentage = float(message.percentage)

    def exploration_callback(self, message):
        self.exploration_status = message.data

    def request_stop_and_cancel(self):
        if not self.stop_sent:
            self.stop_pub.publish(Bool(data=True))
            self.stop_sent = True

        if self.cancel_sent:
            return

        if not self.cancel_client.service_is_ready():
            return

        request = CancelGoal.Request()
        request.goal_info.stamp.sec = 0
        request.goal_info.stamp.nanosec = 0
        request.goal_info.goal_id.uuid = [0] * 16
        self.cancel_client.call_async(request)
        self.cancel_sent = True
        self.get_logger().info('Requested cancellation of all Nav2 goals')

    def request_map_save(self):
        if not self.should_save_map:
            self.transition('FINISHED', 'map saving disabled')
            return

        if self.save_requested:
            if self.save_future is not None and self.save_future.done():
                response = self.save_future.result()
                if response is not None and response.result:
                    self.transition('FINISHED', 'map saved')
                else:
                    self.transition('FAILED', 'map save failed')
            return

        if not self.save_client.service_is_ready():
            return

        request = SaveMap.Request()
        request.map_topic = '/map'
        request.map_url = self.map_url
        request.image_format = 'pgm'
        request.map_mode = 'trinary'
        request.free_thresh = 0.25
        request.occupied_thresh = 0.65
        self.save_future = self.save_client.call_async(request)
        self.save_requested = True
        self.get_logger().info(f'Saving map to {self.map_url}')

    def completion_reason(self, now):
        if self.exploration_status in TERMINAL_EXPLORATION_STATES:
            return f'exploration={self.exploration_status}'

        if (
            self.coverage_target > 0.0
            and self.coverage >= self.coverage_target
        ):
            if self.coverage_reached_wall is None:
                self.coverage_reached_wall = now
            elif now - self.coverage_reached_wall >= self.coverage_hold:
                return (
                    f'coverage={self.coverage:.3f} held for '
                    f'{self.coverage_hold:.1f}s'
                )
        else:
            self.coverage_reached_wall = None

        if (
            self.no_growth_completion > 0.0
            and now - self.last_growth_wall
            >= self.no_growth_completion
        ):
            return (
                'map growth stopped for '
                f'{self.no_growth_completion:.1f}s'
            )

        return None

    def tick(self):
        now = time.monotonic()

        if self.state == 'FINISHED':
            self.print_summary()
            self.get_logger().info('Mission finished; shutting down')
            rclpy.shutdown()
            return

        if self.state == 'SYSTEM_CHECK':
            if self.map_received:
                self.exploring_started = now
                self.transition('EXPLORING', 'map and Nav2 data ready')
            elif now - self.started_wall >= self.startup_timeout:
                self.transition('FAILED', 'startup timeout')
            return

        if self.state == 'EXPLORING':
            if (
                math.isfinite(self.battery_percentage)
                and self.battery_percentage <= self.low_battery
            ):
                self.transition(
                    'LOW_BATTERY',
                    f'battery={self.battery_percentage:.3f}',
                )
                return

            elapsed = now - self.exploring_started
            if (
                self.mission_timeout > 0.0
                and elapsed >= self.mission_timeout
            ):
                self.transition('TIMEOUT', f'elapsed={elapsed:.1f}s')
                return

            reason = self.completion_reason(now)
            if reason is not None:
                self.transition('COMPLETE', reason)
            return

        if self.state in {
            'COMPLETE', 'TIMEOUT', 'LOW_BATTERY', 'FAILED'
        }:
            self.request_stop_and_cancel()
            if self.state == 'FAILED':
                self.get_logger().error(
                    'Mission failed; shutting down launch'
                )
                rclpy.shutdown()
                return
            self.transition('SAVE_MAP', 'navigation stopped')
            return

        if self.state == 'SAVE_MAP':
            self.request_stop_and_cancel()
            self.request_map_save()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_pub.publish(Bool(data=True))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
