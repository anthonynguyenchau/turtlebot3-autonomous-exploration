#!/usr/bin/env python3

import math
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.VOLATILE

        self.map_msg = None
        self.goal_active = False
        self.current_goal = None
        self.blacklist = []

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.declare_parameter('map_topic', '/adaptive_map')
        map_topic = self.get_parameter('map_topic').value

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            map_qos
        )

        self.create_timer(3.0, self.exploration_cycle)

        self.get_logger().info(
            f'Frontier Explorer started: map_topic={map_topic}'
        )

    def map_callback(self, msg):
        self.map_msg = msg

    def get_robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time()
            )

            return (
                transform.transform.translation.x,
                transform.transform.translation.y
            )

        except Exception:
            return None

    @staticmethod
    def neighbors(x, y, width, height):
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue

                nx = x + dx
                ny = y + dy

                if 0 <= nx < width and 0 <= ny < height:
                    yield nx, ny

    def find_frontiers(self):
        msg = self.map_msg

        width = msg.info.width
        height = msg.info.height
        data = msg.data

        frontier_cells = set()

        for y in range(1, height - 1):
            row = y * width

            for x in range(1, width - 1):
                index = row + x

                # A frontier is a free cell adjacent to unknown space.
                if data[index] != 0:
                    continue

                for nx, ny in self.neighbors(x, y, width, height):
                    if data[ny * width + nx] == -1:
                        frontier_cells.add((x, y))
                        break

        clusters = []

        while frontier_cells:
            start = frontier_cells.pop()
            queue = deque([start])
            cluster = [start]

            while queue:
                cell_x, cell_y = queue.popleft()

                for neighbor in self.neighbors(
                    cell_x,
                    cell_y,
                    width,
                    height
                ):
                    if neighbor in frontier_cells:
                        frontier_cells.remove(neighbor)
                        queue.append(neighbor)
                        cluster.append(neighbor)

            # Discard frontier clusters that are too small or noisy.
            if len(cluster) >= 8:
                clusters.append(cluster)

        return clusters

    def cell_to_world(self, cell_x, cell_y):
        info = self.map_msg.info

        world_x = (
            info.origin.position.x
            + (cell_x + 0.5) * info.resolution
        )

        world_y = (
            info.origin.position.y
            + (cell_y + 0.5) * info.resolution
        )

        return world_x, world_y

    def is_blacklisted(self, x, y):
        for blocked_x, blocked_y in self.blacklist:
            if math.hypot(x - blocked_x, y - blocked_y) < 0.6:
                return True

        return False

    def choose_goal(self, robot_x, robot_y):
        clusters = self.find_frontiers()
        candidates = []

        for cluster in clusters:
            mean_x = sum(cell[0] for cell in cluster) / len(cluster)
            mean_y = sum(cell[1] for cell in cluster) / len(cluster)

            # Select the frontier cell nearest the cluster center.
            cell_x, cell_y = min(
                cluster,
                key=lambda cell: (
                    (cell[0] - mean_x) ** 2
                    + (cell[1] - mean_y) ** 2
                )
            )

            goal_x, goal_y = self.cell_to_world(cell_x, cell_y)
            distance = math.hypot(goal_x - robot_x, goal_y - robot_y)

            if distance < 0.45:
                continue

            if self.is_blacklisted(goal_x, goal_y):
                continue

            # Prefer nearby frontiers while rewarding larger clusters.
            score = distance - 0.01 * len(cluster)

            candidates.append(
                (score, goal_x, goal_y, len(cluster))
            )

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0])
        return candidates[0]

    def exploration_cycle(self):
        if self.goal_active or self.map_msg is None:
            return

        robot_position = self.get_robot_position()

        if robot_position is None:
            self.get_logger().warn('Waiting for map → base_footprint TF')
            return

        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('Waiting for NavigateToPose server')
            return

        robot_x, robot_y = robot_position
        selected = self.choose_goal(robot_x, robot_y)

        if selected is None:
            self.get_logger().info(
                'No reachable frontier found. Exploration may be complete.'
            )
            return

        _, goal_x, goal_y, cluster_size = selected

        yaw = math.atan2(
            goal_y - robot_y,
            goal_x - robot_x
        )

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()

        goal_pose.pose.position.x = goal_x
        goal_pose.pose.position.y = goal_y

        goal_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = goal_pose

        self.current_goal = (goal_x, goal_y)
        self.goal_active = True

        self.get_logger().info(
            f'New frontier goal: x={goal_x:.2f}, '
            f'y={goal_y:.2f}, cells={cluster_size}'
        )

        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn('Frontier goal rejected')
            self.blacklist.append(self.current_goal)
            self.goal_active = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        result = future.result()
        status = result.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Frontier goal reached')
        else:
            self.get_logger().warn(
                f'Frontier goal failed, status={status}'
            )

            if self.current_goal is not None:
                self.blacklist.append(self.current_goal)

        self.current_goal = None
        self.goal_active = False


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
