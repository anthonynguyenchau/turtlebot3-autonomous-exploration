"""Non-moving readiness gates for the physical TurtleBot3 pipeline."""
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


VALID_PHASES = ('sensors', 'map', 'adaptive')


def valid_grid(msg):
    """Return true only for a complete, usable occupancy grid."""
    return (msg.info.width > 0 and msg.info.height > 0 and
            msg.info.resolution > 0.0 and
            len(msg.data) == msg.info.width * msg.info.height)


class ReadinessCheck(Node):
    """Wait for fresh messages and exact required TF links without moving."""

    def __init__(self):
        super().__init__('real_readiness_check')
        self.phase = self.declare_parameter('phase', 'sensors').value
        self.timeout = float(self.declare_parameter('timeout_sec', 30.0).value)
        self.max_age = float(self.declare_parameter('max_data_age_sec', 1.0).value)
        if self.phase not in VALID_PHASES:
            raise ValueError(f'phase must be one of {VALID_PHASES}')
        self.started = time.monotonic()
        self.received = {}
        sensor_qos = qos_profile_sensor_data
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._topic_subscriptions = []
        if self.phase in ('sensors', 'adaptive'):
            self._topic_subscriptions.extend([
                self.create_subscription(
                    LaserScan, '/scan', self._callback('/scan'), sensor_qos),
                self.create_subscription(
                    Odometry, '/odom', self._callback('/odom'), sensor_qos),
            ])
        if self.phase in ('map', 'adaptive'):
            self._topic_subscriptions.append(self.create_subscription(
                OccupancyGrid, '/map', self._map_callback('/map'), map_qos))
        if self.phase == 'adaptive':
            self._topic_subscriptions.append(self.create_subscription(
                OccupancyGrid, '/adaptive_map',
                self._map_callback('/adaptive_map'), map_qos))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _callback(self, topic):
        def callback(_msg):
            self.received[topic] = time.monotonic()
        return callback

    def _map_callback(self, topic):
        def callback(msg):
            if valid_grid(msg):
                self.received[topic] = time.monotonic()
        return callback

    def topic_has_publisher(self, topic):
        return bool(self.get_publishers_info_by_topic(topic))

    def fresh(self, topic):
        stamp = self.received.get(topic)
        return stamp is not None and time.monotonic() - stamp <= self.max_age

    def received_valid(self, topic):
        """Maps are durable state; validity does not expire like sensor data."""
        return topic in self.received

    def conditions(self):
        checks = {}
        if self.phase in ('sensors', 'adaptive'):
            checks.update({
                '/scan publisher': self.topic_has_publisher('/scan'),
                '/scan fresh': self.fresh('/scan'),
                '/odom publisher': self.topic_has_publisher('/odom'),
                '/odom fresh': self.fresh('/odom'),
                '/tf publisher': self.topic_has_publisher('/tf'),
                '/tf_static publisher': self.topic_has_publisher('/tf_static'),
                'TF odom->base_footprint': self.tf_buffer.can_transform(
                    'odom', 'base_footprint', rclpy.time.Time()),
                'TF base_footprint->base_scan': self.tf_buffer.can_transform(
                    'base_footprint', 'base_scan', rclpy.time.Time()),
            })
        if self.phase in ('map', 'adaptive'):
            checks.update({
                'slam_toolbox node': any(name == 'slam_toolbox'
                                         for name, _ns in self.get_node_names_and_namespaces()),
                'TF map->odom': self.tf_buffer.can_transform(
                    'map', 'odom', rclpy.time.Time()),
                '/map valid': self.received_valid('/map'),
            })
        if self.phase == 'adaptive':
            checks['/adaptive_map valid'] = self.received_valid('/adaptive_map')
        return checks

    def wait(self):
        last_report = 0.0
        while rclpy.ok() and time.monotonic() - self.started < self.timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            checks = self.conditions()
            if all(checks.values()):
                self.get_logger().info(f'READINESS PASS [{self.phase}]')
                return True
            if time.monotonic() - last_report >= 5.0:
                failed = ', '.join(name for name, passed in checks.items() if not passed)
                self.get_logger().info(f'READINESS WAIT [{self.phase}]: {failed}')
                last_report = time.monotonic()
        checks = self.conditions()
        failed = ', '.join(name for name, passed in checks.items() if not passed)
        self.get_logger().error(f'READINESS FAIL [{self.phase}]: {failed}')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = ReadinessCheck()
    passed = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if passed else 2)
