import time
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from rclpy.node import Node


class CmdWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_watchdog')

        self.declare_parameter('input_topic', '/cmd_vel_nav')
        self.declare_parameter('timeout', 0.4)

        topic = self.get_parameter('input_topic').value
        self.timeout = float(self.get_parameter('timeout').value)

        self.last_rx = time.monotonic()
        self.active = False
        self.timed_out = False

        self.timeout_pub = self.create_publisher(
            Bool, '/cmd_watchdog/timeout', 10
        )
        self.status_pub = self.create_publisher(
            String, '/cmd_watchdog/status', 10
        )
        self.create_subscription(Twist, topic, self.cmd_callback, 20)
        self.create_timer(0.05, self.check_timeout)

        self.publish_state('IDLE', False)
        self.get_logger().info(
            f'Watching {topic}, timeout={self.timeout:.3f}s'
        )

    def publish_state(self, status, timeout):
        self.timeout_pub.publish(Bool(data=timeout))
        self.status_pub.publish(String(data=status))

    def cmd_callback(self, msg):
        self.last_rx = time.monotonic()
        moving = (
            abs(msg.linear.x) > 0.001
            or abs(msg.linear.y) > 0.001
            or abs(msg.angular.z) > 0.001
        )

        if moving:
            if self.timed_out:
                self.get_logger().info('RECOVERED')
            elif not self.active:
                self.get_logger().info('ACTIVE')

            self.active = True
            self.timed_out = False
            self.publish_state('ACTIVE', False)
        else:
            if self.active or self.timed_out:
                self.get_logger().info('IDLE')

            self.active = False
            self.timed_out = False
            self.publish_state('IDLE', False)

    def check_timeout(self):
        gap = time.monotonic() - self.last_rx

        if self.active and not self.timed_out and gap > self.timeout:
            self.timed_out = True
            self.publish_state('TIMEOUT', True)
            self.get_logger().error(f'TIMEOUT: command gap={gap:.3f}s')


def main(args=None):
    rclpy.init(args=args)
    node = CmdWatchdog()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
