#!/usr/bin/env python3

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelSafetyFilter(Node):
    def __init__(self):
        super().__init__('cmd_vel_safety_filter')

        self.declare_parameter(
            'input_topic',
            '/cmd_vel_collision_checked'
        )
        self.declare_parameter(
            'output_topic',
            '/cmd_vel'
        )
        self.declare_parameter(
            'timeout_sec',
            1.0
        )

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.timeout_sec = float(
            self.get_parameter('timeout_sec').value
        )

        self.last_command_time = None
        self.timeout_active = False

        self.publisher = self.create_publisher(
            Twist,
            output_topic,
            10
        )

        self.subscription = self.create_subscription(
            Twist,
            input_topic,
            self.command_callback,
            20
        )

        self.timer = self.create_timer(
            0.1,
            self.timeout_callback
        )

        self.get_logger().info(
            f'Safety pipeline: {input_topic} → {output_topic}, '
            f'timeout={self.timeout_sec:.2f}s'
        )

    def command_callback(self, message):
        self.last_command_time = time.monotonic()

        if self.timeout_active:
            self.get_logger().info('Command stream recovered')

        self.timeout_active = False
        self.publisher.publish(message)

    def timeout_callback(self):
        if self.last_command_time is None:
            # Hold a deterministic zero command throughout hardware preflight.
            self.publisher.publish(Twist())
            return

        gap = time.monotonic() - self.last_command_time

        if gap < self.timeout_sec:
            return

        stop = Twist()
        self.publisher.publish(stop)

        if not self.timeout_active:
            self.timeout_active = True
            self.get_logger().warning(
                f'COMMAND TIMEOUT: gap={gap:.3f}s, publishing stop'
            )

    def publish_stop(self):
        stop = Twist()

        for _ in range(5):
            self.publisher.publish(stop)
            time.sleep(0.02)


def main():
    rclpy.init()
    node = CmdVelSafetyFilter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
