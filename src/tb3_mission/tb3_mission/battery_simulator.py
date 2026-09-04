#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState


class BatterySimulator(Node):
    def __init__(self):
        super().__init__('battery_simulator')
        self.declare_parameter('initial_percentage', 1.0)
        self.declare_parameter('drain_per_minute', 0.01)
        self.declare_parameter('publish_frequency', 1.0)

        self.percentage = float(
            self.get_parameter('initial_percentage').value
        )
        self.drain_per_minute = float(
            self.get_parameter('drain_per_minute').value
        )
        frequency = float(
            self.get_parameter('publish_frequency').value
        )
        if frequency <= 0.0:
            raise RuntimeError('publish_frequency must be positive')

        self.period = 1.0 / frequency
        self.publisher = self.create_publisher(
            BatteryState, '/battery_state', 10
        )
        self.timer = self.create_timer(self.period, self.tick)

    def tick(self):
        self.percentage = max(
            0.0,
            self.percentage
            - self.drain_per_minute * self.period / 60.0,
        )
        message = BatteryState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.percentage = self.percentage
        message.voltage = math.nan
        message.current = math.nan
        message.present = True
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = BatterySimulator()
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
