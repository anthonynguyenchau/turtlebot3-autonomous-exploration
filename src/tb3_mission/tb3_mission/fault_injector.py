#!/usr/bin/env python3

import argparse
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        'scenario',
        choices=['low_battery', 'mission_stop'],
    )
    parser.add_argument('--delay', type=float, default=2.0)
    return parser.parse_args()


def main(args=None):
    options = parse_arguments()
    rclpy.init(args=args)
    node = Node('tb3_fault_injector')

    battery_pub = node.create_publisher(
        BatteryState, '/battery_state', 10
    )
    stop_pub = node.create_publisher(
        Bool, '/mission/stop_requested', 10
    )

    deadline = time.monotonic() + max(0.0, options.delay)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    for _ in range(10):
        if options.scenario == 'low_battery':
            message = BatteryState()
            message.header.stamp = node.get_clock().now().to_msg()
            message.percentage = 0.05
            message.present = True
            battery_pub.publish(message)
        else:
            stop_pub.publish(Bool(data=True))
        rclpy.spin_once(node, timeout_sec=0.1)

    print(f'FAULT_INJECTED={options.scenario}')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
