#!/usr/bin/env python3

import os
import time

import rclpy
from rclpy.node import Node


REQUIRED_NODES = {
    'slam_toolbox',
    'controller_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
    'velocity_smoother',
    'collision_monitor',
    'cmd_vel_safety_filter',
    'exploration_manager',
    'recovery_supervisor',
    'mission_manager',
}

REQUIRED_TOPICS = {
    '/scan',
    '/odom',
    '/map',
    '/cmd_vel_nav',
    '/cmd_vel_raw',
    '/cmd_vel_collision_checked',
    '/cmd_vel',
    '/mission/state',
    '/mission/stop_requested',
    '/exploration/status',
}


def main(args=None):
    rclpy.init(args=args)
    node = Node('tb3_architecture_audit')
    deadline = time.monotonic() + 12.0

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

    nodes = set(node.get_node_names())
    topics = {
        name for name, _types in node.get_topic_names_and_types()
    }

    missing_nodes = sorted(REQUIRED_NODES - nodes)
    missing_topics = sorted(REQUIRED_TOPICS - topics)

    print('===== TB3 ARCHITECTURE AUDIT =====')
    print(f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')}")
    print(
        'missing_nodes='
        + (','.join(missing_nodes) if missing_nodes else 'NONE')
    )
    print(
        'missing_topics='
        + (','.join(missing_topics) if missing_topics else 'NONE')
    )

    if missing_nodes or missing_topics:
        print('RESULT=FAIL')
    else:
        print('RESULT=PASS')

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
