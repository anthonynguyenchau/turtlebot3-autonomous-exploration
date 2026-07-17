import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class GapMonitor(Node):
    def __init__(self):
        super().__init__('cmd_gap_monitor')

        self.start_time = time.monotonic()
        self.last_rx = None
        self.last_cmd_moving = False
        self.interarrival_gaps = []
        self.max_active_silence = 0.0
        self.message_count = 0
        self.finished = False

        self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.cmd_callback,
            20
        )

        self.create_timer(0.02, self.timer_callback)

        print(
            'Monitoring /cmd_vel_nav for 45 seconds.\n'
            'Send a Nav2 Goal and create replanning now...',
            flush=True
        )

    def cmd_callback(self, msg):
        now = time.monotonic()

        moving = (
            abs(msg.linear.x) > 0.001
            or abs(msg.linear.y) > 0.001
            or abs(msg.angular.z) > 0.001
        )

        if self.last_rx is not None and (
            self.last_cmd_moving or moving
        ):
            self.interarrival_gaps.append(now - self.last_rx)

        self.last_rx = now
        self.last_cmd_moving = moving
        self.message_count += 1

    def timer_callback(self):
        now = time.monotonic()

        if self.last_cmd_moving and self.last_rx is not None:
            silence = now - self.last_rx
            self.max_active_silence = max(
                self.max_active_silence,
                silence
            )

        if now - self.start_time >= 45.0:
            self.finished = True


def main():
    rclpy.init()
    node = GapMonitor()

    while rclpy.ok() and not node.finished:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.interarrival_gaps:
        average_gap = statistics.mean(node.interarrival_gaps)
        maximum_gap = max(node.interarrival_gaps)
    else:
        average_gap = 0.0
        maximum_gap = 0.0

    summary = (
        '\n=== CMD GAP SUMMARY ===\n'
        f'messages_received={node.message_count}\n'
        f'average_interarrival_gap={average_gap:.3f}s\n'
        f'max_interarrival_gap={maximum_gap:.3f}s\n'
        f'max_active_silence={node.max_active_silence:.3f}s\n'
    )

    print(summary, flush=True)

    output = (
        '/home/anthony/tb3_auto_mapping_ws/'
        'docs/evidence/day02/cmd_gap_monitor.txt'
    )

    with open(output, 'w', encoding='utf-8') as file:
        file.write(summary)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
