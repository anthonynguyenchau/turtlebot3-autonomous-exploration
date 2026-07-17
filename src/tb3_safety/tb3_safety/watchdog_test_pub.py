import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TestPublisher(Node):
    def __init__(self):
        super().__init__('watchdog_test_pub')
        self.pub = self.create_publisher(Twist, '/cmd_vel_test', 10)
        self.start = time.monotonic()
        self.phase = ''
        self.done = False
        self.create_timer(0.1, self.tick)

    def tick(self):
        t = time.monotonic() - self.start
        msg = Twist()

        if t < 3:
            phase = 'WAITING_FOR_DDS'
        elif t < 6:
            phase = 'TEST_ACTIVE'
            msg.linear.x = 0.1
            self.pub.publish(msg)
        elif t < 8:
            phase = 'TEST_SILENCE'
        elif t < 11:
            phase = 'TEST_RECOVERY'
            msg.linear.x = 0.1
            self.pub.publish(msg)
        elif t < 13:
            phase = 'TEST_IDLE'
            self.pub.publish(msg)
        else:
            self.done = True
            return

        if phase != self.phase:
            self.phase = phase
            print(phase, flush=True)


def main():
    rclpy.init()
    node = TestPublisher()

    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
