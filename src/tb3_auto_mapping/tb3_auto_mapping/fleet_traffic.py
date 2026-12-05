"""Exclusive-room reservation and a fail-closed command gate for simulation."""
from collections import deque
import json
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Reservation:
    """One owner; never transfer ownership before fresh stationary feedback."""
    def __init__(self, names, odom_timeout=1.0, settle_time=0.5):
        self.names = names
        self.odom_timeout = odom_timeout
        self.settle_time = settle_time
        self.feedback = {}
        self.owner = None
        self.state = 'idle'
        self.stopped_since = None

    def observe(self, name, now, speed, turn):
        if not all(math.isfinite(v) for v in (now, speed, turn)):
            self.feedback.pop(name, None)
            return
        self.feedback[name] = (now, speed, turn)

    def fresh(self, now):
        return all(n in self.feedback and 0 <= now-self.feedback[n][0] < self.odom_timeout
                   for n in self.names)

    def stopped(self, now):
        return self.fresh(now) and all(abs(v[1]) < 0.02 and abs(v[2]) < 0.05
                                       for v in self.feedback.values())

    def acquire(self, name, now):
        if self.owner is not None or not self.stopped(now):
            return False
        self.owner, self.state = name, 'sending'
        return True

    def finish(self):
        self.state = 'settling'
        self.stopped_since = None

    def tick(self, now):
        if self.state != 'settling':
            return
        if not self.stopped(now):
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now
        elif now-self.stopped_since >= self.settle_time:
            self.owner, self.state = None, 'idle'

    def allowed(self, name, now):
        return self.owner == name and self.state == 'running' and self.fresh(now)


class FleetTraffic(Node):
    def __init__(self):
        super().__init__('fleet_traffic')
        names = list(self.declare_parameter('robots', ['robot1', 'robot2']).value)
        self.gate = Reservation(names,
            float(self.declare_parameter('odom_timeout', 1.0).value),
            float(self.declare_parameter('settle_time', 0.5).value))
        self.command_timeout = float(self.declare_parameter('command_timeout', 0.5).value)
        self.queue = deque()
        self.commands = {}
        self.navigation_clients, self.outputs, self.subscriptions_ = {}, {}, []
        self.goal_handle = None
        self.cancel_requested = False
        self.last_status = ''
        for name in names:
            self.navigation_clients[name] = ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose')
            self.outputs[name] = self.create_publisher(Twist, f'/{name}/cmd_vel_traffic', 10)
            self.subscriptions_.extend([
                self.create_subscription(PoseStamped, f'/{name}/goal_request',
                    lambda msg, n=name: self.request(n, msg), 10),
                self.create_subscription(Odometry, f'/{name}/odom',
                    lambda msg, n=name: self.odometry(n, msg), qos_profile_sensor_data),
                self.create_subscription(Twist, f'/{name}/cmd_vel_collision_checked',
                    lambda msg, n=name: self.command(n, msg), 10)])
        self.status_pub = self.create_publisher(String, '/traffic/status', 10)
        self.cancel_service = self.create_service(Trigger, '/traffic/cancel_all', self.cancel_all)
        self.timer = self.create_timer(0.05, self.tick)

    def request(self, name, pose):
        q = pose.pose.orientation
        values = [pose.pose.position.x, pose.pose.position.y, q.x, q.y, q.z, q.w]
        if pose.header.frame_id != 'map' or not all(math.isfinite(v) for v in values) or \
                abs(sum(v*v for v in (q.x, q.y, q.z, q.w))-1.0) > 0.01:
            self.get_logger().error('Goal requires map frame and a normalized quaternion')
            return
        # One pending request per robot; active goals are never silently preempted.
        self.queue = deque((n, p) for n, p in self.queue if n != name)
        self.queue.append((name, pose))
        self.get_logger().info(f'Queued {name}: ({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})')

    def odometry(self, name, msg):
        v = msg.twist.twist
        self.gate.observe(name, time.monotonic(), math.hypot(v.linear.x, v.linear.y), v.angular.z)

    def command(self, name, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.commands[name] = (time.monotonic(), msg)

    def tick(self):
        now = time.monotonic()
        self.gate.tick(now)
        if self.gate.owner is None and self.queue:
            name, pose = self.queue[0]
            if self.navigation_clients[name].server_is_ready() and self.gate.acquire(name, now):
                self.queue.popleft()
                self.cancel_requested = False
                self.commands.clear()
                goal = NavigateToPose.Goal()
                pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose = pose
                self.navigation_clients[name].send_goal_async(goal).add_done_callback(self.accepted)
        for name, publisher in self.outputs.items():
            stamp, command = self.commands.get(name, (-math.inf, Twist()))
            publisher.publish(command if self.gate.allowed(name, now) and
                              now-stamp < self.command_timeout else Twist())
        status = json.dumps({'owner': self.gate.owner, 'state': self.gate.state,
                             'queue': [n for n, _ in self.queue],
                             'odometry_fresh': self.gate.fresh(now)})
        self.status_pub.publish(String(data=status))
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status

    def accepted(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.get_logger().warning('Navigation rejected goal')
                self.gate.finish()
                return
            self.goal_handle = handle
            self.gate.state = 'running'
            handle.get_result_async().add_done_callback(self.finished)
            if self.cancel_requested:
                self.gate.state = 'cancelling'
                handle.cancel_goal_async()
        except Exception as exc:
            # Unknown action state must not grant the room to another robot.
            self.gate.state = 'fault'
            self.get_logger().error(f'Goal submission failed; traffic held: {exc}')

    def finished(self, future):
        try:
            self.get_logger().info(f'{self.gate.owner} navigation result: {future.result().status}')
            self.goal_handle = None
            self.gate.finish()
        except Exception as exc:
            self.gate.state = 'fault'
            self.get_logger().error(f'Action result unavailable; traffic held: {exc}')

    def cancel_all(self, request, response):
        self.queue.clear()
        self.cancel_requested = True
        if self.goal_handle is not None:
            self.gate.state = 'cancelling'
            self.goal_handle.cancel_goal_async()
        response.success = True
        response.message = 'Queue cleared; active motion gated off; cancellation requested.'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FleetTraffic()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            for publisher in node.outputs.values():
                publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
