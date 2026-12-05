"""Classify Nav2 success using goal, odometry and TF evidence."""
import math

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


def validate_success(goal_distance, odom_displacement, position_error,
                     orientation_error, tf_valid, position_tolerance=0.25,
                     orientation_tolerance=1.0, motion_threshold=0.05):
    """Return the auditable terminal classification for a Nav2 success."""
    if not tf_valid:
        return 'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION'
    required_motion = goal_distance > position_tolerance
    if required_motion and odom_displacement < motion_threshold:
        return 'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION'
    if (position_error > position_tolerance or
            orientation_error > orientation_tolerance):
        return 'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION'
    return 'VALIDATED_GOAL_SUCCESS'


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GoalMotionValidator(Node):
    """Publish a stricter outcome beside Nav2's action result."""

    def __init__(self):
        super().__init__('goal_motion_validator')
        self.position_tolerance = float(self.declare_parameter(
            'position_tolerance', 0.25).value)
        self.orientation_tolerance = float(self.declare_parameter(
            'orientation_tolerance', 1.0).value)
        self.motion_threshold = float(self.declare_parameter(
            'motion_threshold', 0.05).value)
        self.publisher = self.create_publisher(String, '/validated_goal_result', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom = None
        self.start_odom = None
        self.start_pose = None
        self.goal = None
        self.accepted = False
        self.tf_valid = True
        self.last_status = None
        self.create_subscription(Odometry, '/odom', self.odom_callback, 20)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.create_subscription(Path, '/received_global_plan', self.plan_callback, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.status_callback, 10)
        self.create_timer(0.1, self.check_tf)

    def publish_result(self, value):
        self.publisher.publish(String(data=value))
        self.get_logger().info(value)

    def odom_callback(self, msg):
        self.odom = msg.pose.pose

    def goal_callback(self, msg):
        self.begin_goal(msg)

    def plan_callback(self, msg):
        if msg.poses and self.goal is None:
            self.begin_goal(msg.poses[-1])

    def begin_goal(self, msg):
        if self.odom is None or not self.current_pose_valid():
            self.publish_result('PRECONDITION_FAILED')
            return
        self.goal = msg
        self.start_odom = self.odom
        self.start_pose = self.robot_pose()
        self.accepted = False
        self.tf_valid = self.start_pose is not None
        self.last_status = None

    def current_pose_valid(self):
        return self.robot_pose() is not None

    def robot_pose(self):
        try:
            return self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None

    def check_tf(self):
        if self.goal is not None and self.robot_pose() is None:
            self.tf_valid = False

    def status_callback(self, msg):
        if self.goal is None or not msg.status_list:
            return
        status = msg.status_list[-1].status
        if status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
            self.accepted = True
        if status == self.last_status:
            return
        self.last_status = status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.finish_success()
        elif status in (GoalStatus.STATUS_ABORTED,):
            self.publish_result('GOAL_FAILED')
            self.goal = None
        elif status == GoalStatus.STATUS_CANCELED:
            self.publish_result('GOAL_CANCELLED')
            self.goal = None

    def finish_success(self):
        current = self.robot_pose()
        if not self.accepted or current is None or self.start_pose is None:
            result = 'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION'
        else:
            goal_pose = self.goal.pose
            goal_distance = math.hypot(
                goal_pose.position.x - self.start_pose.translation.x,
                goal_pose.position.y - self.start_pose.translation.y)
            odom_displacement = math.hypot(
                self.odom.position.x - self.start_odom.position.x,
                self.odom.position.y - self.start_odom.position.y)
            position_error = math.hypot(
                goal_pose.position.x - current.translation.x,
                goal_pose.position.y - current.translation.y)
            orientation_error = abs(math.atan2(
                math.sin(yaw(goal_pose.orientation) - yaw(current.rotation)),
                math.cos(yaw(goal_pose.orientation) - yaw(current.rotation))))
            result = validate_success(
                goal_distance, odom_displacement, position_error,
                orientation_error, self.tf_valid, self.position_tolerance,
                self.orientation_tolerance, self.motion_threshold)
        self.publish_result(result)
        self.goal = None


def main(args=None):
    rclpy.init(args=args)
    node = GoalMotionValidator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
