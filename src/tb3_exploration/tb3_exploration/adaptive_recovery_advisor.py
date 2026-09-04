#!/usr/bin/env python3
"""Shadow-mode adaptive recovery advisor for TurtleBot3.

This node publishes recommendations only.  It never publishes velocity
commands, sends Nav2 actions, clears costmaps, or changes lifecycle state.
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PolygonStamped
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class AdaptiveRecoveryAdvisor(Node):
    def __init__(self):
        super().__init__("adaptive_recovery_advisor")

        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("robot_radius_fallback", 0.10)
        self.declare_parameter("safety_margin", 0.03)
        self.declare_parameter("lethal_cost", 253)
        self.declare_parameter("unknown_is_unsafe", True)
        self.declare_parameter("scan_window_deg", 10.0)
        self.declare_parameter("minimum_directional_clearance", 0.22)
        self.declare_parameter("report_period", 1.0)

        self.base_frame = str(self.get_parameter("base_frame").value)
        self.radius_fallback = float(
            self.get_parameter("robot_radius_fallback").value
        )
        self.margin = float(self.get_parameter("safety_margin").value)
        self.lethal = int(self.get_parameter("lethal_cost").value)
        self.unknown_unsafe = bool(
            self.get_parameter("unknown_is_unsafe").value
        )
        self.window = math.radians(
            float(self.get_parameter("scan_window_deg").value)
        )
        self.min_clearance = float(
            self.get_parameter("minimum_directional_clearance").value
        )

        live_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.scan = None
        self.costmap = None
        self.footprint = None
        self.plan = None
        self.last_recommendation = None
        self.last_report = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Costmap,
            "/local_costmap/costmap_raw",
            self.costmap_cb,
            live_qos,
        )
        self.create_subscription(
            PolygonStamped,
            "/local_costmap/published_footprint",
            self.footprint_cb,
            live_qos,
        )
        self.create_subscription(Path, "/plan", self.plan_cb, live_qos)

        self.publisher = self.create_publisher(
            String, "/adaptive_recovery/advisory", 10
        )
        period = float(self.get_parameter("report_period").value)
        self.create_timer(max(0.2, period), self.evaluate)

        self.get_logger().info(
            "SHADOW MODE: advisory only; no cmd_vel/action/service output"
        )

    def scan_cb(self, msg):
        self.scan = msg

    def costmap_cb(self, msg):
        self.costmap = msg

    def footprint_cb(self, msg):
        self.footprint = msg

    def plan_cb(self, msg):
        self.plan = msg

    def transform_xy(self, x, y, source, target):
        transform = self.tf_buffer.lookup_transform(
            target,
            source,
            Time(),
            timeout=Duration(seconds=0.10),
        )
        q = transform.transform.rotation
        a = yaw(q)
        c = math.cos(a)
        s = math.sin(a)
        t = transform.transform.translation
        return c * x - s * y + t.x, s * x + c * y + t.y

    def robot_pose_in_costmap(self):
        frame = self.costmap.header.frame_id
        transform = self.tf_buffer.lookup_transform(
            frame,
            self.base_frame,
            Time(),
            timeout=Duration(seconds=0.10),
        )
        t = transform.transform.translation
        return t.x, t.y, yaw(transform.transform.rotation)

    def active_radius(self, robot_x, robot_y):
        if self.footprint is None or not self.footprint.polygon.points:
            return self.radius_fallback

        frame = self.footprint.header.frame_id
        distances = []
        for point in self.footprint.polygon.points:
            try:
                x, y = self.transform_xy(
                    point.x, point.y, frame, self.costmap.header.frame_id
                )
                distances.append(math.hypot(x - robot_x, y - robot_y))
            except TransformException:
                return self.radius_fallback
        return max(distances) if distances else self.radius_fallback

    def world_to_map(self, wx, wy):
        meta = self.costmap.metadata
        origin = meta.origin
        a = yaw(origin.orientation)
        dx = wx - origin.position.x
        dy = wy - origin.position.y
        c = math.cos(a)
        s = math.sin(a)
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        return (
            int(math.floor(lx / meta.resolution)),
            int(math.floor(ly / meta.resolution)),
        )

    def circle_is_clear(self, wx, wy, radius):
        meta = self.costmap.metadata
        resolution = float(meta.resolution)
        center_x, center_y = self.world_to_map(wx, wy)
        cells = int(math.ceil(radius / resolution)) + 1
        checked = 0
        worst = 0

        for my in range(center_y - cells, center_y + cells + 1):
            for mx in range(center_x - cells, center_x + cells + 1):
                if mx < 0 or my < 0 or mx >= meta.size_x or my >= meta.size_y:
                    return False, 255
                local_x = (mx + 0.5) * resolution
                local_y = (my + 0.5) * resolution
                origin_yaw = yaw(meta.origin.orientation)
                c = math.cos(origin_yaw)
                s = math.sin(origin_yaw)
                cx = meta.origin.position.x + c * local_x - s * local_y
                cy = meta.origin.position.y + s * local_x + c * local_y
                if math.hypot(cx - wx, cy - wy) > radius + resolution * 0.71:
                    continue
                cost = int(self.costmap.data[my * meta.size_x + mx])
                checked += 1
                worst = max(worst, cost)
                if cost >= self.lethal:
                    if cost == 255 and not self.unknown_unsafe:
                        continue
                    return False, cost
        return checked > 0, worst

    def path_heading(self):
        if self.plan is None or not self.plan.poses:
            return None
        source = self.plan.header.frame_id
        for pose in self.plan.poses:
            try:
                x, y = self.transform_xy(
                    pose.pose.position.x,
                    pose.pose.position.y,
                    source,
                    self.base_frame,
                )
            except TransformException:
                return None
            distance = math.hypot(x, y)
            if 0.20 <= distance <= 1.00:
                return math.atan2(y, x)
        return None

    def scan_clearance(self, center):
        if self.scan is None:
            return None, 0
        values = []
        angle = self.scan.angle_min
        for distance in self.scan.ranges:
            if (
                math.isfinite(distance)
                and self.scan.range_min <= distance <= self.scan.range_max
                and abs(wrap(angle - center)) <= self.window
            ):
                values.append(float(distance))
            angle += self.scan.angle_increment
        return (min(values), len(values)) if values else (None, 0)

    def backup_clear(self, x, y, heading, radius, distance):
        steps = max(2, int(math.ceil(distance / 0.02)))
        worst = 0
        for step in range(1, steps + 1):
            d = distance * step / steps
            px = x - math.cos(heading) * d
            py = y - math.sin(heading) * d
            clear, cost = self.circle_is_clear(px, py, radius)
            worst = max(worst, cost)
            if not clear:
                return False, worst
        rear, beams = self.scan_clearance(math.pi)
        scan_ok = rear is not None and rear >= radius + distance + self.margin
        return scan_ok and beams > 0, worst

    def evaluate(self):
        missing = []
        if self.scan is None:
            missing.append("/scan")
        if self.costmap is None:
            missing.append("/local_costmap/costmap_raw")

        if missing:
            self.publish_result(
                {
                    "mode": "SHADOW_ADVISORY_ONLY",
                    "status": "WAITING_FOR_INPUT",
                    "missing": missing,
                }
            )
            return

        try:
            robot_x, robot_y, robot_yaw = self.robot_pose_in_costmap()
        except TransformException as error:
            self.publish_result(
                {
                    "mode": "SHADOW_ADVISORY_ONLY",
                    "status": "TF_UNAVAILABLE",
                    "detail": str(error),
                }
            )
            return

        radius = self.active_radius(robot_x, robot_y)
        swept_radius = radius + self.margin
        pose_clear, pose_cost = self.circle_is_clear(
            robot_x, robot_y, swept_radius
        )
        desired = self.path_heading()

        candidates = []
        for degrees in (-90, -60, -45, -30, -15, 15, 30, 45, 60, 90):
            angle = math.radians(degrees)
            clearance, beams = self.scan_clearance(angle)
            if clearance is None:
                continue
            alignment = (
                abs(wrap(angle - desired)) if desired is not None else 0.0
            )
            repeat_penalty = (
                0.25
                if self.last_recommendation == f"SPIN_{degrees:+d}_DEG"
                else 0.0
            )
            score = clearance - 0.35 * alignment - repeat_penalty
            safe = pose_clear and clearance >= self.min_clearance
            candidates.append(
                {
                    "action": f"SPIN_{degrees:+d}_DEG",
                    "safe": safe,
                    "score": round(score, 4),
                    "clearance_m": round(clearance, 4),
                    "alignment_error_rad": round(alignment, 4),
                    "beams": beams,
                }
            )

        for distance in (0.03, 0.05, 0.10, 0.15):
            clear, worst = self.backup_clear(
                robot_x,
                robot_y,
                robot_yaw,
                swept_radius,
                distance,
            )
            rear, beams = self.scan_clearance(math.pi)
            score = (rear or 0.0) - distance
            candidates.append(
                {
                    "action": f"BACKUP_{distance:.2f}_M",
                    "safe": clear,
                    "score": round(score, 4),
                    "rear_clearance_m": (
                        round(rear, 4) if rear is not None else None
                    ),
                    "worst_cost": worst,
                    "beams": beams,
                }
            )

        safe_candidates = [item for item in candidates if item["safe"]]
        safe_candidates.sort(key=lambda item: item["score"], reverse=True)
        recommendation = (
            safe_candidates[0]["action"] if safe_candidates else "STOP_AND_ESCALATE"
        )

        result = {
            "mode": "SHADOW_ADVISORY_ONLY",
            "status": "READY",
            "recommendation": recommendation,
            "robot_radius_m": round(radius, 4),
            "evaluated_radius_m": round(swept_radius, 4),
            "current_pose_cost": pose_cost,
            "path_heading_rad": (
                round(desired, 4) if desired is not None else None
            ),
            "top_candidates": safe_candidates[:5],
            "invariants": {
                "published_cmd_vel": False,
                "sent_nav2_action": False,
                "changed_bt": False,
                "changed_costmap": False,
            },
        }
        self.last_recommendation = recommendation
        self.publish_result(result)

    def publish_result(self, result):
        encoded = json.dumps(result, sort_keys=True)
        self.publisher.publish(String(data=encoded))
        now = time.monotonic()
        if now - self.last_report >= 5.0:
            self.get_logger().info(encoded)
            self.last_report = now


def main(args=None):
    rclpy.init(args=args)
    node = AdaptiveRecoveryAdvisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
