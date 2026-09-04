#!/usr/bin/env python3
"""Read-only live debugger for the TB3 MPPI command pipeline."""

import math
import os
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan


TOPICS = (
    "/cmd_vel_nav",
    "/cmd_vel_raw",
    "/cmd_vel_collision_checked",
    "/cmd_vel",
)


def moving(msg):
    return (
        abs(msg.linear.x) > 0.001
        or abs(msg.angular.z) > 0.001
    )


class LiveDebugger(Node):
    def __init__(self):
        super().__init__("tb3_mppi_live_debug")

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.samples = {
            topic: [] for topic in TOPICS
        }
        self.odom = []
        self.scan = None
        # Do not use Node._subscriptions: that name belongs to rclpy.
        self._held_subscriptions = []

        for topic in TOPICS:
            sub = self.create_subscription(
                Twist,
                topic,
                lambda msg, name=topic: self.cmd_cb(
                    name, msg
                ),
                qos,
            )
            self._held_subscriptions.append(sub)

        self._held_subscriptions.append(
            self.create_subscription(
                Odometry,
                "/odom",
                self.odom_cb,
                qos,
            )
        )
        self._held_subscriptions.append(
            self.create_subscription(
                LaserScan,
                "/scan",
                self.scan_cb,
                qos_profile_sensor_data,
            )
        )

        self.cpu_previous = None
        self.last_log_position = {}
        self.create_timer(1.0, self.report)

        print("===== TB3 MPPI LIVE DEBUG =====")
        print("READ_ONLY=True")
        print(
            "Columns: CPU, four command stages, odom, "
            "front/rear clearance, diagnosis"
        )
        print(
            "Send a Nav2 goal while this process is running."
        )

    def cmd_cb(self, topic, msg):
        self.samples[topic].append(
            (
                float(msg.linear.x),
                float(msg.angular.z),
                moving(msg),
            )
        )

    def odom_cb(self, msg):
        twist = msg.twist.twist
        self.odom.append(
            (
                float(twist.linear.x),
                float(twist.angular.z),
            )
        )

    def scan_cb(self, msg):
        self.scan = msg

    def sector_min(self, center, half_width):
        if self.scan is None:
            return None

        values = []
        angle = self.scan.angle_min

        for distance in self.scan.ranges:
            delta = math.atan2(
                math.sin(angle - center),
                math.cos(angle - center),
            )

            if (
                abs(delta) <= half_width
                and math.isfinite(distance)
                and self.scan.range_min
                <= distance
                <= self.scan.range_max
            ):
                values.append(float(distance))

            angle += self.scan.angle_increment

        return min(values) if values else None

    def controller_pid_ticks(self):
        for proc in Path("/proc").iterdir():
            if not proc.name.isdigit():
                continue

            try:
                cmdline = (
                    proc.joinpath("cmdline")
                    .read_bytes()
                    .replace(b"\0", b" ")
                    .decode(errors="replace")
                )

                if (
                    "nav2_controller/controller_server"
                    not in cmdline
                ):
                    continue

                # Parse after the final ')' because process names may
                # contain spaces or parentheses.
                stat = proc.joinpath("stat").read_text()
                tail = stat[stat.rfind(")") + 2 :].split()
                ticks = int(tail[11]) + int(tail[12])
                return int(proc.name), ticks
            except (
                FileNotFoundError,
                PermissionError,
                ValueError,
            ):
                continue

        return None, None

    def total_cpu_ticks(self):
        fields = (
            Path("/proc/stat")
            .read_text()
            .splitlines()[0]
            .split()[1:]
        )
        return sum(int(value) for value in fields)

    def cpu_percent(self):
        pid, proc_ticks = self.controller_pid_ticks()
        total_ticks = self.total_cpu_ticks()

        if pid is None:
            self.cpu_previous = None
            return None, None

        current = (pid, proc_ticks, total_ticks)

        if (
            self.cpu_previous is None
            or self.cpu_previous[0] != pid
        ):
            self.cpu_previous = current
            return pid, None

        _, old_proc, old_total = self.cpu_previous
        self.cpu_previous = current

        total_delta = total_ticks - old_total
        proc_delta = proc_ticks - old_proc

        if total_delta <= 0:
            return pid, None

        percentage = (
            proc_delta
            / total_delta
            * (os.cpu_count() or 1)
            * 100.0
        )
        return pid, percentage

    def newest_controller_errors(self):
        root = Path.home() / ".ros" / "log"
        files = sorted(
            root.rglob("controller_server_*.log"),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )

        if not files:
            return []

        path = files[0]
        key = str(path)
        position = self.last_log_position.get(key, 0)

        try:
            with path.open(errors="replace") as stream:
                stream.seek(position)
                lines = stream.readlines()
                self.last_log_position[key] = stream.tell()
        except (FileNotFoundError, OSError):
            return []

        keywords = (
            "error",
            "fail",
            "collision",
            "trajectory",
            "frequency",
            "missed",
        )

        return [
            line.strip()
            for line in lines
            if any(
                word in line.lower()
                for word in keywords
            )
        ][-3:]

    def stage_summary(self, topic):
        data = self.samples[topic]

        if not data:
            return {
                "count": 0,
                "moving": 0,
                "vx": 0.0,
                "wz": 0.0,
                "flips": 0,
            }

        signs = []
        for vx, _, is_moving in data:
            if is_moving and abs(vx) > 0.001:
                signs.append(1 if vx > 0.0 else -1)

        flips = sum(
            left != right
            for left, right in zip(
                signs, signs[1:]
            )
        )
        vx, wz, _ = data[-1]

        return {
            "count": len(data),
            "moving": sum(
                1 for _, _, state in data if state
            ),
            "vx": vx,
            "wz": wz,
            "flips": flips,
        }

    def diagnose(self, stages, odom_speed):
        nav = stages["/cmd_vel_nav"]
        raw = stages["/cmd_vel_raw"]
        checked = stages["/cmd_vel_collision_checked"]
        final = stages["/cmd_vel"]

        if nav["count"] == 0:
            return "NO_CONTROLLER_OUTPUT_OR_NO_ACTIVE_GOAL"

        if nav["moving"] == 0:
            return "CONTROLLER_OUTPUT_ZERO"

        if raw["moving"] == 0:
            return "VELOCITY_SMOOTHER_BLOCK"

        if checked["moving"] == 0:
            return "COLLISION_MONITOR_BLOCK"

        if final["moving"] == 0:
            return "SAFETY_FILTER_BLOCK"

        if abs(final["vx"]) > 0.02 and odom_speed < 0.005:
            return "COMMAND_PRESENT_BUT_ROBOT_NOT_MOVING"

        flips = max(
            stage["flips"]
            for stage in stages.values()
        )
        if flips >= 3:
            return "FORWARD_REVERSE_OSCILLATION"

        return "PIPELINE_MOVING"

    def report(self):
        stages = {
            topic: self.stage_summary(topic)
            for topic in TOPICS
        }

        odom_speed = (
            abs(self.odom[-1][0])
            if self.odom
            else 0.0
        )
        front = self.sector_min(
            0.0, math.radians(15.0)
        )
        rear = self.sector_min(
            math.pi, math.radians(15.0)
        )
        pid, cpu = self.cpu_percent()
        diagnosis = self.diagnose(
            stages, odom_speed
        )

        def command_text(topic):
            item = stages[topic]
            return (
                f"{item['moving']}/{item['count']}"
                f":{item['vx']:+.3f},"
                f"{item['wz']:+.3f}"
            )

        cpu_text = (
            "NO_DATA"
            if cpu is None
            else f"{cpu:.1f}%"
        )
        front_text = (
            "NO_DATA"
            if front is None
            else f"{front:.3f}"
        )
        rear_text = (
            "NO_DATA"
            if rear is None
            else f"{rear:.3f}"
        )

        print(
            f"CPU(pid={pid})={cpu_text} | "
            f"NAV={command_text('/cmd_vel_nav')} | "
            f"RAW={command_text('/cmd_vel_raw')} | "
            f"CHECK={command_text('/cmd_vel_collision_checked')} | "
            f"FINAL={command_text('/cmd_vel')} | "
            f"ODOM_VX={odom_speed:.3f} | "
            f"FRONT={front_text} REAR={rear_text} | "
            f"{diagnosis}",
            flush=True,
        )

        for line in self.newest_controller_errors():
            print(f"CONTROLLER_LOG={line}", flush=True)

        for topic in TOPICS:
            self.samples[topic].clear()
        self.odom.clear()


def main():
    rclpy.init()
    node = LiveDebugger()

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
