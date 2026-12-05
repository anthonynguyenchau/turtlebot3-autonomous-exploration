import math
import time
from collections import deque
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (qos_profile_sensor_data, QoSProfile,
                       DurabilityPolicy, ReliabilityPolicy)

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException


# Number of separate observations needed
# before we call an old occupied cell "confirmed stale"
FREE_CONFIRM_THRESHOLD = 5

# Process every scan; retain five confirmations and the hit veto.
PROCESS_EVERY_N_SCANS = 1


class ChangeDetector(Node):

    def __init__(self):
        super().__init__('change_detector')

        self.edge_tolerance = float(self.declare_parameter(
            "edge_tolerance_m", 0.10).value)
        if not math.isfinite(self.edge_tolerance) or self.edge_tolerance < 0:
            raise ValueError("edge_tolerance_m must be finite and nonnegative")

        self.process_every_n_scans = int(self.declare_parameter(
            "process_every_n_scans", PROCESS_EVERY_N_SCANS).value)
        if self.process_every_n_scans < 1:
            raise ValueError("process_every_n_scans must be at least 1")

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        adaptive_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.adaptive_map_pub = self.create_publisher(
            OccupancyGrid, "/adaptive_map", adaptive_qos)

        # Receive SLAM occupancy map
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Receive LiDAR scans
        scan_topics = self.declare_parameter('scan_topics', ['/scan']).value
        self.scan_subscriptions = [self.create_subscription(
            LaserScan, topic, self.scan_callback, qos_profile_sensor_data
        ) for topic in scan_topics]

        # TF lets us convert base_scan -> map
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Latest raw SLAM map; never modify the incoming message
        self.map_msg = None

        # Count incoming scans
        self.scan_count = 0
        self.pending_scans = deque(maxlen=10)
        self.tf_retry_timer = self.create_timer(0.02, self.retry_pending_scans)

        # Dictionary:
        # (row, col) -> bounded removal score, reduced by nearby hits
        self.free_evidence = {}

        # Cells that already passed threshold T
        self.confirmed_stale = set()

        # Repeat the overlay so RViz can be opened at any time.
        self.stale_marker_pub = self.create_publisher(
            Marker, '/stale_cells', 10
        )
        self.marker_timer = self.create_timer(1.0, self.publish_stale_cells)
        self.adaptive_timer = self.create_timer(0.2, self.publish_adaptive_map)
        self.diagnostic_timer = self.create_timer(5.0, self.publish_diagnostics)
        self.first_map_logged = False
        self.first_adaptive_logged = False
        self.dropped_scans = 0
        self.last_tf_age = None

        self.get_logger().info(
            f'Change Detector started: scan-time TF, '
            f'edge tolerance={self.edge_tolerance:.2f} m, reversible evidence, queued TF, '
            f'processing every {self.process_every_n_scans} scan(s)'
        )


    # --------------------------------------------------
    # Show flagged cells as red squares above the map.
    # This is a visual overlay; it does not change navigation.
    # --------------------------------------------------
    def publish_stale_cells(self):
        marker = Marker()
        marker.header.frame_id = (
            self.map_msg.header.frame_id if self.map_msg is not None else 'map'
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'confirmed_stale'
        marker.id = 0
        marker.type = Marker.CUBE_LIST

        if self.map_msg is None or not self.confirmed_stale:
            marker.action = Marker.DELETE
        else:
            marker.action = Marker.ADD
            marker.pose = deepcopy(self.map_msg.info.origin)
            marker.pose.position.z += 0.03
            resolution = self.map_msg.info.resolution
            marker.scale.x = resolution
            marker.scale.y = resolution
            marker.scale.z = 0.02
            marker.color.r = 1.0
            marker.color.a = 0.9
            # Cell centres are relative to the map origin pose.
            marker.points = [
                Point(x=(col + 0.5) * resolution,
                      y=(row + 0.5) * resolution, z=0.0)
                for row, col in sorted(self.confirmed_stale)
            ]

        self.stale_marker_pub.publish(marker)


    # --------------------------------------------------
    # Follow raw SLAM updates, preserving evidence only on the same grid.
    # --------------------------------------------------
    def map_callback(self, msg):
        if (msg.info.resolution <= 0 or msg.info.width <= 0 or
                msg.info.height <= 0 or
                len(msg.data) != msg.info.width * msg.info.height):
            self.get_logger().warning('Ignoring invalid occupancy grid')
            return
        old = self.map_msg
        same_grid = (old is not None and
                     old.header.frame_id == msg.header.frame_id and
                     old.info.width == msg.info.width and
                     old.info.height == msg.info.height and
                     old.info.resolution == msg.info.resolution and
                     old.info.origin == msg.info.origin)
        if not same_grid:
            # Old row/column indices must never clear a resized/shifted map.
            self.free_evidence.clear()
            self.confirmed_stale.clear()
            self.pending_scans.clear()
            self.get_logger().info('SLAM grid initialized/changed; detection evidence reset')
        else:
            # Retire overrides once SLAM itself no longer marks the cell occupied.
            for cell in list(self.free_evidence):
                row, col = cell
                if msg.data[row * msg.info.width + col] < 50:
                    self.free_evidence.pop(cell, None)
                    self.confirmed_stale.discard(cell)
        self.map_msg = msg
        if not self.first_map_logged:
            self.get_logger().info(
                f'First valid /map received: {msg.info.width} x {msg.info.height}, '
                f'{msg.info.resolution:.3f} m/cell, frame={msg.header.frame_id}')
            self.first_map_logged = True
        self.publish_adaptive_map()

    def make_adaptive_map(self):
        if self.map_msg is None:
            return None
        result = deepcopy(self.map_msg)
        for row, col in self.confirmed_stale:
            if self.inside_map(row, col):
                index = row * result.info.width + col
                if result.data[index] >= 50:
                    result.data[index] = 0
        return result

    def publish_adaptive_map(self):
        result = self.make_adaptive_map()
        if result is not None:
            self.adaptive_map_pub.publish(result)
            if not self.first_adaptive_logged:
                self.get_logger().info('First /adaptive_map published')
                self.first_adaptive_logged = True

    def publish_diagnostics(self):
        """Report accumulated TF drops without flooding the terminal."""
        if self.dropped_scans:
            age = ('unknown' if self.last_tf_age is None
                   else f'{self.last_tf_age:.3f}s')
            self.get_logger().warning(
                f'Scan/TF health: dropped={self.dropped_scans}, last_tf_wait={age}')


    # --------------------------------------------------
    # World coordinates -> map grid
    # --------------------------------------------------
    def world_to_grid(self, x, y):

        resolution = self.map_msg.info.resolution

        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y

        q = self.map_msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin_x, y - origin_y
        col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution)
        row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution)

        return row, col


    # --------------------------------------------------
    # Check whether cell is inside baseline map
    # --------------------------------------------------
    def inside_map(self, row, col):

        return (
            0 <= row < self.map_msg.info.height
            and
            0 <= col < self.map_msg.info.width
        )


    # --------------------------------------------------
    # Read occupancy value
    # --------------------------------------------------
    def get_cell_value(self, row, col):

        if not self.inside_map(row, col):
            return None

        width = self.map_msg.info.width

        index = row * width + col

        return self.map_msg.data[index]


    # --------------------------------------------------
    # Bresenham line algorithm
    #
    # Returns every grid cell crossed by one LiDAR beam
    # --------------------------------------------------
    def trace_grid_line(
        self,
        start_row,
        start_col,
        end_row,
        end_col
    ):

        cells = []

        x0 = start_col
        y0 = start_row

        x1 = end_col
        y1 = end_row

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        error = dx - dy

        while True:

            cells.append((y0, x0))

            if x0 == x1 and y0 == y1:
                break

            e2 = 2 * error

            if e2 > -dy:
                error -= dy
                x0 += sx

            if e2 < dx:
                error += dx
                y0 += sy

        return cells


    def occupied_near_hit(self, x, y):
        """Baseline cells within the tolerance of a hit (including cell extent)."""
        row, col = self.world_to_grid(x, y)
        resolution = self.map_msg.info.resolution
        radius = math.ceil(self.edge_tolerance / resolution)
        origin = self.map_msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin.position.x, y - origin.position.y
        gx = math.cos(yaw) * dx + math.sin(yaw) * dy
        gy = -math.sin(yaw) * dx + math.cos(yaw) * dy
        cells = set()
        for r in range(max(0, row-radius), min(self.map_msg.info.height, row+radius+1)):
            for c in range(max(0, col-radius), min(self.map_msg.info.width, col+radius+1)):
                if self.get_cell_value(r, c) < 50:
                    continue
                # Distance from hit to cell rectangle, in metres.
                ex = max(c*resolution-gx, 0.0, gx-(c+1)*resolution)
                ey = max(r*resolution-gy, 0.0, gy-(r+1)*resolution)
                if math.hypot(ex, ey) <= self.edge_tolerance:
                    cells.add((r, c))
        return cells

    def update_evidence(self, free_cells, occupied_cells):
        """Hits take precedence over free rays within the same scan."""
        before = set(self.confirmed_stale)
        for cell in free_cells | occupied_cells:
            old = self.free_evidence.get(cell, 0)
            score = (max(0, old - 2) if cell in occupied_cells
                     else min(FREE_CONFIRM_THRESHOLD, old + 1))
            if score:
                self.free_evidence[cell] = score
            else:
                self.free_evidence.pop(cell, None)
            if cell in occupied_cells:
                # A fresh hit invalidates the clearing flag immediately.
                self.confirmed_stale.discard(cell)
            elif score >= FREE_CONFIRM_THRESHOLD:
                self.confirmed_stale.add(cell)
        # Unobserved cells are unchanged: occlusion is not free evidence.
        return self.confirmed_stale - before, before - self.confirmed_stale

    # --------------------------------------------------
    # Process LiDAR
    # --------------------------------------------------
    def scan_callback(self, msg):

        if self.map_msg is None:
            return

        self.scan_count += 1

        # Don't process every scan
        if self.scan_count % self.process_every_n_scans != 0:
            return

        self.pending_scans.append((msg, time.monotonic()))
        self.retry_pending_scans()

    def retry_pending_scans(self):
        # Never block the executor: TF subscriptions must remain able to run.
        while self.pending_scans:
            msg, queued_at = self.pending_scans[0]
            if time.monotonic() - queued_at > 1.0:
                self.pending_scans.popleft()
                self.dropped_scans += 1
                self.last_tf_age = time.monotonic() - queued_at
                continue
            if not self.process_scan(msg):
                return
            self.pending_scans.popleft()

    def process_scan(self, msg):
        try:

            # Find LiDAR pose in map frame
            transform = self.tf_buffer.lookup_transform(
                self.map_msg.header.frame_id,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp)
            )

            robot_x = transform.transform.translation.x
            robot_y = transform.transform.translation.y

            q = transform.transform.rotation

            # Quaternion -> yaw
            robot_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )

            start_row, start_col = self.world_to_grid(
                robot_x,
                robot_y
            )

            # IMPORTANT:
            # Use a set so the same cell counts at most
            # ONCE during this scan.
            free_cells_this_scan = set()
            occupied_cells_this_scan = set()


            # ==================================================
            # PROCESS ALL LiDAR BEAMS
            # ==================================================
            for beam_index, measured_range in enumerate(msg.ranges):

                # Missing returns are not evidence that an obstacle is gone.
                # Only use finite hits within the sensor's valid range.
                if not math.isfinite(measured_range):
                    continue

                beam_range = measured_range
                if not msg.range_min <= beam_range <= msg.range_max:
                    continue


                # Beam angle relative to LiDAR
                beam_angle = (
                    msg.angle_min
                    + beam_index * msg.angle_increment
                )

                # Beam angle in map frame
                world_angle = robot_yaw + beam_angle


                # Calculate endpoint
                end_x = (
                    robot_x
                    + beam_range * math.cos(world_angle)
                )

                end_y = (
                    robot_y
                    + beam_range * math.sin(world_angle)
                )

                end_row, end_col = self.world_to_grid(
                    end_x,
                    end_y
                )


                occupied_cells_this_scan.update(self.occupied_near_hit(end_x, end_y))

                # Trace ray through map cells
                ray_cells = self.trace_grid_line(
                    start_row,
                    start_col,
                    end_row,
                    end_col
                )


                # ----------------------------------------------
                # Decide which cells are FREE evidence
                # ----------------------------------------------

                # Keep a two-cell buffer before the finite obstacle hit.
                free_ray_cells = ray_cells[:-2] if len(ray_cells) > 2 else []


                # ----------------------------------------------
                # Look for OLD occupied cells crossed by
                # CURRENT free-space beam
                # ----------------------------------------------
                for row, col in free_ray_cells:

                    baseline_value = self.get_cell_value(
                        row,
                        col
                    )

                    # Baseline says occupied
                    if (
                        baseline_value is not None
                        and baseline_value >= 50
                    ):
                        free_cells_this_scan.add(
                            (row, col)
                        )


            # ==================================================
            # UPDATE EVIDENCE
            # ==================================================

            free_cells_this_scan -= occupied_cells_this_scan
            newly_confirmed, revoked = self.update_evidence(
                free_cells_this_scan, occupied_cells_this_scan)
            if revoked:
                self.get_logger().info(f'Retracted stale cells: {len(revoked)}')

            # --------------------------------------------------
            # Print summary
            # --------------------------------------------------
            self.get_logger().info(
                f'Free evidence this scan: '
                f'{len(free_cells_this_scan)} cells | '
                f'confirmed stale total: '
                f'{len(self.confirmed_stale)}'
            )


            # Print newly confirmed stale cells
            if newly_confirmed:

                self.get_logger().warning(
                    f'CONFIRMED STALE CELLS: '
                    f'{newly_confirmed}'
                )


            return True

        except TransformException:
            # Keep the scan queued until its timestamp is available.
            return False


def main(args=None):

    rclpy.init(args=args)

    node = ChangeDetector()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
