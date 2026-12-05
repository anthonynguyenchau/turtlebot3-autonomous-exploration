"""Synthetic scans test detection decisions without a running ROS graph."""
import math
import time
from collections import deque
from tf2_ros import TransformException
from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tb3_change_map.change_detector import ChangeDetector, PROCESS_EVERY_N_SCANS


def detector():
    node = ChangeDetector.__new__(ChangeDetector)
    node.map_msg = OccupancyGrid()
    node.map_msg.header.frame_id = 'baseline'
    node.map_msg.info.resolution = 0.05
    node.map_msg.info.width = 100
    node.map_msg.info.height = 10
    node.map_msg.info.origin.orientation.w = 1.0
    node.map_msg.data = [0] * 1000
    node.map_msg.data[20] = 100
    node.edge_tolerance = 0.1
    node.free_evidence = {}
    node.confirmed_stale = set()
    node.process_every_n_scans = PROCESS_EVERY_N_SCANS
    node.scan_count = 0
    node.pending_scans = deque(maxlen=10)
    node.first_map_logged = False
    node.first_adaptive_logged = False
    node.dropped_scans = 0
    node.last_tf_age = None
    node.get_logger = lambda: SimpleNamespace(info=lambda *a: None, warning=lambda *a: None)
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    node.tf_calls = []

    def lookup(*args):
        node.tf_calls.append(args)
        return transform

    node.tf_buffer = SimpleNamespace(lookup_transform=lookup)
    return node


def scan(node, ranges):
    msg = LaserScan()
    msg.header.frame_id = 'laser'
    msg.header.stamp.sec = 123
    msg.range_min = 0.1
    msg.range_max = 4.0
    msg.ranges = ranges
    node.scan_count = PROCESS_EVERY_N_SCANS - 1
    node.scan_callback(msg)


def test_edge_hits_veto_crossing_rays():
    node = detector()
    for _ in range(12):
        # One ray crosses old obstacle, another hits within 10 cm of it.
        scan(node, [3.0, 1.12])
    assert not node.confirmed_stale
    assert not node.free_evidence


def test_removal_then_return_retracts_marker_and_score():
    node = detector()
    for _ in range(5):
        scan(node, [3.0])
    assert node.confirmed_stale == {(0, 20)}
    scan(node, [1.02])
    assert not node.confirmed_stale
    assert node.free_evidence[(0, 20)] == 3
    scan(node, [1.02])
    scan(node, [1.02])
    assert not node.free_evidence


def test_scan_timestamp_and_baseline_frame():
    node = detector()
    scan(node, [3.0])
    target, source, stamp = node.tf_calls[0]
    assert (target, source) == ('baseline', 'laser')
    assert stamp.nanoseconds == 123_000_000_000


def test_invalid_and_occluded_rays_do_not_clear():
    node = detector()
    for _ in range(8):
        scan(node, [float('inf'), float('-inf'), float('nan'), 0.0, 5.0, 0.5])
    assert not node.free_evidence
    assert not node.confirmed_stale


def test_unobserved_cells_do_not_gain_evidence():
    node = detector()
    node.free_evidence[(0, 20)] = 2
    node.update_evidence(set(), set())
    assert node.free_evidence[(0, 20)] == 2


def test_grid_origin_rotation_and_negative_bounds():
    node = detector()
    assert node.world_to_grid(-0.01, 0.0) == (0, -1)
    q = node.map_msg.info.origin.orientation
    q.z, q.w = math.sin(math.pi/4), math.cos(math.pi/4)
    assert node.world_to_grid(-0.025, 1.025) == (0, 20)
    assert (0, 20) in node.occupied_near_hit(-0.025, 1.025)


def test_delayed_tf_retries_original_scan_once():
    node = detector()
    original = node.tf_buffer.lookup_transform
    def missing(*args):
        raise TransformException('future extrapolation')
    node.tf_buffer.lookup_transform = missing
    scan(node, [3.0])
    assert len(node.pending_scans) == 1
    assert not node.free_evidence
    node.tf_buffer.lookup_transform = original
    node.retry_pending_scans()
    assert not node.pending_scans
    assert node.free_evidence[(0, 20)] == 1
    assert node.tf_calls[0][2].nanoseconds == 123_000_000_000
    node.retry_pending_scans()
    assert node.free_evidence[(0, 20)] == 1


def test_expired_scan_does_not_change_evidence():
    node = detector()
    node.pending_scans.append((LaserScan(), time.monotonic() - 2.0))
    node.retry_pending_scans()
    assert not node.pending_scans
    assert not node.free_evidence
    assert not node.tf_calls


def test_adaptive_map_preserves_source_and_other_cells():
    node = detector()
    node.map_msg.data[21] = 100
    node.map_msg.data[22] = -1
    node.confirmed_stale = {(0, 20), (0, 22), (999, 999)}
    result = node.make_adaptive_map()
    assert result.data[20] == 0
    assert result.data[21] == 100
    assert result.data[22] == -1
    assert node.map_msg.data[20] == 100
    node.confirmed_stale.clear()
    assert node.make_adaptive_map().data[20] == 100


def test_no_stale_cells_produce_identical_map():
    node = detector()
    source = node.map_msg
    result = node.make_adaptive_map()
    assert result == source
    assert result is not source


def test_slam_healing_retires_override_and_preserves_new_obstacles():
    from copy import deepcopy
    node = detector()
    node.publish_adaptive_map = lambda: None
    node.free_evidence[(0, 20)] = 5
    node.confirmed_stale.add((0, 20))
    updated = deepcopy(node.map_msg)
    updated.data[20] = 0
    updated.data[30] = 100
    node.map_callback(updated)
    assert not node.confirmed_stale
    assert not node.free_evidence
    assert node.make_adaptive_map().data[30] == 100


def test_changed_grid_resets_old_indices():
    from copy import deepcopy
    node = detector()
    node.publish_adaptive_map = lambda: None
    node.free_evidence[(0, 20)] = 5
    node.confirmed_stale.add((0, 20))
    updated = deepcopy(node.map_msg)
    updated.info.origin.position.x = -1.0
    node.map_callback(updated)
    assert not node.confirmed_stale
    assert node.make_adaptive_map().data[20] == 100
