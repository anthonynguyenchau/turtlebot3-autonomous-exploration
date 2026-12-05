"""Offline unit tests for real-hardware readiness and goal validation logic."""
from nav_msgs.msg import OccupancyGrid

from tb3_auto_mapping.goal_motion_validator import validate_success
from tb3_auto_mapping.readiness_check import valid_grid


def test_valid_grid_requires_complete_geometry():
    msg = OccupancyGrid()
    assert not valid_grid(msg)
    msg.info.width = 2
    msg.info.height = 2
    msg.info.resolution = 0.05
    msg.data = [0, 0, 100, -1]
    assert valid_grid(msg)
    msg.data.pop()
    assert not valid_grid(msg)


def test_nav2_success_requires_motion_and_final_pose():
    assert validate_success(1.0, 0.0, 0.0, 0.0, True) == (
        'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION')
    assert validate_success(1.0, 0.9, 0.1, 0.2, False) == (
        'NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION')
    assert validate_success(1.0, 0.9, 0.1, 0.2, True) == 'VALIDATED_GOAL_SUCCESS'
