"""Check namespace isolation and traffic ownership across failures."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml
from tb3_auto_mapping.fleet_config import nav_params, robot_sdf, validate_robots
from tb3_auto_mapping.fleet_traffic import Reservation


def test_model_frames_are_unique_but_joints_are_not_renamed():
    template = '''<sdf><model name="burger"><joint name="wheel_left_joint"/>
    <plugin filename="libgazebo_ros_diff_drive.so"><ros/></plugin>
    <plugin filename="libgazebo_ros_ray_sensor.so"><ros/></plugin></model></sdf>'''
    for name in ('robot1', 'robot2'):
        root = ET.fromstring(robot_sdf(template, name))
        assert root.find('.//joint').get('name') == 'wheel_left_joint'
        assert root.find('.//odometry_frame').text == name + '/odom'
        assert root.find('.//frame_name').text == name + '/base_scan'
        assert {v.text for v in root.findall('.//namespace')} == {'/' + name}


def test_nav_frames_and_scan_topics_are_isolated():
    template = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_change_test.yaml').read_text())
    for name in ('robot1', 'robot2'):
        p = nav_params(template, dict(name=name, x=0, y=0, yaw=0), '/tmp/bt.xml')[name]
        assert p['amcl']['ros__parameters']['odom_frame_id'] == name+'/odom'
        assert p['controller_server']['ros__parameters']['odom_topic'] == '/'+name+'/odom'
        for kind in ('local_costmap', 'global_costmap'):
            c = p[kind][kind]['ros__parameters']
            assert c['obstacle_layer']['scan']['topic'] == '/'+name+'/scan'
            assert c['static_layer']['map_topic'] == '/adaptive_map'
        assert p['amcl']['ros__parameters']['global_frame_id'] == 'map'


def test_reservation_fails_closed_and_waits_for_stop():
    g = Reservation(['robot1', 'robot2'])
    assert not g.acquire('robot1', 0)
    for name in g.names:
        g.observe(name, 0, 0, 0)
    assert g.acquire('robot1', 0)
    assert not g.acquire('robot2', 0)
    assert not g.allowed('robot1', 0)  # goal not accepted yet
    g.state = 'running'
    assert g.allowed('robot1', 0)
    assert not g.allowed('robot2', 0)
    assert not g.allowed('robot1', 1.1)  # missing feedback stops everyone
    g.finish()
    g.observe('robot1', 2, .1, 0)
    g.observe('robot2', 2, 0, 0)
    g.tick(2)
    assert g.owner == 'robot1'
    g.observe('robot1', 2.1, 0, 0)
    g.tick(2.1)
    g.tick(2.7)
    assert g.owner is None
    assert g.acquire('robot2', 2.7)


def test_invalid_feedback_and_duplicate_names():
    g = Reservation(['robot1'])
    g.observe('robot1', 0, float('nan'), 0)
    assert not g.acquire('robot1', 0)
    with pytest.raises(ValueError):
        validate_robots([dict(name='robot1', x=0, y=0, yaw=0)] * 2)
