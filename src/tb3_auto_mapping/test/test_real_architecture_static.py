"""Static guarantees for the physical launch; no hardware is simulated here."""
from pathlib import Path

import yaml


ROOT = Path(__file__).parents[1]


def walk(value):
    if isinstance(value, dict):
        for key, child in value.items():
            yield key, child
            yield from walk(child)
    elif isinstance(value, list):
        for child in value:
            yield from walk(child)


def test_real_slam_is_wall_time_and_uses_physical_frames():
    params = yaml.safe_load((ROOT / 'config/slam_toolbox_real.yaml').read_text())
    values = params['slam_toolbox']['ros__parameters']
    assert values['use_sim_time'] is False
    assert (values['map_frame'], values['odom_frame'], values['base_frame']) == (
        'map', 'odom', 'base_footprint')
    assert values['scan_topic'] == '/scan'


def test_rviz_keeps_raw_and_adaptive_maps_visible():
    config = yaml.safe_load((ROOT / 'rviz/real_mapping.rviz').read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    maps = {d['Topic']['Value']: d for d in manager['Displays']
            if d.get('Class') == 'rviz_default_plugins/Map'}
    assert maps['/map']['Enabled'] is True
    assert maps['/adaptive_map']['Enabled'] is True
    assert maps['/map']['Topic']['Durability Policy'] == 'Transient Local'
    assert maps['/adaptive_map']['Topic']['Durability Policy'] == 'Transient Local'


def test_real_nav_parameters_are_wall_time_and_use_adaptive_map():
    from tb3_auto_mapping.real_config import real_nav_params
    template = yaml.safe_load((ROOT / 'config/nav2_change_test.yaml').read_text())
    params = real_nav_params(template)
    assert all(value is False for key, value in walk(params)
               if key == 'use_sim_time')
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        assert costmap['static_layer']['map_topic'] == '/adaptive_map'


def test_physical_launch_has_staged_gates_and_one_final_velocity_publisher():
    source = (ROOT / 'launch/real_project.launch.py').read_text()
    assert "gate('sensors'" in source
    assert "gate('map'" in source
    # Nav2 may start after the raw-map gate. Its adaptive static layer waits
    # for the detector's transient-local /adaptive_map publication itself.
    assert "[detector, collision_monitor, navigation" in source
    assert 'TimerAction' not in source
    assert 'Nav2 is blocked' in source
    assert source.count("'output_topic': '/cmd_vel'") == 1
