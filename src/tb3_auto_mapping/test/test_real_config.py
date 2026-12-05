from pathlib import Path
import yaml

from tb3_auto_mapping.real_config import real_nav_params


def test_hardware_config_uses_wall_time_and_shared_map():
    template = yaml.safe_load((Path(__file__).parents[1] / 'config/nav2_change_test.yaml').read_text())
    original = yaml.safe_dump(template)
    params = real_nav_params(template)
    assert yaml.safe_dump(template) == original
    def check(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == 'use_sim_time':
                    assert child is False
                else:
                    check(child)
        elif isinstance(value, list):
            for child in value:
                check(child)
    check(params)
    assert params['planner_server']['ros__parameters']['GridBased']['plugin'].endswith('SmacPlanner2D')
    for name in ('local_costmap', 'global_costmap'):
        cost = params[name][name]['ros__parameters']
        assert cost['static_layer']['map_topic'] == '/adaptive_map'
        assert 'obstacle_layer' in cost['plugins']
        assert cost['robot_radius'] == 0.13
    smooth = params['velocity_smoother']['ros__parameters']
    assert smooth['max_velocity'] == [0.10, 0.0, 0.5]
    assert smooth['min_velocity'] == [-0.04, 0.0, -0.5]
    assert params['controller_server']['ros__parameters']['FollowPath']['use_collision_detection']
