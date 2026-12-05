"""Hardware overrides for the tested Smac2D/RPP configuration."""
from copy import deepcopy


def real_nav_params(template):
    params = deepcopy(template)
    def wall_time(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == 'use_sim_time':
                    value[key] = False
                else:
                    wall_time(child)
        elif isinstance(value, list):
            for child in value:
                wall_time(child)
    wall_time(params)
    control = params['controller_server']['ros__parameters']
    control['FollowPath'].update(
        desired_linear_vel=0.10, rotate_to_heading_angular_vel=0.4,
        max_angular_accel=1.0, use_cost_regulated_linear_velocity_scaling=True,
        cost_scaling_dist=0.30, inflation_cost_scaling_factor=5.0)
    smooth = params['velocity_smoother']['ros__parameters']
    smooth.update(max_velocity=[0.10, 0.0, 0.5], min_velocity=[-0.04, 0.0, -0.5],
                  max_accel=[0.3, 0.0, 1.0], max_decel=[-0.5, 0.0, -1.0])
    behavior = params['behavior_server']['ros__parameters']
    behavior.update(max_rotational_vel=0.5, min_rotational_vel=0.2,
                    rotational_acc_lim=1.0)
    for name in ('local_costmap', 'global_costmap'):
        cost = params[name][name]['ros__parameters']
        # A conservative circular envelope for the initial Burger hardware test.
        cost['robot_radius'] = 0.13
        cost['plugins'] = ['static_layer', 'obstacle_layer', 'inflation_layer']
        cost['static_layer'] = {
            'plugin': 'nav2_costmap_2d::StaticLayer',
            'map_topic': '/adaptive_map', 'first_map_only': False,
            # The detector republishes at 5 Hz. Volatile avoids intermittent
            # transient-local discovery failures between laptop processes.
            'map_subscribe_transient_local': False}
    return params
