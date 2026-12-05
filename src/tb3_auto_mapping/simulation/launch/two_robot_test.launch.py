"""Two Burgers, shared reference/adaptive maps, AMCL and exclusive-room traffic."""
import os
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction, UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tb3_auto_mapping.fleet_config import nav_params, robot_sdf, validate_robots, write_reference_map


def setup(context):
    project = Path(share('tb3_auto_mapping'))
    turtlebot = Path(share('turtlebot3_gazebo'))
    fleet = yaml.safe_load(Path(LaunchConfiguration('fleet').perform(context)).read_text())
    robots = fleet['robots']
    validate_robots(robots)
    temporary = tempfile.TemporaryDirectory(prefix='tb3_fleet_')
    folder = Path(temporary.name)
    def cleanup(event, context):
        temporary.cleanup()
        return []
    world = project / 'simulation/worlds/change_test.world'
    reference = write_reference_map(world, folder)
    template = (turtlebot / 'models/turtlebot3_burger/model.sdf').read_text()
    urdf = (turtlebot / 'urdf/turtlebot3_burger.urdf').read_text()
    nav = yaml.safe_load((project / 'simulation/config/nav2_change_test.yaml').read_text())
    collision = yaml.safe_load((project / 'config/collision_monitor_burger.yaml').read_text())
    bt = str(project / 'behavior_trees/tb3_navigate_recovery_tuned.xml')
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    def gazebo(filename, args=None, **kwargs):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('gazebo_ros')) / 'launch' / filename)),
            launch_arguments=(args or {}).items(), **kwargs)
    actions.extend([
        gazebo('gzserver.launch.py', {'world': str(world)}),
        gazebo('gzclient.launch.py', condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'use_sim_time': True, 'yaml_filename': reference}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='map_lifecycle', parameters=[{'use_sim_time': True, 'autostart': True,
                                               'node_names': ['map_server']}]),
        Node(package='tb3_change_map', executable='change_detector', name='change_detector',
             parameters=[{'use_sim_time': True,
                          'scan_topics': [f"/{r['name']}/scan" for r in robots]}], output='screen'),
        Node(package='tb3_auto_mapping', executable='fleet_traffic', name='fleet_traffic',
             parameters=[{'use_sim_time': True, 'robots': [r['name'] for r in robots],
                          **fleet.get('traffic', {})}], output='screen'),
    ])
    # Share /tf globally, with unique frame IDs. Do not prefix the global map frame.
    tf = [('/tf', '/tf'), ('/tf_static', '/tf_static')]
    for index, robot in enumerate(robots):
        name = robot['name']
        sdf = folder / f'{name}.sdf'
        sdf.write_text(robot_sdf(template, name))
        params = folder / f'{name}.yaml'
        params.write_text(yaml.safe_dump(nav_params(nav, robot, bt)))
        cm = collision['collision_monitor']['ros__parameters'].copy()
        # Deep copy nested dictionaries before specializing their topic names.
        cm = yaml.safe_load(yaml.safe_dump(cm))
        cm.update(base_frame_id=f'{name}/base_footprint', odom_frame_id=f'{name}/odom')
        cm['scan']['topic'] = f'/{name}/scan'
        cm['ApproachZone']['footprint_topic'] = f'/{name}/local_costmap/published_footprint'
        cm_path = folder / f'{name}_collision.yaml'
        cm_path.write_text(yaml.safe_dump({name: {'collision_monitor': {'ros__parameters': cm}}}))
        actions.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=name, name='robot_state_publisher', parameters=[{
                     'use_sim_time': True, 'robot_description': urdf, 'frame_prefix': name+'/'}],
                 remappings=tf),
            TimerAction(period=float(index), actions=[Node(
                package='gazebo_ros', executable='spawn_entity.py', name=f'spawn_{name}',
                arguments=['-entity', name, '-file', str(sdf), '-x', str(robot['x']),
                           '-y', str(robot['y']), '-z', '0.01', '-Y', str(robot['yaw'])],
                output='screen')]),
            Node(package='tb3_safety', executable='cmd_vel_safety_filter', namespace=name,
                 parameters=[{'use_sim_time': True, 'input_topic': f'/{name}/cmd_vel_traffic',
                              'output_topic': f'/{name}/cmd_vel', 'timeout_sec': 0.5}]),
        ])
        lifecycle = []
        stack = []
        for package, executable in [
                ('nav2_amcl', 'amcl'), ('nav2_controller', 'controller_server'),
                ('nav2_smoother', 'smoother_server'), ('nav2_planner', 'planner_server'),
                ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator'),
                ('nav2_velocity_smoother', 'velocity_smoother')]:
            remap = list(tf)
            if executable == 'amcl':
                remap += [('map', '/map')]
            if executable == 'controller_server':
                remap += [('cmd_vel', 'cmd_vel_nav')]
            if executable == 'behavior_server':
                remap += [('cmd_vel', 'cmd_vel_raw')]
            if executable == 'velocity_smoother':
                remap += [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_raw')]
            stack.append(Node(package=package, executable=executable, name=executable,
                              namespace=name, parameters=[str(params)], remappings=remap,
                              output='screen'))
            lifecycle.append(executable)
        stack.extend([
            Node(package='nav2_collision_monitor', executable='collision_monitor',
                 namespace=name, name='collision_monitor', parameters=[str(cm_path)], remappings=tf),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=name,
                 name='lifecycle_manager_navigation', parameters=[{
                     'use_sim_time': True, 'autostart': True,
                     'node_names': lifecycle + ['collision_monitor']}], output='screen')])
        actions.append(TimerAction(period=6.0+index*2, actions=stack))
    # One RViz process; two named goal tools publish to the traffic coordinator.
    displays = [{'Class': 'rviz_default_plugins/Map', 'Name': 'Adaptive map', 'Enabled': True,
                 'Topic': {'Value': '/adaptive_map', 'Durability Policy': 'Transient Local'},
                 'Alpha': 0.8},
                {'Class': 'rviz_default_plugins/Map', 'Name': 'Reference map', 'Enabled': False,
                 'Topic': {'Value': '/map', 'Durability Policy': 'Transient Local'}}]
    goal_tools = [{'Class': 'rviz_default_plugins/Interact'},
                  {'Class': 'rviz_default_plugins/MoveCamera'}]
    for robot in robots:
        n = robot['name']
        displays.extend([
            {'Class': 'rviz_default_plugins/RobotModel', 'Name': n, 'Enabled': True,
             'Description Source': 'Topic', 'Description Topic': {
                 'Value': f'/{n}/robot_description', 'Durability Policy': 'Transient Local'},
             'TF Prefix': n},
            {'Class': 'rviz_default_plugins/LaserScan', 'Name': n+' scan', 'Enabled': True,
             'Topic': {'Value': f'/{n}/scan', 'Reliability Policy': 'Best Effort'}, 'Size (m)': 0.025},
            {'Class': 'rviz_default_plugins/Path', 'Name': n+' plan', 'Enabled': True,
             'Topic': {'Value': f'/{n}/plan'}}])
        goal_tools.append({'Class': 'rviz_default_plugins/SetGoal', 'Name': n+' Goal',
                           'Topic': f'/{n}/goal_request'})
    rviz_path = folder / 'fleet.rviz'
    rviz_path.write_text(yaml.safe_dump({
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'},
                   {'Class': 'rviz_common/Tool Properties', 'Name': 'Tool Properties'}],
        'Visualization Manager': {'Global Options': {'Fixed Frame': 'map'},
            'Displays': displays, 'Tools': goal_tools,
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho', 'Scale': 100}}}}))
    actions.append(TimerAction(period=10.0, actions=[Node(
        package='rviz2', executable='rviz2', arguments=['-d', str(rviz_path)],
        parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')))]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fleet', default_value=str(Path(share('tb3_auto_mapping')) / 'config/fleet.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # Isolate from the user's existing single-robot ROS/Gazebo session.
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        # Do not inherit a missing single-robot FastDDS profile file.
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        UnsetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE'),
        SetEnvironmentVariable('GAZEBO_MASTER_URI', 'http://127.0.0.1:11346'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('MESA_LOADER_DRIVER_OVERRIDE', 'llvmpipe'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
        OpaqueFunction(function=setup),
    ])
