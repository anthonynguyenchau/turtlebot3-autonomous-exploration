"""Map-change experiment with removable models and the tb3_world safety pipeline."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    project = get_package_share_directory('tb3_auto_mapping')
    gazebo = get_package_share_directory('gazebo_ros')
    turtlebot = get_package_share_directory('turtlebot3_gazebo')
    slam = get_package_share_directory('slam_toolbox')

    def include(package, filename, arguments=None, **kwargs):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package, 'launch', filename)),
            launch_arguments=(arguments or {}).items(),
            **kwargs,
        )

    return LaunchDescription([
        # Same ROS graph and rendering settings as tb3_world.
        SetEnvironmentVariable('ROS_DOMAIN_ID', '41'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               os.path.expanduser('~/fastdds_unicast.xml')),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('MESA_LOADER_DRIVER_OVERRIDE', 'llvmpipe'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='robot1'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        include(gazebo, 'gzserver.launch.py', {
            'world': os.path.join(project, 'simulation', 'worlds', 'change_test.world'),
        }),
        include(gazebo, 'gzclient.launch.py',
                condition=IfCondition(LaunchConfiguration('gui'))),
        include(turtlebot, 'robot_state_publisher.launch.py', {'use_sim_time': 'true'}),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', LaunchConfiguration('robot_name'),
                '-file', os.path.join(
                    turtlebot, 'models', 'turtlebot3_burger', 'model.sdf'),
                '-x', LaunchConfiguration('x_pose'),
                '-y', LaunchConfiguration('y_pose'),
                '-z', '0.01',
            ],
            output='screen',
        ),
        TimerAction(period=6.0, actions=[
            include(slam, 'online_sync_launch.py', {
                'use_sim_time': 'true',
                'slam_params_file': os.path.join(
                    project, 'simulation', 'config', 'slam_toolbox_sim.yaml'
                ),
            }),
        ]),
        TimerAction(period=7.0, actions=[
            Node(package="tb3_change_map", executable="change_detector",
                 name="change_detector", output="screen",
                 parameters=[{"use_sim_time": True}]),
        ]),
        TimerAction(period=10.0, actions=[
            include(project, 'safe_navigation.launch.py', {
                'use_sim_time': 'true',
                'params_file': os.path.join(project, 'simulation', 'config', 'nav2_change_test.yaml'),
                'bt_xml_file': os.path.join(project, 'behavior_trees',
                                            'tb3_navigate_recovery_tuned.xml'),
                'autostart': 'true',
                'use_composition': 'False',
            }),
        ]),
        # Nav2 -> cmd_vel_raw -> collision monitor
        #      -> cmd_vel_collision_checked -> safety filter -> cmd_vel.
        TimerAction(period=12.0, actions=[
            include(get_package_share_directory('nav2_collision_monitor'),
                    'collision_monitor_node.launch.py', {
                        'use_sim_time': 'true',
                        'params_file': os.path.join(
                            project, 'config', 'collision_monitor_burger.yaml'),
                    }),
            Node(package='tb3_safety', executable='cmd_vel_safety_filter',
                 name='cmd_vel_safety_filter', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]),
        TimerAction(period=14.0, actions=[
            Node(package='rviz2', executable='rviz2', output='screen',
                 arguments=['-d', os.path.join(project, 'simulation', 'rviz', 'tb3_sim.rviz')],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
        # Detector starts automatically and tracks subsequent raw map updates.
    ])
