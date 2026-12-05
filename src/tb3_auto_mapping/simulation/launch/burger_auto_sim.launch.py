import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')

    collision_params_file = os.path.join(
        get_package_share_directory('tb3_auto_mapping'),
        'config',
        'collision_monitor_burger.yaml',
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('turtlebot3_gazebo'),
                'launch',
                'turtlebot3_world.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_sync_launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    # Use the project's navigation launch so the custom behavior-tree
    # filename is rewritten to an absolute installed path and the
    # established velocity/safety pipeline remains identical in every
    # simulation world.
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('tb3_auto_mapping'),
                'launch',
                'safe_navigation.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    collision_monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_collision_monitor'),
                'launch',
                'collision_monitor_node.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': collision_params_file,
        }.items(),
    )

    command_safety_filter = Node(
        package='tb3_safety',
        executable='cmd_vel_safety_filter',
        name='cmd_vel_safety_filter',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz_config = os.path.join(
        get_package_share_directory('tb3_auto_mapping'),
        'rviz',
        'simulation/rviz/tb3_sim.rviz',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        # Keep every process launched by tb3_world on the same ROS graph as
        # day5_demo_600s.sh, regardless of the parent terminal's defaults.
        SetEnvironmentVariable('ROS_DOMAIN_ID', '41'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            os.path.expanduser('~/fastdds_unicast.xml'),
        ),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('MESA_LOADER_DRIVER_OVERRIDE', 'llvmpipe'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),

        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(
                get_package_share_directory('tb3_auto_mapping'),
                'config',
                'nav2_burger.yaml',
            ),
        ),

        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                get_package_share_directory('tb3_auto_mapping'),
                'config',
                'simulation/config/slam_toolbox_sim.yaml',
            ),
        ),

        gazebo_launch,

        # Wait for Gazebo to spawn the Burger and create /odom, /scan, and TF.
        TimerAction(
            period=6.0,
            actions=[slam_launch],
        ),

        # Wait for SLAM to begin publishing the map -> odom transform.
        TimerAction(
            period=10.0,
            actions=[nav2_launch],
        ),

        # Complete the only permitted velocity path:
        # Nav2 -> /cmd_vel_raw -> Collision Monitor
        #      -> /cmd_vel_collision_checked -> Safety Filter -> /cmd_vel.
        TimerAction(
            period=12.0,
            actions=[collision_monitor_launch, command_safety_filter],
        ),

        TimerAction(
            period=14.0,
            actions=[rviz_node],
        ),
    ])
