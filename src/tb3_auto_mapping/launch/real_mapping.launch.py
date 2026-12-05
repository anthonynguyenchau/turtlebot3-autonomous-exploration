"""Mapping-only laptop launch; the Burger's onboard bringup supplies sensors/TF."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    project = Path(get_package_share_directory('tb3_auto_mapping'))
    params = project / 'config/slam_toolbox_real.yaml'
    return LaunchDescription([
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('MESA_LOADER_DRIVER_OVERRIDE', 'llvmpipe'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'llvmpipe'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # Preserve the user's real-robot network/domain settings.
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', parameters=[str(params)], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(project / 'rviz/real_mapping.rviz')],
             parameters=[{'use_sim_time': False}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
