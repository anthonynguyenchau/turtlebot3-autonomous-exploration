#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_battery_simulator = LaunchConfiguration(
        'use_battery_simulator'
    )
    run_duration_sec = LaunchConfiguration('run_duration_sec')
    mission_timeout_sec = LaunchConfiguration(
        'mission_timeout_sec'
    )
    no_map_growth_completion_sec = LaunchConfiguration(
        'no_map_growth_completion_sec'
    )
    map_url = LaunchConfiguration('map_url')

    mission_share = get_package_share_directory('tb3_mission')
    exploration_share = get_package_share_directory(
        'tb3_exploration'
    )

    exploration = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                exploration_share,
                'launch',
                'exploration.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'run_duration_sec': run_duration_sec,
        }.items(),
    )

    mission = Node(
        package='tb3_mission',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[
            os.path.join(mission_share, 'config', 'mission.yaml'),
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                ),
                'mission_timeout_sec': ParameterValue(
                    mission_timeout_sec, value_type=float
                ),
                'no_map_growth_completion_sec': ParameterValue(
                    no_map_growth_completion_sec,
                    value_type=float,
                ),
                'map_url': map_url,
            },
        ],
    )

    battery = Node(
        package='tb3_mission',
        executable='battery_simulator',
        name='battery_simulator',
        output='screen',
        condition=IfCondition(use_battery_simulator),
        parameters=[
            os.path.join(mission_share, 'config', 'mission.yaml'),
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                )
            },
        ],
    )

    map_saver = Node(
        package='nav2_map_server',
        executable='map_saver_server',
        name='map_saver',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(
                use_sim_time, value_type=bool
            ),
            'save_map_timeout': 10.0,
            'free_thresh_default': 0.25,
            'occupied_thresh_default': 0.65,
            'map_subscribe_transient_local': True,
        }],
    )

    map_saver_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_saver',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(
                use_sim_time, value_type=bool
            ),
            'autostart': True,
            'node_names': ['map_saver'],
            'bond_timeout': 0.0,
        }],
    )

    shutdown_when_mission_finishes = RegisterEventHandler(
        OnProcessExit(
            target_action=mission,
            on_exit=[
                EmitEvent(
                    event=Shutdown(
                        reason='Mission Manager reached terminal state'
                    )
                )
            ],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true'
        ),
        DeclareLaunchArgument(
            'use_battery_simulator', default_value='true'
        ),
        DeclareLaunchArgument(
            'run_duration_sec', default_value='600.0'
        ),
        DeclareLaunchArgument(
            'mission_timeout_sec', default_value='900.0'
        ),
        DeclareLaunchArgument(
            'no_map_growth_completion_sec',
            default_value='90.0',
        ),
        DeclareLaunchArgument(
            'map_url', default_value='maps/tb3_mission_map'
        ),
        map_saver,
        map_saver_lifecycle,
        mission,
        battery,
        exploration,
        shutdown_when_mission_finishes,
    ])
