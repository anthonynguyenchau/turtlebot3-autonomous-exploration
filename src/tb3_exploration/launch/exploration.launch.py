#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration(
        'use_sim_time'
    )
    run_duration_sec = LaunchConfiguration(
        'run_duration_sec'
    )
    target_successful_goals = LaunchConfiguration(
        'target_successful_goals'
    )
    maximum_attempts = LaunchConfiguration(
        'maximum_attempts'
    )
    max_consecutive_failures = LaunchConfiguration(
        'max_consecutive_failures'
    )
    no_map_growth_timeout_sec = LaunchConfiguration(
        'no_map_growth_timeout_sec'
    )
    map_growth_epsilon_m2 = LaunchConfiguration(
        'map_growth_epsilon_m2'
    )

    supervisor = Node(
        package='tb3_exploration',
        executable='recovery_supervisor',
        name='recovery_supervisor',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(
                use_sim_time,
                value_type=bool,
            ),
            'max_consecutive_failures': ParameterValue(
                max_consecutive_failures,
                value_type=int,
            ),
            'no_map_growth_timeout_sec': ParameterValue(
                no_map_growth_timeout_sec,
                value_type=float,
            ),
            'map_growth_epsilon_m2': ParameterValue(
                map_growth_epsilon_m2,
                value_type=float,
            ),
        }],
    )

    manager = Node(
        package='tb3_exploration',
        executable='exploration_manager',
        name='exploration_manager',
        output='screen',
        remappings=[('/map', LaunchConfiguration('map_topic'))],
        parameters=[{
            'use_sim_time': ParameterValue(
                use_sim_time,
                value_type=bool,
            ),
            'run_duration_sec': ParameterValue(
                run_duration_sec,
                value_type=float,
            ),
            'target_successful_goals': ParameterValue(
                target_successful_goals,
                value_type=int,
            ),
            'maximum_attempts': ParameterValue(
                maximum_attempts,
                value_type=int,
            ),
            'no_frontier_growth_timeout_sec': ParameterValue(
                no_map_growth_timeout_sec,
                value_type=float,
            ),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_topic', default_value='/map'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'run_duration_sec',
            default_value='600.0',
            description=(
                'Day 5 endurance duration in seconds.'
            ),
        ),
        DeclareLaunchArgument(
            'target_successful_goals',
            default_value='999',
            description=(
                'High value keeps timed exploration active.'
            ),
        ),
        DeclareLaunchArgument(
            'maximum_attempts',
            default_value='100',
        ),
        DeclareLaunchArgument(
            'max_consecutive_failures',
            default_value='3',
            description=(
                'Day 5 escalation threshold.'
            ),
        ),
        DeclareLaunchArgument(
            'no_map_growth_timeout_sec',
            default_value='180.0',
            description=(
                'Matches maximum frontier goal duration.'
            ),
        ),
        DeclareLaunchArgument(
            'map_growth_epsilon_m2',
            default_value='0.01',
            description=(
                'Matches ExplorationManager map-growth threshold.'
            ),
        ),
        supervisor,
        manager,
    ])
