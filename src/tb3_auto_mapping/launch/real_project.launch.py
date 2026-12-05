#!/usr/bin/env python3
"""Complete real-TurtleBot architecture; RViz is intentionally laptop-side."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogError,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, arguments=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), "launch", filename)
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def gate(phase, timeout):
    return Node(
        package="tb3_auto_mapping",
        executable="real_readiness_check",
        name=f"real_{phase}_readiness",
        output="screen",
        arguments=["--phase", phase, "--timeout", str(timeout)],
    )


def continue_if_success(actions, phase):
    def callback(event, _context):
        if event.returncode == 0:
            return actions
        return [
            LogError(msg=f"Readiness phase '{phase}' failed; stopping architecture."),
            EmitEvent(event=Shutdown(reason=f"{phase} readiness failed")),
        ]
    return callback


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    local_slam = LaunchConfiguration("local_slam")
    exploration = LaunchConfiguration("exploration")
    run_duration = LaunchConfiguration("run_duration")

    share = get_package_share_directory("tb3_auto_mapping")
    slam_params = os.path.join(share, "config", "slam_toolbox_real.yaml")

    sensor_gate = gate("sensors", 45.0)
    map_gate = gate("map", 90.0)
    adaptive_gate = gate("adaptive", 45.0)

    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params, {"use_sim_time": use_sim_time}],
        condition=IfCondition(local_slam),
    )

    detector = Node(
        package="tb3_change_map",
        executable="change_detector",
        name="change_detector",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    collision_monitor = include(
        "tb3_auto_mapping",
        "collision_monitor.launch.py",
        {"use_sim_time": use_sim_time},
    )
    navigation = include(
        "tb3_auto_mapping",
        "safe_navigation.launch.py",
        {"use_sim_time": use_sim_time},
    )
    validator = Node(
        package="tb3_auto_mapping",
        executable="goal_motion_validator",
        name="goal_motion_validator",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # This is the validated architecture. Do not replace it with the legacy
    # tb3_auto_mapping/frontier_explorer node.
    exploration_stack = include(
        "tb3_exploration",
        "exploration.launch.py",
        {
            "use_sim_time": use_sim_time,
            "map_topic": "/adaptive_map",
            "run_duration": run_duration,
        },
        condition=IfCondition(exploration),
    )

    # Staging prevents goals from being sent before their input data exists.
    after_sensors = RegisterEventHandler(
        OnProcessExit(
            target_action=sensor_gate,
            on_exit=continue_if_success([slam, map_gate], "sensors"),
        )
    )
    after_map = RegisterEventHandler(
        OnProcessExit(
            target_action=map_gate,
            on_exit=continue_if_success([detector, adaptive_gate], "map"),
        )
    )
    after_adaptive = RegisterEventHandler(
        OnProcessExit(
            target_action=adaptive_gate,
            on_exit=continue_if_success([
                collision_monitor,
                navigation,
                validator,
                # Exploration Manager itself waits for NavigateToPose. This
                # short delay removes the startup race without duplicating it.
                TimerAction(period=8.0, actions=[exploration_stack]),
            ], "adaptive"),
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        # Kept for command-line compatibility. RViz is intentionally laptop-side.
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "local_slam",
            default_value="true",
            description="Start SLAM Toolbox here. Set false only if /map is supplied elsewhere.",
        ),
        DeclareLaunchArgument("exploration", default_value="true"),
        DeclareLaunchArgument("run_duration", default_value="600.0"),
        sensor_gate,
        after_sensors,
        after_map,
        after_adaptive,
    ])
