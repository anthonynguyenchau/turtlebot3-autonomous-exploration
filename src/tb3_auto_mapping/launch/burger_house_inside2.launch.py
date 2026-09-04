import os

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    nav2_params_file = LaunchConfiguration(
        'nav2_params_file'
    )
    slam_params_file = LaunchConfiguration(
        'slam_params_file'
    )

    auto_mapping_share = get_package_share_directory(
        'tb3_auto_mapping'
    )
    turtlebot3_share = get_package_share_directory(
        'turtlebot3_gazebo'
    )
    gazebo_ros_share = get_package_share_directory(
        'gazebo_ros'
    )

    world_file = os.path.join(
        auto_mapping_share,
        'worlds',
        'checkpoint_house_inside2.world',
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_ros_share,
                'launch',
                'gzserver.launch.py',
            )
        ),
        launch_arguments={
            'world': world_file,
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_ros_share,
                'launch',
                'gzclient.launch.py',
            )
        )
    )

    robot_state_publisher = (
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    turtlebot3_share,
                    'launch',
                    'robot_state_publisher.launch.py',
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
            }.items(),
        )
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                turtlebot3_share,
                'launch',
                'spawn_turtlebot3.launch.py',
            )
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(
                    'slam_toolbox'
                ),
                'launch',
                'online_sync_launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                auto_mapping_share,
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

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(
                auto_mapping_share,
                'rviz',
                'tb3_sim.rviz',
            ),
        ],
        parameters=[
            {
                'use_sim_time': use_sim_time,
            }
        ],
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'TURTLEBOT3_MODEL',
            'burger',
        ),
        SetEnvironmentVariable(
            'LIBGL_ALWAYS_SOFTWARE',
            '1',
        ),
        SetEnvironmentVariable(
            'MESA_LOADER_DRIVER_OVERRIDE',
            'llvmpipe',
        ),
        SetEnvironmentVariable(
            'GALLIUM_DRIVER',
            'llvmpipe',
        ),
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.path.join(
                turtlebot3_share,
                'models',
            ),
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='-2.70',
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='0.50',
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(
                auto_mapping_share,
                'config',
                'nav2_burger.yaml',
            ),
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                auto_mapping_share,
                'config',
                'slam_toolbox_sim.yaml',
            ),
        ),

        gzserver,
        gzclient,
        robot_state_publisher,

        TimerAction(
            period=3.0,
            actions=[spawn_robot],
        ),
        TimerAction(
            period=8.0,
            actions=[slam_launch],
        ),
        TimerAction(
            period=12.0,
            actions=[nav2_launch],
        ),
        TimerAction(
            period=14.0,
            actions=[rviz_node],
        ),
    ])
