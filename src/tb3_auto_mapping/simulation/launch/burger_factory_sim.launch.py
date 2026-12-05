import os
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    auto_mapping_share = get_package_share_directory('tb3_auto_mapping')
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    # ------------------------------------------------------------------
    # Factory world
    # ------------------------------------------------------------------
    factory_world = os.path.join(
        auto_mapping_share,
        'simulation', 'worlds',
        'factory.world',
    )

    # ------------------------------------------------------------------
    # Gazebo server
    # ------------------------------------------------------------------
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_ros_share,
                'launch',
                'gzserver.launch.py',
            )
        ),
        launch_arguments={
            'world': factory_world,
        }.items(),
    )

    # ------------------------------------------------------------------
    # Gazebo GUI (optional)
    # ------------------------------------------------------------------
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_ros_share,
                'launch',
                'gzclient.launch.py',
            )
        ),
        condition=IfCondition(gui),
    )

    # ------------------------------------------------------------------
    # TurtleBot3 robot_state_publisher
    #
    # Publishes:
    # base_footprint -> base_link -> base_scan
    # ------------------------------------------------------------------
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                tb3_gazebo_share,
                'launch',
                'robot_state_publisher.launch.py',
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # ------------------------------------------------------------------
    # Spawn TurtleBot3 Burger into factory
    # ------------------------------------------------------------------
    spawn_turtlebot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                tb3_gazebo_share,
                'launch',
                'spawn_turtlebot3.launch.py',
            )
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items(),
    )

    gazebo_launch = GroupAction(
        actions=[
            gzserver,
            gzclient,
            robot_state_publisher,
            spawn_turtlebot,
        ]
    )

    # ------------------------------------------------------------------
    # SLAM Toolbox
    #
    # Keep the same synchronous SLAM used by the proven tb3_world setup.
    # ------------------------------------------------------------------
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

    # ------------------------------------------------------------------
    # Nav2
    # ------------------------------------------------------------------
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
            'bt_xml_file': os.path.join(auto_mapping_share, 'behavior_trees',
                                        'tb3_navigate_recovery_tuned.xml'),
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    # ------------------------------------------------------------------
    # Collision Monitor
    # ------------------------------------------------------------------
    collision_params_file = os.path.join(
        auto_mapping_share,
        'config',
        'collision_monitor_burger.yaml',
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

    # ------------------------------------------------------------------
    # Custom velocity safety filter
    # ------------------------------------------------------------------
    command_safety_filter = Node(
        package='tb3_safety',
        executable='cmd_vel_safety_filter',
        name='cmd_vel_safety_filter',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
            }
        ],
    )

    # ------------------------------------------------------------------
    # RViz2
    # ------------------------------------------------------------------
    rviz_config = os.path.join(
        auto_mapping_share,
        'rviz',
        'simulation/rviz/tb3_sim.rviz',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=[
            '-d',
            rviz_config,
        ],
        parameters=[
            {
                'use_sim_time': use_sim_time,
            }
        ],
    )

    # ------------------------------------------------------------------
    # Launch sequence
    # ------------------------------------------------------------------
    return LaunchDescription([

        # ROS environment
        SetEnvironmentVariable('ROS_DOMAIN_ID', '41'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable(
            'RMW_IMPLEMENTATION',
            'rmw_fastrtps_cpp',
        ),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            os.path.expanduser('~/fastdds_unicast.xml'),
        ),

        # TurtleBot3
        SetEnvironmentVariable(
            'TURTLEBOT3_MODEL',
            'burger',
        ),

        # Software rendering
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

        # --------------------------------------------------------------
        # Launch arguments
        # --------------------------------------------------------------
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
        ),

        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start Gazebo graphical client',
        ),
        
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2',
    ),

        DeclareLaunchArgument(
            'x_pose',
            default_value='0.0',
        ),

        DeclareLaunchArgument(
            'y_pose',
            default_value='0.0',
        ),

        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(
                auto_mapping_share,
                'simulation',
                'config',
                'nav2_change_test.yaml',
            ),
        ),

        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                auto_mapping_share,
                'simulation',
                'config',
                'slam_toolbox_sim.yaml',
            ),
        ),

        # --------------------------------------------------------------
        # t = 0 s
        # Factory + Burger + robot_state_publisher
        # --------------------------------------------------------------
        gazebo_launch,
        TimerAction(period=7.0, actions=[
            Node(package='tb3_change_map', executable='change_detector',
                 name='change_detector', output='screen',
                 parameters=[{'use_sim_time': use_sim_time}]),
        ]),

        # --------------------------------------------------------------
        # t = 6 s
        # Start synchronous SLAM
        # --------------------------------------------------------------
        TimerAction(
            period=6.0,
            actions=[
                slam_launch,
            ],
        ),

        # --------------------------------------------------------------
        # t = 10 s
        # Start Nav2
        # --------------------------------------------------------------
        TimerAction(
            period=10.0,
            actions=[
                nav2_launch,
            ],
        ),

        # --------------------------------------------------------------
        # t = 12 s
        #
        # Nav2
        #   -> /cmd_vel_raw
        #   -> Collision Monitor
        #   -> /cmd_vel_collision_checked
        #   -> Safety Filter
        #   -> /cmd_vel
        # --------------------------------------------------------------
        TimerAction(
            period=12.0,
            actions=[
                collision_monitor_launch,
                command_safety_filter,
            ],
        ),

        # --------------------------------------------------------------
        # t = 14 s
        # RViz2
        # --------------------------------------------------------------
        TimerAction(
            period=14.0,
            actions=[
                rviz_node,
            ],
        ),
    ])