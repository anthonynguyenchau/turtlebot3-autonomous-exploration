
Recording prepared at: 2026-09-07T16:57:41+07:00
ROS_DOMAIN_ID: 41

Discovered nodes:
/bt_navigator
/bt_navigator_navigate_through_poses_rclcpp_node
/bt_navigator_navigate_to_pose_rclcpp_node
/controller_server
/global_costmap/global_costmap
/lifecycle_manager_navigation
/local_costmap/local_costmap
/planner_server
/rviz
/rviz_navigation_dialog_action_client
/smoother_server
/transform_listener_impl_575d70a299d0
/transform_listener_impl_57b95f7c8160
/transform_listener_impl_5c6b18e8d6c0
/transform_listener_impl_5c6de8f1db00
/waypoint_follower

Parameters: /controller_server
/controller_server:
  ros__parameters:
    /bond_disable_heartbeat_timeout: true
    FollowPath:
      allow_reversing: false
      approach_velocity_scaling_dist: 0.6
      cost_scaling_dist: 0.6
      cost_scaling_gain: 1.0
      desired_linear_vel: 0.18
      inflation_cost_scaling_factor: 3.0
      lookahead_dist: 0.35
      lookahead_time: 1.5
      max_allowed_time_to_collision_up_to_carrot: 0.5
      max_angular_accel: 3.0
      max_lookahead_dist: 0.45
      max_robot_pose_search_dist: 3.0
      min_approach_linear_velocity: 0.05
      min_lookahead_dist: 0.35
      plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
      regulated_linear_scaling_min_radius: 0.35
      regulated_linear_scaling_min_speed: 0.05
      rotate_to_heading_angular_vel: 0.8
      rotate_to_heading_min_angle: 0.45
      transform_tolerance: 0.2
      use_collision_detection: true
      use_cost_regulated_linear_velocity_scaling: false
      use_interpolation: true
      use_regulated_linear_velocity_scaling: true
      use_rotate_to_heading: true
      use_velocity_scaled_lookahead_dist: true
    controller_frequency: 10.0
    controller_plugins:
    - FollowPath
    failure_tolerance: 0.3
    general_goal_checker:
      plugin: nav2_controller::SimpleGoalChecker
      stateful: true
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 1.0
    goal_checker_plugins:
    - general_goal_checker
    min_theta_velocity_threshold: 0.001
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    odom_topic: odom
    progress_checker:
      movement_time_allowance: 20.0
      plugin: nav2_controller::SimpleProgressChecker
      required_movement_radius: 0.1
    progress_checker_plugin: progress_checker
    publish_zero_velocity: true
    qos_overrides:
      /clock:
        subscription:
          depth: 1
          durability: volatile
          history: keep_last
          reliability: best_effort
    speed_limit_topic: speed_limit
    use_sim_time: true


Parameters: /global_costmap/global_costmap
failed to check service availability: rcl node's context is invalid, at ./src/rcl/node.c:428

Parameters: /local_costmap/local_costmap
/local_costmap/local_costmap:
  ros__parameters:
    /bond_disable_heartbeat_timeout: true
    always_send_full_costmap: true
    filters: []
    footprint: '[]'
    footprint_padding: 0.009999999776482582
    global_frame: odom
    height: 3
    inflation_layer:
      cost_scaling_factor: 5.0
      enabled: true
      inflate_around_unknown: false
      inflate_unknown: false
      inflation_radius: 0.3
      plugin: nav2_costmap_2d::InflationLayer
    lethal_cost_threshold: 100
    map_topic: /map
    observation_sources: ''
    obstacle_layer:
      combination_method: 1
      enabled: true
      footprint_clearing_enabled: true
      max_obstacle_height: 2.0
      min_obstacle_height: 0.0
      observation_sources: scan
      plugin: nav2_costmap_2d::ObstacleLayer
      scan:
        clearing: true
        data_type: LaserScan
        expected_update_rate: 0.0
        inf_is_valid: true
        marking: true
        max_obstacle_height: 2.0
        min_obstacle_height: 0.0
        observation_persistence: 0.0
        obstacle_max_range: 2.5
        obstacle_min_range: 0.0
        raytrace_max_range: 3.0
        raytrace_min_range: 0.0
        sensor_frame: ''
        topic: /scan
    origin_x: 0.0
    origin_y: 0.0
    plugins:
    - obstacle_layer
    - inflation_layer
    publish_frequency: 2.0
    qos_overrides:
      /clock:
        subscription:
          depth: 1
          durability: volatile
          history: keep_last
          reliability: best_effort
    resolution: 0.05
    robot_base_frame: base_link
    robot_radius: 0.1
    rolling_window: true
    track_unknown_space: false
    transform_tolerance: 0.3
    trinary_costmap: true
    unknown_cost_value: 255
    update_frequency: 5.0
    use_maximum: false
    use_sim_time: true
    width: 3


Parameters: /planner_server
/planner_server:
  ros__parameters:
    /bond_disable_heartbeat_timeout: true
    GridBased:
      allow_unknown: true
      cost_travel_multiplier: 2.0
      downsample_costmap: false
      downsampling_factor: 1
      max_iterations: 100000
      max_on_approach_iterations: 1000
      max_planning_time: 2.0
      plugin: nav2_smac_planner/SmacPlanner2D
      smoother:
        do_refinement: true
        max_iterations: 1000
        tolerance: 1.0e-10
        w_data: 0.2
        w_smooth: 0.3
      tolerance: 0.25
      use_final_approach_orientation: false
    expected_planner_frequency: 20.0
    planner_plugins:
    - GridBased
    qos_overrides:
      /clock:
        subscription:
          depth: 1
          durability: volatile
          history: keep_last
          reliability: best_effort
    use_sim_time: true


SOURCE SNAPSHOT: src/tb3_auto_mapping/config/nav2_change_test.yaml
# Test-world Nav2: static map comes from the change detector.
amcl:
  ros__parameters:
    use_sim_time: False
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    alpha5: 0.2
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 100.0
    laser_min_range: -1.0
    laser_model_type: "likelihood_field"
    max_beams: 60
    max_particles: 2000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.05
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 0.5
    sigma_hit: 0.2
    tf_broadcast: true
    transform_tolerance: 1.0
    update_min_a: 0.2
    update_min_d: 0.25
    z_hit: 0.5
    z_max: 0.05
    z_rand: 0.5
    z_short: 0.05
    scan_topic: scan

amcl_map_client:
  ros__parameters:
    use_sim_time: False

amcl_rclcpp_node:
  ros__parameters:
    use_sim_time: False

bt_navigator:
  ros__parameters:
    use_sim_time: False
    global_frame: map
    robot_base_frame: base_link
    odom_topic: /odom
    default_bt_xml_filename: "tb3_navigate_recovery.xml"
    default_nav_to_pose_bt_xml: "tb3_navigate_recovery.xml"
    bt_loop_duration: 10
    default_server_timeout: 1000
    enable_groot_monitoring: True
    groot_zmq_publisher_port: 1666
    groot_zmq_server_port: 1667
    plugin_lib_names:
    - nav2_compute_path_to_pose_action_bt_node
    - nav2_compute_path_through_poses_action_bt_node
    - nav2_follow_path_action_bt_node
    - nav2_back_up_action_bt_node
    - nav2_spin_action_bt_node
    - nav2_wait_action_bt_node
    - nav2_clear_costmap_service_bt_node
    - nav2_is_stuck_condition_bt_node
    - nav2_goal_reached_condition_bt_node
    - nav2_goal_updated_condition_bt_node
    - nav2_initial_pose_received_condition_bt_node
    - nav2_reinitialize_global_localization_service_bt_node
    - nav2_rate_controller_bt_node
    - nav2_distance_controller_bt_node
    - nav2_speed_controller_bt_node
    - nav2_truncate_path_action_bt_node
    - nav2_goal_updater_node_bt_node
    - nav2_recovery_node_bt_node
    - nav2_pipeline_sequence_bt_node
    - nav2_round_robin_node_bt_node
    - nav2_transform_available_condition_bt_node
    - nav2_time_expired_condition_bt_node
    - nav2_distance_traveled_condition_bt_node
    - nav2_single_trigger_bt_node
    - nav2_is_battery_low_condition_bt_node
    - nav2_navigate_through_poses_action_bt_node
    - nav2_navigate_to_pose_action_bt_node
    - nav2_remove_passed_goals_action_bt_node
    - nav2_planner_selector_bt_node
    - nav2_controller_selector_bt_node
    - nav2_goal_checker_selector_bt_node

bt_navigator_rclcpp_node:
  ros__parameters:
    use_sim_time: False

controller_server:
  ros__parameters:
    use_sim_time: False
    controller_frequency: 10.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.3
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]

    # Progress checker parameters
    # Gazebo Day 4 measurement:
    # 0.5 m / 10 s aborted short frontier goals.
    # 0.10 m / 20 s completed the three-goal navigation test.
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.10
      movement_time_allowance: 20.0

    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 1.0
    # Regulated Pure Pursuit parameters
    # Corner test: replace DWB because it produced prolonged
    # near-zero angular commands at the 90-degree turn.
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"

      desired_linear_vel: 0.18

      lookahead_dist: 0.35
      # Humble RPP: keep minimum lookahead above xy_goal_tolerance (0.25 m)
      # to avoid triggering final-heading rotation before reaching the goal.
      min_lookahead_dist: 0.35
      max_lookahead_dist: 0.45
      lookahead_time: 1.5
      use_velocity_scaled_lookahead_dist: true
      use_interpolation: true

      rotate_to_heading_angular_vel: 0.80
      use_rotate_to_heading: true
      allow_reversing: false
      rotate_to_heading_min_angle: 0.45
      max_angular_accel: 3.0

      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.60

      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 0.50

      use_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.35
      regulated_linear_scaling_min_speed: 0.05

      # Disabled because the TB3 house is continuously high-cost.
      use_cost_regulated_linear_velocity_scaling: false

      transform_tolerance: 0.20
      max_robot_pose_search_dist: 3.0

controller_server_rclcpp_node:
  ros__parameters:
    use_sim_time: False

local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: False
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.1
      plugins: ["obstacle_layer", "inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.30
        cost_scaling_factor: 5.0
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          inf_is_valid: true
      static_layer:
        map_topic: /adaptive_map
        first_map_only: False
        map_subscribe_transient_local: True
      always_send_full_costmap: True
  local_costmap_client:
    ros__parameters:
      use_sim_time: False
  local_costmap_rclcpp_node:
    ros__parameters:
      use_sim_time: False

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: True
      robot_radius: 0.1
      resolution: 0.05
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          inf_is_valid: true
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /adaptive_map
        first_map_only: False
        map_subscribe_transient_local: True
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 5.0
        inflation_radius: 0.35
      always_send_full_costmap: True
  global_costmap_client:
    ros__parameters:
      use_sim_time: False
  global_costmap_rclcpp_node:
    ros__parameters:
      use_sim_time: False

map_server:
  ros__parameters:
    use_sim_time: False
    yaml_filename: "map.yaml"

map_saver:
  ros__parameters:
    use_sim_time: False
    save_map_timeout: 5.0
    free_thresh_default: 0.25
    occupied_thresh_default: 0.65
    map_subscribe_transient_local: True

planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: False
    planner_plugins: ["GridBased"]
    GridBased:
      # 2D A* with smoothing; RPP rotates toward the path before driving.
      plugin: "nav2_smac_planner/SmacPlanner2D"
      allow_unknown: true
      tolerance: 0.25
      downsample_costmap: false
      downsampling_factor: 1
      max_iterations: 100000
      max_on_approach_iterations: 1000
      max_planning_time: 2.0
      cost_travel_multiplier: 2.0
      use_final_approach_orientation: false
      smoother:
        max_iterations: 1000
        w_smooth: 0.3
        w_data: 0.2
        tolerance: 1.0e-10


planner_server_rclcpp_node:
  ros__parameters:
    use_sim_time: False

behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0

    behavior_plugins: ["spin", "backup", "wait"]

    spin:
      plugin: "nav2_behaviors/Spin"

    backup:
      plugin: "nav2_behaviors/BackUp"

    wait:
      plugin: "nav2_behaviors/Wait"

    global_frame: odom
    robot_base_frame: base_link
    transform_timeout: 0.1
    use_sim_time: true

    simulate_ahead_time: 1.0
    max_rotational_vel: 1.0
    min_rotational_vel: 0.4
    rotational_acc_lim: 3.2

robot_state_publisher:
  ros__parameters:
    use_sim_time: False

waypoint_follower:
  ros__parameters:
    loop_rate: 2000
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200

velocity_smoother:
  ros__parameters:
    use_sim_time: true
    smoothing_frequency: 20.0
    scale_velocities: false
    feedback: "OPEN_LOOP"

    max_velocity: [0.22, 0.0, 1.50]
    min_velocity: [-0.22, 0.0, -1.50]

    max_accel: [2.00, 0.0, 3.00]
    max_decel: [-2.00, 0.0, -3.00]

    odom_topic: "odom"
    odom_duration: 0.1
    deadband_velocity: [0.0, 0.0, 0.0]
    velocity_timeout: 1.0

SOURCE SNAPSHOT: src/tb3_auto_mapping/launch/change_test.launch.py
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
            'world': os.path.join(project, 'worlds', 'change_test.world'),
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
                    project, 'config', 'slam_toolbox_sim.yaml'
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
                'params_file': os.path.join(project, 'config', 'nav2_change_test.yaml'),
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
                 arguments=['-d', os.path.join(project, 'rviz', 'tb3_sim.rviz')],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
        # Detector starts automatically and tracks subsequent raw map updates.
    ])

SOURCE SNAPSHOT: src/tb3_auto_mapping/behavior_trees/tb3_navigate_recovery_tuned.xml
<?xml version='1.0' encoding='utf-8'?>
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="3" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <RateController hz="0.5">
          <RecoveryNode number_of_retries="1" name="ComputePathToPose">
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased" />
            <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap" />
          </RecoveryNode>
        </RateController>
        <RecoveryNode number_of_retries="1" name="FollowPath">
          <FollowPath path="{path}" controller_id="FollowPath" />
          <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap" />
        </RecoveryNode>
      </PipelineSequence>
      <ReactiveFallback name="RecoveryFallback">
        <GoalUpdated />
        <RoundRobin name="RecoveryActions">
          <Sequence name="ClearingActions">
            <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap" />
            <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap" />
          </Sequence>
          <BackUp backup_dist="0.10" backup_speed="0.03" />
          <Wait wait_duration="2" />
          <Spin spin_dist="0.785" />
        </RoundRobin>
      </ReactiveFallback>
    </RecoveryNode>
  </BehaviorTree>
</root>
SOURCE SNAPSHOT: src/tb3_auto_mapping/worlds/change_test.world
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>
    <scene><shadows>false</shadows></scene>
    <gui fullscreen="0"><camera name="user_camera"><pose>0 -6 7 0 0.85 1.57</pose></camera></gui>
    <model name="wall_north">
      <static>true</static>
      <pose>0 2 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>5.2 0.15 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>5.2 0.15 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_south">
      <static>true</static>
      <pose>0 -2 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>5.2 0.15 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>5.2 0.15 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_east">
      <static>true</static>
      <pose>2.5 0 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.15 4 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.15 4 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_west">
      <static>true</static>
      <pose>-2.5 0 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.15 4 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.15 4 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="reference_block">
      <static>true</static>
      <pose>-1 1.3 0.4 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.5 0.5 0.8</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.5 0.5 0.8</size></box></geometry>
          <material><ambient>.1 .3 .8 1</ambient><diffuse>.1 .3 .8 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="removable_box">
      <static>true</static>
      <pose>1 0 0.4 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.6 0.8 0.8</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.6 0.8 0.8</size></box></geometry>
          <material><ambient>1 .35 .05 1</ambient><diffuse>1 .35 .05 1</diffuse></material>
        </visual>
      </link>
    </model>
  </world>
</sdf>

SOURCE SNAPSHOT: src/tb3_change_map/tb3_change_map/change_detector.py
import math
import time
from collections import deque
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException


# Number of separate observations needed
# before we call an old occupied cell "confirmed stale"
FREE_CONFIRM_THRESHOLD = 5

# Process every scan; retain five confirmations and the hit veto.
PROCESS_EVERY_N_SCANS = 1


class ChangeDetector(Node):

    def __init__(self):
        super().__init__('change_detector')

        self.edge_tolerance = float(self.declare_parameter(
            "edge_tolerance_m", 0.10).value)
        if not math.isfinite(self.edge_tolerance) or self.edge_tolerance < 0:
            raise ValueError("edge_tolerance_m must be finite and nonnegative")

        self.process_every_n_scans = int(self.declare_parameter(
            "process_every_n_scans", PROCESS_EVERY_N_SCANS).value)
        if self.process_every_n_scans < 1:
            raise ValueError("process_every_n_scans must be at least 1")

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.adaptive_map_pub = self.create_publisher(
            OccupancyGrid, "/adaptive_map", map_qos)

        # Receive SLAM occupancy map
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Receive LiDAR scans
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # TF lets us convert base_scan -> map
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Latest raw SLAM map; never modify the incoming message
        self.map_msg = None

        # Count incoming scans
        self.scan_count = 0
        self.pending_scans = deque(maxlen=10)
        self.tf_retry_timer = self.create_timer(0.02, self.retry_pending_scans)

        # Dictionary:
        # (row, col) -> bounded removal score, reduced by nearby hits
        self.free_evidence = {}

        # Cells that already passed threshold T
        self.confirmed_stale = set()

        # Repeat the overlay so RViz can be opened at any time.
        self.stale_marker_pub = self.create_publisher(
            Marker, '/stale_cells', 10
        )
        self.marker_timer = self.create_timer(1.0, self.publish_stale_cells)
        self.adaptive_timer = self.create_timer(0.2, self.publish_adaptive_map)

        self.get_logger().info(
            f'Change Detector started: scan-time TF, '
            f'edge tolerance={self.edge_tolerance:.2f} m, reversible evidence, queued TF, '
            f'processing every {self.process_every_n_scans} scan(s)'
        )


    # --------------------------------------------------
    # Show flagged cells as red squares above the map.
    # This is a visual overlay; it does not change navigation.
    # --------------------------------------------------
    def publish_stale_cells(self):
        marker = Marker()
        marker.header.frame_id = (
            self.map_msg.header.frame_id if self.map_msg is not None else 'map'
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'confirmed_stale'
        marker.id = 0
        marker.type = Marker.CUBE_LIST

        if self.map_msg is None or not self.confirmed_stale:
            marker.action = Marker.DELETE
        else:
            marker.action = Marker.ADD
            marker.pose = deepcopy(self.map_msg.info.origin)
            marker.pose.position.z += 0.03
            resolution = self.map_msg.info.resolution
            marker.scale.x = resolution
            marker.scale.y = resolution
            marker.scale.z = 0.02
            marker.color.r = 1.0
            marker.color.a = 0.9
            # Cell centres are relative to the map origin pose.
            marker.points = [
                Point(x=(col + 0.5) * resolution,
                      y=(row + 0.5) * resolution, z=0.0)
                for row, col in sorted(self.confirmed_stale)
            ]

        self.stale_marker_pub.publish(marker)


    # --------------------------------------------------
    # Follow raw SLAM updates, preserving evidence only on the same grid.
    # --------------------------------------------------
    def map_callback(self, msg):
        if (msg.info.resolution <= 0 or msg.info.width <= 0 or
                msg.info.height <= 0 or
                len(msg.data) != msg.info.width * msg.info.height):
            self.get_logger().warning('Ignoring invalid occupancy grid')
            return
        old = self.map_msg
        same_grid = (old is not None and
                     old.header.frame_id == msg.header.frame_id and
                     old.info.width == msg.info.width and
                     old.info.height == msg.info.height and
                     old.info.resolution == msg.info.resolution and
                     old.info.origin == msg.info.origin)
        if not same_grid:
            # Old row/column indices must never clear a resized/shifted map.
            self.free_evidence.clear()
            self.confirmed_stale.clear()
            self.pending_scans.clear()
            self.get_logger().info('SLAM grid initialized/changed; detection evidence reset')
        else:
            # Retire overrides once SLAM itself no longer marks the cell occupied.
            for cell in list(self.free_evidence):
                row, col = cell
                if msg.data[row * msg.info.width + col] < 50:
                    self.free_evidence.pop(cell, None)
                    self.confirmed_stale.discard(cell)
        self.map_msg = msg
        self.publish_adaptive_map()

    def make_adaptive_map(self):
        if self.map_msg is None:
            return None
        result = deepcopy(self.map_msg)
        for row, col in self.confirmed_stale:
            if self.inside_map(row, col):
                index = row * result.info.width + col
                if result.data[index] >= 50:
                    result.data[index] = 0
        return result

    def publish_adaptive_map(self):
        result = self.make_adaptive_map()
        if result is not None:
            result.header.stamp = self.get_clock().now().to_msg()
            self.adaptive_map_pub.publish(result)


    # --------------------------------------------------
    # World coordinates -> map grid
    # --------------------------------------------------
    def world_to_grid(self, x, y):

        resolution = self.map_msg.info.resolution

        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y

        q = self.map_msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin_x, y - origin_y
        col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution)
        row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution)

        return row, col


    # --------------------------------------------------
    # Check whether cell is inside baseline map
    # --------------------------------------------------
    def inside_map(self, row, col):

        return (
            0 <= row < self.map_msg.info.height
            and
            0 <= col < self.map_msg.info.width
        )


    # --------------------------------------------------
    # Read occupancy value
    # --------------------------------------------------
    def get_cell_value(self, row, col):

        if not self.inside_map(row, col):
            return None

        width = self.map_msg.info.width

        index = row * width + col

        return self.map_msg.data[index]


    # --------------------------------------------------
    # Bresenham line algorithm
    #
    # Returns every grid cell crossed by one LiDAR beam
    # --------------------------------------------------
    def trace_grid_line(
        self,
        start_row,
        start_col,
        end_row,
        end_col
    ):

        cells = []

        x0 = start_col
        y0 = start_row

        x1 = end_col
        y1 = end_row

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        error = dx - dy

        while True:

            cells.append((y0, x0))

            if x0 == x1 and y0 == y1:
                break

            e2 = 2 * error

            if e2 > -dy:
                error -= dy
                x0 += sx

            if e2 < dx:
                error += dx
                y0 += sy

        return cells


    def occupied_near_hit(self, x, y):
        """Baseline cells within the tolerance of a hit (including cell extent)."""
        row, col = self.world_to_grid(x, y)
        resolution = self.map_msg.info.resolution
        radius = math.ceil(self.edge_tolerance / resolution)
        origin = self.map_msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin.position.x, y - origin.position.y
        gx = math.cos(yaw) * dx + math.sin(yaw) * dy
        gy = -math.sin(yaw) * dx + math.cos(yaw) * dy
        cells = set()
        for r in range(max(0, row-radius), min(self.map_msg.info.height, row+radius+1)):
            for c in range(max(0, col-radius), min(self.map_msg.info.width, col+radius+1)):
                if self.get_cell_value(r, c) < 50:
                    continue
                # Distance from hit to cell rectangle, in metres.
                ex = max(c*resolution-gx, 0.0, gx-(c+1)*resolution)
                ey = max(r*resolution-gy, 0.0, gy-(r+1)*resolution)
                if math.hypot(ex, ey) <= self.edge_tolerance:
                    cells.add((r, c))
        return cells

    def update_evidence(self, free_cells, occupied_cells):
        """Hits take precedence over free rays within the same scan."""
        before = set(self.confirmed_stale)
        for cell in free_cells | occupied_cells:
            old = self.free_evidence.get(cell, 0)
            score = (max(0, old - 2) if cell in occupied_cells
                     else min(FREE_CONFIRM_THRESHOLD, old + 1))
            if score:
                self.free_evidence[cell] = score
            else:
                self.free_evidence.pop(cell, None)
            if cell in occupied_cells:
                # A fresh hit invalidates the clearing flag immediately.
                self.confirmed_stale.discard(cell)
            elif score >= FREE_CONFIRM_THRESHOLD:
                self.confirmed_stale.add(cell)
        # Unobserved cells are unchanged: occlusion is not free evidence.
        return self.confirmed_stale - before, before - self.confirmed_stale

    # --------------------------------------------------
    # Process LiDAR
    # --------------------------------------------------
    def scan_callback(self, msg):

        if self.map_msg is None:
            return

        self.scan_count += 1

        # Don't process every scan
        if self.scan_count % self.process_every_n_scans != 0:
            return

        self.pending_scans.append((msg, time.monotonic()))
        self.retry_pending_scans()

    def retry_pending_scans(self):
        # Never block the executor: TF subscriptions must remain able to run.
        while self.pending_scans:
            msg, queued_at = self.pending_scans[0]
            if time.monotonic() - queued_at > 1.0:
                self.pending_scans.popleft()
                self.get_logger().warning('Dropped scan: matching TF unavailable after 1 second')
                continue
            if not self.process_scan(msg):
                return
            self.pending_scans.popleft()

    def process_scan(self, msg):
        try:

            # Find LiDAR pose in map frame
            transform = self.tf_buffer.lookup_transform(
                self.map_msg.header.frame_id,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp)
            )

            robot_x = transform.transform.translation.x
            robot_y = transform.transform.translation.y

            q = transform.transform.rotation

            # Quaternion -> yaw
            robot_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )

            start_row, start_col = self.world_to_grid(
                robot_x,
                robot_y
            )

            # IMPORTANT:
            # Use a set so the same cell counts at most
            # ONCE during this scan.
            free_cells_this_scan = set()
            occupied_cells_this_scan = set()


            # ==================================================
            # PROCESS ALL LiDAR BEAMS
            # ==================================================
            for beam_index, measured_range in enumerate(msg.ranges):

                # Missing returns are not evidence that an obstacle is gone.
                # Only use finite hits within the sensor's valid range.
                if not math.isfinite(measured_range):
                    continue

                beam_range = measured_range
                if not msg.range_min <= beam_range <= msg.range_max:
                    continue


                # Beam angle relative to LiDAR
                beam_angle = (
                    msg.angle_min
                    + beam_index * msg.angle_increment
                )

                # Beam angle in map frame
                world_angle = robot_yaw + beam_angle


                # Calculate endpoint
                end_x = (
                    robot_x
                    + beam_range * math.cos(world_angle)
                )

                end_y = (
                    robot_y
                    + beam_range * math.sin(world_angle)
                )

                end_row, end_col = self.world_to_grid(
                    end_x,
                    end_y
                )


                occupied_cells_this_scan.update(self.occupied_near_hit(end_x, end_y))

                # Trace ray through map cells
                ray_cells = self.trace_grid_line(
                    start_row,
                    start_col,
                    end_row,
                    end_col
                )


                # ----------------------------------------------
                # Decide which cells are FREE evidence
                # ----------------------------------------------

                # Keep a two-cell buffer before the finite obstacle hit.
                free_ray_cells = ray_cells[:-2] if len(ray_cells) > 2 else []


                # ----------------------------------------------
                # Look for OLD occupied cells crossed by
                # CURRENT free-space beam
                # ----------------------------------------------
                for row, col in free_ray_cells:

                    baseline_value = self.get_cell_value(
                        row,
                        col
                    )

                    # Baseline says occupied
                    if (
                        baseline_value is not None
                        and baseline_value >= 50
                    ):
                        free_cells_this_scan.add(
                            (row, col)
                        )


            # ==================================================
            # UPDATE EVIDENCE
            # ==================================================

            free_cells_this_scan -= occupied_cells_this_scan
            newly_confirmed, revoked = self.update_evidence(
                free_cells_this_scan, occupied_cells_this_scan)
            if revoked:
                self.get_logger().info(f'Retracted stale cells: {len(revoked)}')

            # --------------------------------------------------
            # Print summary
            # --------------------------------------------------
            self.get_logger().info(
                f'Free evidence this scan: '
                f'{len(free_cells_this_scan)} cells | '
                f'confirmed stale total: '
                f'{len(self.confirmed_stale)}'
            )


            # Print newly confirmed stale cells
            if newly_confirmed:

                self.get_logger().warning(
                    f'CONFIRMED STALE CELLS: '
                    f'{newly_confirmed}'
                )


            return True

        except TransformException:
            # Keep the scan queued until its timestamp is available.
            return False


def main(args=None):

    rclpy.init(args=args)

    node = ChangeDetector()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

Recording prepared at: 2026-09-07T17:47:15+07:00
ROS_DOMAIN_ID: 41

Discovered nodes:
[37;1m2026-09-07 17:47:18.684 [31;1m[[37;1mXMLPARSER[31;1m Error] [37mrealpath failed No such file or directory[34;1m -> Function [36mloadDefaultXMLFile[m
/bt_navigator
/bt_navigator_navigate_through_poses_rclcpp_node
/bt_navigator_navigate_to_pose_rclcpp_node
/controller_server
/global_costmap/global_costmap
/local_costmap/local_costmap
/planner_server
/smoother_server
/transform_listener_impl_55b6fe884410
/transform_listener_impl_595ddc07afe0
/transform_listener_impl_59c9f898aee0
/waypoint_follower

Parameters: /controller_server
[37;1m2026-09-07 17:47:21.400 [31;1m[[37;1mXMLPARSER[31;1m Error] [37mrealpath failed No such file or directory[34;1m -> Function [36mloadDefaultXMLFile[m

Parameters: /global_costmap/global_costmap
[37;1m2026-09-07 17:47:30.097 [31;1m[[37;1mXMLPARSER[31;1m Error] [37mrealpath failed No such file or directory[34;1m -> Function [36mloadDefaultXMLFile[m
!rclpy.ok()

Parameters: /local_costmap/local_costmap
[37;1m2026-09-07 17:47:41.968 [31;1m[[37;1mXMLPARSER[31;1m Error] [37mrealpath failed No such file or directory[34;1m -> Function [36mloadDefaultXMLFile[m
failed to initialize wait set: the given context is not valid, either rcl_init() was not called or rcl_shutdown() was called., at ./src/rcl/wait.c:130

Parameters: /planner_server
[37;1m2026-09-07 17:47:50.411 [31;1m[[37;1mXMLPARSER[31;1m Error] [37mrealpath failed No such file or directory[34;1m -> Function [36mloadDefaultXMLFile[m
/planner_server:
  ros__parameters:
    /bond_disable_heartbeat_timeout: true
    GridBased:
      allow_unknown: true
      cost_travel_multiplier: 3.5
      downsample_costmap: false
      downsampling_factor: 1
      max_iterations: 100000
      max_on_approach_iterations: 1000
      max_planning_time: 2.0
      plugin: nav2_smac_planner/SmacPlanner2D
      smoother:
        do_refinement: true
        max_iterations: 1000
        tolerance: 1.0e-10
        w_data: 0.2
        w_smooth: 0.3
      tolerance: 0.25
      use_final_approach_orientation: false
    expected_planner_frequency: 20.0
    planner_plugins:
    - GridBased
    qos_overrides:
      /clock:
        subscription:
          depth: 1
          durability: volatile
          history: keep_last
          reliability: best_effort
    use_sim_time: true


SOURCE SNAPSHOT: src/tb3_auto_mapping/config/nav2_change_test.yaml
# Test-world Nav2: static map comes from the change detector.
amcl:
  ros__parameters:
    use_sim_time: False
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    alpha5: 0.2
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 100.0
    laser_min_range: -1.0
    laser_model_type: "likelihood_field"
    max_beams: 60
    max_particles: 2000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.05
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 0.5
    sigma_hit: 0.2
    tf_broadcast: true
    transform_tolerance: 1.0
    update_min_a: 0.2
    update_min_d: 0.25
    z_hit: 0.5
    z_max: 0.05
    z_rand: 0.5
    z_short: 0.05
    scan_topic: scan

amcl_map_client:
  ros__parameters:
    use_sim_time: False

amcl_rclcpp_node:
  ros__parameters:
    use_sim_time: False

bt_navigator:
  ros__parameters:
    use_sim_time: False
    global_frame: map
    robot_base_frame: base_link
    odom_topic: /odom
    default_bt_xml_filename: "tb3_navigate_recovery.xml"
    default_nav_to_pose_bt_xml: "tb3_navigate_recovery.xml"
    bt_loop_duration: 10
    default_server_timeout: 1000
    enable_groot_monitoring: True
    groot_zmq_publisher_port: 1666
    groot_zmq_server_port: 1667
    plugin_lib_names:
    - nav2_compute_path_to_pose_action_bt_node
    - nav2_compute_path_through_poses_action_bt_node
    - nav2_follow_path_action_bt_node
    - nav2_back_up_action_bt_node
    - nav2_spin_action_bt_node
    - nav2_wait_action_bt_node
    - nav2_clear_costmap_service_bt_node
    - nav2_is_stuck_condition_bt_node
    - nav2_goal_reached_condition_bt_node
    - nav2_goal_updated_condition_bt_node
    - nav2_initial_pose_received_condition_bt_node
    - nav2_reinitialize_global_localization_service_bt_node
    - nav2_rate_controller_bt_node
    - nav2_distance_controller_bt_node
    - nav2_speed_controller_bt_node
    - nav2_truncate_path_action_bt_node
    - nav2_goal_updater_node_bt_node
    - nav2_recovery_node_bt_node
    - nav2_pipeline_sequence_bt_node
    - nav2_round_robin_node_bt_node
    - nav2_transform_available_condition_bt_node
    - nav2_time_expired_condition_bt_node
    - nav2_distance_traveled_condition_bt_node
    - nav2_single_trigger_bt_node
    - nav2_is_battery_low_condition_bt_node
    - nav2_navigate_through_poses_action_bt_node
    - nav2_navigate_to_pose_action_bt_node
    - nav2_remove_passed_goals_action_bt_node
    - nav2_planner_selector_bt_node
    - nav2_controller_selector_bt_node
    - nav2_goal_checker_selector_bt_node

bt_navigator_rclcpp_node:
  ros__parameters:
    use_sim_time: False

controller_server:
  ros__parameters:
    use_sim_time: False
    controller_frequency: 10.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.3
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    controller_plugins: ["FollowPath"]

    # Progress checker parameters
    # Gazebo Day 4 measurement:
    # 0.5 m / 10 s aborted short frontier goals.
    # 0.10 m / 20 s completed the three-goal navigation test.
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.10
      movement_time_allowance: 20.0

    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 1.0
    # Regulated Pure Pursuit parameters
    # Corner test: replace DWB because it produced prolonged
    # near-zero angular commands at the 90-degree turn.
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"

      desired_linear_vel: 0.18

      lookahead_dist: 0.35
      # Humble RPP: keep minimum lookahead above xy_goal_tolerance (0.25 m)
      # to avoid triggering final-heading rotation before reaching the goal.
      min_lookahead_dist: 0.35
      max_lookahead_dist: 0.45
      lookahead_time: 1.5
      use_velocity_scaled_lookahead_dist: true
      use_interpolation: true

      rotate_to_heading_angular_vel: 0.80
      use_rotate_to_heading: true
      allow_reversing: false
      rotate_to_heading_min_angle: 0.45
      max_angular_accel: 3.0

      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.60

      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 0.50

      use_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.35
      regulated_linear_scaling_min_speed: 0.05

      # Slow the approach to obstacles instead of entering corners at cruise speed.
      # Match the local costmap's 0.30 m inflation radius and scaling factor.
      use_cost_regulated_linear_velocity_scaling: true
      cost_scaling_dist: 0.30
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 5.0

      transform_tolerance: 0.20
      max_robot_pose_search_dist: 3.0

controller_server_rclcpp_node:
  ros__parameters:
    use_sim_time: False

local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: False
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.1
      plugins: ["obstacle_layer", "inflation_layer"]
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        inflation_radius: 0.30
        cost_scaling_factor: 5.0
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          inf_is_valid: true
      static_layer:
        map_topic: /adaptive_map
        first_map_only: False
        map_subscribe_transient_local: True
      always_send_full_costmap: True
  local_costmap_client:
    ros__parameters:
      use_sim_time: False
  local_costmap_rclcpp_node:
    ros__parameters:
      use_sim_time: False

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: True
      robot_radius: 0.1
      resolution: 0.05
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          inf_is_valid: true
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /adaptive_map
        first_map_only: False
        map_subscribe_transient_local: True
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 5.0
        # Extend the planner's cost gradient so it can prefer wider corner approaches.
        inflation_radius: 0.45
      always_send_full_costmap: True
  global_costmap_client:
    ros__parameters:
      use_sim_time: False
  global_costmap_rclcpp_node:
    ros__parameters:
      use_sim_time: False

map_server:
  ros__parameters:
    use_sim_time: False
    yaml_filename: "map.yaml"

map_saver:
  ros__parameters:
    use_sim_time: False
    save_map_timeout: 5.0
    free_thresh_default: 0.25
    occupied_thresh_default: 0.65
    map_subscribe_transient_local: True

planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    use_sim_time: False
    planner_plugins: ["GridBased"]
    GridBased:
      # 2D A* with smoothing; RPP rotates toward the path before driving.
      plugin: "nav2_smac_planner/SmacPlanner2D"
      allow_unknown: true
      tolerance: 0.25
      downsample_costmap: false
      downsampling_factor: 1
      max_iterations: 100000
      max_on_approach_iterations: 1000
      max_planning_time: 2.0
      cost_travel_multiplier: 3.5
      use_final_approach_orientation: false
      smoother:
        max_iterations: 1000
        w_smooth: 0.3
        w_data: 0.2
        tolerance: 1.0e-10


planner_server_rclcpp_node:
  ros__parameters:
    use_sim_time: False

behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0

    behavior_plugins: ["spin", "backup", "wait"]

    spin:
      plugin: "nav2_behaviors/Spin"

    backup:
      plugin: "nav2_behaviors/BackUp"

    wait:
      plugin: "nav2_behaviors/Wait"

    global_frame: odom
    robot_base_frame: base_link
    transform_timeout: 0.1
    use_sim_time: true

    simulate_ahead_time: 1.0
    max_rotational_vel: 1.0
    min_rotational_vel: 0.4
    rotational_acc_lim: 3.2

robot_state_publisher:
  ros__parameters:
    use_sim_time: False

waypoint_follower:
  ros__parameters:
    loop_rate: 2000
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200

velocity_smoother:
  ros__parameters:
    use_sim_time: true
    smoothing_frequency: 20.0
    scale_velocities: false
    feedback: "OPEN_LOOP"

    max_velocity: [0.22, 0.0, 1.50]
    min_velocity: [-0.22, 0.0, -1.50]

    max_accel: [2.00, 0.0, 3.00]
    max_decel: [-2.00, 0.0, -3.00]

    odom_topic: "odom"
    odom_duration: 0.1
    deadband_velocity: [0.0, 0.0, 0.0]
    velocity_timeout: 1.0

SOURCE SNAPSHOT: src/tb3_auto_mapping/launch/change_test.launch.py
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
            'world': os.path.join(project, 'worlds', 'change_test.world'),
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
                    project, 'config', 'slam_toolbox_sim.yaml'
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
                'params_file': os.path.join(project, 'config', 'nav2_change_test.yaml'),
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
                 arguments=['-d', os.path.join(project, 'rviz', 'tb3_sim.rviz')],
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('rviz'))),
        ]),
        # Detector starts automatically and tracks subsequent raw map updates.
    ])

SOURCE SNAPSHOT: src/tb3_auto_mapping/behavior_trees/tb3_navigate_recovery_tuned.xml
<?xml version='1.0' encoding='utf-8'?>
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="3" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <RateController hz="0.5">
          <RecoveryNode number_of_retries="1" name="ComputePathToPose">
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased" />
            <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap" />
          </RecoveryNode>
        </RateController>
        <RecoveryNode number_of_retries="1" name="FollowPath">
          <FollowPath path="{path}" controller_id="FollowPath" />
          <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap" />
        </RecoveryNode>
      </PipelineSequence>
      <ReactiveFallback name="RecoveryFallback">
        <GoalUpdated />
        <RoundRobin name="RecoveryActions">
          <Sequence name="ClearingActions">
            <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap" />
            <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap" />
          </Sequence>
          <BackUp backup_dist="0.10" backup_speed="0.03" />
          <Wait wait_duration="2" />
          <Spin spin_dist="0.785" />
        </RoundRobin>
      </ReactiveFallback>
    </RecoveryNode>
  </BehaviorTree>
</root>
SOURCE SNAPSHOT: src/tb3_auto_mapping/worlds/change_test.world
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>
    <scene><shadows>false</shadows></scene>
    <gui fullscreen="0"><camera name="user_camera"><pose>0 -6 7 0 0.85 1.57</pose></camera></gui>
    <model name="wall_north">
      <static>true</static>
      <pose>0 2 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>5.2 0.15 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>5.2 0.15 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_south">
      <static>true</static>
      <pose>0 -2 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>5.2 0.15 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>5.2 0.15 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_east">
      <static>true</static>
      <pose>2.5 0 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.15 4 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.15 4 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="wall_west">
      <static>true</static>
      <pose>-2.5 0 0.5 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.15 4 1</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.15 4 1</size></box></geometry>
          <material><ambient>.65 .65 .65 1</ambient><diffuse>.65 .65 .65 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="reference_block">
      <static>true</static>
      <pose>-1 1.3 0.4 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.5 0.5 0.8</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.5 0.5 0.8</size></box></geometry>
          <material><ambient>.1 .3 .8 1</ambient><diffuse>.1 .3 .8 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="removable_box">
      <static>true</static>
      <pose>1 0 0.4 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>0.6 0.8 0.8</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>0.6 0.8 0.8</size></box></geometry>
          <material><ambient>1 .35 .05 1</ambient><diffuse>1 .35 .05 1</diffuse></material>
        </visual>
      </link>
    </model>
  </world>
</sdf>

SOURCE SNAPSHOT: src/tb3_change_map/tb3_change_map/change_detector.py
import math
import time
from collections import deque
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException


# Number of separate observations needed
# before we call an old occupied cell "confirmed stale"
FREE_CONFIRM_THRESHOLD = 5

# Process every scan; retain five confirmations and the hit veto.
PROCESS_EVERY_N_SCANS = 1


class ChangeDetector(Node):

    def __init__(self):
        super().__init__('change_detector')

        self.edge_tolerance = float(self.declare_parameter(
            "edge_tolerance_m", 0.10).value)
        if not math.isfinite(self.edge_tolerance) or self.edge_tolerance < 0:
            raise ValueError("edge_tolerance_m must be finite and nonnegative")

        self.process_every_n_scans = int(self.declare_parameter(
            "process_every_n_scans", PROCESS_EVERY_N_SCANS).value)
        if self.process_every_n_scans < 1:
            raise ValueError("process_every_n_scans must be at least 1")

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.adaptive_map_pub = self.create_publisher(
            OccupancyGrid, "/adaptive_map", map_qos)

        # Receive SLAM occupancy map
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Receive LiDAR scans
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # TF lets us convert base_scan -> map
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Latest raw SLAM map; never modify the incoming message
        self.map_msg = None

        # Count incoming scans
        self.scan_count = 0
        self.pending_scans = deque(maxlen=10)
        self.tf_retry_timer = self.create_timer(0.02, self.retry_pending_scans)

        # Dictionary:
        # (row, col) -> bounded removal score, reduced by nearby hits
        self.free_evidence = {}

        # Cells that already passed threshold T
        self.confirmed_stale = set()

        # Repeat the overlay so RViz can be opened at any time.
        self.stale_marker_pub = self.create_publisher(
            Marker, '/stale_cells', 10
        )
        self.marker_timer = self.create_timer(1.0, self.publish_stale_cells)
        self.adaptive_timer = self.create_timer(0.2, self.publish_adaptive_map)

        self.get_logger().info(
            f'Change Detector started: scan-time TF, '
            f'edge tolerance={self.edge_tolerance:.2f} m, reversible evidence, queued TF, '
            f'processing every {self.process_every_n_scans} scan(s)'
        )


    # --------------------------------------------------
    # Show flagged cells as red squares above the map.
    # This is a visual overlay; it does not change navigation.
    # --------------------------------------------------
    def publish_stale_cells(self):
        marker = Marker()
        marker.header.frame_id = (
            self.map_msg.header.frame_id if self.map_msg is not None else 'map'
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'confirmed_stale'
        marker.id = 0
        marker.type = Marker.CUBE_LIST

        if self.map_msg is None or not self.confirmed_stale:
            marker.action = Marker.DELETE
        else:
            marker.action = Marker.ADD
            marker.pose = deepcopy(self.map_msg.info.origin)
            marker.pose.position.z += 0.03
            resolution = self.map_msg.info.resolution
            marker.scale.x = resolution
            marker.scale.y = resolution
            marker.scale.z = 0.02
            marker.color.r = 1.0
            marker.color.a = 0.9
            # Cell centres are relative to the map origin pose.
            marker.points = [
                Point(x=(col + 0.5) * resolution,
                      y=(row + 0.5) * resolution, z=0.0)
                for row, col in sorted(self.confirmed_stale)
            ]

        self.stale_marker_pub.publish(marker)


    # --------------------------------------------------
    # Follow raw SLAM updates, preserving evidence only on the same grid.
    # --------------------------------------------------
    def map_callback(self, msg):
        if (msg.info.resolution <= 0 or msg.info.width <= 0 or
                msg.info.height <= 0 or
                len(msg.data) != msg.info.width * msg.info.height):
            self.get_logger().warning('Ignoring invalid occupancy grid')
            return
        old = self.map_msg
        same_grid = (old is not None and
                     old.header.frame_id == msg.header.frame_id and
                     old.info.width == msg.info.width and
                     old.info.height == msg.info.height and
                     old.info.resolution == msg.info.resolution and
                     old.info.origin == msg.info.origin)
        if not same_grid:
            # Old row/column indices must never clear a resized/shifted map.
            self.free_evidence.clear()
            self.confirmed_stale.clear()
            self.pending_scans.clear()
            self.get_logger().info('SLAM grid initialized/changed; detection evidence reset')
        else:
            # Retire overrides once SLAM itself no longer marks the cell occupied.
            for cell in list(self.free_evidence):
                row, col = cell
                if msg.data[row * msg.info.width + col] < 50:
                    self.free_evidence.pop(cell, None)
                    self.confirmed_stale.discard(cell)
        self.map_msg = msg
        self.publish_adaptive_map()

    def make_adaptive_map(self):
        if self.map_msg is None:
            return None
        result = deepcopy(self.map_msg)
        for row, col in self.confirmed_stale:
            if self.inside_map(row, col):
                index = row * result.info.width + col
                if result.data[index] >= 50:
                    result.data[index] = 0
        return result

    def publish_adaptive_map(self):
        result = self.make_adaptive_map()
        if result is not None:
            result.header.stamp = self.get_clock().now().to_msg()
            self.adaptive_map_pub.publish(result)


    # --------------------------------------------------
    # World coordinates -> map grid
    # --------------------------------------------------
    def world_to_grid(self, x, y):

        resolution = self.map_msg.info.resolution

        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y

        q = self.map_msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin_x, y - origin_y
        col = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / resolution)
        row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / resolution)

        return row, col


    # --------------------------------------------------
    # Check whether cell is inside baseline map
    # --------------------------------------------------
    def inside_map(self, row, col):

        return (
            0 <= row < self.map_msg.info.height
            and
            0 <= col < self.map_msg.info.width
        )


    # --------------------------------------------------
    # Read occupancy value
    # --------------------------------------------------
    def get_cell_value(self, row, col):

        if not self.inside_map(row, col):
            return None

        width = self.map_msg.info.width

        index = row * width + col

        return self.map_msg.data[index]


    # --------------------------------------------------
    # Bresenham line algorithm
    #
    # Returns every grid cell crossed by one LiDAR beam
    # --------------------------------------------------
    def trace_grid_line(
        self,
        start_row,
        start_col,
        end_row,
        end_col
    ):

        cells = []

        x0 = start_col
        y0 = start_row

        x1 = end_col
        y1 = end_row

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)

        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        error = dx - dy

        while True:

            cells.append((y0, x0))

            if x0 == x1 and y0 == y1:
                break

            e2 = 2 * error

            if e2 > -dy:
                error -= dy
                x0 += sx

            if e2 < dx:
                error += dx
                y0 += sy

        return cells


    def occupied_near_hit(self, x, y):
        """Baseline cells within the tolerance of a hit (including cell extent)."""
        row, col = self.world_to_grid(x, y)
        resolution = self.map_msg.info.resolution
        radius = math.ceil(self.edge_tolerance / resolution)
        origin = self.map_msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - origin.position.x, y - origin.position.y
        gx = math.cos(yaw) * dx + math.sin(yaw) * dy
        gy = -math.sin(yaw) * dx + math.cos(yaw) * dy
        cells = set()
        for r in range(max(0, row-radius), min(self.map_msg.info.height, row+radius+1)):
            for c in range(max(0, col-radius), min(self.map_msg.info.width, col+radius+1)):
                if self.get_cell_value(r, c) < 50:
                    continue
                # Distance from hit to cell rectangle, in metres.
                ex = max(c*resolution-gx, 0.0, gx-(c+1)*resolution)
                ey = max(r*resolution-gy, 0.0, gy-(r+1)*resolution)
                if math.hypot(ex, ey) <= self.edge_tolerance:
                    cells.add((r, c))
        return cells

    def update_evidence(self, free_cells, occupied_cells):
        """Hits take precedence over free rays within the same scan."""
        before = set(self.confirmed_stale)
        for cell in free_cells | occupied_cells:
            old = self.free_evidence.get(cell, 0)
            score = (max(0, old - 2) if cell in occupied_cells
                     else min(FREE_CONFIRM_THRESHOLD, old + 1))
            if score:
                self.free_evidence[cell] = score
            else:
                self.free_evidence.pop(cell, None)
            if cell in occupied_cells:
                # A fresh hit invalidates the clearing flag immediately.
                self.confirmed_stale.discard(cell)
            elif score >= FREE_CONFIRM_THRESHOLD:
                self.confirmed_stale.add(cell)
        # Unobserved cells are unchanged: occlusion is not free evidence.
        return self.confirmed_stale - before, before - self.confirmed_stale

    # --------------------------------------------------
    # Process LiDAR
    # --------------------------------------------------
    def scan_callback(self, msg):

        if self.map_msg is None:
            return

        self.scan_count += 1

        # Don't process every scan
        if self.scan_count % self.process_every_n_scans != 0:
            return

        self.pending_scans.append((msg, time.monotonic()))
        self.retry_pending_scans()

    def retry_pending_scans(self):
        # Never block the executor: TF subscriptions must remain able to run.
        while self.pending_scans:
            msg, queued_at = self.pending_scans[0]
            if time.monotonic() - queued_at > 1.0:
                self.pending_scans.popleft()
                self.get_logger().warning('Dropped scan: matching TF unavailable after 1 second')
                continue
            if not self.process_scan(msg):
                return
            self.pending_scans.popleft()

    def process_scan(self, msg):
        try:

            # Find LiDAR pose in map frame
            transform = self.tf_buffer.lookup_transform(
                self.map_msg.header.frame_id,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp)
            )

            robot_x = transform.transform.translation.x
            robot_y = transform.transform.translation.y

            q = transform.transform.rotation

            # Quaternion -> yaw
            robot_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )

            start_row, start_col = self.world_to_grid(
                robot_x,
                robot_y
            )

            # IMPORTANT:
            # Use a set so the same cell counts at most
            # ONCE during this scan.
            free_cells_this_scan = set()
            occupied_cells_this_scan = set()


            # ==================================================
            # PROCESS ALL LiDAR BEAMS
            # ==================================================
            for beam_index, measured_range in enumerate(msg.ranges):

                # Missing returns are not evidence that an obstacle is gone.
                # Only use finite hits within the sensor's valid range.
                if not math.isfinite(measured_range):
                    continue

                beam_range = measured_range
                if not msg.range_min <= beam_range <= msg.range_max:
                    continue


                # Beam angle relative to LiDAR
                beam_angle = (
                    msg.angle_min
                    + beam_index * msg.angle_increment
                )

                # Beam angle in map frame
                world_angle = robot_yaw + beam_angle


                # Calculate endpoint
                end_x = (
                    robot_x
                    + beam_range * math.cos(world_angle)
                )

                end_y = (
                    robot_y
                    + beam_range * math.sin(world_angle)
                )

                end_row, end_col = self.world_to_grid(
                    end_x,
                    end_y
                )


                occupied_cells_this_scan.update(self.occupied_near_hit(end_x, end_y))

                # Trace ray through map cells
                ray_cells = self.trace_grid_line(
                    start_row,
                    start_col,
                    end_row,
                    end_col
                )


                # ----------------------------------------------
                # Decide which cells are FREE evidence
                # ----------------------------------------------

                # Keep a two-cell buffer before the finite obstacle hit.
                free_ray_cells = ray_cells[:-2] if len(ray_cells) > 2 else []


                # ----------------------------------------------
                # Look for OLD occupied cells crossed by
                # CURRENT free-space beam
                # ----------------------------------------------
                for row, col in free_ray_cells:

                    baseline_value = self.get_cell_value(
                        row,
                        col
                    )

                    # Baseline says occupied
                    if (
                        baseline_value is not None
                        and baseline_value >= 50
                    ):
                        free_cells_this_scan.add(
                            (row, col)
                        )


            # ==================================================
            # UPDATE EVIDENCE
            # ==================================================

            free_cells_this_scan -= occupied_cells_this_scan
            newly_confirmed, revoked = self.update_evidence(
                free_cells_this_scan, occupied_cells_this_scan)
            if revoked:
                self.get_logger().info(f'Retracted stale cells: {len(revoked)}')

            # --------------------------------------------------
            # Print summary
            # --------------------------------------------------
            self.get_logger().info(
                f'Free evidence this scan: '
                f'{len(free_cells_this_scan)} cells | '
                f'confirmed stale total: '
                f'{len(self.confirmed_stale)}'
            )


            # Print newly confirmed stale cells
            if newly_confirmed:

                self.get_logger().warning(
                    f'CONFIRMED STALE CELLS: '
                    f'{newly_confirmed}'
                )


            return True

        except TransformException:
            # Keep the scan queued until its timestamp is available.
            return False


def main(args=None):

    rclpy.init(args=args)

    node = ChangeDetector()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
