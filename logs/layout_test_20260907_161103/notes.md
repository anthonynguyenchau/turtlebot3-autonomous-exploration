# Combined navigation and map adaptation test

User feedback before this test: after replacing/moving five or six obstacles,
unchanged walls appeared shifted or rotated and overlapped earlier wall positions.
“Bending” means duplicated/displaced wall observations, not a curved physical wall.
It is not yet established whether this was present in raw /map or only overlapping
RViz displays. A SLAM pose/alignment problem is a hypothesis, not a diagnosis.

Test objectives:
- Smac2D navigation: path changes, unnecessary turning, stops, recovery, goal results.
- Stale cells: false detections before changes, detection delay after changes,
  retraction when occupied again.
- Adaptive map: exactly which raw occupied cells become free; preservation of walls.
- Raw map: wall displacement/duplication, map geometry changes, map-to-odom jumps.

Suggested sequence (about 5 minutes total):
1. Record before moving or changing anything. Wait 20 seconds.
2. Send two navigation goals without changing the world (include a turn).
3. Mark each object change, then move/remove objects one at a time, up to five/six.
   Describe the object and its old/new location in each marker.
4. Send goals that let the robot observe the changed areas and travel through
   cleared space. Mark any oscillation, stuck motion, or wall overlap immediately.
5. If overlap appears, inspect /map and /adaptive_map separately in RViz and note
   which one contains it. Finish by stopping the recording with Ctrl+C.

Do not restart SLAM or the detector during the run unless necessary; mark any restart.
Recordings do not automatically include Gazebo GUI edits as events. Use the marker
command supplied by record_layout_test.sh so change times are captured in the bag.

Analysis pending: no new test results have been collected or evaluated yet.

Recording prepared at: 2026-09-07T16:11:03+07:00
ROS_DOMAIN_ID: 41

Discovered nodes:
/behavior_server
/bt_navigator
/bt_navigator_navigate_through_poses_rclcpp_node
/bt_navigator_navigate_to_pose_rclcpp_node
/change_detector
/cmd_vel_safety_filter
/collision_monitor
/controller_server
/gazebo
/global_costmap/global_costmap
/lifecycle_manager_navigation
/local_costmap/local_costmap
/planner_server
/smoother_server
/transform_listener_impl_56e362f294e0
/transform_listener_impl_5780ca0c86c0
/transform_listener_impl_59b0b06a1470
/transform_listener_impl_5ab354c32880
/transform_listener_impl_60edd64aeb00
/turtlebot3_diff_drive
/turtlebot3_imu
/turtlebot3_joint_state
/turtlebot3_laserscan
/velocity_smoother

Parameters: /change_detector
Node not found

Parameters: /controller_server
Node not found

Parameters: /global_costmap/global_costmap
failed to check service availability: rcl node's context is invalid, at ./src/rcl/node.c:428

Parameters: /local_costmap/local_costmap
failed to check service availability: rcl node's context is invalid, at ./src/rcl/node.c:428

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

