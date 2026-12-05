# Two-robot small-world test

Verified: package build succeeded; 15 configuration/traffic/detector tests passed.
In a headless Gazebo run, both robots spawned and both lifecycle stacks activated.
Two queued short goals both returned SUCCEEDED, in robot1 then robot2 order.
A command-topic probe observed no simultaneous nonzero robot commands during that
test. GUI appearance and complex congestion have not been validated by that check.

## What runs

One Gazebo world, two Burger models, one RViz, separate Smac2D/RPP + AMCL +
collision-monitor stacks. Robot names and poses come from config/fleet.yaml.
The existing single-robot launch is unchanged.

This fleet launch uses ROS domain **42** and Gazebo port **11346**. The earlier
single-robot test used domain 41. Stop the old simulation first to save laptop CPU.

The reference /map is rasterized from change_test.world at startup. It is fixed;
this launch does NOT run SLAM. Each robot localizes against that same reference
using AMCL, with its configured spawn pose as the initial pose. One change detector
reads both /robot1/scan and /robot2/scan and publishes /adaptive_map. Both local and
global costmaps use that adaptive map plus their own live obstacle observations.
Added obstacles are handled by live obstacle layers; persistent addition mapping
and robust localization after large layout changes are not implemented here.

Traffic version 1 treats the whole small room as one exclusive zone: both robots
are present and sensing, but only one navigation mission moves at a time. Requests
for the other robot queue. This is not concurrent corridor-reservation planning.
Waiting robots remain physical obstacles; do not set goals on their parking spots.

## Files to open in VS Code

```bash
cd ~/tb3_auto_mapping_ws
code src/tb3_auto_mapping/launch/two_robot_test.launch.py \
     src/tb3_auto_mapping/config/fleet.yaml \
     src/tb3_auto_mapping/tb3_auto_mapping/fleet_traffic.py
```

- launch/two_robot_test.launch.py: world, robot spawning, Nav2, AMCL and RViz.
- config/fleet.yaml: names, spawn poses, traffic timeouts.
- tb3_auto_mapping/fleet_config.py: per-robot model/parameter generation.
- tb3_auto_mapping/fleet_traffic.py: FIFO goal queue, ownership and velocity gate.
- ../tb3_change_map/tb3_change_map/change_detector.py: scan_topics parameter added;
  default remains ['/scan'], preserving the single-robot setup.

One installed Burger template supplies both models. Generated SDF/YAML/map/RViz
files live in a temporary directory and are removed on normal launch shutdown.

## Start

```bash
cd ~/tb3_auto_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch tb3_auto_mapping two_robot_test.launch.py
```

If rebuilding after Python entry-point/package changes:
```bash
colcon build --symlink-install --packages-select tb3_auto_mapping tb3_change_map
source install/setup.bash
```

Wait for BOTH robot1 and robot2 lifecycle managers to say 'Managed nodes are active'.
Gazebo should contain robot1 at (-1.5,-1.25) and robot2 at (1.5,-1.25).
RViz displays both robots, scans, paths and the adaptive map in the shared map frame.
For less load use `gui:=false` to hide Gazebo, or `rviz:=false` to hide RViz.

## Test queued navigation

In every additional terminal:
```bash
source /opt/ros/humble/setup.bash
source ~/tb3_auto_mapping_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
```

Send these two short goals, one after the other:
```bash
ros2 topic pub --once /robot1/goal_request geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: -0.8, y: -1.25}, orientation: {w: 1.0}}}'
ros2 topic pub --once /robot2/goal_request geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.8, y: -1.25}, orientation: {z: 1.0, w: 0.0}}}'
```

Robot1 should move first. Robot2 waits, then moves when robot1's action finishes
and fresh odometry confirms both robots have stopped for 0.5 seconds.

Watch ownership in a third terminal:
```bash
ros2 topic echo /traffic/status
```

RViz includes two SetGoal tools targeting /robot1/goal_request and
/robot2/goal_request. If both buttons display '2D Goal Pose', identify each through
the Tool Properties panel's Topic field. Click and drag to choose heading.
Always use goal_request for fleet navigation. Direct Nav2 goals bypass the queue
and will be blocked by the velocity gate without a reservation.

Cancel all queued/active missions:
```bash
ros2 service call /traffic/cancel_all std_srvs/srv/Trigger '{}'
```

## Test map adaptation

After queue behavior works, remove one existing block in Gazebo while one robot
can see its former position, then send a goal through the cleared region. Inspect
/map and /adaptive_map separately. The reference remains unchanged; adaptive
clearing is shared by both robots. Repeat from the other robot. Keep the room walls.
This remains an experimental detector; existing wall-edge false positives have
not been solved by adding a second robot.

## Adding robot3

Add another unique name and clear spawn position to config/fleet.yaml. The launch
loop creates its model, frames, navigation, sensors and traffic client automatically.
It joins the same exclusive queue; adding robots does not enable simultaneous motion.
The map builder is intentionally limited to this small world's axis-aligned boxes.

## Traffic failure behavior

Only the owner gets nonzero collision-checked commands. Missing/stale odometry
from either robot stops the gate. Missing commands stop after 0.5 seconds.
If the traffic node exits, each downstream safety filter stops after 0.5 seconds.
Unknown action state holds the reservation instead of handing it to another robot.
Traffic ownership is not saved across process restarts; stop the whole fleet before
restarting the traffic process. Collision checking stays enabled throughout.
