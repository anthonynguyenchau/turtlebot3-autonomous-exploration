# First real Burger mapping test — domain 41

Discovery update: direct FastDDS peer discovery from the laptop to robot
10.80.136.41 succeeded, and a direct subscriber received real /scan (base_scan)
and /odom (odom) messages. Multicast test traffic did not arrive at the laptop.
The laptop could ping the robot; WSL was already mirrored with Hyper-V default
inbound Allow. The exact multicast drop location was not determined.

Use this additional environment setting in EVERY laptop ROS terminal:
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/tb3_auto_mapping_ws/src/tb3_auto_mapping/config/fastdds_real_pc.xml"
unset FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER CYCLONEDDS_URI
```
The peer profile targets domain 41 and robot IP 10.80.136.41 (participant IDs 0–31),
uses UDP, and includes local peers. Update it if the robot IP/domain changes.
Stop the ROS CLI daemon after changing middleware/profile settings. This is a
laptop-side profile; robot settings were not modified during the successful test.

The simulation's generated factory map is not a map of this room. Create a room
map first, then configure real navigation/adaptation against that map.

Read-only inspection on 2026-09-08 did not discover a /scan publisher or /cmd_vel
subscriber on domain 41. It did discover several /cmd_vel publisher endpoints and
an existing slam_toolbox. Discovery was incomplete and showed FastDDS errors;
these observations do not prove the robot itself is powered off.

Before starting, stop old laptop Gazebo/Nav2/SLAM/teleop sessions with Ctrl+C.
Keep the robot's onboard bringup. Do not run two SLAM nodes or competing velocity
controllers. This mapping-only launch neither publishes velocity nor starts Nav2.

In each laptop terminal (and matching domain/localhost settings on the robot):
```bash
source /opt/ros/humble/setup.bash
source ~/tb3_auto_mapping_ws/install/setup.bash
export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=burger
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

If the robot bringup is not running, in its SSH terminal, with its own workspace
sourced and the same environment settings:
```bash
ros2 launch turtlebot3_bringup robot.launch.py
```
Do not launch a duplicate if bringup is already running. Official reference:
https://emanual.robotis.com/docs/en/platform/turtlebot3/bringup/

Verify reception on the laptop before moving:
```bash
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic echo /odom --once --qos-reliability best_effort
ros2 topic info /cmd_vel --verbose --no-daemon
```
Expect live messages and the robot driver subscribing to /cmd_vel. If scans do
not arrive, fix the connection first; starting SLAM cannot repair missing sensors.

Mapping terminal:
```bash
ros2 launch tb3_auto_mapping real_mapping.launch.py
```
The launch uses wall time, onboard odom/base/laser TF and the real /scan topic.
It inherits the network settings; it does not switch domain or start Gazebo.

After confirming the velocity graph has no competing controllers, use your usual
manual control, or in another configured terminal:
```bash
ros2 run turtlebot3_teleop teleop_keyboard
```
Drive slowly (about 0.05m/s for the first pass), inspect room walls in RViz, and
return near the starting area. Keep a reachable stop control; teleop is manual
mapping, not the navigation collision-monitor pipeline. Stop before saving.

Save into this folder, keeping the mapping process running:
```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/tb3_auto_mapping_ws/maps/real_room/baseline \
  --ros-args -p use_sim_time:=false -p save_map_timeout:=10.0
```
This creates baseline.yaml and baseline.pgm. Do not overwrite a baseline you intend
to preserve. The physical mapping session and autonomous navigation have not yet
been tested by the assistant. Real navigation requires a separate hardware launch;
two_robot_test.launch.py remains simulation-only.

The maintained hardware procedure is `src/tb3_auto_mapping/REAL_PROJECT.md`.
The staged launch requires a valid raw map before the detector and a valid
adaptive map before Nav2. Offline tests are never physical validation.
