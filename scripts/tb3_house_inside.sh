#!/usr/bin/env bash
set -eo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"

source /opt/ros/humble/setup.bash
source install/setup.bash

# ROS setup scripts may inspect variables that do not exist yet.
# Enable nounset only after the environment has been sourced.
set -u

export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"

SPAWN_X="-6.227123"
SPAWN_Y="-2.846369"
SPAWN_YAW="0.000006"

if pgrep -x gzserver >/dev/null 2>&1
then
  echo "FAIL: gzserver is already running."
  echo "Close the existing simulation before running tb3_house_inside."
  exit 1
fi

echo "===== TB3 HOUSE INSIDE ====="
echo "world=checkpoint_house.world"
echo "spawn_x=$SPAWN_X"
echo "spawn_y=$SPAWN_Y"
echo "spawn_yaw_rad=$SPAWN_YAW"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo

# The launch file currently accepts x/y. The measured yaw is nearly zero,
# so TurtleBot3's default spawn orientation is already the desired heading.
exec ros2 launch tb3_auto_mapping \
  burger_house_inside_test.launch.py \
  use_sim_time:=true \
  x_pose:="$SPAWN_X" \
  y_pose:="$SPAWN_Y"
