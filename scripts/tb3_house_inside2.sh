#!/usr/bin/env bash
set -eo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"

set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u

export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"

SPAWN_X="-6.227123"
SPAWN_Y="-2.846369"

if pgrep -x gzserver >/dev/null 2>&1; then
  echo "FAIL: gzserver is already running. Close the existing simulation first."
  exit 1
fi

echo "===== TB3 HOUSE INSIDE 2 ====="
echo "world=checkpoint_house_inside2.world"
echo "spawn_x=$SPAWN_X"
echo "spawn_y=$SPAWN_Y"

exec ros2 launch tb3_auto_mapping \
  burger_house_inside2.launch.py \
  use_sim_time:=true \
  x_pose:="$SPAWN_X" \
  y_pose:="$SPAWN_Y"
