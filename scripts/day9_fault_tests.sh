#!/usr/bin/env bash
set -eo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-41}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"

scenario="${1:-}"
case "$scenario" in
  low_battery|mission_stop)
    ros2 run tb3_mission fault_injector "$scenario"
    ;;
  command_loss)
    echo "COMMAND LOSS TEST:"
    echo "Stop the upstream command publisher only."
    echo "PASS requires cmd_vel_safety_filter to publish zero after 1.0 s."
    ;;
  *)
    echo "Usage: $0 {low_battery|mission_stop|command_loss}"
    exit 2
    ;;
esac
