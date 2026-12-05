#!/usr/bin/env bash
# Source this file in each laptop terminal used for the real TurtleBot3.
source /opt/ros/humble/setup.bash
TB3_REAL_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$TB3_REAL_WS/install/setup.bash"

export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export TURTLEBOT3_MODEL=burger
export ROBOT_IP="${ROBOT_IP:-10.80.136.41}"

if [[ ! "$ROBOT_IP" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    echo "Invalid ROBOT_IP: $ROBOT_IP" >&2
    return 2 2>/dev/null || exit 2
fi
IFS=. read -r a b c d <<< "$ROBOT_IP"
for octet in "$a" "$b" "$c" "$d"; do
    if ((octet < 0 || octet > 255)); then
        echo "Invalid ROBOT_IP: $ROBOT_IP" >&2
        return 2 2>/dev/null || exit 2
    fi
done

TB3_DDS_TEMPLATE="$TB3_REAL_WS/src/tb3_auto_mapping/config/fastdds_real_pc.xml"
TB3_DDS_PROFILE="/tmp/tb3_fastdds_${ROBOT_IP//./_}.xml"
sed "s/10\.80\.136\.41/$ROBOT_IP/g" "$TB3_DDS_TEMPLATE" > "$TB3_DDS_PROFILE"
export FASTRTPS_DEFAULT_PROFILES_FILE="$TB3_DDS_PROFILE"
unset FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER CYCLONEDDS_URI

if [[ "${TB3_RESTART_DAEMON:-0}" == "1" ]]; then
    ros2 daemon stop || true
    ros2 daemon start
fi
