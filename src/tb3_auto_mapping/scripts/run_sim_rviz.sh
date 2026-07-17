#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/sim_env.sh"

PACKAGE_SHARE="$(
    ros2 pkg prefix tb3_auto_mapping
)/share/tb3_auto_mapping"

exec rviz2 \
    -d "$PACKAGE_SHARE/rviz/tb3_sim.rviz" \
    --ros-args -p use_sim_time:=true
