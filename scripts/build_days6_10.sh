#!/usr/bin/env bash
set -eo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"

source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
set -u

python3 scripts/tb3_engineering_gate.py

colcon build --symlink-install \
  --packages-select \
  tb3_interfaces \
  tb3_exploration \
  tb3_mission

set +u
source install/setup.bash
set -u

colcon test \
  --packages-select \
  tb3_exploration \
  tb3_mission \
  --event-handlers console_direct+

colcon test-result --verbose

echo "===== BUILD DAYS 6-10 COMPLETE ====="
echo "Launch after simulation/safety is ready:"
echo "ros2 launch tb3_mission mission.launch.py"
