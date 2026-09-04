#!/usr/bin/env bash
set -e

MODE="${1:-}"
WS="${HOME}/tb3_auto_mapping_ws"
CONFIG="${WS}/src/tb3_auto_mapping/config"
ACTIVE="${CONFIG}/nav2_burger.yaml"

case "${MODE}" in
  rpp)
    SOURCE="${CONFIG}/nav2_burger_rpp_baseline.yaml"
    ;;
  mppi)
    SOURCE="${CONFIG}/nav2_burger_mppi_test.yaml"
    ;;
  *)
    echo "Usage: tb3_controller_switch.sh rpp|mppi"
    exit 2
    ;;
esac

if pgrep -f "controller_server" >/dev/null; then
  echo "FAIL: controller_server is running."
  echo "Stop the simulation before switching controller."
  exit 1
fi

if [[ ! -f "${SOURCE}" ]]; then
  echo "FAIL: ${SOURCE} not found"
  exit 1
fi

cp "${SOURCE}" "${ACTIVE}"

cd "${WS}"
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
set -u

colcon build --symlink-install --packages-select tb3_auto_mapping

echo "===== CONTROLLER SELECTED ====="
echo "mode=${MODE}"
grep -n -A2 '^[[:space:]]*FollowPath:' "${ACTIVE}" | head -n 3
echo "Restart the simulation to apply it."
