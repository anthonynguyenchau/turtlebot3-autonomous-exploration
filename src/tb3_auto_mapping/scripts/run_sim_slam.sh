#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/sim_env.sh"

exec ros2 launch tb3_auto_mapping simulation_slam.launch.py
