#!/usr/bin/env bash
set -euo pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS"

mkdir -p docs/day5_endurance scripts

cat > docs/day5_endurance/STATUS.md <<'EOF'
# Day 5 Checkpoint Status

## Completed evidence

- Exploration runtime: 601.6 seconds
- Frontier attempts: 11
- Frontier goals succeeded: 11
- Supervisor escalation: false
- Terminal state: RUNTIME_REACHED
- Collision Monitor static-obstacle test: PASS
- Custom recovery BT loaded: PASS
- BT server timeout: 1000 ms
- Recovery actions no longer overlap
- Goal cancellation: PASS

## Current gate

The functional 600-second run passed. The log-quality gate still
requires a headless diagnostic because RViz consumed about 95% CPU
and the Behavior Tree produced frequent tick-rate warnings.

## Tomorrow

Start a fresh simulation, wait for SLAM/Nav2/safety, then run:

```bash
tb3_diag120
```
EOF

cat > scripts/day5_diag_120s.sh <<'EOF'
#!/usr/bin/env bash
set -u

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS" || exit 1

source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"

if pgrep -f 'tb3_exploration/(exploration_manager|recovery_supervisor)' \
  >/dev/null 2>&1
then
  echo "FAIL: Exploration subsystem is already running."
  exit 1
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="docs/day5_endurance/diagnostic_${STAMP}"
mkdir -p "$RUN_DIR"

echo "===== DAY 5 HEADLESS DIAGNOSTIC ====="
echo "run_dir=$RUN_DIR"

pkill -INT -x rviz2 2>/dev/null || true
pkill -INT -x gzclient 2>/dev/null || true
sleep 3

if ! pgrep -x gzserver >/dev/null 2>&1
then
  echo "FAIL: gzserver is not running."
  echo "Start the simulation before running tb3_diag120."
  exit 1
fi

BT_LOG="$(
  find "$HOME/.ros/log" -type f -name 'bt_navigator_*.log' \
    -printf '%T@ %p\n' 2>/dev/null \
    | sort -nr | head -n 1 | cut -d' ' -f2-
)"
BT_LOG_SIZE=0

if [ -n "$BT_LOG" ] && [ -f "$BT_LOG" ]
then
  BT_LOG_SIZE="$(stat -c '%s' "$BT_LOG")"
fi

{
  echo "timestamp,pid,process,cpu_percent,memory_percent"
  for sample in $(seq 1 30)
  do
    timestamp="$(date --iso-8601=seconds)"
    ps -eo pid=,comm=,%cpu=,%mem=,args= \
      | grep -E \
        'slam_toolbox|controller_server|planner_server|bt_navigator|behavior_server|collision_monitor|cmd_vel_safety_filter|exploration_manager|recovery_supervisor|gzserver|rviz2|gzclient' \
      | grep -vE 'grep -E|cpu_120s' \
      | while read -r pid process cpu memory args
        do
          printf '%s,%s,%s,%s,%s\n' \
            "$timestamp" "$pid" "$process" "$cpu" "$memory"
        done
    sleep 5
  done
} > "$RUN_DIR/cpu_120s.csv" &
CPU_PID=$!

timeout --signal=INT --kill-after=15s 150s \
  ros2 launch tb3_exploration exploration.launch.py \
    use_sim_time:=true \
    run_duration_sec:=120.0 \
    target_successful_goals:=999 \
    maximum_attempts:=40 \
    max_consecutive_failures:=3 \
    no_map_growth_timeout_sec:=180.0 \
    map_growth_epsilon_m2:=0.01 \
  2>&1 | tee "$RUN_DIR/exploration_120s.log"

LAUNCH_RESULT="${PIPESTATUS[0]}"
wait "$CPU_PID"

LATEST_BT_LOG="$(
  find "$HOME/.ros/log" -type f -name 'bt_navigator_*.log' \
    -printf '%T@ %p\n' 2>/dev/null \
    | sort -nr | head -n 1 | cut -d' ' -f2-
)"

NEW_BT_LOG="$RUN_DIR/bt_new_events.log"

if [ -n "$BT_LOG" ] \
  && [ "$LATEST_BT_LOG" = "$BT_LOG" ] \
  && [ -f "$BT_LOG" ]
then
  tail -c "+$((BT_LOG_SIZE + 1))" "$BT_LOG" > "$NEW_BT_LOG"
elif [ -n "$LATEST_BT_LOG" ] && [ -f "$LATEST_BT_LOG" ]
then
  cp "$LATEST_BT_LOG" "$NEW_BT_LOG"
else
  : > "$NEW_BT_LOG"
fi

BT_TICK_WARNINGS="$(
  grep -ci 'Behavior Tree tick rate.*exceeded' \
    "$NEW_BT_LOG" 2>/dev/null || true
)"

BT_TIMEOUT_WARNINGS="$(
  grep -ciE 'timed out|timeout' "$NEW_BT_LOG" 2>/dev/null || true
)"

RUNTIME="$(
  grep -Eo 'runtime_sec=[0-9.]+' "$RUN_DIR/exploration_120s.log" \
    | tail -n 1 | cut -d= -f2
)"

TERMINAL_STATE="$(
  grep -Eo 'terminal_state=[A-Z_]+' \
    "$RUN_DIR/exploration_120s.log" \
    | tail -n 1 | cut -d= -f2
)"

{
  echo "===== DAY 5 120-SECOND RESULT ====="
  echo "run_dir=$RUN_DIR"
  echo "launch_return_code=$LAUNCH_RESULT"
  echo "runtime_sec=${RUNTIME:-NOT_FOUND}"
  echo "terminal_state=${TERMINAL_STATE:-NOT_FOUND}"
  echo "bt_tick_rate_warnings=$BT_TICK_WARNINGS"
  echo "bt_timeout_warnings=$BT_TIMEOUT_WARNINGS"
  echo "rviz_running=$(pgrep -x rviz2 >/dev/null && echo YES || echo NO)"
  echo "gzclient_running=$(pgrep -x gzclient >/dev/null && echo YES || echo NO)"
  echo "gzserver_running=$(pgrep -x gzserver >/dev/null && echo YES || echo NO)"
} | tee "$RUN_DIR/summary.txt"

echo
echo "Send this file:"
echo "$RUN_DIR/summary.txt"
EOF

chmod +x scripts/day5_diag_120s.sh

ALIAS="alias tb3_diag120='cd ~/tb3_auto_mapping_ws && ./scripts/day5_diag_120s.sh'"
touch "$HOME/.bash_aliases"
grep -Fqx "$ALIAS" "$HOME/.bash_aliases" \
  || printf '\n%s\n' "$ALIAS" >> "$HOME/.bash_aliases"

STAMP="$(date +%Y%m%d_%H%M%S)"
BUNDLE="docs/day5_checkpoint_${STAMP}.tar.gz"

tar -czf "$BUNDLE" \
  docs/day5_endurance \
  docs/perf_week1.md \
  src/tb3_auto_mapping/config/nav2_burger.yaml \
  src/tb3_auto_mapping/config/collision_monitor_burger.yaml \
  src/tb3_auto_mapping/behavior_trees \
  src/tb3_auto_mapping/launch/safe_navigation.launch.py \
  src/tb3_exploration \
  src/tb3_interfaces

echo "===== SETUP COMPLETE ====="
ls -lh \
  docs/day5_endurance/STATUS.md \
  scripts/day5_diag_120s.sh \
  "$BUNDLE"
echo
echo "Tomorrow: source ~/.bash_aliases && tb3_diag120"
