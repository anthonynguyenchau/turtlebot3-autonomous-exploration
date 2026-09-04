#!/usr/bin/env bash
set -o pipefail

WS="$HOME/tb3_auto_mapping_ws"
cd "$WS" || exit 1

MAP_ID_RAW="${1:-map_unknown}"
MAP_ID="$(
  printf '%s' "$MAP_ID_RAW" |
  tr -cs 'A-Za-z0-9._-' '_'
)"
MAP_ID="${MAP_ID#_}"
MAP_ID="${MAP_ID%_}"

if [ -z "$MAP_ID" ]; then
  echo "FAIL: Invalid map label: $MAP_ID_RAW"
  exit 1
fi

# The basic TurtleBot3 World is completion-driven: stop after the
# configured consecutive empty-frontier checks. Larger benchmark maps
# retain the fixed 600-second observation window.
if [ "$MAP_ID" = "map_1_basic" ]; then
  RUN_DURATION_SEC="0.0"
  OUTER_TIMEOUT_SEC="660"
  EXPECTED_TERMINAL_STATE="NO_REACHABLE_FRONTIERS"
  TEST_MODE="FRONTIER_COMPLETION"
  BASIC_AUTO_COMPLETE_MODE=True
else
  RUN_DURATION_SEC="600.0"
  OUTER_TIMEOUT_SEC="660"
  EXPECTED_TERMINAL_STATE="RUNTIME_REACHED"
  TEST_MODE="FIXED_RUNTIME"
  BASIC_AUTO_COMPLETE_MODE=False
fi

source /opt/ros/humble/setup.bash
source install/setup.bash

# ROS setup scripts may inspect variables that do not exist yet.
set -u

export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"

echo "===== DAY 5 EXPLORATION DEMO 600S ====="
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
echo "MAP_ID=$MAP_ID"
echo "TEST_MODE=$TEST_MODE"
echo "RUN_DURATION_SEC=$RUN_DURATION_SEC"

if ! pgrep -x gzserver >/dev/null 2>&1; then
  echo "FAIL: gzserver is not running."
  echo "Start the complete simulation before running this script."
  exit 1
fi

if pgrep -f \
  'tb3_exploration/(exploration_manager|recovery_supervisor)' \
  >/dev/null 2>&1
then
  echo "FAIL: Exploration Manager or Recovery Supervisor is running."
  echo "Do not run two exploration subsystems at the same time."
  exit 1
fi

# Check process executables instead of using `ros2 node list`.
# In a new terminal, the ROS CLI daemon may not have discovered the graph
# yet, which can produce a false negative while the node is running normally.
declare -A REQUIRED_PROCESSES=(
  [slam_toolbox]='/slam_toolbox/'
  [controller_server]='/nav2_controller/controller_server'
  [planner_server]='/nav2_planner/planner_server'
  [behavior_server]='/nav2_behaviors/behavior_server'
  [bt_navigator]='/nav2_bt_navigator/bt_navigator'
  [velocity_smoother]='/nav2_velocity_smoother/velocity_smoother'
  [collision_monitor]='/nav2_collision_monitor/collision_monitor'
  [cmd_vel_safety_filter]='tb3_safety/cmd_vel_safety_filter'
)

for process_name in "${!REQUIRED_PROCESSES[@]}"
do
  pattern="${REQUIRED_PROCESSES[$process_name]}"

  if ! pgrep -f "$pattern" >/dev/null 2>&1
  then
    echo "FAIL: Process not found: $process_name"
    echo "pattern=$pattern"
    exit 1
  fi
done

echo "PRECHECK=ALL_REQUIRED_PROCESSES_RUNNING"

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="$WS/docs/day5_endurance/demo_600s_${MAP_ID}_${STAMP}"
mkdir -p "$RUN_DIR"

printf '%s\n' \
  "run_id=demo_600s_${MAP_ID}_${STAMP}" \
  "start_time=$(date --iso-8601=seconds)" \
  "workspace=$WS" \
  "map_id=$MAP_ID" \
  "ros_domain_id=$ROS_DOMAIN_ID" \
  "rmw_implementation=$RMW_IMPLEMENTATION" \
  "ros_localhost_only=$ROS_LOCALHOST_ONLY" \
  "gui_demo=true" \
  "performance_authoritative=false" \
  > "$RUN_DIR/run_manifest.txt"

if command -v git >/dev/null 2>&1 \
  && git -C "$WS" rev-parse --is-inside-work-tree \
  >/dev/null 2>&1
then
  git -C "$WS" rev-parse HEAD \
    > "$RUN_DIR/git_commit.txt" 2>/dev/null || true
  git -C "$WS" status --short \
    > "$RUN_DIR/git_status.txt" 2>/dev/null || true
fi

sha256sum \
  src/tb3_auto_mapping/config/nav2_burger.yaml \
  src/tb3_auto_mapping/config/collision_monitor_burger.yaml \
  src/tb3_auto_mapping/behavior_trees/tb3_navigate_recovery.xml \
  > "$RUN_DIR/config_sha256.txt" 2>/dev/null || true

printf "SKIPPED_ROS_CLI_TO_AVOID_HANG
" > "$RUN_DIR/nodes_before.txt"
printf "SKIPPED_ROS_CLI_TO_AVOID_HANG
" > "$RUN_DIR/topics_before.txt"

{
  echo "timestamp,pid,process,cpu_percent,memory_percent"
  for sample in $(seq 1 126)
  do
    timestamp="$(date --iso-8601=seconds)"
    ps -eo pid=,comm=,%cpu=,%mem=,args= \
      | grep -E \
        'slam_toolbox|controller_server|planner_server|bt_navigator|behavior_server|collision_monitor|cmd_vel_safety_filter|exploration_manager|recovery_supervisor|gzserver|gzclient|rviz2' \
      | grep -vE 'grep -E|cpu_samples' \
      | while read -r pid process cpu memory args
        do
          printf '%s,%s,%s,%s,%s\n' \
            "$timestamp" "$pid" "$process" "$cpu" "$memory"
        done
    sleep 5
  done
} > "$RUN_DIR/cpu_samples.csv" &
CPU_PID=$!
LAUNCH_PID=""
CLEANUP_DONE=0

cleanup()
{
  if [ "$CLEANUP_DONE" -eq 1 ]; then
    return
  fi
  CLEANUP_DONE=1

  if [ -n "$LAUNCH_PID" ] \
    && kill -0 "$LAUNCH_PID" 2>/dev/null
  then
    echo "Stopping exploration mission..."

    # Give Exploration Manager a brief chance to cancel its active Nav2
    # action before the ROS processes receive SIGINT. This publisher is
    # volatile, so the stop request is not retained for the next run.
    timeout 3s ros2 topic pub --once \
      /mission/stop_requested std_msgs/msg/Bool \
      "{data: true}" >/dev/null 2>&1 || true
    sleep 0.5

    # LAUNCH_PID is GNU timeout. Signal it once and let timeout forward the
    # interrupt to ros2 launch. Signalling the entire group also interrupted
    # ros2 launch directly, so its children received SIGINT twice.
    kill -INT "$LAUNCH_PID" 2>/dev/null || true

    for _ in $(seq 1 50)
    do
      if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        break
      fi
      sleep 0.1
    done

    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "Graceful shutdown timed out; terminating mission processes."
      kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || \
        kill -TERM "$LAUNCH_PID" 2>/dev/null || true

      for _ in $(seq 1 30)
      do
        if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
          break
        fi
        sleep 0.1
      done
    fi

    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
      echo "Mission processes did not terminate; forcing cleanup."
      kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || \
        kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi

    wait "$LAUNCH_PID" 2>/dev/null || true
    LAUNCH_PID=""
  fi

  if [ -n "$CPU_PID" ]; then
    # Non-interactive background shells may ignore SIGINT. TERM reliably
    # stops the sampler so cleanup can continue to the final map save.
    kill -TERM "$CPU_PID" 2>/dev/null || true
    wait "$CPU_PID" 2>/dev/null || true
    CPU_PID=""
  fi
}

interrupt()
{
  echo
  echo "INTERRUPTED: resetting exploration mission."
  cleanup
  exit 130
}

trap cleanup EXIT
trap interrupt INT TERM

echo
echo "run_dir=$RUN_DIR"
echo "Starting the 600-second run. Keep the simulation running and do not send manual Nav2 goals."
echo

LOG="$RUN_DIR/exploration_600s.log"
BASIC_TERMINAL_MONITOR_INSTALLED=True

set +e

# Always use a dedicated process group. This gives Ctrl+C one explicit
# target and prevents exploration nodes from surviving into the next run.
setsid timeout --signal=INT --kill-after=20s "${OUTER_TIMEOUT_SEC}s" \
  ros2 launch tb3_exploration exploration.launch.py \
    use_sim_time:=true \
    run_duration_sec:="$RUN_DURATION_SEC" \
    target_successful_goals:=999 \
    maximum_attempts:=100 \
    max_consecutive_failures:=3 \
    no_map_growth_timeout_sec:=180.0 \
    map_growth_epsilon_m2:=0.01 \
  > >(tee "$LOG") 2>&1 &
LAUNCH_PID=$!

if [ "$TEST_MODE" = "FRONTIER_COMPLETION" ]; then
  while kill -0 "$LAUNCH_PID" 2>/dev/null
  do
    if grep -q 'terminal_state=NO_REACHABLE_FRONTIERS' \
      "$LOG" 2>/dev/null
    then
      echo "AUTO_STOP=NO_REACHABLE_FRONTIERS"
      kill -INT "$LAUNCH_PID" 2>/dev/null || true
      break
    fi
    sleep 1
  done

  wait "$LAUNCH_PID"
  LAUNCH_RC=$?
else
  wait "$LAUNCH_PID"
  LAUNCH_RC=$?
fi
LAUNCH_PID=""
set -e

kill -TERM "$CPU_PID" 2>/dev/null || true
wait "$CPU_PID" 2>/dev/null || true
CPU_PID=""
trap - EXIT INT TERM

echo
echo "===== AUTOMATIC FINAL MAP SAVE ====="
MAP_DIR="$RUN_DIR/map"
MAP_PREFIX="$MAP_DIR/final_map"
MAP_SAVE_LOG="$RUN_DIR/map_save.log"
mkdir -p "$MAP_DIR"

set +e
timeout --signal=INT --kill-after=5s 30s   ros2 run nav2_map_server map_saver_cli     -f "$MAP_PREFIX"     --ros-args -p use_sim_time:=true   >"$MAP_SAVE_LOG" 2>&1
MAP_SAVE_RC=$?
set -e

if [ -s "${MAP_PREFIX}.pgm" ]   && [ -s "${MAP_PREFIX}.yaml" ]
then
  MAP_SAVE_RESULT="PASS"
  echo "MAP_SAVE_RESULT=PASS"
  echo "map_pgm=${MAP_PREFIX}.pgm"
  echo "map_yaml=${MAP_PREFIX}.yaml"
else
  MAP_SAVE_RESULT="FAIL"
  echo "MAP_SAVE_RESULT=FAIL"
  echo "map_save_return_code=$MAP_SAVE_RC"
  cat "$MAP_SAVE_LOG" || true
fi

LOG="$RUN_DIR/exploration_600s.log"

RUNTIME="$(
  grep -Eo 'runtime_sec=[0-9.]+' "$LOG" \
    | tail -n 1 | cut -d= -f2
)"
ATTEMPTS="$(
  grep -Eo 'attempts=[0-9]+' "$LOG" \
    | tail -n 1 | cut -d= -f2
)"
SUCCESSES="$(
  grep -Eo 'frontier_goals_succeeded=[0-9]+' "$LOG" \
    | tail -n 1 | cut -d= -f2
)"
TERMINAL="$(
  grep -Eo 'terminal_state=[A-Z_]+' "$LOG" \
    | tail -n 1 | cut -d= -f2
)"
ESCALATED="$(
  grep -Eo 'supervisor_escalated=(True|False)' "$LOG" \
    | tail -n 1 | cut -d= -f2
)"

WARNINGS="$(
  grep -ciE '\[WARN\]|\[ERROR\]' "$LOG" 2>/dev/null || true
)"
BT_TICK_WARNINGS="$(
  grep -ci 'Behavior Tree tick rate.*exceeded' \
    "$LOG" 2>/dev/null || true
)"

RESULT="REVIEW_REQUIRED"
if [ "$TEST_MODE" = "FRONTIER_COMPLETION" ]; then
  if [ "${TERMINAL:-}" = "NO_REACHABLE_FRONTIERS" ] \
    && [ "${SUCCESSES:-0}" -gt 0 ]
  then
    RESULT="FUNCTIONAL_PASS"
  fi
else
  if awk "BEGIN {exit !(${RUNTIME:-0} >= 600.0)}" \
    && [ "${TERMINAL:-}" = "RUNTIME_REACHED" ] \
    && [ "${SUCCESSES:-0}" -gt 0 ]
  then
    RESULT="FUNCTIONAL_PASS"
  fi
fi

{
  echo "===== DAY 5 EXPLORATION 600S SUMMARY ====="
  echo "run_dir=$RUN_DIR"
  echo "launch_return_code=$LAUNCH_RC"
  echo "runtime_sec=${RUNTIME:-NOT_FOUND}"
  echo "attempts=${ATTEMPTS:-NOT_FOUND}"
  echo "frontier_goals_succeeded=${SUCCESSES:-NOT_FOUND}"
  echo "terminal_state=${TERMINAL:-NOT_FOUND}"
  echo "supervisor_escalated=${ESCALATED:-NOT_FOUND}"
  echo "warn_error_in_launch_output=$WARNINGS"
  echo "bt_tick_rate_warnings_in_launch_output=$BT_TICK_WARNINGS"
  echo "result=$RESULT"
  echo "map_id=$MAP_ID"
  echo "test_mode=$TEST_MODE"
  echo "configured_runtime_sec=$RUN_DURATION_SEC"
  echo "expected_terminal_state=$EXPECTED_TERMINAL_STATE"
  echo "map_save_result=$MAP_SAVE_RESULT"
  echo "map_save_return_code=$MAP_SAVE_RC"
  echo "map_prefix=$MAP_PREFIX"
  echo "note=GUI demo; CPU data is reference only"
} | tee "$RUN_DIR/summary.txt"

printf '%s\n' \
  "end_time=$(date --iso-8601=seconds)" \
  "launch_return_code=$LAUNCH_RC" \
  "result=$RESULT" \
  >> "$RUN_DIR/run_manifest.txt"

tar -czf "${RUN_DIR}.tar.gz" \
  -C "$(dirname "$RUN_DIR")" "$(basename "$RUN_DIR")"

echo
echo "===== FILES TO KEEP ====="
echo "$RUN_DIR/summary.txt"
echo "$RUN_DIR/exploration_600s.log"
echo "${MAP_PREFIX}.pgm"
echo "${MAP_PREFIX}.yaml"
echo "$MAP_SAVE_LOG"
echo "${RUN_DIR}.tar.gz"
