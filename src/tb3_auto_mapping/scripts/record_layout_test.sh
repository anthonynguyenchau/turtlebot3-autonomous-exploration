#!/usr/bin/env bash
# Run with bash; no build required. One bag per test, no cameras or video.
set -e
source /opt/ros/humble/setup.bash
task_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$task_ws/install/setup.bash"
export ROS_DOMAIN_ID=41
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/fastdds_unicast.xml"
task_run="$task_ws/logs/corner_test"
mkdir -p "$task_run"

if [[ "${1:-}" == mark ]]; then
    shift
    if [[ $# -eq 0 ]]; then
        echo 'Usage: bash record_layout_test.sh mark "removed blue block at x,y"'
        exit 1
    fi
    # JSON is valid YAML; serialize text rather than interpolate it into YAML.
    task_payload="$(python3 -c 'import json,sys; print(json.dumps({"data": sys.argv[1]}))' "$*")"
    timeout 12s ros2 topic pub --once /experiment/events std_msgs/msg/String "$task_payload"
    printf '%s\t%s\n' "$(date -Is)" "$*" >> "$task_run/events.tsv"
    exit $?
fi

if [[ -e "$task_run/bag" ]]; then
    echo "A recording already exists at $task_run/bag; refusing to overwrite it."
    exit 1
fi
printf '\nRecording prepared at: %s\nROS_DOMAIN_ID: %s\n' "$(date -Is)" "$ROS_DOMAIN_ID" >> "$task_run/notes.md"

# Save actual running parameters, including namespaced nodes, before the test.
# Individual timeouts prevent unavailable nodes from hanging setup indefinitely.
task_nodes="$(timeout 8s ros2 node list --no-daemon 2>/dev/null || true)"
if [[ -z "$task_nodes" ]]; then
    echo 'No ROS nodes discovered on domain 41. Start the simulation, then retry.'
    exit 1
fi
printf '\nDiscovered nodes:\n%s\n' "$task_nodes" >> "$task_run/notes.md"
while IFS= read -r task_node; do
    case "$task_node" in
        */planner_server|*/controller_server|*/slam_toolbox|*/change_detector|*/global_costmap/global_costmap|*/local_costmap/local_costmap)
            printf '\nParameters: %s\n' "$task_node" >> "$task_run/notes.md"
            timeout 8s ros2 param dump --no-daemon --spin-time 2 "$task_node" >> "$task_run/notes.md" 2>&1 || true
            ;;
    esac
done <<< "$task_nodes"

# Keep source settings in the same folder if a runtime service is unavailable.
# These are explicitly source snapshots, not proof of the active parameters.
for task_file in \
    src/tb3_auto_mapping/config/nav2_change_test.yaml \
    src/tb3_auto_mapping/launch/change_test.launch.py \
    src/tb3_auto_mapping/behavior_trees/tb3_navigate_recovery_tuned.xml \
    src/tb3_auto_mapping/worlds/change_test.world \
    src/tb3_change_map/tb3_change_map/change_detector.py; do
    if [[ -f "$task_ws/$task_file" ]]; then
        printf '\nSOURCE SNAPSHOT: %s\n' "$task_file" >> "$task_run/notes.md"
        cat "$task_ws/$task_file" >> "$task_run/notes.md"
    fi
done

echo "Recording to: $task_run/bag"
echo 'Wait for Recording... and topic subscriptions before starting the test.'
echo "Test instructions: $task_run/TEST.md"
echo 'Stop with Ctrl+C when finished. Aim for 6–8 minutes to limit disk use.'
# Match both global and robot-prefixed topics. Include costmap updates because
# full costmap messages alone may not contain every intervening change.
exec ros2 bag record -o "$task_run/bag" --include-hidden-topics --regex \
'(^|/)(plan|plan_smoothed|received_global_plan|odom|imu|tf|tf_static|scan|clock|cmd_vel_nav|cmd_vel_raw|cmd_vel_collision_checked|cmd_vel|map|adaptive_map|stale_cells|goal_pose|rosout|parameter_events|amcl_pose|particle_cloud|model_states|link_states)$|(^|/)(global_costmap|local_costmap)/(costmap|costmap_updates|published_footprint)$|/[^/]+/_action/(status|feedback)$|^/experiment/events$|/slam_toolbox/pose$'
