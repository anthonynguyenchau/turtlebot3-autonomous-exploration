# Real TurtleBot3 hardware procedure

This path is separate from Project 1 simulation. It never uses Gazebo or
`use_sim_time`. Offline checks do not prove a physical map or movement works.

## Data flow and startup gates

```text
Burger /scan + /odom + /tf + /tf_static
  -> sensor/TF readiness gate
  -> asynchronous SLAM Toolbox -> valid /map + map->odom gate
  -> change_detector -> valid /adaptive_map gate
  -> Nav2 + goal validator + RViz

Nav2 -> /cmd_vel_nav -> velocity smoother -> /cmd_vel_raw
  -> collision monitor -> /cmd_vel_collision_checked
  -> cmd_vel safety filter -> /cmd_vel -> Burger driver
```

The safety filter and RViz start first. The safety filter is the sole laptop node
configured to publish `/cmd_vel`. Nav2 does not start on a timer. A failed gate
prints the exact missing condition and blocks Nav2, while RViz, SLAM (when sensor
readiness passed), and the zero-velocity output stay alive for diagnosis.

## Raspberry Pi command

```bash
source /opt/ros/humble/setup.bash && \
export ROS_DOMAIN_ID=41 ROS_LOCALHOST_ONLY=0 TURTLEBOT3_MODEL=burger && \
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE \
      ROS_DISCOVERY_SERVER CYCLONEDDS_URI && \
ros2 launch turtlebot3_bringup robot.launch.py
```

## Laptop command

The default peer is `10.80.136.41`. Override it when DHCP changes the address:

```bash
ROBOT_IP=10.80.136.41 \
~/tb3_auto_mapping_ws/src/tb3_auto_mapping/scripts/tb3_real_project
```

This generates a temporary Fast DDS profile from the proven template, checks the
robot clock over SSH, then starts the staged project. It never changes clocks.
Set `ROBOT_SSH_HOST` if the SSH name differs. Set `TB3_RESTART_DAEMON=1` only
when a daemon restart is requested.

Both machines must use NTP or Chrony. Clock preflight takes five SSH samples and
subtracts half of the best round-trip time, because asymmetric network delay is
indistinguishable from clock skew. It warns when the conservative skew lower
bound exceeds 100 ms and fails above 500 ms. `CLOCK_WARN_MS` and
`CLOCK_LIMIT_MS` configure those thresholds. The sensor gate still requires
fresh scans and the robot TF chain before SLAM. Queue and TF timeout settings
accommodate bounded Wi-Fi delay but cannot correct clock skew.

## Physical validation

1. Start robot bringup. Keep the robot stationary.
2. Run the laptop command. Enter the robot SSH password if requested.
3. Confirm `READINESS PASS [sensors]`.
4. Confirm `READINESS PASS [map]`; this requires a valid `/map` and `map -> odom`.
5. Confirm the detector's first-map and first-adaptive-map logs, followed by
   `READINESS PASS [adaptive]`.
6. In RViz compare `Raw SLAM map (/map)` at alpha 1.0 with
   `Adaptive map (/adaptive_map)` at alpha 0.45. Both must show `OK`.
7. Confirm Nav2 nodes are active and the safety filter is the only laptop
   publisher on `/cmd_vel`.
8. Clear the area, send one short RViz goal, and keep a stop control ready.
   Accept movement only when `/validated_goal_result` says
   `VALIDATED_GOAL_SUCCESS`.

## PASS/FAIL definitions

| Gate | PASS | FAIL |
|---|---|---|
| Discovery | Laptop sees real sensor publishers | Only architecture topics appear |
| Clock | <=100 ms clean; 100–500 ms warning plus sensor/TF gate | >500 ms or SSH check fails |
| Sensors | Fresh `/scan` and `/odom` | Missing publisher or data older than 1 s |
| TF | `odom -> base_footprint -> base_scan` resolves | Required link unavailable |
| Raw map | Valid `/map` and `map -> odom` | No valid grid within 60 s |
| Adaptive map | Valid `/adaptive_map` follows `/map` | No valid grid within 20 s |
| Nav2 | Starts only after all earlier gates pass | Starts before adaptive PASS |
| Movement | Motion, valid TF and final tolerance all pass | Any other validated result |

The validator publishes `VALIDATED_GOAL_SUCCESS`,
`NAV2_SUCCESS_WITHOUT_VERIFIED_MOTION`, `GOAL_FAILED`, `GOAL_CANCELLED`, or
`PRECONDITION_FAILED`. A raw Nav2 `SUCCEEDED` result is not physical proof.

## Remaining physical risks

Wi-Fi loss, cross-machine clock behavior, real timestamp behavior, SLAM map
creation, adaptive clearing, footprint clearance, emergency stopping and actual
goal motion still require hardware. No saved physical baseline exists.
