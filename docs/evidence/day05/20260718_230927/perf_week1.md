# Week 1 Performance Measurements

- Start: 2026-07-18T23:06:45
- End: 2026-07-18T23:16:29
- Duration: 600 s
- Sampling interval: 1.0 s
- Environment: TurtleBot3 Burger Gazebo simple world
- ROS_DOMAIN_ID: 41
- RMW: rmw_fastrtps_cpp

## System CPU

- Average: 93.19%
- Maximum: 100.00%

## ROS Node Performance

| Process | Samples | CPU avg (%) | CPU max (%) | RAM avg (MB) | RAM max (MB) |
|---|---:|---:|---:|---:|---:|
| slam_toolbox | 567 | 5.75 | 25.10 | 46.16 | 53.58 |
| controller_server | 567 | 15.12 | 38.30 | 47.85 | 48.90 |
| planner_server | 567 | 7.04 | 25.60 | 44.60 | 47.88 |
| bt_navigator | 567 | 14.92 | 28.90 | 49.48 | 50.03 |
| behavior_server | 567 | 6.80 | 22.00 | 40.01 | 40.52 |
| velocity_smoother | 567 | 4.79 | 16.60 | 31.29 | 31.40 |
| exploration_manager | 567 | 17.14 | 83.10 | 69.71 | 103.08 |
| recovery_supervisor | 567 | 1.09 | 47.80 | 66.37 | 94.22 |
| collision_monitor | 567 | 6.96 | 64.40 | 79.77 | 80.02 |
| cmd_vel_safety_filter | 567 | 3.27 | 13.50 | 93.00 | 93.14 |

## Evidence

- `docs/evidence/day05/perf_week1_raw.csv`
- `docs/evidence/day05/simple_world_10min.txt`
- `docs/evidence/day05/nav2_slam_log_audit.txt`

## Result

- Checkpoint result: PENDING
