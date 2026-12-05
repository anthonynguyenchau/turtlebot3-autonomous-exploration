# Day 4 — Nav2 Recovery Pipeline and Frontier Exploration

## Track A — Recovery through safety pipeline

Final velocity pipeline:

velocity_smoother / behavior_server
→ /cmd_vel_raw
→ collision_monitor
→ /cmd_vel_collision_checked
→ cmd_vel_safety_filter
→ /cmd_vel
→ turtlebot3_diff_drive

### Graph audit

- `/cmd_vel` publishers: 1
- Publisher: `/cmd_vel_safety_filter`
- No direct recovery publisher to `/cmd_vel`

### Spin test

- Action status: SUCCEEDED
- Angular distance travelled: approximately 1.585 rad
- `/cmd_vel_raw`: 32 non-zero angular samples
- `/cmd_vel_collision_checked`: 32 non-zero angular samples
- `/cmd_vel`: 32 non-zero angular samples

### BackUp test

- Action status: SUCCEEDED
- Distance travelled: approximately 0.103 m
- `/cmd_vel_raw`: 41 negative samples
- `/cmd_vel_collision_checked`: 41 negative samples
- `/cmd_vel`: 41 negative samples
- Positive samples: 0

## Infrastructure corrections

### SLAM transform timestamp

The simulation launch previously loaded the default Slam Toolbox
configuration instead of the project configuration.

The launch now loads:

`tb3_auto_mapping/config/slam_toolbox_sim.yaml`

with:

- `restamp_tf: true`
- `transform_publish_period: 0.02`
- `map_update_interval: 1.0`

Final timing probe:

- `/clock` increased continuously
- `/scan` increased continuously
- `map → odom` timestamp increased in 12/12 transitions
- Result: PASS

### Nav2 progress checker

Persisted configuration:

- `required_movement_radius: 0.10`
- `movement_time_allowance: 20.0`

Values were verified again after a fresh restart.

## Track B — Live frontier exploration

Pipeline:

`/map`
→ frontier detector
→ frontier clusterer
→ frontier scorer
→ exploration manager
→ NavigateToPose

Final test:

- Frontier Goal 1: SUCCEEDED
- Frontier Goal 2: SUCCEEDED
- Frontier Goal 3: SUCCEEDED
- Attempts: 3
- Successful goals: 3/3
- Manual intervention: none

## Final result

Day 4 functional result: PASS

Required evidence:

- Terminal logs: complete
- `/cmd_vel` publisher graph: complete
- Spin and BackUp pipeline probes: complete
- Three-frontier exploration log: complete
- Gazebo screen recording: required for final submission evidence
