# After-tuning comparison

New recording: bag/bag_0.db3, 858.80 seconds (14m19s), 363,106 messages, 181MB.
Reference: bag_before_tuning/bag_0.db3, 1531.61 seconds (25m32s), 280MB.
Read-only analysis; no additional controller/planner changes made.

## Main finding

Lower forward commands and fewer RPP collision warnings were recorded, but the
navigation problem is not resolved. The later run contains repeated planner
failures, including starts inside the global costmap's inscribed obstacle band.
Global/local clearance disagreement is now the most actionable finding.

## Comparison

| Measurement | Before | After |
|---|---:|---:|
| Median positive /cmd_vel_nav forward command (>0.01m/s) | 0.180m/s | 0.121m/s |
| RPP collision-ahead log messages | 301 | 53 |
| Collision log messages per recording minute | 11.8 | 3.7 |
| Explicit Goal failed log messages | 5 | 7 |
| Largest consecutive map->odom translation change | 4.77cm | 3.50cm |

Warning counts are repeated log messages, not independent collision incidents.
Run duration, layouts and goal sequences differ; this is not a controlled estimate
of tuning improvement. There are no event markers in either run. The new bag starts
mid-navigation and includes eleven already-terminal historical goal IDs at its
first status message. Naive goal-status totals would overcount this run's results.

The new bag has 48 'no valid path found' planner warnings and 14 'Starting point
in lethal space' warnings. Explicit goal failures occur at 635.7, 678.6, 702.6,
739.5, 809.4, 827.3 and 842.3 elapsed recording seconds. Several additional goals
were replaced by the user. One goal remains executing at recording end.

## Costmap evidence

At three planner start failures, nearest preceding maps/costmaps were sampled at
robot position reconstructed from odometry and map->odom. They are asynchronous
snapshots, not the planner's exact internal costmap at its evaluation instant.

| Time from bag start | Raw /map at robot | Adaptive map | Global costmap | Local costmap |
|---|---:|---:|---:|---:|
| 172.69s | 0 | 0 | 99 | 82 |
| 735.68s | 0 | 0 | 99 | 79 |
| 857.47s | 0 | 0 | 99 | 79 |

OccupancyGrid cost 99 represents the inscribed obstacle band, rather than a raw
occupied map cell at robot centre. The raw/adaptive/global nearest occupied cell
centres are only 12.4cm, 11.4cm and 11.1cm away respectively; corresponding local
lethal cell distances are 13.6cm, 14.0cm and 15.1cm. With a 10cm robot radius and
5cm grid discretization these are marginal clearances. Raw free at the centre
does not establish that the footprint fits. Global snapshots were 1.75s, 0.25s,
1.24s old; local snapshots 0.41s, 0.31s, 0.10s old.

This supports a conflict between global planning clearance and local execution
clearance near mapped edges. It does not establish that the nearby obstacle was
physically absent: no Gazebo ground truth/edit markers were captured.

Increasing inflation radius from 0.35 to 0.45m expands the soft-cost gradient;
it does not by itself enlarge the robot's inscribed radius. Therefore claiming
that this parameter alone made the start lethal is not justified.

## Settings verification

Runtime planner dump confirms cost_travel_multiplier=3.5 and SmacPlanner2D.
Runtime controller and costmap dumps failed. Saved source settings show the intended
proximity slowdown and inflation changes, but are not proof of active parameters.
Reduced forward commands are consistent with slowdown, not complete verification.
notes.md includes FastDDS XML path errors during parameter capture; topics were
nevertheless recorded. Those setup errors are not established causes of navigation
failure. Keep the previous notes section when interpreting the appended snapshots.

## Map behavior

All 3899 adaptive messages can match nearby raw maps with identical geometry and
only occupied->free differences. Peak override count 71; peak stale marker count 66
(publication timing differs). Up to nine overrides fall in a perimeter screening
band |x|>2.3 or |y|>1.8m; that band is not ground-truth wall labeling. Seven grid
resets occurred. No repeat of the earlier 15cm pose jump was observed.
Exact removal latency and correctness of each clearing cannot be established
without object edit timing/ground truth. See map_comparison_after_tuning.png.

## Next corrective action

Preserve collision checks and footprint. Verify active global/local footprint and
inflation settings agree, then check a failing mapped edge against live scans.
The local controller should use a consistent structural obstacle representation
or otherwise be constrained from entering cells the global planner treats as
nontraversable. A shared adaptive static layer in a rolling local costmap is one
candidate, but requires handling map-update clearing and validating ghost behavior;
it is not applied or proven here. First confirm whether the conflicting edge is
real or stale, so consistency does not simply preserve a false obstacle.

Continue the obstacle slowdown; do not keep increasing cost penalties blindly,
disable collision checking, or assume a controller swap resolves the mismatch.
Images and this report remain in logs/corner_test alongside both original bags.
