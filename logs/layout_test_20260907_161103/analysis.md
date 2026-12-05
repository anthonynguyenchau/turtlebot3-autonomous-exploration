# Recorded test analysis

Analyzed bag/bag_0.db3 read-only. Duration: 1,337.75 seconds of recording time
(22 minutes 18 seconds), about 1,005.5 seconds of recorded simulation-clock advance.
503,146 messages; 11 user event markers. Times below are seconds from bag start,
not simulation time. Event markers describe when the user reported an operation;
they are not exact Gazebo edit timestamps.

## Navigation and corner failures

The runtime planner parameter snapshot confirms nav2_smac_planner/SmacPlanner2D.
Controller logs identify RegulatedPurePursuitController. The controller parameter
dump failed, so the full running controller configuration was not captured.

31 unique NavigateToPose goal IDs: 23 ended succeeded, 8 ended aborted. Do not
interpret this as eight autonomous navigation failures: five aborted statuses
coincide with logged goal preemption requests (replacement goals), two have explicit
Goal failed logs (461.1s and 1149.2s), and one abort occurs at recording end (1337s).

134 collision-ahead warnings from RPP, 22 controller-patience-exceeded warnings.
Recovery action IDs: three successful backups, three successful waits, two successful
spins and one failed spin. At 901.1s the behavior server explicitly reports
Collision Ahead - Exiting Spin. Recovery exists and runs; it does not resolve every trap.

During problem windows 428–461s, 795–902s, and 1126–1149s, median received /plan
intervals were approximately 2.04, 2.03, and 2.03 recording seconds. Thus the data
does not support a claim of extremely high global replanning frequency. During
795–899s, nontrivial angular command signs switched 15 times (threshold |w|>0.1
rad/s, zero/small commands ignored), and median commanded forward velocity was zero.
This supports turn indecision/stalling, but does not isolate planner geometry,
controller tuning, costmap clearance, or physical clearance as the sole cause.

The goal associated with the later 90-degree problem failed at 1149.2s, before the
1180.7s stuck marker. An aborted goal cannot resume automatically just because an
obstacle is removed. A new goal appears at 1238.4s and succeeds at 1251.0s, spanning
the 1242.4s removal marker. The recording therefore does show successful motion
after a new goal in that interval.

## Detection and adaptive map

Before the first marked removal (192.6s), stale markers reached two cells. The first
matched wall-region clearing appeared at 133.39s. A marker at approximately
(2.418, -1.361) m lies at the east wall, consistent with a false wall-edge detection
if the wall remained unchanged as reported.

Peak stale marker count: 281. Peak matched raw occupied -> adaptive free changes:
284 (different topic publication times explain differing maxima).
Using a room perimeter screening band |x|>2.3 or |y|>1.8 m, up to nine cleared cells
occurred near the walls in one map. This is a boundary screening count, not a
ground-truth segmentation of all nine cells. The exact Gazebo model states were
not recorded, so complete false-positive/recall scoring is unavailable.

All 6,274 adaptive messages could be matched to a nearby raw map of identical
geometry with differences restricted to occupied -> free. Matching examined nearby
raw messages on either side of receipt time to accommodate DDS arrival order;
it is not an exact source-message identity guarantee.

After the 1302.5s 'removed all blocks' marker, the final raw map still contains 232
occupied interior cells in |x|<2.2, |y|<1.7 m. The final adaptive map contains zero
occupied cells in that same interior. Removal adaptation clearly helped in this run.
Exact detection latency per object cannot be inferred from retrospective markers
without exact edit locations/times and first valid sensor visibility.

## Wall displacement and pose alignment

The raw map itself develops a wider east-wall footprint: occupied x coordinates
within |y|<1.7 changed from approximately 2.442–2.492m at 1019.6s to
2.442–2.592m at 1099.1s. The wider footprint remains at the end. These are wall-band
extents, not a fitted rigid displacement of the entire wall.

Largest consecutive recorded map->odom change: 0.154m translation and 8.382 degrees
rotation at 1102.57s. Several smaller corrections occurred around 1045–1111s.
This is evidence of alignment instability/correction and raw-map thickening; it
does not prove the entire wall duplicated or identify the underlying scan-matching
failure. No ground-truth robot trajectory or SLAM internal matching diagnostics
were available. The adaptive node cannot create displaced occupied cells: the
matched messages only remove occupancy from raw-map cells.

Fifteen detector grid-reset logs occurred; 16 distinct raw grid geometries were
recorded. Geometry changes erase evidence under the current implementation.

## Recommended priority

1. Address corner navigation using the recorded failed windows: inspect path
clearance and RPP collision projection before changing planner families or merely
reducing replanning frequency. Preserve collision protection.
2. Prevent persistent map clearing under unreliable alignment and strengthen wall
edge evidence. A frozen baseline alone does not correct an erroneous scan pose.
3. Preserve the working adaptation behavior and compare changes against this bag.

No robot configuration or algorithm was changed during this analysis.
See map_comparison.png for raw/adaptive snapshots on common world-coordinate axes.
