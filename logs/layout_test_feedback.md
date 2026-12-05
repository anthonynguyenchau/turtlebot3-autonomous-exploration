# Combined navigation and map adaptation test

User feedback before this test: after replacing/moving five or six obstacles,
unchanged walls appeared shifted or rotated and overlapped earlier wall positions.
“Bending” means duplicated/displaced wall observations, not a curved physical wall.
It is not yet established whether this was present in raw /map or only overlapping
RViz displays. A SLAM pose/alignment problem is a hypothesis, not a diagnosis.

Test objectives:
- Smac2D navigation: path changes, unnecessary turning, stops, recovery, goal results.
- Stale cells: false detections before changes, detection delay after changes,
  retraction when occupied again.
- Adaptive map: exactly which raw occupied cells become free; preservation of walls.
- Raw map: wall displacement/duplication, map geometry changes, map-to-odom jumps.

Suggested sequence (about 5 minutes total):
1. Record before moving or changing anything. Wait 20 seconds.
2. Send two navigation goals without changing the world (include a turn).
3. Mark each object change, then move/remove objects one at a time, up to five/six.
   Describe the object and its old/new location in each marker.
4. Send goals that let the robot observe the changed areas and travel through
   cleared space. Mark any oscillation, stuck motion, or wall overlap immediately.
5. If overlap appears, inspect /map and /adaptive_map separately in RViz and note
   which one contains it. Finish by stopping the recording with Ctrl+C.

Do not restart SLAM or the detector during the run unless necessary; mark any restart.
Recordings do not automatically include Gazebo GUI edits as events. Use the marker
command supplied by record_layout_test.sh so change times are captured in the bag.

Analysis pending: no new test results have been collected or evaluated yet.
