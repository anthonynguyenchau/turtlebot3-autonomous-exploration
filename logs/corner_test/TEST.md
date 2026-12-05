# Smac2D / RPP corner and map adaptation test

All output from this test belongs in this folder: bag/, notes.md, events.tsv,
and later analysis/images. Previous test recordings are preserved elsewhere.
The recorder refuses to overwrite an existing bag. No video or camera recording.

## Preparation

Use the small change_test world, one robot, current Smac2D/RPP configuration.
Do not tune parameters during this run. Keep the four room walls unchanged.
Use a single block to create a 90-degree route around its corner; avoid beginning
with a visibly impassable gap. Keep the same block pose for the fixed-layout trials.
Write its Gazebo pose and dimensions in an event marker if available.

Map the test area before the trials, then begin recording before navigation.
In RViz enable /map, /adaptive_map (toggle separately when inspecting walls),
/plan, /local_costmap/costmap, robot footprint and /stale_cells.
The bag stores full map messages and costmaps over time, not merely final images.

Run:
  bash ~/tb3_auto_mapping_ws/src/tb3_auto_mapping/scripts/record_layout_test.sh

In another terminal define a shortcut:
  mark() { bash ~/tb3_auto_mapping_ws/src/tb3_auto_mapping/scripts/record_layout_test.sh mark "$*"; }

Wait for Recording and topic subscriptions. Allow 10 seconds for discovery.
Use a single RViz navigation goal per trial; do not repeatedly replace a stuck goal.
Record the same destination position AND arrow orientation for repeated trials.
Save approximate start/goal coordinates in marker text. Use navigation to return
to the start, rather than dragging/teleporting the robot in Gazebo.

## A — unchanged layout, 30 seconds

mark "A start: unchanged layout, robot stationary"
Wait 30 seconds. No world edits. This checks false clearing without motion.

## B — straight route, about 30–60 seconds

mark "B start: straight route; goal x=... y=... yaw=..."
Send a reachable goal in open space. Wait for its result.
mark "B end: reached goal"  (or describe failure)

## C — fixed corner, two attempts, about 2–3 minutes

mark "C1 start: fixed corner; start x=... y=...; goal x=... y=... yaw=..."
Send the goal beyond the block so the path must turn around its corner.
Keep obstacles unchanged. Allow recovery to run. Mark stuck behavior immediately.
If it has not resolved after about 45 seconds, cancel the goal once in RViz and
mark the cancellation. Do not let a failed trial run indefinitely.

Return to approximately the same start using navigation. Mark this return trip.
Repeat the same destination/orientation as C2 with unchanged obstacle geometry.
If unable to return safely, mark that and skip the second attempt.

## D — obstacle removal, about 1–2 minutes

From a position where the block is visible to LiDAR:
mark "D BEFORE removal: block name=... old pose=..."
Delete that one block in Gazebo immediately, then:
mark "D AFTER removal: same block deleted"
These two markers bracket the edit; the observer must not claim an exact deletion
time based only on a delayed note.

Wait 10 seconds with a view of the former block. Then send a NEW goal through
its former footprint and mark it. An already aborted goal will not restart itself.
Observe raw-map ghosts, stale markers and adaptive-map clearing while moving.

## E — obstacle addition, about 1 minute

After the robot stops, add a block in free space ahead, without overlapping the robot.
Bracket the edit with E BEFORE / E AFTER markers including its name and pose.
Send a goal beyond it and observe whether the new path/obstacle sensing avoids it.
This tests new-obstacle integration, not a custom persistent addition classifier.

## Finish

If wall overlap appears, mark it immediately, inspect /map and /adaptive_map
separately, and record which display contains it. Optional screenshots belong here.
mark "END test"
Ctrl+C in the recording terminal; wait for the shell prompt so metadata is finalized.
Tell the assistant the recording is done.

## Analysis criteria

- Path clearance versus footprint and local collision costs before corner failure.
- Plan update intervals, angular reversals, actual odometry progress, recovery result.
- Compare input/output velocity stages to identify where stopping originates.
- Stale/wall cells before edits; clearing after finite scan visibility of removal.
- Raw/adaptive map differences and raw-wall displacement in common coordinates.
- Map->odom corrections, grid resets and timing problems during failures.
- Distinguish goal success, replacement/preemption, user cancellation and true failure.

The recorder captures Gazebo model states only if that topic is published. Marked
object poses remain necessary when model states are unavailable. This test does
not by itself establish collision-free physical factory deployment.
