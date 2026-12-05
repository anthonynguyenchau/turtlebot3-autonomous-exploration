# Adaptive navigation test

Run from the workspace after stopping the old simulation and any manually started detector:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch tb3_auto_mapping change_test.launch.py
```

This starts Gazebo, SLAM, the change detector, Nav2, collision monitor, safety filter and RViz. Do not start a second detector.

## Data flow

`/map` + `/scan` + scan-time TF -> change_detector -> `/adaptive_map` -> Nav2 global static layer

The detector copies the latest raw SLAM map and sets currently confirmed stale occupied cells to free in the copy. It publishes full maps at 5 Hz and on incoming SLAM maps, with transient-local durability for late subscribers. The source `/map` is never edited. Current scan hits near an obstacle reduce removal evidence and retract clearing flags; retracted cells take their value from raw SLAM again. Nav2's live obstacle layers, inflation and collision protection remain enabled. The local costmap already uses live obstacles, without a static layer.

Unlike the earlier frozen-baseline diagnostic, the detector now tracks the latest raw SLAM map. When SLAM repairs a cell, the redundant override is retired. If map dimensions, origin, frame or resolution change, all evidence and pending scans reset, because the old indices are no longer valid. Evidence must then be collected again. SLAM corrections within an unchanged grid and motion during a scan remain sources of potential error.

## Files

- `src/tb3_change_map/tb3_change_map/change_detector.py`: detection, markers, adaptive map publisher.
- `src/tb3_auto_mapping/config/nav2_change_test.yaml`: dedicated copy of the Nav2 settings, with static map topic `/adaptive_map` and repeated full maps enabled.
- `src/tb3_auto_mapping/launch/change_test.launch.py`: starts the detector automatically and uses the dedicated Nav2 configuration.
- `src/tb3_change_map/test/test_change_evidence.py`: synthetic detection and map-update tests.

## Visual check

In RViz add a Map display for `/adaptive_map`, with transient-local durability. Toggle the original `/map` display to compare; avoid drawing both maps over each other. Keep Marker `/stale_cells` enabled.

1. With both blocks present, drive around and check for false red markers.
2. Stop with a clear view of one block and a wall behind it; delete that block in Gazebo.
3. Confirm its observed footprint becomes free on `/adaptive_map`, even if `/map` still contains it.
4. Confirm the global costmap opens a footprint-wide path, then send a Nav2 goal beyond the deleted block.
5. Obstacles that remain must stay blocked. Partial clearing may leave the passage too narrow due to inflation; unobserved cells are deliberately retained.

The publisher does not command movement itself. Detection, map publication and the global costmap each contribute latency. The global costmap updates at 1 Hz. Full end-to-end traversal must be verified in the running simulation; passing synthetic tests alone does not establish safe or successful navigation.
