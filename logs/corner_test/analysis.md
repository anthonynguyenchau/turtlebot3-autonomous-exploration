# Corner test findings and proposed solution

Analyzed bag/bag_0.db3 read-only: 536,254 messages, 1531.61 recording seconds
(25 minutes 32 seconds), approximately 280 MB. All derived output is in this folder.
Times below are recording elapsed seconds, not simulation seconds.

## Recording limitations

No /experiment/events messages and no events.tsv were recorded. Exact A–E stage
identities, object deletion/addition times and matching repeat-trial conditions
cannot be established. Model ground truth was unavailable. Goal replacements
occurred during several attempts. Therefore this is diagnostic evidence, not a
controlled before/after performance benchmark. No tuning was applied in this review.

## Navigation

Runtime notes confirm SmacPlanner2D and RegulatedPurePursuitController.
37 unique navigation goals: 23 succeeded, 13 have final aborted status, one was
still executing at the end. Five explicit Goal failed log entries occur at 329.4,
421.2, 1068.9, 1193.8 and 1409.8s. Other aborted statuses coincide with goal
replacement/preemption; they must not all be counted as independent failures.

301 RPP collision-ahead warnings, 52 controller patience exceeded warnings,
21 missed controller-loop warnings. Six backups: three succeeded and three failed
with Collision Ahead - Exiting DriveOnHeading. Six waits succeeded. Five spins
succeeded and one failed. Recovery is active but can be blocked by the geometry.

Median plan arrival intervals in failed windows were about 3.42s (312–330s),
2.66s (406–422s) and 2.03s (1170–1194s). Reducing global replanning frequency is
not the primary evidence-supported fix.

## Corner geometry evidence

corner_evidence.png overlays the latest preceding /plan, transformed from map
to odom using recorded map->odom, on preceding local costmaps and odometry.
Costmap ages at the three illustrated samples were 0.13, 0.26 and 0.14 seconds.
Transforms and message receipt times are approximate alignment, not beam-level
reconstruction. Costmaps have 5 cm cells; distances below are to occupied cell
centres, not exact physical surfaces. The configured circular radius is 0.10m.

At 314.4s, planned points within 0.65m of the robot came as close as 0.1086m to a
lethal cell centre. One sampled path point had local OccupancyGrid cost 99, the
inscribed-obstacle band. The robot centre was 0.1443m from a lethal cell centre.
At 406.4s the corresponding path distance was 0.1213m and robot distance 0.1480m.
At 1173.5s path distance was 0.1482m and robot distance 0.1677m.

This demonstrates tight clearance and disagreement between a supplied global path
and locally traversable motion. It does not prove that every failure is caused by
the planner alone, nor that reducing robot footprint is appropriate. RPP may also
cut inside a curved path; its projected arc was not included in this recording.

## Runtime settings relevant to a fix

RPP obstacle-proximity speed regulation is false. Desired speed 0.18m/s; minimum
lookahead 0.35m; failure_tolerance 0.3s; cost_scaling_dist 0.6m;
inflation_cost_scaling_factor 3.0. Runtime local inflation radius is 0.30m and
cost_scaling_factor is 5.0. The latter two RPP cost parameters are currently
inactive for proximity slowdown, but must be corrected if enabling it.
Global runtime parameter dump failed; source settings are not proof of runtime.

Proposed first controlled tuning candidate (not yet applied or validated):
- Enable use_cost_regulated_linear_velocity_scaling.
- Set cost_scaling_dist to 0.30m for the recorded 0.30m local inflation radius.
- Set inflation_cost_scaling_factor to 5.0 to match the local inflation layer.
- Keep collision detection, the measured physical footprint, and current lookahead.

Humble parameter semantics:
https://api.nav2.org/nav2-humble/html/md_nav2_regulated_pure_pursuit_controller_README.html

Slowing down alone cannot make an invalid path safe. Compare global/local obstacle
representation at the same corner and tune planner inflation/cost preference for
more clearance where space exists. If the gap cannot fit the footprint plus
margin, the appropriate outcome is rerouting or reporting blockage. Do not force
passage by shrinking footprint or disabling collision checks. No exact new global
inflation value is validated by this recording.

The 0.3s failure tolerance can rapidly escalate repeated collision predictions
into recovery. Evaluate a modest increase only after fixing clearance; it cannot
resolve a genuinely blocked route. A different controller is a subsequent A/B
comparison if adequate-clearance paths still fail, not a demonstrated cure here.

## Map adaptation

All 7,142 adaptive messages matched nearby raw maps of identical grid geometry
with differences restricted to occupied -> free. Matching chooses among nearby
raw receipts to accommodate delivery order; it is not source-message identity.
Peak override count 284; peak published stale marker count 284.
The final raw map has 270 occupied interior cells in |x|<2.2m, |y|<1.7m, while the
adaptive map has zero. Without edit markers this demonstrates clearing, not proof
that every cleared interior cell corresponded to a deliberately removed object.

Up to 14 cleared cells in one frame fall in a perimeter screening band
|x|>2.3m or |y|>1.8m. The first is at 318.5s. These need wall-specific validation;
the band alone is not a ground-truth label for every cell. First 192s had no flags.
28 grid-reset log entries occurred, interrupting evidence accumulation.

Largest consecutive map->odom translation correction was approximately 4.77cm
at 1339.7s, with 1.68 degrees rotation in that update. This run did not reproduce
the previous 15.4cm translation jump. Snapshot comparison does not show gross
whole-wall duplication; it is not proof that all intermediate alignment was ideal.

Keep map reliability separate from navigation tuning. Strengthen boundary evidence
and reject clearing under unreliable pose alignment; a frozen baseline alone does
not correct a bad pose. Retain the raw/adaptive history for comparisons.

Files: corner_evidence.png, map_comparison.png, notes.md and original bag/.
