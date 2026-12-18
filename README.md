# TurtleBot3 Autonomous Exploration

Autonomous mapping, frontier-based exploration, navigation, recovery, and safety system for the TurtleBot3 Burger using ROS 2 and Nav2.

## Overview

This project develops an autonomous exploration system for a TurtleBot3 mobile robot. The robot can explore an unknown environment, build a map, select frontier goals, navigate toward unexplored regions, recover from navigation failures, and apply additional safety supervision during operation.

The project was developed as part of a university robotics project and is designed for both simulation and future real-robot deployment.

> **All results below are from Gazebo simulation** (TurtleBot3 Burger, ROS 2 Humble). A hardware
> procedure for the real robot is in `src/tb3_auto_mapping/REAL_PROJECT.md`, but it has not been
> validated on a physical robot yet.

## Results

<p align="center">
  <img src="docs/images/house_map_600s.png" width="720" alt="Map of the simulated house built autonomously in a 10-minute run">
</p>
<p align="center"><em>Map built fully autonomously in one ~10-minute run of the house world (27 of 28 frontier goals reached).</em></p>

| Measurement | Result |
|---|---|
| Six ~10-minute autonomous runs in the house world | **122 / 130 frontier goals reached (94%)**, every run finished by its own timer, maps saved automatically |
| Recovery Supervisor escalations in those runs | 0 |
| Frontier pipeline unit tests (detection, clustering, scoring, full pipeline) | 6 / 6 passing |
| Nav2 command rate during active navigation | ~10 Hz, largest normal gap 0.133 s (used to size the command watchdog) |

Each run's summary, CPU samples, config hashes and git commit are recorded in
[`docs/day5_endurance/`](docs/day5_endurance/).

## Key Features

* Autonomous frontier-based exploration
* SLAM-based map generation
* Nav2 autonomous navigation
* Smac Hybrid-A* global path planning
* Regulated Pure Pursuit path following
* Adaptive frontier candidate selection
* Navigation recovery behaviors
* Recovery Supervisor for repeated failures
* Velocity safety filtering
* Collision monitoring
* Mission-level state management
* Map growth monitoring
* Autonomous mission termination and map saving

## System Architecture

The system is organized into five core ROS 2 packages (two more, `factory_sim` and `tb3_change_map`, are listed under Repository Structure):

```text
tb3_auto_mapping_ws/
└── src/
    ├── tb3_auto_mapping/
    ├── tb3_exploration/
    ├── tb3_interfaces/
    ├── tb3_mission/
    └── tb3_safety/
```

### `tb3_auto_mapping`

Contains the main simulation, navigation, SLAM, configuration, launch, RViz, world, and behavior-tree resources.

### `tb3_exploration`

Implements the autonomous exploration pipeline:

```text
Occupancy Grid
      ↓
Frontier Detection
      ↓
Frontier Clustering
      ↓
Candidate Scoring
      ↓
Safe Goal Selection
      ↓
Nav2 Navigation
```

The package also contains the Recovery Supervisor and adaptive recovery logic.

### `tb3_interfaces`

Contains custom ROS 2 interfaces used for communication between project components.

### `tb3_mission`

Provides mission-level supervision and system state management.

Example mission flow:

```text
SYSTEM_CHECK
      ↓
EXPLORING
      ↓
COMPLETE / TIMEOUT / LOW_BATTERY / FAILED
      ↓
SAVE_MAP
      ↓
FINISHED
```

### `tb3_safety`

Provides an additional safety layer between navigation commands and the robot.

The safety system monitors motion commands and operating conditions before allowing commands to reach the robot.

## Navigation Stack

The project uses the ROS 2 Navigation Stack with:

* **Global Planner:** Smac Hybrid-A*
* **Controller:** Regulated Pure Pursuit
* **SLAM:** SLAM Toolbox
* **Navigation Framework:** Nav2
* **Robot Platform:** TurtleBot3 Burger

Navigation recovery behaviors include operations such as:

```text
Navigation Failure
       ↓
Clear Costmaps
       ↓
Back Up
       ↓
Wait / Spin
       ↓
Retry Navigation
       ↓
Recovery Supervisor
```

Repeatedly unreachable exploration goals can be rejected or blacklisted to prevent the robot from continuously attempting the same failed target.

## Exploration Strategy

The exploration system detects boundaries between known free space and unknown space.

These frontier cells are grouped into clusters and evaluated as potential exploration goals.

Candidate goals are evaluated according to factors such as:

* Exploration utility
* Robot distance
* Navigation feasibility
* Obstacle clearance
* Previous navigation failures

If suitable frontier goals are unavailable, the exploration manager can search for alternative safe candidates inside known free space.

## Safety Architecture

Navigation commands pass through multiple layers before reaching the robot:

```text
Nav2
  ↓
Velocity Smoother
  ↓
Collision Monitor
  ↓
Safety Filter
  ↓
TurtleBot3
```

The safety layer provides additional protection against invalid or unsafe motion commands.

## Software Stack

| Technology             | Purpose                           |
| ---------------------- | --------------------------------- |
| ROS 2 Humble           | Robotics middleware               |
| Python                 | ROS 2 nodes and exploration logic |
| Nav2                   | Autonomous navigation             |
| SLAM Toolbox           | Mapping                           |
| Smac Hybrid-A*         | Global path planning              |
| Regulated Pure Pursuit | Path tracking                     |
| Gazebo                 | Robot simulation                  |
| RViz2                  | Visualization                     |
| TurtleBot3             | Mobile robot platform             |

## Development Environment

The main simulation environment was developed using:

```text
Ubuntu 22.04
ROS 2 Humble
TurtleBot3 Burger
Gazebo
Nav2
SLAM Toolbox
```

## Testing

The system has been tested using autonomous exploration runs in multiple simulated environments.

Testing includes:

* Frontier detection
* Frontier clustering
* Goal selection
* Navigation replanning
* Collision monitoring
* Command watchdog behavior
* Navigation recovery
* Recovery supervision
* Map growth monitoring
* Long-duration autonomous exploration

Test evidence and engineering results are available in the `docs/` directory.

## Repository Structure

```text
.
├── docs/
├── maps/
├── scripts/
├── src/
│   ├── factory_sim/        # Gazebo factory world generator
│   ├── tb3_auto_mapping/   # launch, Nav2/SLAM config, behavior trees, worlds
│   ├── tb3_change_map/     # detects layout changes against a saved map
│   ├── tb3_exploration/    # frontier pipeline, exploration manager, recovery supervisor
│   ├── tb3_interfaces/     # custom messages
│   ├── tb3_mission/        # mission state machine, fault injection
│   └── tb3_safety/         # cmd_vel safety filter, command watchdog
├── tools/
├── .gitignore
└── README.md
```

## Project Status

The project currently supports autonomous exploration and mapping in simulation, including navigation recovery and safety supervision.

Further development includes validation on the physical TurtleBot3 platform and continued improvement of exploration efficiency and failure recovery.

## Author

**Anthony Nguyen**

Automation Engineering student, Eastern International University (Vietnam)

Focus areas:

* Autonomous Mobile Robots
* ROS 2
* Embedded Systems
* Control Engineering
* Industrial Automation

