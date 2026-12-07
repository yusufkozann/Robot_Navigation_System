# Robot Navigation System — ROS 1 & Stage 2D Simulation (`simstage_group2`)

[![ROS 1](https://img.shields.io/badge/ROS-Noetic%20%2F%20Melodic-22314E.svg)](http://wiki.ros.org/)
[![Simulator: Stage 2D](https://img.shields.io/badge/Simulator-stage__ros%202D-blueviolet.svg)](http://wiki.ros.org/stage_ros)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

ROS 1 (`catkin`) 2D mobile-robot navigation and SLAM simulation package (`simstage_group2`) developed during **RobotCraft 2024 (Group 2)** using `stage_ros`.

> **Scope & Attribution:** This repository implements a **ROS 1 + Stage 2D** simulated differential-drive robot (`autobot`) equipped with three 90° laser scanners (`base_scan_0` front, `base_scan_1` left, `base_scan_2` right), reactive obstacle avoidance, `gmapping` occupancy-grid SLAM, `amcl` Monte Carlo localization, and `move_base` path planning. Developed as part of RobotCraft 2024 Group 2 coursework.

---

## Architecture Overview

```mermaid
flowchart LR
    STAGE["stage_ros (2D Simulator)<br/>blueprint.world + autobot.inc"] -- "base_scan_0 (front)<br/>base_scan_1 (left)<br/>base_scan_2 (right)" --> REACT["reactive_navigation.py<br/>(ReactiveController)"]
    STAGE -- "base_scan_0 + /odom + TF" --> SLAM["slam_gmapping<br/>(Occupancy Grid SLAM)"]
    STAGE -- "base_scan_0 + /odom" --> AMCL["amcl + map_server<br/>(Localization)"]
    AMCL -- "map -> odom TF" --> MB["move_base<br/>(NavfnROS + TrajectoryPlannerROS)"]
    REACT -- "/cmd_vel" --> STAGE
    MB -- "/cmd_vel" --> STAGE
```

---

## Repository Structure

```text
Robot_Navigation_System/
├── simstage_group2/
│   ├── launch/
│   │   ├── move.launch             # Stage simulation + reactive obstacle avoidance
│   │   ├── teleop.launch           # Stage simulation + keyboard teleoperation
│   │   ├── gmapping.launch         # 2D SLAM mapping (slam_gmapping)
│   │   ├── amcl.launch             # Map server + AMCL particle filter localization
│   │   └── move_base.launch        # Global (NavfnROS) & local trajectory planning
│   ├── maps/
│   │   ├── example.pgm             # Floorplan occupancy map
│   │   └── example.yaml            # Map metadata (0.15 m/pixel)
│   ├── params/
│   │   └── move_base_params.yaml   # Global/local costmap and planner configuration
│   ├── robots/
│   │   └── autobot.inc             # Differential-drive Stage robot w/ 3 outward lasers
│   ├── scripts/
│   │   └── reactive_navigation.py  # ROS 1 node wrapper for ReactiveController
│   ├── src/simstage_group2/
│   │   └── navigation_core.py      # ROS-independent 3-sector reactive controller + scan filter
│   ├── tests/
│   │   └── test_navigation.py      # Controller unit tests + XML/YAML portability checks
│   ├── worlds/
│   │   └── blueprint.world         # 27 m x 24 m indoor Stage environment
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── setup.py
├── .github/workflows/ci.yml
├── .gitignore
└── LICENSE
```

---

## Build & Run (ROS 1 Noetic / Ubuntu 20.04)

Clone into your catkin workspace `src/` folder:

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/yusufkozann/Robot_Navigation_System.git
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
```

### 1. Reactive Autonomous Exploration + GMapping SLAM

```bash
# Terminal 1: Launch Stage 2D simulator and reactive navigation
roslaunch simstage_group2 move.launch

# Terminal 2: Launch GMapping SLAM
roslaunch simstage_group2 gmapping.launch
```

### 2. Localization (AMCL) + Autonomous Goal Navigation (`move_base`)

```bash
# Terminal 1: Launch Stage simulator (or teleop)
roslaunch simstage_group2 teleop.launch

# Terminal 2: Launch map server and AMCL
roslaunch simstage_group2 amcl.launch

# Terminal 3: Launch move_base path planner
roslaunch simstage_group2 move_base.launch
```

---

## Automated Validation (No ROS Master Required)

```bash
pip install pytest PyYAML
pytest simstage_group2/tests
```

---

## Engineering Fixes Applied

- Unpacked `simstage_group2` directly into the repository root and removed `robotic_mapping.zip` (which previously bundled nested `.git/` folders, `build/`, and `devel/` artifacts, resolving Issue #1).
- Corrected Stage laser orientations in `autobot.inc` (`+90°` left, `-90°` right facing outward) and fixed the swapped left/right `LaserScan` callbacks in `reactive_navigation.py`.
- Replaced asymmetric obstacle logic (which ignored `left_distance`) with a symmetric, unit-tested 3-sector `ReactiveController` featuring `NaN`/`Inf` range filtering and corridor centering.
- Fixed `amcl.launch` by replacing the hardcoded `/home/Desktop/.../example.yaml` path with `$(find simstage_group2)/maps/example.yaml` and correcting `laser_max_beams` from `5.6` to `60` (adding `laser_max_range: 5.6`).
- Completed `package.xml` runtime dependencies and added MIT license and CI validation.

---

## License

Licensed under the [MIT License](LICENSE).
