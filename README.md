# Autopilot TurtleBot3 — Autonomous Exploration Package

This ROS 2 package implements an autonomous exploration system for TurtleBot3 Burger.  
It uses a sector-based LiDAR obstacle detector, a side-aware motion controller, and an exploration manager that halts exploration once the map has reached a desired level.

The system is designed to assess the reliability of autonomous exploration, SLAM-based mapping, and mobile robot navigation as opposed to a manual operation.

---

# 1. Repository Overview

The repository contains three primary CPP files creating ROS2 nodes:

## 1.1 `obstacle_detector.cpp`
Processes incoming LiDAR scans and extracts directional obstacle information:
- Detects obstacles in the forward sector.
- Computes clearance on the left and right sides.
- Publishes:
  - `/obstacle_detected` (`std_msgs/Bool`)
  - `/left_clearance` (`std_msgs/Float32`)
  - `/right_clearance` (`std_msgs/Float32`)

This node converts raw sensor data into compact representations used by the movement controller.

---

## 1.2 `movement_controller.cpp`
A reactive motion controller that:
- Moves forward when safe.
- Stops and turns when an obstacle is detected.
- Selects turn direction based on which side has greater clearance.
- Subscribes to `/stop_exploration` to halt motion immediately.

Published topic:
- `/cmd_vel` (`geometry_msgs/Twist`)

---

## 1.3 `exploration_manager.cpp`
A supervision node that monitors map progress by analyzing the occupancy grid:
- Subscribes to `/map` (from Cartographer or another SLAM module).
- Computes map coverage using the ratio of known free space.
- Uses an adjustable `map_ratio` parameter to calibrate stopping conditions.
- Publishes `/stop_exploration` when exploration is considered complete.

---

# 2. Installation and Build Instructions

Clone the package into a ROS 2 workspace:

```bash
cd ~/YOURPATH/src
git clone https://gitarero.ecam.fr/charles.stelandre/AdvancedRobotics_Lab2.git
```
---

# 3. Usage
## 3.1 Running the autopilot
After 2. Installaiton and Build Instructions :
```bash
ros2 launch autopilot autopilot.launch.py
```
## 3.2 Configurable Parameters

All nodes support runtime tuning through ROS 2 parameters. You may modify parameters directly in the code or via a YAML configuration file.

### Obstacle Detector Parameters (`obstacle_detector.cpp`)

- **`min_distance (double)`**  
  Minimum distance at which an obstacle is considered dangerous.  
  **Default:** 0.5 meters

- **`sector_width_deg (int)`**  
  Angular width (in degrees) of the forward, left, and right sectors.  
  **Default:** 25 degrees

### Movement Controller Parameters (`movement_controller.cpp`)

- **`forward_speed (double)`**  
  Linear velocity when no obstacle is detected.  
  **Default:** 0.22 m/s

- **`turn_speed (double)`**  
  Angular velocity when turning to avoid obstacles.  
  **Default:** 0.8 rad/s

- **`debounce_cycles (int)`**  
  Number of consecutive detections required to confirm an obstacle.  
  **Default:** 3

### Exploration Manager Parameters (`exploration_manager.cpp`)

- **`map_ratio (double)`**  
  Defines the portion of the occupancy grid that must be explored before stopping the robot.  
  **Default:** 0.54

**Explanation:**  
The TurtleBot3 SLAM map may allocate a fixed-size occupancy grid larger than the actual environment.  
`map_ratio` calibrates the “usable” portion of the map. Typical values range from 0.40 to 0.70 depending on the world size and SLAM resolution.


# 4. Structure
## This architecture is to be followed :
autopilot/
├── src/
│   ├── obstacle_detector.cpp        # Processes LiDAR scans and computes obstacle detection and side clearances
│   ├── movement_controller.cpp     # Drives the robot using side-aware reactive obstacle avoidance
│   ├── exploration_manager.cpp     # Monitors map coverage and triggers exploration stop
├── launch/
│   ├── autopilot.launch.py         # Launch file to start all autopilot nodes
├── CMakeLists.txt                  # Build instructions for colcon
└── package.xml                     # ROS 2 package metadata and dependencies

# 5. Contacts

For any assistance, support, or questions regarding the autopilot, please contact:

**Email:** `charles.stelandre@ecam.fr`