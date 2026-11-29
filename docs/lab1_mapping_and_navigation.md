# Lab 1: ROS 2 basics, SLAM mapping, Nav2 navigation

Course: Advanced Robotics (Robotics & Automation pathway), ECAM, October 2025.

The aim was to understand how a robot interacts with its environment through ROS 2:
nodes, topics, services, then mapping with SLAM and navigating on the resulting map.
This lab used the stock TurtleBot3 Cartographer and Navigation2 launch files, so there
is no custom code for it in this repository. The only script from this lab is the
entropy tool in `tools/`.

## Setup

- TurtleBot3 Burger (Raspberry Pi 3, ARM Cortex-M7 MCU board, Dynamixel X-series servos, LDS-02 LiDAR, IMU).
- Ubuntu 22.04 laptop, ROS 2 Humble, `rmw_cyclonedds_cpp`.
- Robot and laptop on a shared D-Link DIR-615 router, one `ROS_DOMAIN_ID` per robot/laptop pair,
  link checked with ping, robot reached over SSH. About a dozen groups shared the router.

## What was done

1. Bringup, then exploration of nodes, topics (`/scan`, `/imu`, `/odom`, `/cmd_vel`) and services
   (a `/sound` service call as a test).
2. Keyboard teleoperation combined with Cartographer, with and without odometry/IMU.
3. Map assessment with per-cell Shannon entropy (see `entropy.md`).
4. Navigation: 2D Pose Estimate, goal in RViz, global planner on the grid, and the effect of the
   inflation radius.

## Results

Mapping, with and without odometry (one run each):

| | Total entropy | Mean per cell |
|---|---|---|
| With odometry | 3834.26 bits | 0.6907 bits |
| Without odometry | 3159.52 bits | 0.6848 bits |

The map without odometry visibly had unclear obstacles, distorted borders and misalignment.
The entropy did not show it: the with-odometry map scored higher, and the mean per cell barely
changed. I put this down to noise (different robot motion, other robots moving in the room), but
with one run each, and the legacy metric described in `entropy.md`, I would not draw a conclusion
from these two numbers. The visual comparison is the more reliable result here.

Navigation, same start pose and goal each time, odometry map only:

| Inflation radius | Obstacle | Time | Collision | Reached goal |
|---|---|---|---|---|
| 0.5 | none | 24 s | no | yes |
| 0.5 | placed on the path | 64 s | no | yes, replanned around it |
| 0.2 | placed on the path | n/a | yes | no |

With a small inflation radius the planner leaves too little margin and the robot hit a simple
obstacle. With a larger one it went around. These are single runs.

## Observations

- Other robots' LiDARs scanning at the same rate caused some light interference.
- The old router added visible delay with this many robots, without a noticeable effect on the measurements.
- Not done, for lack of time: navigation on the map built without odometry.
