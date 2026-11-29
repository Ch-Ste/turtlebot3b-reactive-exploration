# Lab 2: reactive autonomous exploration vs human teleoperation

Course: Advanced Robotics, ECAM, November 2025. Code: this repository.

## Question

Can a simple autopilot replace a human teleoperating the TurtleBot3 to map an arena, and how much
does it cost in time and in map quality?

A smarter robot would pick targets (frontier exploration plus a path planner). I chose the opposite
on purpose: a random-wander, "early Roomba" baseline, to see how far reactive behaviour alone goes.

## Design

![RQT graph of the autopilot](img/rqt_autopilot.png)

- `obstacle_detector` reads `/scan` and publishes `/obstacle_detected` (front), `/left_clearance`, `/right_clearance`.
- `movement_controller` drives forward, and turns toward the side with more clearance when the front is blocked.
  A 3-cycle debounce stops it from flip-flopping on LiDAR noise.
- `exploration_manager` reads `/map` and publishes `/stop_exploration` when the explored ratio
  passes a threshold calibrated on the world (about 53-54% of the grid in the simulated arena,
  the rest is empty space outside the arena walls).

Teleoperation for the human runs used `turtlebot3_teleop`:

![RQT graph of the teleoperation](img/rqt_teleop.png)

## Tuning (one parameter at a time, simulation)

| Parameter | Tried | Kept | Why |
|---|---|---|---|
| Obstacle distance (m) | 0.2, 0.4, 0.5, 0.8 | 0.5 | 0.2 and 0.4 hit obstacles, 0.8 turned too early and got stuck. Only 0.5 finished (1:40). |
| Sector width (deg) | 10, 20, 25, 30 | 25 | Best turn decisions, 1:36. |
| Turn speed (rad/s) | 0.6, 0.8, 0.9, 1.2, 1.8 | 0.8 | Precise enough, 1:58. Faster turns blurred obstacle borders in the map. |
| Forward speed (m/s) | 0.2, 0.22, 0.3 | 0.22 | Robot maximum, 1:44. 0.3 is above the hardware limit. |

Parameters were tuned independently. Interactions between them were not studied (no design of experiments, lack of time).

## Results: simulation (5 runs each)

| | Mapping time | Map entropy (legacy metric) |
|---|---|---|
| Autopilot | 143.4 s mean (148 s median, std 17.1 s) | 4300 bits mean (std 328) |
| Human | 59.4 s mean (60 s median, std 4.3 s) | 4051 bits mean (std 48) |

Decision matrix (weights: time 70%, map accuracy 20%, ease of setup 10%): autopilot 61, human 90.
The gap is 29 points, inside the 40% efficiency loss I set as the limit for calling the robot reliable.

- The human is about 2.4x faster, mainly in tight corners and long corridors, where planning avoids redundant moves.
- Entropy is close between the two. The autopilot has a higher variance in both time and entropy,
  because it takes a different path from the same start pose. The metric has the limits described in `entropy.md`.
- The autopilot sometimes drove to central obstacles because they were the only boundaries in LiDAR range.

Entropy maps, run 1 (autopilot, then human), simulation:

![Autopilot map entropy, run 1](img/entropy_robot_test1.png)
![Human map entropy, run 1](img/entropy_human_test1.png)

The other runs are in `img/`.

## Results: physical robot

Only 2 of 5 autopilot runs finished (24 s and 38 s, 3484 and 3294 bits). The human finished 5 of 5
(16 to 31 s). The arena was much smaller than the simulated one, so both were fast and comparable.

The other 3 autopilot runs failed because of the network, not the algorithm. The robot streams the scan
to a laptop which sends velocity commands back, and with about a dozen groups on one old router the round trip delay
grew until the robot could not react in time. A real deployment needs a dedicated link, or the
nodes need to run on the robot itself.

## Limits and next steps

- Random exploration is wasteful. Frontier-based exploration (free cells next to unknown cells,
  nearest first) sent to Nav2 as goals is the obvious upgrade.
- The stop threshold needs a calibration run in each new world.
- No watchdog on stale `/scan` data. Under network delay, the robot keeps executing old commands.
- Entropy should be computed on `/map`, not on saved PGM files (see `entropy.md`).
- Physical tests used the simulation parameters without re-tuning.
