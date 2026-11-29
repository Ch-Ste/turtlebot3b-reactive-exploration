# TurtleBot3 reactive exploration and map entropy

A small ROS 2 package that lets a TurtleBot3 Burger map an unknown arena on its own, using only its LiDAR
and a Cartographer SLAM map, plus a tool that scores how uncertain the resulting map is. I built it for
the Advanced Robotics course (EENG4, ECAM LaSalle) and compared it against a human teleoperating the same robot,
in Gazebo and on real hardware.

![RQT graph of the autopilot](docs/img/rqt_autopilot.png)

## What it does

- `obstacle_detector` splits each LiDAR scan into front, left and right sectors and publishes whether the front is blocked and how much room each side has.
- `movement_controller` drives straight, and turns toward the freer side when the front is blocked. A debounce filter avoids jitter on noisy scans.
- `exploration_manager` watches the SLAM map and stops the robot once the explored share of the arena passes a threshold.
- `tools/map_entropy.py` computes per-cell Shannon entropy of a saved map (`.yaml` + `.pgm`), after Stachniss et al.

It is deliberately a baseline: random, reactive wandering with no planner, to measure what the simplest approach costs.

## Results

Five runs per case, same start pose, tuned parameters.

| | Autopilot | Human teleop |
|---|---|---|
| Simulation, mapping time | 143.4 s mean (std 17.1) | 59.4 s mean (std 4.3) |
| Simulation, map entropy | 4300 bits mean | 4051 bits mean |
| Real robot, runs finished | 2 of 5 | 5 of 5 |

- On the decision matrix from the report (time 70%, accuracy 20%, ease of setup 10%) the autopilot scored 61 and the human 90.
- The autopilot's maps were about as certain as the human ones, but it took roughly 2.4x longer and varied more from run to run.
- On the real robot, the failed runs were caused by network delay on a router shared by about a dozen groups, not by the algorithm.

Full method, tuning tables and discussion: [docs/lab2_autonomous_exploration.md](docs/lab2_autonomous_exploration.md).
The earlier lab (SLAM with and without odometry, Nav2 goals and inflation radius) is summarised in
[docs/lab1_mapping_and_navigation.md](docs/lab1_mapping_and_navigation.md).

**Caveat on the entropy numbers.** The bit counts above come from my first version of the entropy script, which turned out to
weigh mostly unknown cells. The corrected default is in `tools/map_entropy.py`, and the original is kept as `--legacy`.
Details in [docs/entropy.md](docs/entropy.md).

## Quick start

Tested design target: Ubuntu 22.04, ROS 2 Humble, TurtleBot3 packages, Gazebo, real world arena made of wood planks, Physical TurtleBot3 Burger.

```bash
cd ~/ros2_ws/src
git clone https://github.com/Ch-Ste/turtlebot3-reactive-exploration.git autopilot
cd ~/ros2_ws && colcon build --packages-select autopilot
source install/setup.bash
```

In simulation, in separate terminals:

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py            # or your own world
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
ros2 launch autopilot autopilot.launch.py                           # use_sim_time:=false on the real robot
```

The robot wanders, the log prints `Explored: xx.x%`, and it stops when the threshold is reached.
To resume after a stop: `ros2 topic pub --once /stop_exploration std_msgs/msg/Bool "{data: false}"`.

### Calibrating `map_ratio` for a new world

The SLAM grid is larger than the arena, so the free-cell ratio never reaches 100%. Run once with
`completion_threshold` very high, note the final raw ratio in the log, then set `map_ratio` to that value.
The default (0.54) matches my simulated arena.

## Parameters

Set in [config/autopilot_params.yaml](config/autopilot_params.yaml), changeable at runtime with `ros2 param set`.

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| obstacle_detector | `min_distance` | 0.5 m | Front obstacle threshold |
| obstacle_detector | `sector_width_deg` | 25 | Width of the front, left and right sectors |
| movement_controller | `forward_speed` | 0.22 m/s | Burger maximum |
| movement_controller | `turn_speed` | 0.8 rad/s | Turn rate when blocked |
| movement_controller | `debounce_cycles` | 3 | Consecutive scans needed to flip the obstacle flag |
| exploration_manager | `map_ratio` | 0.54 | Free/total ratio of a fully mapped arena |
| exploration_manager | `completion_threshold` | 0.98 | Fraction of `map_ratio` at which to stop |

## Map entropy tool

```bash
pip install -r tools/requirements.txt
python tools/map_entropy.py path/to/map.yaml --save docs/img/my_map_entropy.png
python tools/map_entropy.py path/to/map.yaml --legacy       # method used in the lab reports
```

## Tests

```bash
colcon test --packages-select autopilot && colcon test-result --verbose   # C++ sector and debounce logic
pytest tools/tests -q                                                      # entropy tool
```

CI builds the package and runs both on every push (`.github/workflows/ci.yml`).

## Layout

```
include/autopilot/sector_logic.hpp   LiDAR sector split, turn choice, debounce (no ROS dependency)
src/                                 the three ROS 2 nodes
launch/  config/                     launch file and parameters
test/                                gtest for the sector logic
tools/                               map entropy script and its tests
docs/                                lab write-ups, entropy notes, figures
```

## Known limits

- Random exploration is slow. Frontier-based goals sent to Nav2 are the next step.
- No watchdog on stale LiDAR data, which hurts under network delay.
- Entropy is computed from saved trinary maps, so it mostly counts unknown cells.
- Simulation parameters were reused on the real robot without re-tuning.

## References

- C. Stachniss, G. Grisetti, W. Burgard, "Information Gain-based Exploration Using Rao-Blackwellized Particle Filters", RSS 2005. doi:10.15607/RSS.2005.I.009
- H. Carrillo, P. Dames, V. Kumar, J. A. Castellanos, "Autonomous robotic exploration using occupancy grid maps and graph SLAM based on Shannon and Renyi entropy", ICRA 2015. doi:10.1109/ICRA.2015.7139224
- ROBOTIS, [TurtleBot3 e-manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/)

## License

MIT, see [LICENSE](LICENSE).
