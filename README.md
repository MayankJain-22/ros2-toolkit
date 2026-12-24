# ros2-toolkit

A ROS 2 Jazzy workspace where I build robotics fundamentals from scratch, one project at a time. Each project produces reusable code, automated tests and measured results.

Everything here runs in **simulation** (turtlesim with a software plant model). There is no hardware.

## Status

| Project | Package(s) | Status |
|---|---|---|
| P0: Dev environment | `tk_hello` | done |
| P1: Node Zoo | `node_zoo`, `tk_interfaces` | done |
| P2: Turtlesim controllers | `turtle_ctrl` | done |
| P3 and later: diff-drive robot, SLAM, Nav2, arm kinematics, MoveIt 2 | not started | planned |

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy (`ros-jazzy-turtlesim` is needed for P2)
- `colcon` and `pytest` (installed with ROS 2 development tools)
- `python3-matplotlib` (only for the analysis scripts): `sudo apt install python3-matplotlib`

`setup/install_deps.sh` installs system dependencies. Read it before running it.

## Build and test

```bash
git clone https://github.com/MayankJain-22/ros2-toolkit.git
cd ros2-toolkit
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## Repository layout

```
src/
  basics/
    tk_hello/      P0: minimal rclpy node with a timer and a parameter
    node_zoo/      P1: publishers, subscribers, service, action, launch, QoS, rosbag2
    turtle_ctrl/   P2: PID, go-to-goal, waypoint following, pure pursuit
  common/
    tk_interfaces/ P1: custom interfaces (Countdown action)
results/           CSVs and plots, grouped by project
notes/             defense sheets and experiment notes
templates/         starter files for each node type, launch and parameter files
setup/             dependency install script
```

---

## P1: node_zoo

<!-- TODO(verify): confirm node, topic and service names against the code before publishing -->

A set of small nodes that exercise the core ROS 2 communication patterns:

- `sensor_sim`: publishes a simulated temperature, with the publish rate as a parameter.
- `monitor`: computes a moving average and raises an alarm above a threshold parameter.
- `countdown_server` and `countdown_client`: a `Countdown` action (from `tk_interfaces`) with feedback and cancel.
- A launch file with YAML parameters, a remap and a namespace.
- A QoS experiment (best-effort publisher with a reliable subscriber) and a rosbag2 record and replay.

```bash
ros2 launch node_zoo node_zoo.launch.py
```

See `notes/p1_defense_sheet.md` and `notes/qos_demo.md` for design decisions and the QoS findings.

---

## P2: turtle_ctrl

Controllers for turtlesim, written from scratch and compared with measurements:

1. **Go-to-goal:** P control on distance, PID on heading, speed limits, and speed scaled by `cos(heading error)`.
2. **Waypoint follower:** visits a list of points, switching to the next one inside a configurable switch radius.
3. **Pure pursuit:** chases a look-ahead point that slides along the path.

### Architecture

Turtlesim obeys velocity commands instantly, so the package adds a small `plant_lag` node. It applies a first-order lag and acceleration limits, which is closer to a real robot.

```
                 /turtle1/pose (turtlesim/msg/Pose)
   turtlesim ──────────────────────────────────────► controller
      ▲                                              (go_to_goal | waypoint_follower
      │                                               | pure_pursuit_node)
      │ /turtle1/cmd_vel                                     │
      │ (geometry_msgs/msg/Twist)                            │ /cmd_vel_raw (Twist)
      │                                                      ▼
      └─────────────────────────────────────────────── plant_lag
```

`trial_logger` subscribes to `/turtle1/pose` and `/turtle1/cmd_vel` and writes a CSV (`t, x, y, theta, goal_x, goal_y, v, w`) for the analysis scripts.

Control logic lives in plain Python modules with no ROS imports, so it can be unit-tested and reused. The nodes are thin wrappers around them.

| Module | Purpose |
|---|---|
| `pid.py` | PID with output clamp and integral anti-windup clamp |
| `angles.py` | `wrap_angle` into [-pi, pi] |
| `goto_controller.py` | go-to-goal law: PID heading, proportional speed, `cos` gating |
| `waypoint_tracker.py` | waypoint sequencing with switch radius, final tolerance and laps |
| `pure_pursuit.py` | look-ahead tracking with monotonic progress search |
| `path_utils.py` | cross-track error, polyline resampling, circle, square and rounded-square generators |

| Executable | Purpose |
|---|---|
| `go_to_goal` | drive to one (x, y) goal |
| `waypoint_follower` | follow a list of waypoints, exit when done |
| `pure_pursuit_node` | follow a path with pure pursuit, exit when done |
| `plant_lag` | actuator lag, acceleration limits and a watchdog that ramps velocity to zero when commands stop |
| `trial_logger` | CSV logger for experiments |

### Run

Launch files start turtlesim, `plant_lag` and the controller together:

```bash
ros2 launch turtle_ctrl waypoints.launch.py
ros2 launch turtle_ctrl pure_pursuit.launch.py
```

They start from turtlesim's default spawn point (5.54, 5.54). The experiment scripts below teleport to the path's start first.

To run a single controller by hand (three terminals, each with the workspace sourced):

```bash
ros2 run turtlesim turtlesim_node
ros2 run turtle_ctrl plant_lag
ros2 run turtle_ctrl go_to_goal --ros-args \
  -r /turtle1/cmd_vel:=/cmd_vel_raw -p goal_x:=8.0 -p goal_y:=8.0
```

Gains can be changed live, for example `ros2 param set /go_to_goal kd_ang 1.0`. Use a decimal point for float parameters.

### Parameters (defaults)

| Node | Parameters |
|---|---|
| `go_to_goal` | `goal_x` 8.0, `goal_y` 8.0, `k_lin` 1.5, `kp_ang` 6.0, `ki_ang` 0.0, `kd_ang` 1.0, `v_max` 2.0, `w_max` 4.0, `tolerance` 0.1 |
| `waypoint_follower` | `waypoints` (flat array `[x0, y0, x1, y1, ...]`, each coordinate in [1, 10]), `switch_radius` 0.5, `tolerance` 0.1, `laps` 2 (0 means loop forever), plus the gains and limits above |
| `pure_pursuit_node` | `path_type` (`square`, `circle`, `rounded_square` or `custom`), `laps` 2, `path` (flat array for `custom`), `lookahead` 0.6 (the YAML uses 1.2), `v_cmd` 2.0, `w_max` 4.0, `tolerance` 0.1 |
| `plant_lag` | `tau` 0.3 s, plus acceleration limits <!-- TODO(verify): list the plant_lag parameter names and defaults --> |

### Reproduce the experiments

The run scripts do not start turtlesim or `plant_lag`. Start both first (for example in two terminals), with the workspace sourced.


| Experiment | Run | Analyze |
|---|---|---|
| Heading gains: 10 start poses, P-only vs PD | `run_trials.py` (sweeps: `tune_sweep.py`) | `analyze_trials.py` |
| Waypoint follower, switch radius 0.1, 0.5, 1.0 | `run_waypoint_experiment.py` | `analyze_waypoints.py` |
| Pure pursuit look-ahead sweep, square and circle | `run_pure_pursuit_experiment.py` | `analyze_pure_pursuit.py` |
| Rounded square, pure pursuit vs waypoint follower | `run_rounded_square.py` | (built into the script) |

```bash
python3 src/basics/turtle_ctrl/scripts/run_trials.py
python3 src/basics/turtle_ctrl/scripts/analyze_trials.py results/p2/trials
```

### Results

All numbers come from the CSVs in the `results/p2/` folders. Setup: `v_max` = 2 m/s, `w_max` = 4 rad/s, `plant_lag` with `tau` = 0.3 s. Cross-track error (CTE) is the distance to the nearest segment of the reference path. Each configuration was run once.

#### 1. Heading control: P-only vs PD

10 start poses, goal (8, 8). Gains: P-only `kp` = 6, `kd` = 0. PD `kp` = 6, `kd` = 1.0. `ki` = 0 in both, because the data showed no need for an integral term.

| Metric (mean over poses) | P-only | PD |
|---|---:|---:|
| Heading overshoot (rad) | 0.392 | 0.044 |
| Turn settling time (s) | 1.94 (1 DNF) | 0.82 |
| Position settling time (s) | 3.73 | 3.69 |
| Mean path deviation (m) | 0.020 | 0.014 |
| Max path deviation (m) | 0.147 | 0.093 |

Heading metrics cover the 7 poses that need a turn. Position settling time is unchanged because it is set by `v_max`, not by the heading loop.

#### 2. Waypoint follower: switch radius

2-lap square, start (2, 2).

| Switch radius (m) | 2-lap time (s) | Mean CTE (m) | Max CTE (m) |
|---:|---:|---:|---:|
| 0.1 | 31.74 | 0.085 | 0.237 |
| 0.5 | 28.46 | 0.019 | 0.100 |
| 1.0 | 25.95 | 0.137 | 0.328 |

These times run until speed drops below 0.05 m/s, so they include the stopping tail. With the first-arrival end rule used in section 4, radius 0.5 gives 27.65 s and radius 1.0 gives 25.23 s.

#### 3. Pure pursuit: look-ahead sweep

| L (m) | Square 2 laps: time (s) | Mean CTE | Max CTE | Circle r = 3: time (s) | Mean CTE | Max CTE |
|---:|---:|---:|---:|---:|---:|---:|
| 0.3 | diverged | n/a | n/a | tracking failed | 0.605 | 2.094 |
| 0.6 | diverged | n/a | n/a | 9.71 | 0.003 | 0.009 |
| 1.0 | 24.24 | 0.095 | 0.260 | 9.84 | 0.005 | 0.014 |
| 1.5 | 23.76 | 0.114 | 0.292 | 9.92 | 0.008 | 0.021 |

The square runs at L = 0.3 and 0.6 diverged until the turtle hit the arena wall, so their CTE values only reflect the distance to the wall and are not reported.

#### 4. Pure pursuit vs waypoint follower

Sharp-cornered square, 2 laps:

| Controller | Time (s) | Mean CTE (m) | Max CTE (m) |
|---|---:|---:|---:|
| Pure pursuit, L = 1.0 | 24.24 | 0.095 | 0.260 |
| Waypoint follower, r = 0.5 | 27.65 | 0.014 | 0.104 |
| Waypoint follower, r = 1.0 | 25.23 | 0.142 | 0.347 |

Rounded square (corner radius 1.2 m), 2 laps:

| Controller | Time (s) | Mean CTE (m) | Max CTE (m) |
|---|---:|---:|---:|
| Pure pursuit, L = 1.0 | 22.85 | 0.060 | 0.147 |
| Waypoint follower, r = 0.5 | 32.11 | 0.015 | 0.041 |

The follower is slow on the rounded square mainly because its speed is proportional to the distance to the next waypoint, which throttles it on closely spaced waypoints. Pure pursuit holds constant speed.

### Findings

- **A derivative term on the heading loop** cut heading overshoot about 9x and turn settling time by more than half. It did not change position settling time.
- **Scaling forward speed by `cos(heading error)`** removed the curved path the turtle took when the goal was beside or behind it.
- **Smaller switch radius did not give the smallest error.** With lag, the turtle overshoots small-radius corners. The best accuracy was at 0.5 m and the shortest time at 1.0 m. The best radius depends on speed and lag, so it is not a universal value.
- **Pure pursuit has a stability limit set by the look-ahead distance.** A linearized model with a first-order lag predicts stability only when `L > v * tau`. With v = 2 m/s and tau = 0.3 s that is 0.6 m, which matches the sweep: 0.3 m diverged and 0.6 m diverged on the square. I have not yet tested the prediction by changing `tau`.
- **A waypoint follower tracks points, not the path between them.** Its legs are straight lines from wherever the previous corner left the robot to the next waypoint.
- **A sharp-cornered square is the wrong test for pure pursuit,** because cutting corners is how it works. On smooth paths it is faster, but both stable look-ahead values weave along straight edges, so its accuracy was lower than the follower's in every comparison here.

### Known limitations

- The derivative term differentiates the wrapped heading error, which jumps near +/-pi. Clamping hides it at the current gains, and the test poses avoid exactly pi. An angle-aware derivative or the measured yaw rate would fix it.
- The unit tests simulate a robot without lag, so they pass at look-ahead values that are unstable on the lagged plant.
- Pure pursuit does not slow down for tight curvature or large heading error, and its progress search uses a 2 m forward window that can lose a robot that strays far from the path.
- The waypoint follower's distance-proportional speed applies at every waypoint, not only the last.
- One run per configuration, with no repeats, so small differences are not statistically supported.
- All results depend on the simulated plant (`tau`, acceleration limits) and on `v_max`.

---

## Roadmap

Planned next: a diff-drive robot in Gazebo Harmonic with `ros2_control`, odometry and sensing, a behavior layer, SLAM Toolbox and AMCL, Nav2, then arm kinematics, `ros2_control` for an arm, MoveIt 2, and a pick-and-place project.

## License

See `LICENSE`.
