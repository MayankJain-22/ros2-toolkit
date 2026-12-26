# ros2-toolkit

A ROS 2 Jazzy workspace where I build robotics fundamentals from scratch, one project at a time. Each project produces reusable code, automated tests and measured results.

Everything here runs in **simulation** (turtlesim with a software plant model, and Gazebo Harmonic for mobile robotics). There is no hardware.

## Status

| Project | Package(s) | Status |
|---|---|---|
| P0: Dev environment | `tk_hello` | done |
| P1: Node Zoo | `node_zoo`, `tk_interfaces` | done |
| P2: Turtlesim controllers | `turtle_ctrl` | done |
| P3: Diff-drive robot | `tkbot_description`, `tkbot_bringup` | done |
| P4: Odometry, EKF & wall follower | `tkbot_odometry`, `tk_utils` | done |
| P5 and later: Behavior layer, SLAM, Nav2, arm kinematics, MoveIt 2 | not started | planned |

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy (`ros-jazzy-turtlesim` for P2; Gazebo Harmonic + `ros2_control` packages for P3; `robot_localization` for P4)
- `colcon` and `pytest` (installed with ROS 2 development tools)
- Analysis scripts (P2 & P4): `sudo apt install python3-matplotlib python3-numpy`
- P3 packages:
  ```bash
  sudo apt install ros-jazzy-xacro ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-gz-ros2-control ros-jazzy-ros-gz ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-tools liburdfdom-tools
  ```
- P4 packages:
  ```bash
  sudo apt install ros-jazzy-robot-localization
  ```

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
    tk_hello/           P0: minimal rclpy node with a timer and a parameter
    node_zoo/           P1: publishers, subscribers, service, action, launch, QoS, rosbag2
    turtle_ctrl/        P2: PID, go-to-goal, waypoint following, pure pursuit
  common/
    tk_interfaces/      P1: custom interfaces (Countdown action)
    tk_utils/           P4: shared ROS-free PID and angle wrapping utilities
  mobile/
    tkbot_description/  P3: URDF/Xacro model, sensor frames, RViz display, URDF tests
    tkbot_bringup/      P3: Gazebo Harmonic world, ros2_control config, bridge, sim launch
    tkbot_odometry/     P4: wheel odometry, noise injection, EKF fusion, wall follower, bag analysis
results/                CSVs and plots, grouped by project
notes/                  defense sheets and experiment notes
templates/              starter files for each node type, launch and parameter files
setup/                  dependency install script
```

---

## P1: node_zoo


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
| `plant_lag` | `tau` 0.3 s, `a_max` 4.0, `alpha_max` 8.0, `watchdog_timeout` 0.5 |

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

![Trajectories from the 10 start poses](results/p2/trials/trajectories_grid.png)

![Heading Kp sweep](results/p2/trials/sweep_kp.png)

![Heading Kd sweep at Kp = 6](results/p2/trials/sweep_kd_kp6.0.png)

#### 2. Waypoint follower: switch radius

2-lap square, start (2, 2).

| Switch radius (m) | 2-lap time (s) | Mean CTE (m) | Max CTE (m) |
|---:|---:|---:|---:|
| 0.1 | 31.74 | 0.085 | 0.237 |
| 0.5 | 28.46 | 0.019 | 0.100 |
| 1.0 | 25.95 | 0.137 | 0.328 |

These times run until speed drops below 0.05 m/s, so they include the stopping tail. With the first-arrival end rule used in section 4, radius 0.5 gives 27.65 s and radius 1.0 gives 25.23 s.

![Waypoint follower: switch radius](results/p2/waypoints/waypoints_comparison.png)

#### 3. Pure pursuit: look-ahead sweep

| L (m) | Square 2 laps: time (s) | Mean CTE | Max CTE | Circle r = 3: time (s) | Mean CTE | Max CTE |
|---:|---:|---:|---:|---:|---:|---:|
| 0.3 | diverged | n/a | n/a | tracking failed | 0.605 | 2.094 |
| 0.6 | diverged | n/a | n/a | 9.71 | 0.003 | 0.009 |
| 1.0 | 24.24 | 0.095 | 0.260 | 9.84 | 0.005 | 0.014 |
| 1.5 | 23.76 | 0.114 | 0.292 | 9.92 | 0.008 | 0.021 |

The square runs at L = 0.3 and 0.6 diverged until the turtle hit the arena wall, so their CTE values only reflect the distance to the wall and are not reported.

![Pure pursuit: look-ahead sweep](results/p2/pure_pursuit/pure_pursuit_trajectories.png)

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

![Rounded square comparison](results/p2/rounded_square/rounded_square_comparison.png)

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

## P3: tkbot

A custom two-wheel differential-drive robot built from scratch in Xacro/URDF, driven via `ros2_control` (`diff_drive_controller`), and simulated in Gazebo Harmonic with GPU lidar, IMU and RGB camera bridged to ROS 2. This robot is the shared platform for P4 through P9.

### Architecture

The robot model (`tkbot_description`) is decoupled from simulation bringup (`tkbot_bringup`). `sim.launch.py` passes the controller YAML path into `tkbot.urdf.xacro` via a `controllers_file` xacro argument so the description package has no dependency on bringup.

```
teleop_twist_keyboard (TwistStamped, manual)
  → /diff_drive_controller/cmd_vel
  → diff_drive_controller (100 Hz, gz_ros2_control)
  → wheel joints (Gazebo Harmonic)
  → /odom + odom → base_footprint TF

Gazebo sensors (gpu_lidar, imu, camera) + /clock
  → ros_gz_bridge (config/bridge.yaml)
  → /scan (10 Hz), /imu (100 Hz), /camera/image_raw (30 Hz), /camera/camera_info
```

| Package | Contents |
|---|---|
| `tkbot_description` | `tkbot.urdf.xacro`, `inertials.xacro`, `wheel.xacro`, `sensors.xacro`, `ros2_control.xacro`, `display.launch.py`, `tkbot.rviz`, `test_urdf.py` |
| `tkbot_bringup` | `room.sdf` (8 m x 8 m enclosed room with 3 obstacle boxes), `controllers.yaml`, `bridge.yaml`, `sim.launch.py` |

### Run

Inspect the URDF and wheel joints in RViz without Gazebo:

```bash
ros2 launch tkbot_description display.launch.py
```

Launch the Gazebo Harmonic simulation (world, `robot_state_publisher`, robot spawn, `ros_gz_bridge`, `joint_state_broadcaster` and `diff_drive_controller`):

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  ros2 launch tkbot_bringup sim.launch.py
```

`sim.launch.py` starts neither RViz nor teleop. Start them in separate terminals with `use_sim_time:=true`:

```bash
# RViz (set Fixed Frame to odom; add LaserScan on /scan and Image on /camera/image_raw)
rviz2 -d src/mobile/tkbot_description/rviz/tkbot.rviz --ros-args -p use_sim_time:=true

# Teleop (Jazzy diff_drive_controller expects TwistStamped)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p use_sim_time:=true \
  -r /cmd_vel:=/diff_drive_controller/cmd_vel
```

Run the automated URDF/inertial tests:

```bash
colcon test --packages-select tkbot_description
colcon test-result --test-result-base build/tkbot_description --all
```

### Results

- **Static stability:** Robot settled onto the floor and remained level and still for 60 s of sim time with zero drift.
- **1 m straight odometry:** Gazebo `x = 0.99953 m` vs. `/odom` `x = 0.99949 m` (`+0.037 mm`, `0.004%` error; `0.00°` yaw error).
- **Yaw calibration (quarter-turn test, away from +/-180° wrap):** At the nominal center-to-center `wheel_separation: 0.23 m`, `/odom` under-estimated rotation by `12.0%`. Because the `0.03 m`-wide flat cylindrical wheels make primary contact near their inner edges (`0.23 - 0.03 = 0.20 m`), calibrating `wheel_separation: 0.20 m` reduced yaw error by ~20x:

| Run | `wheel_separation` | Gazebo yaw (truth) | `/odom` yaw | Error (`truth - odom`) | Relative error |
|---|---:|---:|---:|---:|---:|
| Before | 0.23 m | 1.8445 rad (105.68°) | 1.6231 rad (93.00°) | +0.2214 rad (+12.69°) | -12.0% |
| After | 0.20 m | 1.6017 rad (91.77°) | 1.6120 rad (92.36°) | -0.0104 rad (-0.59°) | +0.65% |

- **Sensors & TF:** `/scan` publishes at ~10 Hz (sim time) in `lidar_link` and aligns with the room walls and boxes; `/imu` publishes at ~100 Hz in `imu_link`; `/camera/image_raw` publishes at ~30 Hz (640x480) in `camera_optical_frame`. `tf2_tools view_frames` confirms one connected TF tree rooted at `odom`.

### Findings & known limitations

- **Wrapped angles hide full turns:** An initial 360° spin appeared close to 0° after wrapping; switching to a ~90° turn isolated the `12.0%` under-estimate cleanly and supported a `0.20 m` effective track width.
- **Open-loop `odom` still drifts over long loops:** Even after calibrating `wheel_separation`, pure wheel odometry accumulates heading and position drift over repeated turns. Per REP 105, `odom → base_footprint` remains continuous for local control, while IMU fusion (EKF) and `map → odom` (SLAM/AMCL in later projects) correct global drift.
- **Caster model:** The caster is a fixed low-friction sphere (`mu1 = mu2 = 0.001`) rather than a trailing swivel joint, trading mechanical realism for solver stability.

See `notes/p3_defense_sheet.md` for full design trade-offs, derivations and test notes.

---

## P4: tkbot_odometry

Custom midpoint-integrated wheel odometry, deterministic sensor noise injection, `robot_localization` EKF sensor fusion, and a reactive lidar wall follower for `tkbot`, benchmarked against Gazebo ground truth across three repeatable autonomous runs.

### Architecture

Core math (`DiffDriveOdometry`, `WheelNoiseModel`, `ImuNoiseModel`, `sector_min_range`) lives in ROS-free Python modules under `tkbot_odometry/`, reusing `PID` and `wrap_angle` from `tk_utils` so every algorithm is unit-tested independently of `rclpy`. `diff_drive_controller` sets `enable_odom_tf: false` and `wheel_odom` publishes no TF, leaving `ekf_filter_node` as the single broadcaster of `odom → base_footprint` at 50 Hz.

```
/joint_states ──► sensor_noise ──► /joint_states/noisy ──► wheel_odom ──► /wheel/odom (no TF) ──┐
                  (seeded RNGs)                                                                  ├──► ekf_filter_node ──► /odometry/filtered
/imu          ──► sensor_noise ──► /imu/noisy ───────────────────────────────────────────────────┘    (50 Hz, 2D mode)     + TF: odom -> base_footprint

/scan         ──► wall_follower (3-state FSM + PID + 0.5 s watchdog) ──► /diff_drive_controller/cmd_vel
/ground_truth ──► (Gazebo OdometryPublisher — offline bag scoring only, never fused)
```

| Module / Executable | Purpose |
|---|---|
| `diff_drive_odom.py` / `wheel_odom` | Midpoint (RK2) differential-drive odometry from named `/joint_states` (`r = 0.05 m`, `b = 0.20 m`) |
| `noise_models.py` / `sensor_noise` | Independent seeded wheel scale/Gaussian noise (`1.015` / `0.985`, `σ = 0.002 rad`) and IMU gyro bias/noise (`+0.002 rad/s`, `σ = 0.005 rad/s`) |
| `config/ekf.yaml` + `odometry.launch.py` | 50 Hz 2D EKF fusing `/wheel/odom` (`vx`, `vy = 0`) and `/imu/noisy` (`vyaw`) |
| `scan_utils.py` / `wall_follower` | 3-state right-wall follower (`FIND_WALL`, `FOLLOW_WALL`, `TURN_LEFT`) using `tk_utils.PID` and a scan watchdog |
| `scripts/analyze_bags.py` | Offline rosbag2 evaluator aligning trajectories at `t0`, computing unwrapped yaw/position drift, and generating plots and CSV/Markdown tables |

### Run

Start Gazebo in Terminal 1, the odometry + EKF stack in Terminal 2, and the wall follower in Terminal 3:

```bash
# Terminal 1: Gazebo simulation
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  ros2 launch tkbot_bringup sim.launch.py

# Terminal 2: sensor_noise + wheel_odom + robot_localization EKF
ros2 launch tkbot_odometry odometry.launch.py seed:=42

# Terminal 3: autonomous lidar wall follower
ros2 run tkbot_odometry wall_follower --ros-args -p use_sim_time:=true
```

To record and evaluate a drift benchmark bag:

```bash
ros2 bag record --use-sim-time -o bags/p4_run1 \
  /ground_truth /wheel/odom /odometry/filtered /imu/noisy /scan

python3 src/mobile/tkbot_odometry/scripts/analyze_bags.py \
  bags/p4_run1 bags/p4_run2 bags/p4_run3
```

Run the unit tests and linters (12 unit tests across `test_diff_drive_odom`, `test_noise_models`, and `test_scan_utils` plus `flake8`/`pep257`):

```bash
colcon test --packages-select tk_utils tkbot_odometry
colcon test-result --test-result-base build/tkbot_odometry --verbose
```

### Results

Three independent ~136 s autonomous wall-following laps (`29.40 m` mean path length, seeds `42`, `43`, `44`) were recorded in Gazebo and scored against `/ground_truth`. `wall_follower` was also verified collision-free for 5.5 minutes (~3 full laps / 11 consecutive corners).

| Run | Estimator | Distance (m) | Final Pos Err (m) | Final Yaw Err (deg) | Pos RMSE (m) | Error / m (m/m) |
|---|---|---:|---:|---:|---:|---:|
| `p4_run1` (seed 42) | `wheel_only` | 29.39 | 16.454 | 244.38 | 11.375 | 0.5598 |
| `p4_run1` (seed 42) | `ekf` | 29.39 | 0.799 | 16.30 | 0.643 | 0.0272 |
| `p4_run2` (seed 43) | `wheel_only` | 29.38 | 16.962 | 250.54 | 11.704 | 0.5774 |
| `p4_run2` (seed 43) | `ekf` | 29.38 | 0.806 | 15.98 | 0.639 | 0.0274 |
| `p4_run3` (seed 44) | `wheel_only` | 29.43 | 16.400 | 249.83 | 11.555 | 0.5572 |
| `p4_run3` (seed 44) | `ekf` | 29.43 | 0.788 | 16.05 | 0.647 | 0.0268 |
| **Mean** | **`wheel_only`** | **29.40** | **16.605** | **248.25** | **11.545** | **0.5648** |
| **Mean** | **`ekf`** | **29.40** | **0.798** | **16.11** | **0.643** | **0.0271** |

- **Final position error:** reduced by **20.8x (95.2%)** (`16.605 m` → `0.798 m`).
- **Position RMSE:** reduced by **18.0x (94.4%)** (`11.545 m` → `0.643 m`).
- **Unwrapped yaw error:** reduced by **15.4x (93.5%)** (`248.25°` → `16.11°`).

#### Aligned Trajectories (Ground Truth vs. Wheel-Only vs. EKF)

![P4 Aligned Trajectories](results/p4/p4_trajectories.png)

#### Position Error Over Time

![P4 Position Error vs Time](results/p4/p4_position_error.png)

### Findings & known limitations

- **Gain depends on the injected noise regime:** The ~20.8x position improvement is specific to the configured `±1.5%` wheel scale mismatch vs. `+0.002 rad/s` IMU gyro bias. Because the EKF takes yaw rate solely from `/imu/noisy` (ignoring wheel-derived yaw), it rejects the wheel scale error directly; the three seeds (`42`, `43`, `44`) varied only the stochastic Gaussian jitter while keeping the deterministic scale error and gyro bias fixed.
- **Unbounded residual drift from unmodeled gyro bias:** `robot_localization`'s 15-state EKF does not estimate gyro bias. Over ~136 s, `+0.002 rad/s` integrates to `~15.6°` (closely matching the observed `16.11°` mean yaw error) and visibly rotates the blue EKF square relative to ground truth. Removing this requires global loop closure or localization (SLAM in P6 and AMCL in P7).
- **Planar, no-slip assumption:** `two_d_mode: true` and tight `vy` covariance break on slopes or heavy lateral wheel slip.
- **Reactive wall follower:** Tracks convex room perimeters reliably but has no global map or recovery for narrow dead-ends.

See `notes/p4_defense_sheet.md` and `results/p4/drift_report.md` for full derivations, failure modes and metrics.

---

## Roadmap

Planned next: a behavior layer (P5), SLAM Toolbox (P6), AMCL (P7) and Nav2 (P8), then arm kinematics, `ros2_control` for an arm, MoveIt 2, and a pick-and-place project.

## License

See `LICENSE`.
