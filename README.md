# ROS 2 Toolkit

Personal collection of reusable ROS 2 packages, templates, notes and setup scripts,
built project by project (software-only, ROS 2 Jazzy + Gazebo Harmonic).

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3, colcon, Git

Dev tools can be installed with `setup/install_deps.sh`.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotics/ros2-toolkit
colcon build --symlink-install
source install/setup.bash
```

## Packages

| Package | Type | Purpose |
|---|---|---|
| `tk_hello` | ament_python | P0: first rclpy node (timer + parameter) |
| `tk_interfaces` | ament_cmake | Custom interfaces (`Countdown.action`) |
| `node_zoo` | ament_python | P1: pub/sub, service, action, parameters, launch, QoS, tests |

## P1: Node Zoo

A small sensor pipeline that exercises the core ROS 2 communication primitives.

| Node | Role |
|---|---|
| `sensor_sim` | Publishes `std_msgs/Float32` on `temperature` (sine + Gaussian noise). QoS: BEST_EFFORT, depth 10. Parameters `publish_rate_hz`, `base_temp`, `noise_std`; the rate can be changed at runtime and invalid values are rejected by a parameter callback |
| `monitor` | Subscribes to `temperature`, publishes the rolling mean on `temperature_avg` (`Float32`) and an alarm flag on `alarm` (`Bool`). Service `reset_stats` (`std_srvs/Trigger`) clears the window |
| `countdown_server` | Action server `countdown` (`tk_interfaces/action/Countdown`) with feedback and cancel, using a `ReentrantCallbackGroup` and `MultiThreadedExecutor` |
| `countdown_client` | Sends a goal, cancels it after about 3 s, prints the final status |

The rolling-mean maths lives in `node_zoo/stats.py` and has no `rclpy` import, so it is
unit-tested without starting ROS.

### Run

```bash
ros2 launch node_zoo node_zoo.launch.py rate:=8.0
```

Everything runs in namespace `p1`; `temperature` is remapped to `sensors/temperature`.

```bash
ros2 topic list                                  # /p1/sensors/temperature, /p1/temperature_avg, /p1/alarm
ros2 service call /p1/reset_stats std_srvs/srv/Trigger
ros2 param set /p1/sensor_sim publish_rate_hz 10.0     # accepted
ros2 param set /p1/sensor_sim publish_rate_hz -1.0     # rejected
ros2 run node_zoo countdown_client
```

Pass the rate as a float (`8.0`, not `8`): the parameter is declared as a double.

### Test

```bash
colcon test --packages-select node_zoo tk_interfaces
colcon test-result --verbose
```

### rosbag2

A short recording of `/p1/sensors/temperature` (24 messages, about 11.5 s, MCAP storage)
was used to replay data through `monitor`. Bags are not committed (see `.gitignore`);
record your own with:

```bash
ros2 bag record -o bags/run1 /p1/sensors/temperature
ros2 bag play bags/run1
```

## Repository layout

- `src/`: ROS 2 packages
- `templates/`: copy-and-edit skeletons (publisher, subscriber, service, action server, launch, params)
- `notes/`: learning notes and defense sheets
- `setup/`: environment setup scripts

## Roadmap

| Phase | Projects |
|---|---|
| A: Foundations | P0 dev environment (done), P1 Node Zoo (this repo), P2 turtlesim controllers, P3 own diff-drive robot, P4 odometry and sensing, P5 behavior layer |
| B: SLAM and navigation | P6 mapping, P7 localization, P8 Nav2, P9 capstone I (Transcend in simulation + C++ Nav2 plugin) |
| C: Arm manipulation | P10 arm kinematics, P11 arm + ros2_control, P12 MoveIt 2, P13 capstone II (pick-and-place) |

## License

MIT, see `LICENSE`.
