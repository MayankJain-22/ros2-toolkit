
# ROS 2 Toolkit

It is a personal collection of reusable ROS 2 packages, templates, notes and development tools.

## Purpose

To develop professional ROS 2 skills and build reusable components for robotics projects.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3
- Colcon
- Git

## Quick Start

```bash
source /opt/ros/jazzy/setup.bash

cd ~/robotics/ros2-toolkit

colcon build --symlink-install

source install/setup.bash

ros2 run tk_hello hello_node
```

## Repository Layout

- src/: ROS 2 packages
- templates/: Reusable templates
- notes/: Learning notes
- setup/: Environment setup scripts

## Roadmap (Planned Till Now)

P0 - ROS 2 workspace and first package
P1 - Publishers and subscribers
P2 - Services and clients
P3 - ROS 2 parameters
P4 - Launch files
P5 - Custom interfaces
P6 - TF2
P7 - URDF and Xacro
P8 - ros2_control
P9 - Sensor integration
P10 - Navigation 2
P11 - SLAM
P12 - Gazebo simulation
P13 - Docker integration
