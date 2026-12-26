# P3 Defense Sheet: tkbot differential-drive simulation

## Architecture

```
teleop → diff_drive_controller → wheel velocity commands → Gazebo
wheel states → diff_drive_controller → /odom and odom TF
wheel states → joint_state_broadcaster → /joint_states → robot_state_publisher → TF
Gazebo sensors → ros_gz_bridge → /scan, /imu, /camera/*
```

`tkbot_description` defines what the robot is. `tkbot_bringup` defines how to simulate it. The controller file path is passed in as a xacro argument, so the description does not depend on the bringup package.

## TF ownership

| Transform | Publisher |
|---|---|
| `odom → base_footprint` | `diff_drive_controller` |
| `base_link → wheels` | `robot_state_publisher`, from `/joint_states` |
| Fixed frames | `robot_state_publisher`, from the URDF |

## Design choices

| Choice | Reason |
|---|---|
| Empty `base_footprint` root on the floor | Gives a planar base frame and avoids inertia on the root link |
| `base_link` midway between the wheels | The robot turns about this point |
| Low-friction fixed sphere caster | Simple support with no extra joints |
| Separate camera optical frame | Camera convention is z forward, x right, y down |
| Controllers spawned in sequence | Orders startup; each spawner waits for the controller manager |
| `TwistStamped` commands | What the Jazzy diff drive controller subscribes to |

## Kinematics

With wheel radius r, separation b and wheel speeds ω_L, ω_R:

- v = r(ω_R + ω_L) / 2
- ω = r(ω_R − ω_L) / b
- ω_L = (v − ωb/2) / r
- ω_R = (v + ωb/2) / r

Caster height relative to `base_link`: r_caster − r_wheel = −0.025 m.

## Results

**Straight 1 m:** Gazebo x = 0.99953 m, `/odom` x = 0.99949 m.

**Yaw calibration (quarter turn):**

| wheel_separation | Gazebo yaw | `/odom` yaw | Odometry error |
|---|---|---|---|
| 0.23 m | 105.68° | 93.00° | −12.0% |
| 0.20 m | 91.77° | 92.36° | +0.65% |

My explanation is that the flat cylinder wheels contact the ground near their inner edges (0.23 − 0.03 = 0.20 m). The result supports this, but I did not inspect the contact points directly.

## Problems found and fixed

| Problem | Cause | Fix |
|---|---|---|
| `/odom` under-reported rotation by 12% | Effective separation differs from the geometric value | Calibrated the controller to 0.20 m |
| Description depended on bringup | `$(find tkbot_bringup)` inside the xacro | Passed the path as a xacro argument |
| Dependencies not declared | `package.xml` had no `exec_depend` entries | Added them |

## Limitations

- Simulation only.
- Calibration used one run per setting, in one direction.
- Wheel odometry drifts over time and nothing corrects it yet.

## Next steps

Compare odometry with ground truth, add noise, and fuse wheel odometry with the IMU using an EKF.

## Moving to real hardware

Replace the Gazebo hardware plugin with a `hardware_interface::SystemInterface` for the motor driver, replace the bridge with real sensor drivers, and recalibrate wheel radius and separation.
