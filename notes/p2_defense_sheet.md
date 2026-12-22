# Project 2 Defense Sheet
## ROS 2 Path-Tracking Controllers — Stages 1–6

> **Purpose:** A consolidated technical reference for explaining the system architecture, controller design, implementation decisions, experiments, failures, fixes, and future improvements during the project defense.

---

## Contents

1. Project Overview
2. System Architecture and ROS 2 Interfaces
3. Software Architecture and Implementation
4. Stage 1–4: Go-To-Goal Controller and PID Tuning
5. Stage 5: Waypoint Follower
6. Stage 6: Pure Pursuit Controller
7. Experimental Results and Comparisons
8. Failures, Debugging, and Fixes
9. Design Choices and Their Rationale
10. Known Limitations
11. Future Work and Real-Robot Readiness
12. Quick Defense Answers

---

# 1. Project Overview

## 1.1 Objective

The project develops and evaluates ROS 2 path-tracking controllers in simulation. Across Stages 1–6, the work progresses from a go-to-goal controller with angular PID control to waypoint following and then Pure Pursuit path tracking.

The main objectives are to:

- Implement reusable controller logic independently of ROS 2.
- Build ROS 2 nodes that receive robot pose information and publish velocity commands.
- Tune controller gains and evaluate their effect on settling time, overshoot, and path deviation.
- Introduce actuator lag to make simulation tests expose control problems hidden by an ideal simulator.
- Compare waypoint-based tracking and Pure Pursuit on sharp and smooth paths.
- Validate behavior through automated tests, repeated trials, CSV logging, and offline analysis.

## 1.2 Platform and Tools

| Component | Technology / Configuration |
|---|---|
| Middleware | ROS 2 Jazzy |
| Simulator | `turtlesim` |
| Robot model | Differential-drive/unicycle-style planar motion |
| Actuator model | Custom `plant_lag` node |
| Actuator time constant | Approximately `0.3 s` |
| Controller loop | 50 Hz |
| Unit and closed-loop testing | `pytest`, `colcon test` |
| Code quality | `ament_flake8` |
| Trial logging | `trial_logger` |
| Result processing | CSV files and `analyze_*.py` scripts |

## 1.3 Overall Development Progression

| Stage | Main work |
|---|---|
| Stages 1–3 | Build the basic controller foundations, angle utilities, and PID logic |
| Stage 4 | Tune and benchmark the go-to-goal controller |
| Stage 5 | Refactor reusable control logic and implement waypoint following |
| Stage 6 | Implement Pure Pursuit and evaluate look-ahead distance |

---

# 2. System Architecture and ROS 2 Interfaces

## 2.1 Node and Dataflow Diagram

```text
                       /turtle1/pose
                    (turtlesim/msg/Pose)
                              |
                              v
                +---------------------------+
                |       Controller Node     |
                |                           |
                | go_to_goal /              |
                | waypoint_follower /       |
                | pure_pursuit_node         |
                +-------------+-------------+
                              |
                              | /cmd_vel_raw
                              | geometry_msgs/msg/Twist
                              | (remapped from
                              | /turtle1/cmd_vel)
                              v
                +---------------------------+
                |         plant_lag         |
                |                           |
                | First-order actuator lag  |
                | tau approximately 0.3 s   |
                | Safety watchdog           |
                +-------------+-------------+
                              |
                              | /turtle1/cmd_vel
                              | geometry_msgs/msg/Twist
                              v
                +---------------------------+
                |       turtlesim_node      |
                |                           |
                | Simulated robot motion    |
                +-------------+-------------+
                              |
                              | Pose and velocity data
                              v
                +---------------------------+
                |       trial_logger        |
                +-------------+-------------+
                              |
                              v
                       CSV log files
                              |
                              v
                     analyze_*.py
```

The controller receives the robot's pose, calculates the required linear and angular velocity, and publishes a raw velocity command. The `plant_lag` node models actuator response before the command reaches `turtlesim_node`. The logger records the trial data for offline analysis.

## 2.2 ROS 2 Topics and Services

| Name | Type | Purpose |
|---|---|---|
| `/turtle1/pose` | `turtlesim/msg/Pose` | Robot state: position `(x, y)`, heading `theta`, linear velocity `v`, and angular velocity `omega`. Published at approximately 62 Hz. |
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Unfiltered velocity command from the controller. |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Lagged velocity command published by `plant_lag` and consumed by the simulator and logger. |
| `/turtle1/teleport_absolute` | `turtlesim/srv/TeleportAbsolute` | Resets the robot pose between automated trials. |
| `/clear` | `std_srvs/srv/Empty` | Clears the simulator trail between trials. |

## 2.3 Why Is `plant_lag` Used?

The default `turtlesim` response is effectively instantaneous compared with a real robot's motor and actuator response. This can hide problems such as:

- Overshoot caused by delayed actuator response.
- Oscillation during sharp turns.
- Derivative-control behavior under lag.
- Instability when Pure Pursuit uses a very small look-ahead distance.

The custom `plant_lag` node introduces a first-order actuator model with a time constant of approximately `0.3 s`, along with a watchdog for command safety.

The first-order update is:

\[
v_{\text{actual}} \mathrel{+}=
(v_{\text{cmd}}-v_{\text{actual}})\frac{dt}{\tau}
\]

The same form is applied to angular velocity:

\[
\omega_{\text{actual}} \mathrel{+}=
(\omega_{\text{cmd}}-\omega_{\text{actual}})\frac{dt}{\tau}
\]

Here, `tau` is the actuator time constant. A larger time constant means a slower response.

---

# 3. Software Architecture and Implementation

## 3.1 ROS-Free Core and ROS 2 Wrapper Nodes

The code is separated into reusable controller logic and thin ROS 2 nodes.

### ROS-free core modules

| Module | Responsibility |
|---|---|
| `pid.py` | PID controller implementation |
| `angles.py` | Angle wrapping and angle-related utilities |
| `goto_controller.py` | Go-to-goal velocity calculation |
| `waypoint_tracker.py` | Waypoint progression and arrival tracking |
| `pure_pursuit.py` | Pure Pursuit path-tracking logic |
| `path_utils.py` | Path-related helper functions |

### ROS 2 wrapper nodes

- `go_to_goal`
- `waypoint_follower`
- `pure_pursuit_node`

The wrapper nodes handle ROS communication, subscriptions, publishers, timers, and node-level behavior. The core classes perform the actual control calculations.

## 3.2 Why Keep the Core Classes ROS-Free?

- **Reusability:** The same controller logic can be used by multiple ROS nodes.
- **Testability:** The core can be tested directly using `pytest`, without starting ROS 2.
- **Reduced coupling:** Controller mathematics is not tied to ROS callbacks or message handling.
- **Maintainability:** Controller logic can be changed without rewriting the ROS communication layer.
- **Offline testing:** Deterministic unit tests and closed-loop simulations can run independently.

Verification uses `colcon test` and `ament_flake8`, along with automated trial execution and CSV-based analysis.

## 3.3 Why Use a Fixed-Rate Timer Instead of Running Control in the Pose Callback?

The controller uses a 50 Hz `create_timer` loop. The pose callback only stores the latest pose.

Reasons:

1. It decouples controller execution from the incoming pose-message rate.
2. It provides a predictable control interval, approximately `0.02 s`.
3. It makes the `dt` used by derivative and integral calculations more consistent.
4. It provides a steady command stream to the `plant_lag` watchdog.
5. It avoids making control-loop timing directly dependent on sensor message arrival.

The pose topic runs at approximately 62 Hz, but the controller deliberately executes at 50 Hz.

---

# 4. Stages 1–4: Go-To-Goal Controller and PID Tuning

## 4.1 What Does Go-To-Goal Do?

The go-to-goal controller moves the robot from its current pose toward a target position.

It calculates:

- Distance error between the robot and the target.
- Heading error between the robot's current orientation and the direction to the target.
- Linear velocity based on distance and heading.
- Angular velocity using angular PID control.

The controller returns:

\[
(v,\ \omega,\ d_{\text{err}})
\]

The distance error is returned so that the caller can decide whether the target has been reached.

## 4.2 Angular PID Controller

The angular controller uses:

\[
u(t)=K_p e(t)+K_i\int e(t)\,dt+K_d\frac{de(t)}{dt}
\]

Where:

- \(e(t)\): heading error.
- \(K_p\): proportional gain.
- \(K_i\): integral gain.
- \(K_d\): derivative gain.
- \(u(t)\): angular velocity command before output limiting.

### Selected gains

| Parameter | Selected value |
|---|---:|
| `kp_ang` | `6.0` |
| `ki_ang` | `0.0` |
| `kd_ang` | `1.0` |
| `k_lin` | `1.5` |
| `v_max` | `2.0 m/s` |
| `w_max` | `4.0 rad/s` |

## 4.3 Why Was `kp_ang = 6.0` Selected?

- `kp = 2.0` was too sluggish and produced slow heading convergence.
- `kp = 10.0` produced severe ringing, with `3.58 s` settling time and `0.79 rad` overshoot in the reported tuning comparison.
- `kp = 6.0` provided faster initial convergence while keeping the response manageable.

The selected proportional gain still showed lag-induced overshoot, which motivated adding derivative damping.

## 4.4 Why Was `kd_ang = 1.0` Selected?

The derivative term reacts to the rate of change of heading error. It helps damp the response and reduce overshoot.

The tuning comparison reported:

- Compared with `kd = 0.0`, `kd = 1.0` reduced the reported 180-degree turn settling time from `2.54 s` to `1.18 s`.
- Heading overshoot reduced from `0.56 rad` to `0.07 rad`.
- Compared with `kd = 0.5`, `kd = 1.0` cost only `0.08 s` on gentle turns, while reducing 180-degree turn settling time by `0.58 s` and overshoot by 70%.

A separate 20-trial benchmark is presented in Section 7. These figures come from different reported comparisons and should not be treated as the same aggregate measurement.

### Important caveat

`kd = 1.0` was the largest value tested in the sweep:

\[
K_d \in \{0.0,\ 0.2,\ 0.5,\ 1.0\}
\]

It was not proven to be the globally optimal value.

At `kd = 1.0`, Pose 04 overshoot was `0.01 rad`, and Pose 09 overshoot was `0.07 rad`. Both entered the `±0.1 rad` band on the first pass without ringing. This was considered close to critically damped for the tested simulation.

Values of `kd = 1.5` and `2.0` were not tested, so the exact transition into overdamping is unknown.

The `/turtle1/pose` signal is noiseless in this simulation. On a physical robot, noisy yaw or odometry measurements could be amplified by derivative control and cause motor chatter. A lower derivative gain, possibly closer to `0.5`, or a low-pass filter on the derivative term may be needed.

## 4.5 Why Was `ki_ang = 0.0` Selected?

The controller commands velocity for a unicycle-style robot. The simulated system does not have the same constant bias torque or gravity disturbance that would normally require integral correction.

During tuning:

- `ki = 0.3` caused integral windup during large turns.
- It produced tail drift and five DNFs in the reported tests.
- `ki = 0.0` settled cleanly with zero steady-state error in the tested scenarios.

Therefore, the integral term was disabled.

## 4.6 Cosine Speed Gating

The controller scales linear velocity using:

\[
v = v_{\text{cmd}}\max(0,\cos(e_\theta))
\]

where \(e_\theta\) is the heading error.

Why is this needed?

- If the robot faces toward the target, linear speed remains high.
- As heading error increases, linear speed decreases.
- At an error of \(90^\circ\), linear speed becomes zero.
- If the robot faces away from the target, it turns instead of driving farther away.

This prevents wide arcs and unnecessary path deviation during large turns.

## 4.7 Why Reset the PID When the Target Changes?

When the target waypoint changes, the heading error can change abruptly. The derivative term may interpret this as a very large error rate, producing a derivative kick.

Resetting the angular PID on a waypoint switch clears the previous error and integral state, preventing a roughly 90-degree target-switch derivative spike.

---

# 5. Stage 5: Waypoint Follower

## 5.1 What Is Waypoint Following?

The waypoint follower tracks a path represented by a sequence of target points. It uses the go-to-goal controller to move toward the current waypoint and advances to the next waypoint when the arrival condition is met.

It can follow multiple legs and multiple laps of a path.

## 5.2 Arrival Ownership

`GoToController.compute()` returns:

\[
(v,\ \omega,\ d_{\text{err}})
\]

It does not decide by itself when to advance the waypoint.

The caller, `waypoint_follower`, owns the arrival decision:

- `switch_radius` is used for intermediate waypoints.
- `tolerance` is used for the final waypoint of the final lap.

This separates velocity calculation from path progression and allows different arrival conditions for intermediate and final targets.

## 5.3 Why Reset the PID on a Waypoint Switch?

A new waypoint can have a substantially different bearing. Resetting the angular PID prevents the previous target's error history from producing a derivative kick when the new target is selected.

## 5.4 Why Advance Only One Waypoint Per Tick?

`WaypointTracker.update()` advances at most once per call.

This prevents the tracker from skipping multiple path legs in one update when the switch radius overlaps adjacent waypoints.

## 5.5 Regression Check

After refactoring `go_to_goal` into the reusable `GoToController`, the Stage 4 Pose 09 result was reproduced:

- Position settling: `4.06 s`
- Turn settling: `1.18 s`
- Heading overshoot: `0.075 rad`

This regression check helped confirm that the refactoring preserved the original controller behavior.

## 5.6 Switch-Radius Experiment

A two-lap square path was tested with three switch-radius values.

| Trial | 2-Lap Time | Average Lap Time | Mean CTE | Max CTE |
|---|---:|---:|---:|---:|
| `wp_r0.1` | `31.74 s` | `15.87 s` | `0.085 m` | `0.237 m` |
| **`wp_r0.5`** | **`28.46 s`** | **`14.23 s`** | **`0.019 m`** | **`0.100 m`** |
| `wp_r1.0` | `25.95 s` | `12.98 s` | `0.137 m` | `0.328 m` |

### What is CTE?

CTE means **Cross-Track Error**. It measures the distance between the robot's current position and the intended path.

- Mean CTE describes average tracking error.
- Max CTE describes the largest observed tracking error.

### Predictions vs. actual results

**Fastest lap:** The prediction was that `wp_r1.0` would be fastest. This was confirmed: it achieved `12.98 s` per lap.

**Lowest path deviation:** It was predicted that `wp_r0.1` would have the smallest maximum CTE. This was overturned. `wp_r0.5` performed best, with `0.019 m` mean CTE and `0.100 m` maximum CTE.

Why?

- `0.1 m` switches too late under actuator lag, causing the robot to balloon outside corners.
- `0.5 m` initiates the turn early enough to compensate for lag.
- `1.0 m` initiates the switch too early and cuts inside corners.

Under `plant_lag`, the switch radius effectively acts as an implicit turn-initiation lead distance.

### Why did corner speed not reach zero?

The prediction was that `wp_r0.1` would reach `0.0 m/s` at corners. The observed speed floor was approximately `0.35 m/s`.

The actuator lag prevents instantaneous stopping, while the angular PID begins rotating the robot before its linear velocity has fully decayed.

---

# 6. Stage 6: Pure Pursuit Controller

## 6.1 What Is Pure Pursuit?

Pure Pursuit is a geometric path-tracking algorithm. Instead of targeting only the next waypoint, it selects a point ahead of the robot on the path, called the **look-ahead point**.

The controller calculates the curvature of a circular arc that starts tangent to the robot's current heading and passes through that look-ahead point.

It then converts curvature into angular velocity.

The look-ahead distance \(L\) strongly affects the controller:

- Small look-ahead: tighter tracking but potentially more oscillation.
- Large look-ahead: smoother tracking but more corner cutting.

## 6.2 Transform the Look-Ahead Point into the Robot Frame

Let:

- Robot position be \((x,y)\).
- Robot heading be \(\theta\).
- Look-ahead point be \((x_g,y_g)\).

First calculate the world-frame displacement:

\[
dx=x_g-x,\qquad dy=y_g-y
\]

Transform it into the robot frame, where \(+x_r\) points forward and \(+y_r\) points left:

\[
x_r=\cos\theta\cdot dx+\sin\theta\cdot dy
\]

\[
y_r=-\sin\theta\cdot dx+\cos\theta\cdot dy
\]

The actual Euclidean distance to the selected look-ahead point is:

\[
L_d=\sqrt{x_r^2+y_r^2}
\]

## 6.3 Curvature Derivation

A circular arc begins at the robot's position \((0,0)\), tangent to the robot's forward axis \(+x_r\), and passes through the look-ahead point \((x_r,y_r)\).

Let the circle center be \((0,R)\). The point must satisfy:

\[
x_r^2+(y_r-R)^2=R^2
\]

Expanding:

\[
x_r^2+y_r^2-2Ry_r+R^2=R^2
\]

Therefore:

\[
R=\frac{x_r^2+y_r^2}{2y_r}
=\frac{L_d^2}{2y_r}
\]

Curvature is the reciprocal of radius:

\[
\kappa=\frac{1}{R}
=\frac{2y_r}{L_d^2}
\]

Angular velocity is linear velocity multiplied by curvature:

\[
\boxed{\omega=v\kappa=\frac{2vy_r}{L_d^2}}
\]

### Sign check

- If the look-ahead point is to the left, \(y_r>0\), so \(\omega>0\): counter-clockwise turn.
- If the point is straight ahead, \(y_r=0\), so \(\omega=0\).
- A point to the right gives negative angular velocity and a clockwise turn.

### Why use actual \(L_d\) instead of nominal look-ahead \(L\)?

The nominal \(L\) is the configured look-ahead distance. The selected discrete point may be at a different actual distance when the robot is off the path.

Using:

\[
L_d=\sqrt{x_r^2+y_r^2}
\]

ensures the calculated circle passes through the actual selected look-ahead point.

## 6.4 End-of-Path Speed Tapering

Near the end of the path, the look-ahead point can approach the robot. Since:

\[
\omega=\frac{2vy_r}{L_d^2}
\]

a very small \(L_d\) can produce an excessively large angular command.

To prevent this, linear speed is tapered within \(L\) of the goal:

\[
v=\min(v_{\text{cmd}},k_{\text{end}}L_d)
\]

Substituting into the angular velocity equation:

\[
\omega=\frac{2k_{\text{end}}L_dy_r}{L_d^2}
\]

Since \(y_r=L_d\sin\alpha\):

\[
\boxed{\omega=2k_{\text{end}}\sin\alpha}
\]

This keeps angular velocity bounded as \(L_d\rightarrow0\).

## 6.5 Monotonic Progress Search

Pure Pursuit tracks a path using `_progress_idx`.

The tracker:

- Maintains its current progress index.
- Searches forward within a `2.0 m` window.
- Does not freely jump backward or across the path.

Why?

On self-overlapping paths, especially a two-lap square, an unrestricted nearest-point search could select a point on a different lap. This could cause lap skipping or premature completion.

The forward progress window makes path progression more stable and predictable.

---

# 7. Experimental Results and Comparisons

## 7.1 Stage 4: 20-Trial Go-To-Goal Benchmark

The benchmark compares:

- `p_only`: \(k_p=6,\ k_d=0\)
- `tuned`: \(k_p=6,\ k_d=1\)

The timing origin was corrected to the first motion tick, where:

\[
|v|>0.05 \quad \text{or} \quad |\omega|>0.05
\]

This removes approximately one second of ROS node startup delay from settling-time measurements.

| Metric (Mean) | `p_only` | `tuned` | Improvement |
|---|---:|---:|---:|
| Turn settling time (poses 04–10) | `1.94 s` (1 DNF) | **`0.82 s`** (0 DNF) | **58% lower** |
| Heading overshoot (poses 04–10) | `0.392 rad` | **`0.044 rad`** | **89% lower** |
| Maximum path deviation (all 10) | `0.147 m` | **`0.093 m`** | **37% lower** |
| Maximum path deviation on 180° turns (09–10) | `0.366–0.394 m` | **`0.097–0.114 m`** | **72% lower** |

### Interpretation

The prediction was that derivative control would damp lag-induced oscillation without significantly reducing straight-line performance.

The benchmark confirmed the prediction across all ten poses:

- Zero DNFs with the tuned controller.
- Improved turn settling.
- Much lower heading overshoot.
- Lower maximum path deviation.
- Symmetric mirror-pose behavior.

**Trade-off:** On gentle turns (poses 04–05), `p_only` had slightly lower maximum path deviation (`0.07 m` versus `0.11 m`) because derivative action caused the tuned controller to brake earlier.

## 7.2 Stage 5: Waypoint Follower Switch-Radius Sweep

| Trial | 2-Lap Time | Average Lap Time | Mean CTE | Max CTE |
|---|---:|---:|---:|---:|
| `wp_r0.1` | `31.74 s` | `15.87 s` | `0.085 m` | `0.237 m` |
| **`wp_r0.5`** | **`28.46 s`** | **`14.23 s`** | **`0.019 m`** | **`0.100 m`** |
| `wp_r1.0` | `25.95 s` | `12.98 s` | `0.137 m` | `0.328 m` |

Main conclusions:

- `wp_r1.0` was fastest.
- `wp_r0.5` had the smallest mean and maximum CTE.
- `wp_r0.1` turned too late under actuator lag.
- `wp_r1.0` cut corners more aggressively.
- `wp_r0.5` offered the best accuracy/speed compromise in this sweep.

## 7.3 Stage 6: Pure Pursuit Look-Ahead Sweep

The look-ahead distance was tested on:

- A two-lap sharp square.
- A one-lap circle with radius \(r=3\text{ m}\).

| Look-ahead \(L\) | Square 2-Lap Time | Square Mean / Max CTE | Circle 1-Lap Time | Circle Mean / Max CTE |
|---:|---:|---:|---:|---:|
| `0.3 m` | `DNF` | `1.275 / 3.089 m`* | `11.07 s` | `0.605 / 2.094 m` |
| `0.6 m` | `44.18 s` | `0.841 / 3.089 m`* | **`9.71 s`** | **`0.003 / 0.009 m`** |
| **`1.0 m`** | **`24.24 s`** | **`0.095 / 0.260 m`** | `9.84 s` | `0.005 / 0.014 m` |
| `1.5 m` | `23.76 s` | `0.114 / 0.292 m` | `9.92 s` | `0.008 / 0.021 m` |

\*The `3.089 m` maximum CTE is wall-clamped by the `turtlesim` arena. It is not a true controller error bound. See Section 8.5.

### Why did small look-ahead distances fail on the square?

At maximum linear speed:

\[
v=2.0\text{ m/s}
\]

With actuator time constant:

\[
\tau=0.3\text{ s}
\]

The approximate lag travel distance is:

\[
v\tau=2.0\times0.3=0.6\text{ m}
\]

On the sharp square, look-ahead distances at or below `0.6 m` lost phase margin around the 90-degree step corners and produced loops.

The circle is different because its curvature is smooth and constant. At `L = 0.6 m`, the circle had only `0.003 m` mean CTE and `0.009 m` maximum CTE.

**Important conclusion:** The useful look-ahead distance depends on path geometry. A value that is unstable on sharp corners can perform very well on a smooth circle.

### Interpretation

- `L = 0.3 m`: too small for the sharp square under the tested lag and speed.
- `L = 0.6 m`: excellent circle tracking but poor square tracking.
- `L = 1.0 m`: strong balance on the sharp square.
- `L = 1.5 m`: slightly faster on the square, but with somewhat greater path deviation than `L = 1.0 m`.

## 7.4 Head-to-Head: Sharp Square vs. Smooth Rounded Square

The rounded square used a corner radius of:

\[
corner\_r=1.2\text{ m}
\]

| Path and Controller | 2-Lap Time | Average Lap Time | Mean CTE | Max CTE |
|---|---:|---:|---:|---:|
| Sharp square: Pure Pursuit (`L=1.0`) | `24.24 s` | `12.12 s` | `0.095 m` | `0.260 m` |
| Sharp square: Waypoint Follower (`r=0.5`) | `27.65 s` | `13.82 s` | `0.014 m` | `0.104 m` |
| Sharp square: Waypoint Follower (`r=1.0`) | `25.23 s` | `12.62 s` | `0.142 m` | `0.347 m` |
| Rounded square: Pure Pursuit (`L=1.0`) | **`22.85 s`** | **`11.42 s`** | `0.060 m` | `0.147 m` |
| Rounded square: Waypoint Follower (`r=0.5`) | `32.11 s` | `16.06 s` | **`0.015 m`** | **`0.041 m`** |

### Interpretation: Do not claim that Pure Pursuit always wins

**On the sharp square:**

- Pure Pursuit was about 4% faster than waypoint following with `r=1.0`.
- Its mean CTE was about 33% lower than the `r=1.0` waypoint result.
- It was about 12% faster than waypoint following with `r=0.5`.
- However, its mean CTE was approximately seven times higher than the `r=0.5` waypoint result.

This is because Pure Pursuit naturally cuts sharp corners by following a look-ahead point rather than precisely visiting every corner.

**On the rounded square:**

- Pure Pursuit reduced its CTE by approximately 37–43% compared with its sharp-square result.
- It ran approximately 29% faster than the waypoint follower (`11.42 s` versus `16.06 s` per lap).
- The waypoint follower's linear-speed law, \(\min(k_{\text{lin}}d,v_{\max})\), throttles speed toward every closely spaced waypoint.
- Pure Pursuit benefits from the smoother path and avoids the same repeated waypoint-level speed reductions.

### Different benchmark runs: preserve the context

The Stage 5 switch-radius sweep reports `wp_r0.5` at `28.46 s` for two laps. The later head-to-head comparison reports the sharp-square `wp_r0.5` waypoint result at `27.65 s`.

These are separate reported experimental results. They should not be silently substituted for one another or presented as one identical run.

---

# 8. Failures, Debugging, and Fixes

## 8.1 Failure 1: Wide Arc During Large Turns

**Problem**

Without cosine speed gating, `go_to_goal` commanded full linear velocity even when the robot was facing approximately 180 degrees away from the target.

The robot drove away from the target in a wide arc before turning back.

**Fix**

Scale linear velocity by:

\[
\max(0,\cos(e_\theta))
\]

This makes the robot turn in place when:

\[
|e_\theta|\geq90^\circ
\]

It removed the reported 180-degree path-deviation problem cleanly.

## 8.2 Failure 2: Derivative Spike at the ±π Angle Boundary

**Problem**

Angles wrap at the \(-\pi\) and \(+\pi\) boundary.

For example, heading error may change from:

\[
+3.13\rightarrow-3.13\text{ rad}
\]

A raw derivative calculation sees a change of approximately \(-6.26\) radians, even though the actual angular change is very small.

At `dt = 0.02 s`, the apparent derivative magnitude is approximately:

\[
\frac{2\pi}{0.02}\approx314\text{ rad/s}
\]

This can cause the angular command to hit its saturation limit.

**Fixes**

- Wrap heading error using `wrap_angle()` into \([-\pi,\pi]\).
- Reset the PID when the target changes to remove target-switch derivative kicks.
- A further improvement is an angle-aware derivative inside the PID implementation (see Section 11).

## 8.3 Failure 3: Startup Delay Contaminated Settling Time

**Problem**

The original analysis used the first CSV row as the timing origin:

\[
t_0=rows[0]['t']
\]

This included approximately one second of ROS startup delay. It introduced up to `0.76 s` of jitter between otherwise identical straight-ahead trials.

**Fix**

Start the measured trial at the first motion tick satisfying:

\[
|v|>0.05\quad\text{or}\quad|\omega|>0.05
\]

A `1.2 s` inter-trial cooldown was also added for `plant_lag`.

After the correction, straight-ahead poses `01–03` matched within one 50 Hz control tick:

\[
0.02\text{ s}
\]

## 8.4 Failure 4: Lag-Induced Instability Was Missed by Unit Tests

**Problem**

The original no-lag closed-loop test, `test_closed_loop_circle_and_square`, passed at:

\[
L=0.6\text{ m}
\]

However, the actual `turtlesim` plus `plant_lag` experiment produced wild corner loops at the same look-ahead distance, with maximum CTE reported as `3.089 m`.

The unit test was too idealized because it did not model actuator lag.

**Fix**

First-order actuator lag was added to `_sim_unicycle` in `test_pure_pursuit.py`:

\[
v_{\text{actual}} \mathrel{+}=
(v-v_{\text{actual}})\frac{dt}{\tau}
\]

The same update was applied to angular velocity.

A regression test was added to assert that:

\[
L=1.0\text{ m}
\]

completes the two-lap square under:

\[
\tau=0.3\text{ s}
\]

This makes the test better reflect the simulated plant behavior.

## 8.5 Failure 5: Wall-Clamped Maximum CTE

**Problem**

The `square_L0.3` DNF and `square_L0.6` runs reported the exact same maximum CTE:

\[
3.089\text{ m}
\]

This was not a genuine controller error limit. It came from the `turtlesim` arena boundary.

The robot's position was clamped at:

\[
x\text{ or }y=11.089\text{ m}
\]

For a path coordinate of `8.0 m`:

\[
11.089-8.0=3.089\text{ m}
\]

**Fix**

- Updated `run_pure_pursuit_experiment.py` to catch timeouts cleanly.
- Updated `analyze_pure_pursuit.py` to label unfinished runs as `DNF`.
- Prevented wall-bounded timeout trajectories from being treated as valid lap times.

**Defense point:** A wall-clamped CTE is a simulator-boundary artifact, not evidence that the controller's actual maximum tracking error is exactly `3.089 m`.

---

# 9. Design Choices and Their Rationale

This section collects the main implementation decisions in one place.

| Design choice | Reason |
|---|---|
| 50 Hz fixed-rate control timer | Decouples control from pose arrival rate and keeps `dt` predictable. |
| Pose callback only caches the latest message | Keeps subscription handling lightweight and control execution timer-driven. |
| ROS-free core classes | Enables reuse and fast offline testing without ROS dependencies. |
| Cosine speed gating | Prevents the robot from driving away from the target during large heading errors. |
| PD heading control | Proportional action gives fast convergence; derivative action damps lag-induced overshoot. |
| `ki = 0` | Avoids integral windup and tail drift in the tested velocity-commanded system. |
| First-order `plant_lag` | Exposes realistic response delay and instability that ideal `turtlesim` can hide. |
| Monotonic Pure Pursuit progress | Prevents path-index jumps across self-overlapping laps. |
| Forward search window of `2.0 m` | Limits progress search to a local forward section of the path. |
| Caller-owned arrival check | Allows separate switch-radius and final-goal tolerance behavior. |
| PID reset on waypoint switch | Prevents derivative kick from a sudden change in target bearing. |
| One waypoint advance per update | Prevents skipped legs when arrival regions overlap. |
| Actual look-ahead distance \(L_d\) in curvature | Makes the calculated circle pass through the actual selected point. |
| End-of-path speed tapering | Prevents angular velocity from becoming unbounded as look-ahead distance approaches zero. |
| Lag-aware closed-loop tests | Prevents idealized tests from missing plant-induced instability. |
| Motion-based timing origin | Removes ROS startup delay from settling-time comparisons. |
| DNF classification for unfinished trials | Prevents incomplete trajectories from being counted as successful lap times. |

---

# 10. Known Limitations

## 10.1 Pure Pursuit Search-Window Stall

The monotonic search only looks forward within a `2.0 m` window.

If a disturbance pushes the robot more than `2.0 m` off the path, the tracker may fail to find a suitable forward path point and stall until the robot re-enters the search window.

## 10.2 Unregulated Linear Speed

The current Pure Pursuit implementation can maintain full commanded linear speed into tight corners.

This can cause poor tracking under actuator lag, especially when the path has sharp curvature changes.

Nav2's Regulated Pure Pursuit addresses this by reducing linear speed according to path curvature and heading error.

## 10.3 Idealized Pose Measurements

The simulator's `/turtle1/pose` is noiseless compared with real sensor and odometry data.

This makes high derivative gain easier to use in simulation. Real hardware may require derivative filtering or lower derivative gain.

## 10.4 Test Fidelity

No-lag unit tests did not detect the `L = 0.6 m` square instability. The tests needed the same first-order lag model to expose and reproduce the issue.

This demonstrates why controller validation should include both mathematical unit tests and plant-aware closed-loop tests.

---

# 11. Future Work and Real-Robot Readiness

## 11.1 Speed-Scaled Look-Ahead

Replace fixed look-ahead distance with a speed-dependent value:

\[
L=\operatorname{clamp}
(v\cdot t_{\text{la}},L_{\min},L_{\max})
\]

This keeps look-ahead distance larger at high speed and smaller at low speed.

The intention is to keep the look-ahead distance above the approximate lag travel distance \(v\tau\) at high speed while tightening tracking at low speed.

## 11.2 Regulated Linear Speed

Use a speed-regulation approach similar to Nav2 Regulated Pure Pursuit.

Reduce linear speed when:

- Path curvature is high.
- Heading error is large.
- The robot is approaching a tight turn.

This prevents the robot from entering sharp turns at full commanded speed under actuator lag.

## 11.3 Angle-Aware Derivative in the PID Class

Add an optional `angle_mode` flag to `PID`.

Instead of directly calculating:

\[
\Delta e=e_k-e_{k-1}
\]

calculate:

\[
\Delta e=\operatorname{wrap\_angle}(e_k-e_{k-1})
\]

This makes the derivative calculation inherently aware of angular wrapping.

An alternative is derivative-on-measurement:

\[
-\frac{\Delta\theta}{dt}
\]

This can reduce setpoint-induced derivative kicks and avoid relying entirely on external PID resets.

## 11.4 C++ Implementation and Nav2 Integration

Port the ROS-free controller and Nav2 plugin architecture to C++ using:

`nav2_core::Controller`

Potential benefits:

- More deterministic execution.
- Avoidance of Python garbage-collection timing jitter in the control path.
- Closer integration with the Nav2 controller architecture.

The implementation should also address the existing `2.0 m` search-window stall limitation by adding a global-fallback recovery when the robot is significantly off-path.

---

# 12. Quick Defense Answers

## Q1. Why did you use a 50 Hz timer?

To maintain a predictable control-loop interval independent of pose-message arrival timing. This makes `dt` more consistent for PID calculations and provides a steady command stream to the actuator-lag node.

## Q2. Why did you introduce actuator lag?

Ideal `turtlesim` responds almost instantly and hides real-world actuator delays. The first-order lag model exposes overshoot, oscillation, and look-ahead instability that would otherwise be missed.

## Q3. Why did you use PD instead of PID?

The proportional term provides heading correction, while the derivative term damps overshoot caused by lag. Integral action was unnecessary in the tested velocity-commanded system and caused windup and tail drift.

## Q4. Is `kd = 1.0` the optimal gain?

It is the best-performing value among the tested values `[0.0, 0.2, 0.5, 1.0]`, not a proven global optimum. Higher values were not tested, and real hardware noise may require a lower gain or derivative filtering.

## Q5. Why use cosine speed gating?

It reduces linear speed as heading error increases and sets forward speed to zero when the robot faces at least 90 degrees away from the target. This prevents large turning arcs and driving away from the goal.

## Q6. Why reset the PID when switching waypoints?

A new target can cause an abrupt heading-error change. Resetting the PID prevents the old error history from generating a large derivative kick.

## Q7. Why did `wp_r0.5` have lower CTE than `wp_r0.1`?

Because actuator lag delays the robot's response. A `0.1 m` switch radius initiates the turn too late, while `0.5 m` provides enough lead distance to compensate for lag.

## Q8. Why was `wp_r1.0` faster but less accurate?

It switches to the next waypoint earlier, allowing the robot to cut corners. This reduces travel time but increases cross-track error.

## Q9. What is the look-ahead distance in Pure Pursuit?

It is the configured distance used to select a target point ahead on the path. The robot calculates a circular arc through that point and follows the resulting curvature.

## Q10. Why does a smaller look-ahead distance cause oscillation?

A smaller look-ahead makes the controller react more aggressively to local path changes. Under actuator lag, the robot may not complete the requested correction before the target geometry changes again, leading to oscillation or loops.

## Q11. Why did `L = 0.6 m` work on the circle but fail on the square?

The circle has smooth, constant curvature, while the square has abrupt 90-degree corners. The actuator lag is much more challenging at those sharp changes in direction.

## Q12. Why does Pure Pursuit cut corners?

It tracks a point ahead of the robot rather than forcing the robot to pass through every corner waypoint. This naturally creates smoother, rounded trajectories around sharp corners.

## Q13. Does Pure Pursuit always perform better than waypoint following?

No. On the sharp square, waypoint following with `r = 0.5` had much lower CTE, while Pure Pursuit was faster. On the rounded square, Pure Pursuit was both faster and reasonably accurate. Performance depends on path geometry and the metric being optimized.

## Q14. Why use actual \(L_d\) in the curvature equation?

The actual selected point may not be exactly the nominal look-ahead distance away when the robot is off-path. Using \(L_d\) makes the calculated circle pass through the actual selected point.

## Q15. Why is linear speed tapered near the end of the path?

As the look-ahead point approaches the robot, the denominator \(L_d^2\) in the angular-velocity equation can become very small. Tapering linear speed keeps angular velocity bounded.

## Q16. Why use monotonic progress search?

It prevents the tracker from jumping to another section of a self-overlapping path or skipping to a different lap.

## Q17. Why did the unit test pass when the real experiment failed?

The original closed-loop test did not model actuator lag. Adding the first-order lag model made the test reproduce the behavior observed in the simulator.

## Q18. What does DNF mean in your results?

DNF means Did Not Finish. It identifies a trial that did not complete the intended path within the experiment's completion conditions or timeout.

## Q19. Why was the maximum CTE exactly `3.089 m` in two failed runs?

It was caused by the `turtlesim` arena boundary clamping the robot position at `11.089 m`. Relative to the path coordinate at `8.0 m`, this produces `3.089 m`. It is a simulator boundary artifact, not a true controller error limit.

## Q20. What would you improve before deploying on a real robot?

I would add speed-scaled look-ahead, regulate speed based on curvature and heading error, filter or retune derivative control for noisy measurements, add recovery for large off-path errors, and port the controller into a C++ Nav2 controller plugin.

---

# Final Defense Takeaways

1. **The controller is modular:** ROS-free control classes are separated from ROS 2 communication nodes.
2. **The simulation is more realistic than ideal turtlesim:** `plant_lag` introduces actuator delay and a watchdog.
3. **PD improved turning performance:** The tuned controller reduced overshoot and settling time in the reported benchmark.
4. **Waypoint switch radius is a speed–accuracy trade-off:** `r = 0.5` gave the best CTE in the switch-radius sweep, while `r = 1.0` was faster.
5. **Pure Pursuit depends on path geometry:** A small look-ahead worked extremely well on a circle but failed on the sharp square under the same lag.
6. **Pure Pursuit naturally cuts corners:** It can be faster, but it does not necessarily provide the smallest CTE on sharp paths.
7. **Testing must model the plant:** No-lag tests missed an instability that appeared when actuator lag was introduced.
8. **Results must be interpreted honestly:** Keep benchmark contexts distinct, identify DNFs, and do not treat wall-clamped CTE as a real controller bound.
9. **Real-robot deployment needs further work:** Speed regulation, derivative filtering, recovery behavior, and a Nav2 C++ implementation are logical next steps.
