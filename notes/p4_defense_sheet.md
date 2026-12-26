# P4 Defense Sheet — Odometry, EKF Sensor Fusion & Lidar Wall Following (`tkbot_odometry`)

**Repository:** `ros2-toolkit` (`src/mobile/tkbot_odometry`, `src/common/tk_utils`)  
**Stack:** ROS 2 Jazzy · Gazebo Harmonic · `ros2_control` · `robot_localization` · Python 3.12  
**Platform:** `tkbot` differential-drive robot ($r = 0.05\text{ m}$, calibrated $b = 0.20\text{ m}$, 2D lidar, IMU, camera)

---

## 1. Elevator Pitch (30-Second Summary)

Built an end-to-end state estimation and reactive navigation stack for `tkbot`: a custom midpoint-integrated wheel odometry node, a deterministic seeded noise injector for encoders and IMU, a 50 Hz `robot_localization` EKF owning the `odom → base_footprint` transform, and a 3-state lidar wall follower with a scan watchdog. Across three repeatable autonomous 29.4 m laps in Gazebo under injected `±1.5%` wheel scale mismatch and `+0.002 rad/s` gyro bias, fusing IMU yaw rate with wheel linear velocity cut final position error by **20.8× (95.2%)**—from **16.605 m** down to **0.798 m**—and unwrapped yaw error by **15.4× (93.5%)**—from **248.25°** down to **16.11°**—while empirically exposing the residual yaw drift from unmodeled gyro bias.

---

## 2. System Architecture & TF Ownership

```text
                       ┌──────────────────┐
/joint_states ────────►│                  │──► /joint_states/noisy ──► wheel_odom ──► /wheel/odom (no TF) ──┐
                       │   sensor_noise   │                                                                 ├──► ekf_filter_node ──► /odometry/filtered
/imu ─────────────────►│ (seeded RNGs)    │──► /imu/noisy ──────────────────────────────────────────────────┘      (robot_localization)   + TF: odom -> base_footprint
                       └──────────────────┘
                                                                                                             
/scan ────────────────► wall_follower (3-state FSM + PID + watchdog) ──► /diff_drive_controller/cmd_vel
/ground_truth ────────► (Gazebo OdometryPublisher — offline bag scoring ONLY, never fused)
```

### Package & Module Decoupling
* **ROS-free algorithm layer:** `diff_drive_odom.py`, `noise_models.py`, and `scan_utils.py` have zero `rclpy` imports and reuse `PID` and `wrap_angle` from `tk_utils`. All core math is unit-tested via `pytest` without spinning ROS nodes.
* **Thin ROS 2 wrappers:** `wheel_odom.py`, `sensor_noise.py`, and `wall_follower.py` handle parameter declaration, topic I/O, ROS clock timestamps (`use_sim_time`), and clean shutdown.
* **Single TF authority:**
  * `diff_drive_controller`: `enable_odom_tf: false` (still advertises `/tf` during `on_configure()`, verified via `ros2 param get` and 50 Hz rate check that it publishes no `odom → base_footprint` transforms).
  * `wheel_odom`: publishes `/wheel/odom` only—never broadcasts TF.
  * `ekf_filter_node`: sole broadcaster of `odom → base_footprint` at 50 Hz.
  * `robot_state_publisher`: owns `base_footprint → base_link → {wheels, caster, lidar, imu, camera}`.

---

## 3. Kinematic Derivation & Integration Choice

From wheel angle increments $\Delta\phi_L, \Delta\phi_R$ over $\Delta t$, with wheel radius $r = 0.05\text{ m}$ and calibrated effective wheel separation $b = 0.20\text{ m}$ (calibrated in P3 because wide flat-cylinder wheels pivot near their inner contact edge during turns, shrinking the effective wheel separation and reducing angular drift from ~12% to ~0.65%):

$$\Delta s_L = r\,\Delta\phi_L, \qquad \Delta s_R = r\,\Delta\phi_R$$

$$\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{b}$$

$$x_{k+1} = x_k + \Delta s \cos\!\left(\theta_k + \frac{\Delta\theta}{2}\right), \qquad y_{k+1} = y_k + \Delta s \sin\!\left(\theta_k + \frac{\Delta\theta}{2}\right), \qquad \theta_{k+1} = \text{wrap\_angle}(\theta_k + \Delta\theta)$$

$$v = \frac{\Delta s}{\Delta t}, \qquad \omega = \frac{\Delta\theta}{\Delta t}$$

* **Midpoint (RK2) vs. Euler:** Using $\theta_{\text{mid}} = \theta_k + \frac{\Delta\theta}{2}$ is second-order accurate on circular arcs; Euler integration ($\theta_k$) systematically lags heading on curved trajectories.
* **Joint lookup by name:** `wheel_odom` and `sensor_noise` resolve `left_wheel_joint` and `right_wheel_joint` by name in `JointState.name`, never by hard-coded array index.

---

## 4. Noise Models, EKF Configuration & Design Trade-offs

### Deterministic Noise Injection (`sensor_noise`)
* **Two independent seeded RNGs:** `seed` for wheels and `seed + 1` for IMU so asynchronous topic arrival order never breaks run-to-run repeatability.
* **Wheel noise (`WheelNoiseModel`):** Asymmetric scale mismatch (`left_scale=1.015`, `right_scale=0.985`) plus Gaussian increment jitter ($\sigma = 0.002\text{ rad}$), gated when $|\Delta\phi| \le 10^{-9}$ so parked encoders do not random-walk.
* **IMU noise (`ImuNoiseModel`):** Constant yaw-rate bias (`+0.002 rad/s`) plus Gaussian gyro noise ($\sigma = 0.005\text{ rad/s}$), publishing matching variance (`2.5e-5 rad²/s²`) in `angular_velocity_covariance`.

### EKF Configuration (`config/ekf.yaml`)
* **Mode:** `two_d_mode: true`, `frequency: 50.0`, `world_frame: odom`, `base_link_frame: base_footprint`.
* **`odom0` (`/wheel/odom`):** Fuses `vx` and `vy` only (`vy = 0` with tight variance `1e-4` enforces the non-holonomic no-lateral-slip constraint). Wheel-derived `x`, `y`, `yaw`, and `vyaw` are excluded so wheel scale error does not corrupt heading.
* **`imu0` (`/imu/noisy`):** Fuses `vyaw` (angular velocity $z$) only.
* **Covariance hygiene:** All diagonal entries are strictly positive; unobserved 3D axes (`z`, `roll`, `pitch`) are set to `1e6`.

### Wall Follower (`wall_follower.py`)
* **3-state FSM:** `FIND_WALL` (drive straight at `0.25 m/s` until wall detected) → `FOLLOW_WALL` (PID from `tk_utils` holding `0.65 m` off the right wall with corner speed scaling) ↔ `TURN_LEFT` (spin in place at `0.7 rad/s` when `front < 0.65 m`, clearing at `0.85 m` hysteresis).
* **Scan filtering (`scan_utils.py`):** Rejects `NaN`, `±inf`, and out-of-range beams; normalizes angles via `wrap_angle` so sector queries work across $\pm\pi$.
* **Safety watchdog:** 10 Hz timer publishes zero `TwistStamped` if no `/scan` arrives within `0.5 s`. Verified collision-free for **5.5 minutes** (11 consecutive corners / ~3 laps).

---

## 5. Empirical Drift Results (3 Autonomous Bag Runs)

Each run restarts Gazebo and `odometry.launch.py` cleanly, records `/ground_truth`, `/wheel/odom`, `/odometry/filtered`, `/imu/noisy`, and `/scan` for ~136 s (~1 full perimeter lap), and aligns all trajectories to $(0, 0, 0)$ at $t_0$ using `scripts/analyze_bags.py` with unwrapped yaw comparison.

| Run | Estimator | Distance (m) | Final Pos Err (m) | Final Yaw Err (deg) | Pos RMSE (m) | Error / m (m/m) |
|---|---|---:|---:|---:|---:|---:|
| `p4_run1` (seed 42) | `wheel_only` | 29.39 | 16.454 | 244.38 | 11.375 | 0.5598 |
| `p4_run1` (seed 42) | `ekf` | 29.39 | 0.799 | 16.30 | 0.643 | 0.0272 |
| `p4_run2` (seed 43) | `wheel_only` | 29.38 | 16.962 | 250.54 | 11.704 | 0.5774 |
| `p4_run2` (seed 43) | `ekf` | 29.38 | 0.806 | 15.98 | 0.639 | 0.0274 |
| `p4_run3` (seed 44) | `wheel_only` | 29.43 | 16.400 | 249.83 | 11.555 | 0.5572 |
| `p4_run3` (seed 44) | `ekf` | 29.43 | 0.788 | 16.05 | 0.647 | 0.0268 |
| **Mean ± Std** | **`wheel_only`** | **29.40 ± 0.03** | **16.605 ± 0.310** | **248.25 ± 3.37** | **11.545 ± 0.165** | **0.5648 ± 0.0110** |
| **Mean ± Std** | **`ekf`** | **29.40 ± 0.03** | **0.798 ± 0.009** | **16.11 ± 0.17** | **0.643 ± 0.004** | **0.0271 ± 0.0003** |

### Key Quantitative Takeaways
* **Final position error:** **20.8× reduction (95.2%)** (`16.605 m → 0.798 m`).
* **Position RMSE:** **18.0× reduction (94.4%)** (`11.545 m → 0.643 m`).
* **Final unwrapped yaw error:** **15.4× reduction (93.5%)** (`248.25° → 16.11°`).
* **Scope of the ~20× gain:** This improvement is specific to the injected noise regime (`±1.5%` wheel scale mismatch vs. `+0.002 rad/s` gyro bias). Because the EKF takes yaw rate exclusively from `/imu/noisy` and ignores wheel-derived yaw, it rejects the wheel scale error directly; the three seeds (`42`, `43`, `44`) varied only the stochastic Gaussian jitter while holding the deterministic wheel scale mismatch and gyro bias constant across runs.
* **Residual drift matches theory:** `+0.002 rad/s × 136 s ≈ 0.272 rad (15.6°)`, closely matching the measured **16.11°** mean EKF yaw error and explaining the slight CCW rotation of the EKF trajectory relative to ground truth in `results/p4/p4_trajectories.png`.

---

## 6. Verification & Automated Test Suite

`colcon test --packages-select tkbot_odometry` passes with **0 failures** across:
* `test_diff_drive_odom.py` (4 tests): straight line with non-zero initial encoder offset, in-place spin, quarter-circle arc accuracy, $2\pi$ angle wrapping.
* `test_noise_models.py` (4 tests): bit-for-bit seed repeatability, seed sensitivity, exact scale error + standstill gating, IMU bias mean and variance.
* `test_scan_utils.py` (4 tests): `NaN`/`±inf`/bounds rejection, empty sector returns `None`, independent front/right sector isolation, wrap-around across $\pm\pi$.
* Static linters: `ament_flake8`, `ament_pep257`, and Apache-2.0 headers.

---

## 7. Failure Modes Encountered & Resolved

1. **Idle gyro-bias pre-accumulation:** Leaving `odometry.launch.py` running idle for ~210 s before driving integrated `+0.002 rad/s` into `+24°` of heading error, projecting `+0.71 m` of lateral error on a 1.88 m straight test. *Lesson:* Unmodeled gyro bias drifts even at standstill; start EKF synchronously with runs and align at $t_0$.
2. **Open-space limit cycle in `FIND_WALL`:** Commanding `(v=0.25, w=-0.25)` traced a fixed 1 m circle in the center of the room without ever reaching a wall. *Fix:* Drive straight (`w=0.0`) until `front < front_stop_dist`.
3. **False corner trigger from `-55°` beam:** Merging `front_right` into `front_dist` made a parallel wall at `0.65 m` read `0.65 / sin(55°) = 0.79 m < front_clear_dist (0.85 m)`, causing over-rotation. *Fix:* Restrict `front_dist` to `[-35°, +35°]`.
4. **ROS 2 Jazzy `SIGINT` double-shutdown `RCLError`:** `rclpy` shuts down its context before `finally:` runs on `Ctrl+C`. *Fix:* Guard `rclpy.shutdown()` with `if rclpy.ok():` and rely on `diff_drive_controller`'s command-timeout brake.
5. **Dual `/tf` publisher false alarm:** `diff_drive_controller` advertises `/tf` in `on_configure()` even when `enable_odom_tf: false`. *Verification:* Confirmed live parameter is `False`, `odom → base_footprint` publishes at EKF's 50 Hz, and stops immediately when `odometry.launch.py` is killed.
6. **Wrapped yaw metric artifact in `analyze_bags.py`:** Wrapping yaw difference into `±180°` folded `~248°` of cumulative wheel-only heading drift down to `111.75°`. *Fix:* Compare `np.unwrap()` yaw trajectories directly.

---

## 8. Known Limits

* **Unbounded long-term drift:** `robot_localization`'s 15-state EKF does not estimate gyro bias; eliminating the remaining `~0.027 m/m` drift requires a global loop-closure/localization source (SLAM in P6 and AMCL in P7).
* **Planar, no-slip assumption:** `two_d_mode: true` and tight `vy` covariance break on ramps, bumps, or heavy lateral slip.
* **Reactive-only navigation:** The wall follower has no map or global planner and cannot escape narrow dead-ends or navigate to arbitrary goal poses.

