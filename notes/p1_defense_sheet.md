# P1 Defense Sheet: `node_zoo`

One-page interview reference for the P1 ROS 2 Jazzy sensor-monitor-action pipeline (`ros2-toolkit`).

---

## 1. Computation Graph (Namespace `/p1`)

```text
[sensor_sim]
   |
   |  (publishes std_msgs/msg/Float32, QoS: BEST_EFFORT, depth 10)
   v
/p1/sensors/temperature   <--- remapped from relative topic 'temperature'
   |
   +---> [monitor]
            |-- publishes: /p1/temperature_avg  (std_msgs/msg/Float32, depth 10)
            |-- publishes: /p1/alarm            (std_msgs/msg/Bool, depth 10)
            +-- service:   /p1/reset_stats      (std_srvs/srv/Trigger)

[countdown_client]  <--action goal / feedback / cancel / result-->  [countdown_server]
                   action: /p1/countdown (tk_interfaces/action/Countdown)
```

---

## 2. QoS Table & Experiment Result

| Endpoint | Topic | Reliability | History / Depth | Outcome |
|---|---|---|---|---|
| `sensor_sim` publisher | `/p1/sensors/temperature` | `BEST_EFFORT` | `KEEP_LAST`, `10` | Publishes continuous stream |
| `monitor` subscriber (Exp. A) | `/p1/sensors/temperature` | `RELIABLE` | `KEEP_LAST`, `10` | **No connection**; messages dropped |
| `monitor` subscriber (Exp. B) | `/p1/sensors/temperature` | `BEST_EFFORT` | `KEEP_LAST`, `10` | **Connected**; receives stream |

* **Result:** A `BEST_EFFORT` publisher cannot satisfy a `RELIABLE` subscriber's requested QoS policy in DDS. Aligning both endpoints to `BEST_EFFORT` restores message flow and suits high-rate sensor streams where newer samples supersede older ones.

---

## 3. Why Each Interface Type

* **Topic (`/p1/sensors/temperature`, `/p1/temperature_avg`, `/p1/alarm`):** Continuous, streaming state and telemetry with decoupled many-to-many pub/sub delivery and configurable QoS.
* **Service (`/p1/reset_stats` — `std_srvs/srv/Trigger`):** Short, synchronous request/response command that clears the rolling window and returns a boolean status plus cleared-sample count.
* **Action (`/p1/countdown` — `tk_interfaces/action/Countdown`):** Long-running countdown task requiring periodic feedback (`remaining`), live mid-execution cancellation (`is_cancel_requested` -> `canceled()`), and a final outcome (`completed`, `final_value`).

---

## 4. Five Real Failures & Fixes

1. **Incompatible QoS (`BEST_EFFORT` vs. `RELIABLE`):** `monitor` received zero messages from `sensor_sim` even though `sensor_sim` was publishing. *Fix:* Switched `monitor`'s subscription QoS reliability to `BEST_EFFORT` to match `sensor_sim` and verified via `ros2 topic info --verbose`.
2. **Service Name Namespace Resolution:** Defining `'reset_stats'` as a relative name on `monitor` in namespace `/p1` resolved to `/p1/reset_stats` rather than `/p1/monitor/reset_stats`. *Fix:* Verified with `ros2 service list` and documented relative vs. private (`~/`) name resolution.
3. **Non-Live `alarm_threshold` Parameter:** Copying `alarm_threshold` once in `__init__` meant `ros2 param set /p1/monitor alarm_threshold 20.0` changed the parameter server value without updating alarm evaluation. *Fix:* Added `add_on_set_parameters_callback` with validation so threshold updates take effect immediately.
4. **Stale YAML & Missing Launch Wiring:** `config/node_zoo.yaml` used `publish_rate` and `28.0` while `sensor_sim` expected `publish_rate_hz` and the launch file did not load the YAML or expose a `rate` launch argument. *Fix:* Aligned YAML keys/node names, passed `params_file` into node `parameters`, and added `DeclareLaunchArgument('rate')`.
5. **`colcon test` Lint Failures (`ament_flake8` / `ament_pep257`):** Missing trailing newlines (W292), single blank line before `def` in `test_stats.py` (E302), lines over 99 characters, and missing docstrings caused test failures. *Fix:* Added docstrings, enforced 2 blank lines before top-level functions, wrapped lines under 99 chars, and added trailing newlines.

---

## 5. Measured Metrics

* **Publish Rate:** **24 messages** recorded over **~11.5 s** (**~2 Hz** measured vs. **2.0 Hz** configured `publish_rate_hz`).
* **Bag Footprint:** **~5.2 KB** recorded bag size for the ~11.5 s capture.
* **Unit Tests:** `RollingMean` (`node_zoo/stats.py`) tested independently of `rclpy` via `pytest` (`colcon test --packages-select node_zoo`).