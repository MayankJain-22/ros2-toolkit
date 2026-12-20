#the qos profile code on publisher and subscriber are respectively- \

CASE 1: 

#Susbscriber

monitor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

#publisher 
sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

this resulted in 
CMD - ros2 topic info /p1/sensors/temperature --verbose
OUTPUT:
Type: std_msgs/msg/Float32

Publisher count: 1

Node name: sensor_sim
Node namespace: /p1
Topic type: std_msgs/msg/Float32
Topic type hash: RIHS01_7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2
Endpoint type: PUBLISHER
GID: 01.0f.56.f6.4b.3a.b6.b3.00.00.00.00.00.00.13.03
QoS profile:
  Reliability: BEST_EFFORT
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: monitor
Node namespace: /p1
Topic type: std_msgs/msg/Float32
Topic type hash: RIHS01_7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2
Endpoint type: SUBSCRIPTION
GID: 01.0f.56.f6.4c.3a.01.ed.00.00.00.00.00.00.13.04
QoS profile:
  Reliability: RELIABLE
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

CASE 2: 

#Susbscriber

monitor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

#publisher 
sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

this resulted in 
Type: std_msgs/msg/Float32

Publisher count: 1

Node name: sensor_sim
Node namespace: /p1
Topic type: std_msgs/msg/Float32
Topic type hash: RIHS01_7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2
Endpoint type: PUBLISHER
GID: 01.0f.56.f6.10.3f.50.62.00.00.00.00.00.00.13.03
QoS profile:
  Reliability: BEST_EFFORT
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: monitor
Node namespace: /p1
Topic type: std_msgs/msg/Float32
Topic type hash: RIHS01_7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2
Endpoint type: SUBSCRIPTION
GID: 01.0f.56.f6.11.3f.97.3d.00.00.00.00.00.00.13.04
QoS profile:
  Reliability: BEST_EFFORT
  History (Depth): UNKNOWN
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

# ROS 2 DDS QoS Compatibility Reference

In ROS 2, DDS matches publishers (`offered` QoS) with subscribers (`requested` QoS) using the **RxO (Requested vs. Offered)** model: the publisher's offered guarantee must be **greater than or equal to** what the subscriber requests.

---

## 1. Reliability Compatibility

| Publisher (`offered`) | Subscriber (`requested`) | Compatible? | Behavior & Use Case                                                                         |
| :-------------------- | :----------------------- | :---------- | :------------------------------------------------------------------------------------------ |
| `RELIABLE`            | `RELIABLE`               | **Yes**     | Retransmits dropped samples; used for commands, state transitions, and critical messages.     |
| `RELIABLE`            | `BEST_EFFORT`            | **Yes**     | Publisher guarantees delivery; subscriber accepts samples without demanding retries.          |
| `BEST_EFFORT`         | `BEST_EFFORT`            | **Yes**     | No retransmission overhead; standard for high-rate sensor streams (LiDAR, IMU, temperature). |
| `BEST_EFFORT`         | `RELIABLE`               | **No**      | **DDS refuses to match endpoints**; zero messages are delivered.                            |

---

## 2. Durability Compatibility

| Publisher (`offered`) | Subscriber (`requested`) | Compatible? | Behavior & Use Case                                                                      |
| :-------------------- | :----------------------- | :---------- | :--------------------------------------------------------------------------------------- |
| `TRANSIENT_LOCAL`     | `TRANSIENT_LOCAL`        | **Yes**     | Publisher caches historical samples for late-joining subscribers (maps, static TF, params). |
| `TRANSIENT_LOCAL`     | `VOLATILE`               | **Yes**     | Publisher caches samples, but subscriber only receives messages published after it joins.   |
| `VOLATILE`            | `VOLATILE`               | **Yes**     | No history persisted; subscribers only receive live messages after connection.             |
| `VOLATILE`            | `TRANSIENT_LOCAL`        | **No**      | **DDS refuses to match endpoints**; publisher does not retain past samples for late joiners. |

---

## 3. Liveliness Compatibility

| Publisher (`offered`) | Subscriber (`requested`) | Compatible? | Notes                                                                                     |
| :-------------------- | :----------------------- | :---------- | :---------------------------------------------------------------------------------------- |
| `MANUAL_BY_TOPIC`     | `MANUAL_BY_TOPIC`        | **Yes**     | Publisher explicitly asserts liveliness per topic within `lease_duration`.                 |
| `MANUAL_BY_TOPIC`     | `AUTOMATIC`              | **Yes**     | Stronger offered assertion satisfies weaker automatic check (if `offered_lease <= req_lease`). |
| `AUTOMATIC`           | `AUTOMATIC`              | **Yes**     | DDS infrastructure automatically asserts liveliness while process runs (`offered <= req`).    |
| `AUTOMATIC`           | `MANUAL_BY_TOPIC`        | **No**      | **DDS refuses to match endpoints**; automatic assertion does not satisfy manual assertion.  |

> **Lease Duration Rule:** Regardless of kind, `offered_lease_duration` must be **less than or equal to** (`<=`) `requested_lease_duration`.

---

## 4. Timing, Queueing & Other QoS Policies

| QoS Policy    | Compatibility Rule (`offered` vs. `requested`) | Effect When Violated                                                              |
| :------------ | :--------------------------------------------- | :---------------------------------------------------------------------------------- |
| **Deadline**  | `offered_period <= requested_period`           | **Incompatible:** DDS will not connect if publisher is slower than subscriber expects. |
| **Lifespan**  | Per-message expiration (`age > lifespan`)      | Does not block matching; expired messages are discarded before delivery to subscribers. |
| **History**   | Local per-endpoint setting (`KEEP_LAST` / `ALL`) | Does not block matching; governs local DDS send/receive queue behavior only.          |
| **Depth**     | Local queue size when `History == KEEP_LAST`   | Does not block matching; controls how many recent samples are buffered before eviction.  |

---

## 5. Common Built-in ROS 2 QoS Profiles

| Profile (`rclpy.qos`)        | Reliability     | Durability | History / Depth    | Typical Usage                              |
| :--------------------------- | :-------------- | :--------- | :----------------- | :----------------------------------------- |
| `qos_profile_default` / `10` | `RELIABLE`      | `VOLATILE` | `KEEP_LAST` (`10`) | General topics, commands, state updates    |
| `qos_profile_sensor_data`    | `BEST_EFFORT`   | `VOLATILE` | `KEEP_LAST` (`5`)  | High-frequency sensor streams              |
| `qos_profile_parameters`     | `RELIABLE`      | `VOLATILE` | `KEEP_LAST` (`1000`)| Parameter events and services              |
| `qos_profile_services_default`| `RELIABLE`     | `VOLATILE` | `KEEP_LAST` (`10`) | ROS 2 services and action goals/results    |
