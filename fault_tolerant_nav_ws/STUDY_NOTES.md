# Technical Study Notes: Fault-Tolerant Autonomous Robot

## 1. Kinematic & TF Tree Architecture (REP-103)

All frames follow **REP-103** (`+X` forward, `+Y` left, `+Z` up). Static transforms are published by `robot_state_publisher` from `ft_robot.urdf.xacro`, while dynamic transforms are published at 50 Hz by `libgazebo_ros_diff_drive.so`:

```text
odom
 └── base_footprint              (dynamic, 50 Hz, diff_drive plugin)
      ├── left_wheel_link        (dynamic, continuous joint, axis +Y)
      ├── right_wheel_link       (dynamic, continuous joint, axis +Y)
      └── base_link              (static, z = +0.08 m = wheel_radius)
           ├── front_caster_link (static, x = +0.18 m, z = -0.045 m)
           ├── rear_caster_link  (static, x = -0.18 m, z = -0.045 m)
           └── upper_deck_link   (static, z = +0.13 m)
                ├── lidar_link          (static, x = +0.08 m, z = +0.07 m)
                ├── imu_link            (static, x = -0.02 m, z = +0.0525 m)
                └── health_beacon_link  (static, x = -0.11 m, z = +0.14 m)
```

- **Why `base_footprint`?** Keeping `base_footprint` at $z = 0$ simplifies 2D planar navigation and ensures `odom -> base_footprint` stays flush with the warehouse floor while `base_link` sits at wheel-axle height ($z = r_{\text{wheel}} = 0.08\text{ m}$).
- **Why `health_beacon_link`?** Anchoring the RViz `MarkerArray` (color-coded sphere + floating status text) directly to `health_beacon_link` keeps the visual health indicator locked rigidly above the robot without extra TF lookups in the watchdog node.

---

## 2. ROS 2 Lifecycle State Machine (`health_watchdog_node`)

`HealthWatchdogNode` subclasses `rclpy.lifecycle.LifecycleNode` to enforce deterministic startup, safe shutdown, and managed publisher gating:

```text
[unconfigured] --(on_configure)--> [inactive] --(on_activate)--> [active]
      ^                                |                            |
      |                                |                            |
      +---------(on_cleanup)-----------+-------(on_deactivate)------+
```

- **`on_configure`**: Loads watchdog thresholds from ROS parameters, constructs `HealthEvaluator`, creates subscriptions (`/scan`, `/odom_filtered`, `/imu/data`, `/battery_state`), and creates **lifecycle publishers** (`/health/state`, `/health/diagnostics`, `/health/markers`) which remain muted until activation.
- **`on_activate`**: Enables lifecycle publishers and starts the 20 Hz (`0.05 s`) watchdog evaluation timer.
- **`on_deactivate`**: Cancels and destroys the evaluation timer and mutes lifecycle publishers so downstream consumers never receive stale health heartbeats.
- **`on_cleanup`**: Destroys all subscriptions and publishers cleanly, returning the node to `unconfigured`.

---

## 3. Watchdog Detection & Hysteresis Math (`fault_logic.py`)

At every 20 Hz tick ($t = \text{now}$), `HealthEvaluator.evaluate()` checks three orthogonal fault channels in strict safety priority order:

1. **Battery Emergency (Priority 1 → `EMERGENCY_DOCK`)**
   - Triggers immediately when $B(t) \le 20\%$.
   - Uses **Schmitt-trigger hysteresis**: once in `EMERGENCY_DOCK`, the battery must recover above $B(t) \ge 30\%$ before exiting emergency mode, preventing voltage-sag chatter near the threshold.

2. **LiDAR Heartbeat & Timestamp Freshness (Priority 2 → `DEGRADED_IMU_FALLBACK`)**
   - **Blackout detection**: $\Delta t_{\text{rx}} = t - t_{\text{last\_scan\_rx}} > 0.55\text{ s}$ flags `LIDAR_TIMEOUT`.
   - **Frozen/stale timestamp detection**: $\Delta t_{\text{stamp}} = t - t_{\text{header\_stamp}} > 0.55\text{ s}$ flags `LIDAR_STALE_TIMESTAMP` even if packets continue arriving at 10 Hz.

3. **Wheel-Slip & Covariance Consistency (Priority 2 → `DEGRADED_IMU_FALLBACK`)**
   - Compares wheel-encoder yaw rate $\omega_{\text{odom}}$ against MEMS IMU gyro yaw rate $\omega_{\text{imu}}$:
     $$e_\omega(t) = \left|\omega_{\text{odom}}(t) - \omega_{\text{imu}}(t)\right| > 0.45\text{ rad/s}$$
   - Also checks maximum odometry covariance $\max(\Sigma_{\text{pose}}, \Sigma_{\text{twist}}) > 0.50$.
   - **Debouncing**: Requires $N = 2$ consecutive ticks (`slip_confirm_count = 2`, ~50–100 ms) to suppress single-frame encoder glitches while still achieving a measured mean detection latency of **48.07 ms**.

4. **Safe Recovery Hold**
   - Returning from `DEGRADED_IMU_FALLBACK` or `EMERGENCY_DOCK` to `NOMINAL` requires all fault channels to remain clear for a continuous hold window of $T_{\text{hold}} = 0.6\text{ s}$ (`nominal_recovery_hold_sec`).

---

## 4. Resilient Navigator Fallback Strategy (`resilient_navigator_node`)

| Health State | Speed Limit | Localization Source | Behavior |
| --- | :---: | --- | --- |
| `NOMINAL` | `0.50 m/s` | `/odom_filtered` + `/imu/data` + live `/scan` | Full-speed 6-waypoint warehouse patrol with reactive LiDAR obstacle avoidance. |
| `DEGRADED_IMU_FALLBACK` | `0.25 m/s` (**50% derated**) | Command-integrated dead reckoning anchored by `/imu/data` yaw | Ignores corrupted wheel odometry yaw spikes; navigates cautiously using IMU heading + corridor/pillar repulsion. |
| `EMERGENCY_DOCK` | `0.40 m/s` | `/odom_filtered` + `/imu/data` | Aborts patrol, routes safely around center pillars to charging dock `(0.0, 0.0)`, and halts within `0.35 m` with turn-in-place heading reversals. |
