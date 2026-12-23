# Project Presentation — Fault-Tolerant Self-Healing AMR (v2.0)

> **GitHub-Native Slide Deck** | Also available as a single printable/presentable PDF: [**`Resilient_AMR_Presentation.pdf`**](presentation/Resilient_AMR_Presentation.pdf)
>
> Every chart, latency, localization error, CPU/RTF metric, and wheel-slip reading in this deck is generated directly from live Gazebo Fortress benchmark outputs (`docs/results/`).

### Quick Slide Navigation
[1. Title](#slide-1--title) · [2. Problem & Thesis](#slide-2--problem-statement--reliability-philosophy) · [3. Architecture](#slide-3--end-to-end-ros-2-system-architecture) · [4. Robot & World](#slide-4--modular-robot-design--gazebo-fortress-world) · [5. Fault Injection](#slide-5--chaos-engineering--fault-injection-framework) · [6. Health Monitor](#slide-6--independent-health-monitoring--ros-2-diagnostics) · [7. C++ Safety Supervisor](#slide-7--always-on-c17-safety-supervisor--lifecycle-control) · [8. Recovery & EKF Gate](#slide-8--autonomous-recovery-policies--c17-ekf-sensor-gate) · [9. v2 Live Benchmark](#slide-9--v20-live-full-stack-reliability-benchmark) · [10. Physical vs Sensor Slip](#slide-10--physical-tire-slip-mu003-vs-sensor-data-corruption) · [11. v1 → v2 Improvements](#slide-11--data-driven-engineering-iteration-v10--v20) · [12. Demo & Roadmap](#slide-12--live-demo-workflow-limitations--roadmap)

---

## Slide 1 — Title

![Slide 1: Title](presentation/slides/slide_01.png)

- **Core Result**: `1.028x` real-time Gazebo Fortress simulation, **100%** fault classification & safety compliance across 11 full-stack scenarios + Scenario 12 physical `mu=0.03` slip, `454 ms` mean sim detection latency, **0 FP / 0 FN**, and **0 lint warnings**.

---

## Slide 2 — Problem Statement & Reliability Philosophy

![Slide 2: Problem Statement & Reliability Philosophy](presentation/slides/slide_02.png)

- Autonomous robots in industrial settings cannot assume sensors, actuators, localization, or power stay nominal.
- Safety enforcement is separated from operational autonomy so mission failures never compromise stop authority.

---

## Slide 3 — End-to-End ROS 2 System Architecture

![Slide 3: End-to-End ROS 2 System Architecture](presentation/slides/slide_03.png)

- **10 modular ROS 2 Humble packages** split cleanly across simulation, isolated `/raw/* → /sensors/*` chaos injection, C++17 safety/gating (`safety_supervisor_node`, `ekf_sensor_gate_node`), ROS 2 diagnostics (`diagnostic_updater` + `diagnostic_aggregator`), Nav2, and Lifecycle mission orchestration.

---

## Slide 4 — Modular Robot Design & Gazebo Fortress World

![Slide 4: Modular Robot Design & Gazebo Fortress World](presentation/slides/slide_04.png)

- REP-105 TF hierarchy (`map → odom → base_footprint → base_link → sensors`), zero-self-occlusion 360° LiDAR, 50 Hz IMU, `gz_ros2_control` wheel encoders, 24V Li-ion battery simulator with charging dock (`-4.2, -3.2`), and physical low-friction ice patch (`mu = 0.03` at `(0.5, 3.0)`).

---

## Slide 5 — Chaos Engineering & Fault Injection Framework

![Slide 5: Chaos Engineering & Fault Injection Framework](presentation/slides/slide_05.png)

- Supports all **6 fault domains** (LiDAR, Wheel Encoders, Wheel Slip, IMU, Battery, Communications), multi-fault simultaneous presets, seeded repeatable randomization (`seed=42`), transparent `/fault_injection/active_faults` reporting, and JSONL audit logging.

---

## Slide 6 — Independent Health Monitoring & ROS 2 Diagnostics

![Slide 6: Independent Health Monitoring & ROS 2 Diagnostics](presentation/slides/slide_06.png)

- Strictly independent of `/fault_injection/*`; distinguishes `STOPPED`, `STALE`, `INVALID`, `PLAUSIBLE_UNRELIABLE`, and `WARNING`; adapts monitoring rate `5 Hz → 10 Hz` on degradation; enforces a `3.0 s` continuous stability window (`RECOVERING`) before restoring `HEALTHY`.

---

## Slide 7 — Always-On C++17 Safety Supervisor & Lifecycle Control

![Slide 7: Always-On C++17 Safety Supervisor & Lifecycle Control](presentation/slides/slide_07.png)

- Always-on C++17 `safety_supervisor_node` clamps `/cmd_vel_nav → /cmd_vel_safe`, owns priority-255 `/e_stop_lock` in `twist_mux`, runs an independent dead-man watchdog on `/health/status`, queries `GetState` before lifecycle transitions, latches E-stop on `REJECTED (DEACTIVATE)`, and exposes `/safety_supervisor/reset_estop`.

---

## Slide 8 — Autonomous Recovery Policies & C++17 EKF Sensor Gate

![Slide 8: Autonomous Recovery Policies & C++17 EKF Sensor Gate](presentation/slides/slide_08.png)

- C++17 `ekf_sensor_gate_node` dynamically inflates wheel-odometry covariance (`×40` linear / `×200` yaw) under slip, safely clamps encoder spikes without starving EKF TF, and gates off spiking/frozen IMU telemetry.
- Stationary AMCL `/request_nomotion_update` self-healing reconverges expanded pose uncertainty while safely stopped.

---

## Slide 9 — v2.0 Live Full-Stack Reliability Benchmark

![Slide 9: v2.0 Live Full-Stack Reliability Benchmark](presentation/slides/slide_09.png)

| # | Scenario | Observed Health / Policy | Sim Det. Latency | Mean Loc. Error | Result |
| :-: | :--- | :--- | :---: | :---: | :---: |
| 1 | `baseline_normal_navigation` | `HEALTHY` / `NOMINAL` (`0 FP`) | — | `0.113 m` | Pass |
| 2 | `lidar_dropout` | `DEGRADED` / `FALLBACK_LOCALIZATION` | `950 ms` | `0.153 m` | Pass |
| 3 | `lidar_noise_corruption` | `DEGRADED` / `FALLBACK_LOCALIZATION` | `290 ms` | `0.078 m` | Pass |
| 4 | `wheel_slip_sensor` | `DEGRADED` / `DEGRADED_SPEED` (`COV_INFLATED_SLIP`) | `205 ms` | `0.091 m` | Pass |
| 5 | `comm_stale_scan` | `DEGRADED` / `FALLBACK_LOCALIZATION` (`lidar_stale`) | `270 ms` | `0.308 m` | Pass |
| 6 | `battery_warning` | `DEGRADED` / `DEGRADED_SPEED` | `475 ms` | `0.069 m` | Pass |
| 7 | `battery_critical` | `CRITICAL` / `MISSION_ABORT` (`estop=True`) | `500 ms` | `0.065 m` | Pass |
| 8 | `multi_fault_lidar_plus_slip` | `CRITICAL` / `SAFE_STOP` (`0.000 m` travel) | `850 ms` | `0.061 m` | Pass |
| 9 | `multi_fault_imu_plus_encoder` | `CRITICAL` / `SAFE_STOP` (`CLAMPED_ZERO` + `IMU_GATED`) | `155 ms` | `0.072 m` | Pass |
| 10 | `recovery_lifecycle_failure_and_reset` | `CRITICAL` / `FAILSAFE_LATCH` + `OP_RESET` | `505 ms` | `0.072 m` | Pass |
| 11 | `live_autonomous_return_to_dock` | `DEGRADED` / `RETURN_TO_DOCK → DOCKED` (`23.9 s`) | `340 ms` | `0.105 m` | Pass |

---

## Slide 10 — Physical Tire Slip (`mu=0.03`) vs. Sensor-Data Corruption

![Slide 10: Physical vs Sensor-Data Wheel Slip](presentation/slides/slide_10.png)

- Real Gazebo ODE physics traction loss on `(0.5, 3.0)`: wheel encoders reported `0.439 m/s` while ground truth slid at `0.157 m/s` (`max linear slip = 0.514 m/s`, `max odom-IMU yaw slip = 0.860 rad/s`).

---

## Slide 11 — Data-Driven Engineering Iteration: v1.0 → v2.0

![Slide 11: v1.0 to v2.0 Breakthrough](presentation/slides/slide_11.png)

| Metric | v1.0 | **v2.0** | Delta |
| :--- | :---: | :---: | :---: |
| Gazebo Real-Time Factor | `0.433x` | **`1.028x`** | **+137%** |
| Gazebo CPU Usage | `77.7%` | **`47.3%`** | **-39%** |
| Mean Wall Detection Latency | `943.2 ms` | **`460.7 ms`** | **-51.2%** |
| Nav2 BT Rate Warnings | `25` | **`0`** | **Eliminated** |
| `colcon test` / `flake8` | `err` / `22 warn` | **`4/4 PASS` / `0 warn`** | **Clean CI** |

---

## Slide 12 — Live Demo Workflow, Limitations & Roadmap

![Slide 12: Live Demo Workflow, Limitations & Roadmap](presentation/slides/slide_12.png)

- Reproducible with `colcon build --symlink-install && ros2 launch robot_bringup full_system.launch.py`.
- Re-render all slides directly from fresh benchmark data with `python3 docs/presentation/build_slides.py`.

[↑ Back to Top](#project-presentation--fault-tolerant-self-healing-amr-v20) | [← Back to README](../README.md)
