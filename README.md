<div align="center">

# Fault-Tolerant Self-Healing Autonomous Mobile Robot (ROS 2 Humble)

**Production-Oriented Robotics Reliability Engineering · Chaos Engineering · C++17 Safety Supervision · Autonomous Recovery**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress_6.18-orange)](https://gazebosim.org/)
[![C++17 & Python 3](https://img.shields.io/badge/Code-C%2B%2B17_%7C_Python_3.10-blue)](#architecture-highlights)
[![CI Status](https://img.shields.io/badge/Lint_%26_Tests-0_Warnings_%7C_4%2F4_PASS-brightgreen)](.github/workflows/ci.yml)
[![Safety Compliance](https://img.shields.io/badge/Safety_Compliance-100%25_(11%2F11)-success)](#v10--v20-measured-performance-breakthrough)
[![License](https://img.shields.io/badge/License-Apache_2.0-lightgrey)](LICENSE)

[**View 12-Slide Presentation**](resilient_amr_v2_ws/docs/PRESENTATION.md) · [**Download PDF Deck**](resilient_amr_v2_ws/docs/presentation/Resilient_AMR_Presentation.pdf) · [**Flagship v2.0 README**](resilient_amr_v2_ws/README.md) · [**Architecture Spec**](resilient_amr_v2_ws/docs/ARCHITECTURE.md)

</div>

---

## Executive Summary

Real-world autonomous mobile robots cannot assume their LiDAR, IMU, wheel encoders, localization, communication links, or battery are always reliable. This portfolio repository demonstrates a complete, experimentally validated **fault-tolerant, self-healing ROS 2 autonomous mobile robot** built across three documented engineering iterations:

| Workspace | Stack & Focus | Key Measured Outcome |
| :--- | :--- | :--- |
| [**`resilient_amr_v2_ws`**](resilient_amr_v2_ws/) *(Flagship v2.0)* | Gazebo Fortress + `gz_ros2_control` + **C++17 EKF Sensor Fusion Gate** + **C++17 State-Aware Safety Supervisor** + Nav2 + Stationary AMCL Self-Healing + 10 Modular Packages | **`1.028x` RTF**, **`454 ms`** sim detection, **`100%`** classification & safety (11/11 + Physical `mu=0.03` slip), **`0 FP / 0 FN`**, **`0` lint warnings** |
| [**`resilient_amr_ws`**](resilient_amr_ws/) *(Baseline v1.0)* | First full 10-package Gazebo Fortress + Nav2 + `robot_localization` + `diagnostic_aggregator` + C++ Safety Supervisor architecture | `0.433x` RTF, `943 ms` detection, `100%` classification/safety (10/10), intentional fail-safe latch on Test #10 |
| [**`fault_tolerant_nav_ws`**](fault_tolerant_nav_ws/) *(Early Prototype)* | Gazebo Classic 11 + custom Python reactive navigator + 3-fault proof-of-concept | 20 randomized trials, `271 ms` mean detection, `0` collisions |

---

## Project Presentation (GitHub-Native 12-Slide Deck)

> Browse the full annotated deck in [**`resilient_amr_v2_ws/docs/PRESENTATION.md`**](resilient_amr_v2_ws/docs/PRESENTATION.md) or view/download the printable PDF [**`Resilient_AMR_Presentation.pdf`**](resilient_amr_v2_ws/docs/presentation/Resilient_AMR_Presentation.pdf).

| Executive KPIs & Scope | End-to-End 10-Package Architecture |
| :---: | :---: |
| [![Slide 1: Title](resilient_amr_v2_ws/docs/presentation/slides/slide_01.png)](resilient_amr_v2_ws/docs/PRESENTATION.md#slide-1--title) | [![Slide 3: Architecture](resilient_amr_v2_ws/docs/presentation/slides/slide_03.png)](resilient_amr_v2_ws/docs/PRESENTATION.md#slide-3--end-to-end-ros-2-system-architecture) |
| **v2.0 Live Benchmark (11 Scenarios)** | **v1.0 → v2.0 Performance Breakthrough** |
| [![Slide 9: Benchmark](resilient_amr_v2_ws/docs/presentation/slides/slide_09.png)](resilient_amr_v2_ws/docs/PRESENTATION.md#slide-9--v20-live-full-stack-reliability-benchmark) | [![Slide 11: v1 vs v2](resilient_amr_v2_ws/docs/presentation/slides/slide_11.png)](resilient_amr_v2_ws/docs/PRESENTATION.md#slide-11--data-driven-engineering-iteration-v10--v20) |

<details>
<summary><b>Click to view all 12 presentation slides inline</b></summary>

1. ![Slide 1](resilient_amr_v2_ws/docs/presentation/slides/slide_01.png)
2. ![Slide 2](resilient_amr_v2_ws/docs/presentation/slides/slide_02.png)
3. ![Slide 3](resilient_amr_v2_ws/docs/presentation/slides/slide_03.png)
4. ![Slide 4](resilient_amr_v2_ws/docs/presentation/slides/slide_04.png)
5. ![Slide 5](resilient_amr_v2_ws/docs/presentation/slides/slide_05.png)
6. ![Slide 6](resilient_amr_v2_ws/docs/presentation/slides/slide_06.png)
7. ![Slide 7](resilient_amr_v2_ws/docs/presentation/slides/slide_07.png)
8. ![Slide 8](resilient_amr_v2_ws/docs/presentation/slides/slide_08.png)
9. ![Slide 9](resilient_amr_v2_ws/docs/presentation/slides/slide_09.png)
10. ![Slide 10](resilient_amr_v2_ws/docs/presentation/slides/slide_10.png)
11. ![Slide 11](resilient_amr_v2_ws/docs/presentation/slides/slide_11.png)
12. ![Slide 12](resilient_amr_v2_ws/docs/presentation/slides/slide_12.png)

</details>

---

## v1.0 → v2.0 Measured Performance Breakthrough

Every metric below was measured live against headless Gazebo Fortress (`seed=42`) on the exact same Ubuntu 22.04 WSL2 machine (8 vCPUs, 7.6 GiB RAM). **No experimental results are fabricated.**

| Metric | v1.0 Baseline | **v2.0 Flagship** | Measured Improvement |
| :--- | :---: | :---: | :---: |
| **Gazebo Real-Time Factor (RTF)** | `0.433x` | **`1.028x`** | **+137% (Full Real-Time)** |
| **Gazebo CPU Usage** | `77.7%` | **`47.3%`** | **-39% CPU** |
| **Mean Wall Fault Detection Latency** | `943.2 ms` | **`460.7 ms`** (`454.0 ms` sim) | **-51.2% faster** |
| **Mean Wall Recovery Time** | `7.21 s` | **`5.10 s`** *(incl. 23.9 s live dock)* | **-29.3% faster** |
| **Nav2 `bt_navigator` Rate Warnings** | `25` | **`0`** | **Eliminated** |
| **Classification & Safety Compliance** | `100%` (10/10) | **`100%` (11/11)** + Physical Slip (#12) | **+2 Live Scenarios** |
| **Recovery / Operator Reset Success** | `88.9%` (8/9) | **`100%` (10/10)** | **Audited Reset Service** |
| **False Positives / False Negatives** | `0 / 0` | **`0 / 0`** | **Zero Spurious Faults** |
| **CI Hygiene (`colcon test` / `flake8`)** | `err` / `22 warn` | **`4/4 PASS` / `0 warnings`** | **Production Clean** |

![v1 vs v2 Comparison](resilient_amr_v2_ws/docs/results/v1_vs_v2_comparison.png)

---

## Architecture Highlights

- **Isolated Chaos Engineering Bus (`/raw/* → /sensors/*`)**: `fault_injector_node` injects all **6 fault domains** (LiDAR, Wheel Encoders, Wheel Slip, IMU, Battery, Communications) with multi-fault presets, seeded RNG repeatability, live `/fault_injection/active_faults` broadcast, and JSONL audit logs—never silently corrupting production data.
- **Strictly Independent Health Monitor (`robot_health_monitor`)**: Never subscribes to `/fault_injection/*`; classifies **6 per-sensor conditions** (`OK`, `STOPPED`, `STALE`, `INVALID`, `PLAUSIBLE_UNRELIABLE`, `WARNING`) and **4 operational states** (`HEALTHY`, `DEGRADED`, `CRITICAL`, `RECOVERING` with `3.0 s` hysteresis); integrates standard ROS 2 `diagnostic_updater` + `diagnostic_aggregator` (`/diagnostics_agg`) and RViz2 3D Health Beacon.
- **Always-On C++17 Safety Layer (`robot_control`)**:
  - `safety_supervisor_node`: Velocity limiter (`/cmd_vel_nav → /cmd_vel_safe`), priority-255 `/e_stop_lock` owner into `twist_mux`, independent dead-man watchdog, `GetState`-driven lifecycle verifier, and `/safety_supervisor/reset_estop` audited operator reset service.
  - `ekf_sensor_gate_node`: Dynamically inflates wheel-odom covariance (`×40` lin / `×200` yaw) under wheel slip, safely clamps corrupted encoder spikes without starving EKF TF, and gates off spiking/frozen IMU streams.
- **Self-Healing Recovery & Lifecycle Mission Management**: Drift-bounded EKF fallback (`2.5 m / 15 s`), stationary AMCL `/request_nomotion_update` relocalization, live Nav2 **Autonomous Return-to-Dock** (`23.9 s`, `0.572 m`), and verified Gazebo **physical `mu=0.03` low-friction tire slip** (`0.514 m/s` max linear slip, `0.860 rad/s` max yaw slip).

---

## Quick Start (Flagship v2.0)

```bash
# 1. Install ROS 2 Humble dependencies
sudo apt update && sudo apt install -y \
  ros-humble-ros-gz ros-humble-xacro ros-humble-rviz2 \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gz-ros2-control \
  ros-humble-robot-localization ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-diagnostic-updater ros-humble-diagnostic-aggregator \
  ros-humble-rqt-robot-monitor ros-humble-twist-mux

# 2. Build resilient_amr_v2_ws cleanly
source /opt/ros/humble/setup.bash
cd resilient_amr_v2_ws
colcon build --symlink-install
source install/setup.bash

# 3. Launch live GUI demo (Gazebo Fortress + RViz2 + Nav2 + Safety Stack)
ros2 launch robot_bringup full_system.launch.py headless:=false use_rviz:=true enable_mission:=true

# 4. Inject faults in Terminal 2
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'battery_low_dock', seed: 42, duration_sec: 0.0}"
ros2 service call /fault_injector/clear robot_interfaces/srv/ClearFault "{fault_id: 'ALL'}"
```

---

## Author

**Omar Mwafy** — Mechatronics Engineering Portfolio  
GitHub: [@Oomar666](https://github.com/Oomar666)
