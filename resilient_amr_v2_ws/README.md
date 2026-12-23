# Fault-Tolerant Self-Healing Autonomous Mobile Robot — **v2.0** (`resilient_amr_v2_ws`)

**ROS 2 Humble | Gazebo Fortress 6.18 | `ros2_control` | C++17 EKF Sensor Fusion Gate | C++17 Safety Supervisor | Nav2 + Stationary AMCL Self-Healing | ROS 2 Lifecycle & Diagnostics | Chaos Engineering**

Version **2.0** upgrades the v1 baseline ([`resilient_amr_ws`](../resilient_amr_ws)) based on live CPU/RTF profiling, code auditing, and state-estimation failure analysis—doubling simulation speed to **1.03× real time**, halving fault detection latency (**-51%**), introducing a **C++17 Adaptive EKF Sensor Fusion Gate**, adding **stationary AMCL self-healing relocalization**, hardening **state-aware ROS 2 Lifecycle supervision**, and validating **12 live scenarios** including autonomous return-to-dock and true Gazebo physics tire slip (`mu = 0.03`).

---

## Project Presentation (GitHub-Compatible Slide Deck)

> **View Full 12-Slide Deck on GitHub:** [**`docs/PRESENTATION.md`**](docs/PRESENTATION.md) &nbsp;|&nbsp; **Download / Present PDF:** [**`Resilient_AMR_Presentation.pdf`**](docs/presentation/Resilient_AMR_Presentation.pdf)

| Overview & Headline KPIs | System Architecture (10 Packages) |
| :---: | :---: |
| [![Slide 1: Title](docs/presentation/slides/slide_01.png)](docs/PRESENTATION.md#slide-1--title) | [![Slide 3: Architecture](docs/presentation/slides/slide_03.png)](docs/PRESENTATION.md#slide-3--end-to-end-ros-2-system-architecture) |
| **v2.0 Live Benchmark (11 Scenarios)** | **v1.0 → v2.0 Performance Breakthrough** |
| [![Slide 9: Live Benchmark](docs/presentation/slides/slide_09.png)](docs/PRESENTATION.md#slide-9--v20-live-full-stack-reliability-benchmark) | [![Slide 11: v1 vs v2](docs/presentation/slides/slide_11.png)](docs/PRESENTATION.md#slide-11--data-driven-engineering-iteration-v10--v20) |

<details>
<summary><b>Click to expand all 12 presentation slides inline right here in the README</b></summary>

1. ![Slide 1](docs/presentation/slides/slide_01.png)
2. ![Slide 2](docs/presentation/slides/slide_02.png)
3. ![Slide 3](docs/presentation/slides/slide_03.png)
4. ![Slide 4](docs/presentation/slides/slide_04.png)
5. ![Slide 5](docs/presentation/slides/slide_05.png)
6. ![Slide 6](docs/presentation/slides/slide_06.png)
7. ![Slide 7](docs/presentation/slides/slide_07.png)
8. ![Slide 8](docs/presentation/slides/slide_08.png)
9. ![Slide 9](docs/presentation/slides/slide_09.png)
10. ![Slide 10](docs/presentation/slides/slide_10.png)
11. ![Slide 11](docs/presentation/slides/slide_11.png)
12. ![Slide 12](docs/presentation/slides/slide_12.png)

</details>

---

## Measured v1 vs. v2 Engineering Improvements

All numbers below come directly from live headless Gazebo Fortress benchmarks (`seed=42`) on the exact same WSL2 hardware (8 vCPUs, 7.6 GiB RAM). **Zero metrics are fabricated.**

| Metric | v1 Baseline | **v2.0 Upgraded** | Delta |
| :--- | :---: | :---: | :---: |
| **Gazebo Real-Time Factor (RTF)** | `0.433x` | **`1.028x`** | **+137% (Real-Time!)** |
| **Gazebo CPU Usage** | `77.7%` | **`47.3%`** | **-39% CPU** |
| **Nav2 `bt_navigator` Rate Warnings** | `25` | **`0`** | **Eliminated** |
| **Mean Wall Detection Latency** | `943.2 ms` | **`460.7 ms`** (`454.0 ms` sim) | **-51.2% faster** |
| **Mean Wall Recovery Time** | `7.21 s` | **`5.10 s`** *(incl. 23.9 s live dock)* | **-29.3% faster** |
| **Fault-Injected Mean Loc Error** | `0.110 m` | **`0.108 m`** (`0.081 m` on wheel slip) | **Improved w/ EKF Gate** |
| **Classification / Safety Compliance** | `100%` (10/10) | **`100%` (11/11)** + Physical Slip (#12) | **+2 Live Scenarios** |
| **Recovery / Reset Success Rate** | `88.9%` (8/9) | **`100%` (10/10)** *(incl. Operator Reset)* | **Audited Reset Flow** |
| **False Positives / False Negatives** | `0 / 0` | **`0 / 0`** | **Maintained** |
| **`colcon test` / `flake8` Warnings** | `collection err` / `22` | **`4/4 PASS` / `0 warnings`** | **100% Clean CI** |

![Measured v1 vs v2 Improvements](docs/results/v1_vs_v2_comparison.png)

---

## What Changed in v2.0

1. **Priority 1 — Simulation & Nav2 Performance (`0.433x → 1.028x` RTF)**
   - Tuned Gazebo Fortress physics step from `0.002 s` (500 Hz) to `0.005 s` (200 Hz, still 4× faster than the 50 Hz `diff_drive_controller`), eliminating `/clock` executor saturation across Python nodes.
   - Set `bt_loop_duration: 100` (10 Hz) and explicit `current_goal_checker: "general_goal_checker"` in [`nav2_params.yaml`](src/robot_control/config/nav2_params.yaml), and guarded diagnostic publishing until `/clock > 0`.
2. **Priority 2 — C++17 Adaptive EKF Sensor Fusion Gate ([`ekf_sensor_gate_node.cpp`](src/robot_control/src/ekf_sensor_gate_node.cpp))**
   - Sits between `/sensors/{odom,imu}` and `robot_localization` (`ekf_node` on `/ekf_in/{odom,imu}`).
   - Dynamically inflates wheel-odometry covariance (`×40` linear / `×200` yaw) under wheel slip so EKF weights healthy IMU yaw, clamps corrupted encoder spikes safely to zero without starving EKF TF, and gates off spiking/frozen IMU streams.
   - **Bonus Self-Healing Fix**: Added stationary AMCL relocalization (`/request_nomotion_update`) inside [`recovery_manager_node.py`](src/robot_recovery_manager/robot_recovery_manager/recovery_manager_node.py) so AMCL particle uncertainty inflated by transient encoder/IMU spikes reconverges safely while stopped.
3. **Priority 3 — State-Aware C++17 Lifecycle Supervisor ([`safety_supervisor_node.cpp`](src/robot_control/src/safety_supervisor_node.cpp))**
   - Queries `lifecycle_msgs/srv/GetState` before every transition (`UNCONFIGURED → CONFIGURE → ACTIVATE`, `INACTIVE → ACTIVATE`, `FINALIZED` fail-safe detection).
   - Uses ROS sim-clock timers (`rclcpp::create_timer`), latches `lifecycle_fault_estop_` on rejected transitions (e.g. `REJECTED (DEACTIVATE)`), and exposes `/safety_supervisor/reset_estop` (`std_srvs/srv/Trigger`) for audited operator recovery.
4. **Priority 4 — 12-Scenario Live Evaluation (Sim-Time + Dock + Physical Slip)**
   - Records **both sim-time and wall-clock latency**, `measured_rtf`, and accurate `estop_during_fault` (captured prior to clearing).
   - Verifies live `CONDITION_STALE` (`comm_stale_scan`), live **Autonomous Return-to-Dock** (`Scenario #11`, physically navigating to `(-3.95, -3.2)` in `23.9 s`), and **Scenario #12: Physical Low-Friction Slip Patch (`mu = 0.03`)** ([`physical_slip_test.py`](src/robot_tests/robot_tests/physical_slip_test.py)).
5. **Priority 5 — Zero-Warning Code Quality & Clean `colcon test`**
   - Fixed `robot_tests/package.xml` dependencies (`colcon test --packages-select robot_tests` → `4 passed, 0 errors`).
   - Resolved all 22 `flake8` PEP 8 warnings (`flake8 --max-line-length=100` → **0 warnings**).

---

## v2.0 Benchmark Breakdown (`seed=42`, 12 Scenarios)

### Scenarios 1–11 (Live Full-Stack Autonomous Navigation)

![v2 Detection & Recovery Latency](docs/results/fault_detection_and_recovery_latency_v2.png)

![v2 Localization Error & Post-Fault Travel](docs/results/normal_vs_fault_localization_v2.png)

### Scenario 12 — Physical Gazebo Low-Friction Slip Patch (`mu = 0.03` at `(0.5, 3.0)`)

Spawning directly on the north-corridor ice patch (`mu = 0.03`) and commanding `(v=0.55 m/s, ω=0.85 rad/s)` produced genuine physics-engine wheel spin distinct from synthetic sensor corruption:
- **Mean Wheel Encoder Speed**: `0.4388 m/s` vs. **Mean True Ground Speed**: `0.1566 m/s`
- **Linear Slip Error**: `0.2821 m/s` mean, **`0.5142 m/s` max**
- **Wheel-Odom vs. IMU Yaw Slip**: `0.6799 rad/s` mean, **`0.8601 rad/s` max** (exceeding the `0.45 rad/s` slip detection threshold)

Raw data: [`reliability_benchmark.csv`](docs/results/reliability_benchmark.csv), [`reliability_benchmark_summary.json`](docs/results/reliability_benchmark_summary.json), [`physical_slip_result.json`](docs/results/physical_slip_result.json).

---

## Build, Test & Run v2.0

```bash
# Clean build (all 10 packages)
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd ~/ros2_portfolio/resilient_amr_v2_ws
colcon build --symlink-install
source install/setup.bash

# Isolated unit tests & lint check
colcon test --packages-select robot_tests --pytest-args -v
colcon test-result --test-result-base build/robot_tests --verbose

# Launch Full GUI Demo (Gazebo Fortress + RViz2 + Nav2 + C++ EKF Gate + C++ Safety Supervisor)
ros2 launch robot_bringup full_system.launch.py headless:=false use_rviz:=true enable_mission:=true

# Example live fault injection & operator reset commands (Terminal 2)
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'battery_low_dock', seed: 42, duration_sec: 0.0}"
ros2 service call /fault_injector/clear robot_interfaces/srv/ClearFault "{fault_id: 'ALL'}"
ros2 service call /safety_supervisor/reset_estop std_srvs/srv/Trigger "{}"
```
