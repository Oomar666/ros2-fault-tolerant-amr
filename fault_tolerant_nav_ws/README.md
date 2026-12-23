# Fault-Tolerant "Self-Healing" Autonomous Robot (ROS 2 Humble + Gazebo Classic 11)

> **Chaos Engineering for Robotics:** A production-style ROS 2 Humble mobile robot stack featuring runtime fault injection, a ROS 2 Lifecycle health watchdog, automatic IMU dead-reckoning fallback with 50% speed derating, and autonomous emergency return-to-dock under simulated battery failure.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Classic 11 (warehouse_corridor.world)"]
        DD["diff_drive\n(/odom, /cmd_vel)"]
        RAY["ray_sensor\n(/scan_raw)"]
        IMU["imu_sensor\n(/imu/data)"]
        P3D["p3d_ground_truth\n(/ground_truth/odom)"]
    end

    subgraph FaultLayer["Chaos Engineering Layer (ft_fault_system)"]
        FI["fault_injector_node\nProxies /scan_raw -> /scan\nProxies /odom -> /odom_filtered\nPublishes /battery_state"]
    end

    subgraph SafetyLayer["Safety & Autonomy Layer (ft_fault_system)"]
        WD["health_watchdog_node\n(ROS 2 Lifecycle Node)\n/health/state, /health/markers"]
        NAV["resilient_navigator_node\nNOMINAL | DEGRADED | EMERGENCY_DOCK"]
    end

    RAY --> FI
    DD --> FI
    FI -->|"/scan, /odom_filtered, /battery_state"| WD
    IMU -->|"/imu/data"| WD
    FI -->|"/scan, /odom_filtered"| NAV
    IMU -->|"/imu/data"| NAV
    WD -->|"/health/state"| NAV
    NAV -->|"/cmd_vel"| DD
    WD -->|"/health/markers (Green/Yellow/Red)"| RVIZ["RViz2"]
```

### Package Layout

| Package | Build Type | Responsibility |
| --- | --- | --- |
| `ft_robot_description` | `ament_cmake` | Modular REP-103 Xacro robot (multi-tier chassis, diff-drive wheels, casters, 2D LiDAR, IMU, health beacon frame), Gazebo Classic plugins, and saved `rviz/demo.rviz`. |
| `ft_robot_gazebo` | `ament_cmake` | Custom `worlds/warehouse_corridor.world` with perimeter walls, pillars, crates, and a marked charging dock zone, plus `sim_headless.launch.py` and `demo_gui.launch.py`. |
| `ft_fault_system` | `ament_python` | `fault_injector_node`, `health_watchdog_node` (ROS 2 Lifecycle), `resilient_navigator_node`, `benchmark_runner`, and `pytest` unit/integration suite. |
| `ft_robot_bringup` | `ament_cmake` | Top-level launch files (`fault_tolerant_headless.launch.py` and `fault_tolerant_demo.launch.py`) unifying simulation and autonomy. |

---

## Benchmark Results (20 Randomized Chaos Trials)

All 20 trials were executed end-to-end against headless Gazebo Classic (`gzserver`) using `benchmark_runner` (`--trials 20 --seed 42`) with ground-truth collision checking via `libgazebo_ros_p3d.so` (`/ground_truth/odom`).

![Fault Detection & Recovery Benchmark](docs/results/fault_recovery_plot.png)

| Fault Mode | Trials | Expected State | Mean Detection Latency (ms) | Recovery Success Rate | Collisions |
| --- | :---: | --- | :---: | :---: | :---: |
| **LiDAR Blackout** | 5 | `DEGRADED_IMU_FALLBACK` | **545.89 ms** | **100.0% (5/5)** | **0** |
| **LiDAR Stale Timestamp** | 3 | `DEGRADED_IMU_FALLBACK` | **614.15 ms** | **100.0% (3/3)** | **0** |
| **Wheel-Slip Spike** | 7 | `DEGRADED_IMU_FALLBACK` | **48.07 ms** | **100.0% (7/7)** | **0** |
| **Low-Battery Emergency** | 5 | `EMERGENCY_DOCK` | **103.27 ms** | **100.0% (5/5)** | **0** |
| **Overall Total** | **20** | — | **271.24 ms** | **100.0% (20/20)** | **0** |

- Raw trial CSV: [`docs/results/fault_benchmark.csv`](docs/results/fault_benchmark.csv)
- Captured TF tree: [`docs/results/frames_2026-12-23_01.43.42.pdf`](docs/results/frames_2026-12-23_01.43.42.pdf)
- Automated tests (`colcon test`): **6 passed, 0 failed, 0 skipped** (unit + live ROS 2 Lifecycle integration).

---

## Quick Start: 1-Command Live GUI Demo

### 1. Build (if not already built)

```bash
cd ~/ros2_portfolio/fault_tolerant_nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### 2. Launch Full Gazebo Classic GUI + RViz2 + Fault-Tolerant Stack

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_portfolio/fault_tolerant_nav_ws/install/setup.bash && ros2 launch ft_robot_bringup fault_tolerant_demo.launch.py
```

### 3. Inject Live Faults in a Second Terminal

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_portfolio/fault_tolerant_nav_ws/install/setup.bash

# (a) Inject LiDAR blackout -> Beacon turns YELLOW, speed drops 50%, IMU fallback activates
ros2 service call /fault_injector/inject_lidar_blackout std_srvs/srv/SetBool "{data: true}"

# (b) Inject wheel-slip yaw/covariance spike -> Beacon turns YELLOW, IMU fallback activates
ros2 service call /fault_injector/inject_wheel_slip std_srvs/srv/SetBool "{data: true}"

# (c) Inject low-battery emergency -> Beacon turns RED, robot aborts patrol & returns to dock (0, 0)
ros2 service call /fault_injector/inject_low_battery std_srvs/srv/SetBool "{data: true}"

# Clear all active faults -> Beacon returns GREEN, robot resumes patrol
ros2 service call /fault_injector/clear_all std_srvs/srv/Trigger "{}"
```

### 4. Re-Run Headless Benchmark & Unit Tests

```bash
# Unit + ROS 2 Lifecycle integration tests
cd ~/ros2_portfolio/fault_tolerant_nav_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
colcon test --packages-select ft_fault_system --pytest-args -v
colcon test-result --verbose
```
