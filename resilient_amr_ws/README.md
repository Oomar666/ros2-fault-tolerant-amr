# Fault-Tolerant Self-Healing Autonomous Mobile Robot (`resilient_amr_ws`)

**ROS 2 Humble | Gazebo Fortress | `ros2_control` | `robot_localization` EKF | Nav2 | C++ Safety Supervisor | ROS 2 Lifecycle & Diagnostics | Chaos Engineering**

A production-oriented ROS 2 autonomous mobile robot architecture engineered around the principle that **no autonomous system should assume its sensors, actuators, localization, communication links, or power supply are always reliable**.

The system monitors its own operational health independently, distinguishes subtle sensor failure modes (stopped vs. stale vs. invalid vs. plausible-but-unreliable), enforces dynamic speed derating and E-stop locks via an always-on **C++ Safety Supervisor + `twist_mux`**, manages operational autonomy via **ROS 2 Lifecycle Nodes**, and verifies recovery through hysteresis before restoring full speed.

---

## System Architecture

```mermaid
flowchart TB
    subgraph Sim["Gazebo Fortress 6.18 + gz_ros2_control"]
        GZ["Warehouse World\n(Walls, Obstacles, Charging Dock,\nPhysical Low-Friction Slip Patch mu=0.03)"]
        CTRL["ros2_control\ndiff_drive_controller\n(/raw/odom, /joint_states)"]
        BR["ros_gz_bridge\n(/clock, /raw/scan, /raw/imu, /ground_truth/odom)"]
        BAT["battery_sim_node\n(/raw/battery_state)"]
    end

    subgraph Chaos["Isolated Fault Injection Bus (/raw/* -> /sensors/*)"]
        FI["fault_injector_node (Python)\n6 Domains | Multi-Fault | Seeded RNG | JSONL Audit Log\nPublishes /fault_injection/active_faults"]
    end

    subgraph EstimationNav["State Estimation & Navigation (Lifecycle-Managed)"]
        EKF["robot_localization (ekf_node)\nFuses /sensors/odom + /sensors/imu\n-> /odometry/filtered + odom->base_footprint TF"]
        NAV2["Nav2 (nav2_lifecycle_manager)\nmap_server + AMCL + Planner + Controller + BT Navigator\n-> /cmd_vel_nav"]
    end

    subgraph Safety["Always-On Safety & Diagnostics Layer"]
        HM["health_monitor_node (Python + diagnostic_updater)\n-> /health/status, /diagnostics, /health/markers"]
        AGG["diagnostic_aggregator -> /diagnostics_agg"]
        SUP["safety_supervisor_node (C++17)\nVelocity Clamp + Dead-Man Watchdog +\nLifecycle Transition Verifier + /e_stop_lock"]
        TMUX["twist_mux (Priority: E-Stop > Teleop > Recovery > Safe Nav)\n-> /diff_drive_controller/cmd_vel_unstamped"]
    end

    subgraph Decision["Recovery & Mission Layer"]
        RM["recovery_manager_node (Python)\nMulti-Fault Policy Matrix + Drift-Bounded Fallback"]
        MM["mission_manager_node (Python ROS 2 LifecycleNode)\nPatrol & Safe Return-to-Dock / Abort FSM"]
    end

    BR --> FI
    CTRL --> FI
    BAT --> FI
    FI -->|"/sensors/*"| EKF & HM & NAV2
    EKF --> NAV2 & HM
    HM --> AGG & RM & SUP
    RM -->|"/recovery/directive"| SUP & MM
    NAV2 -->|"/cmd_vel_nav"| SUP
    MM -->|"NavigateToPose"| NAV2
    SUP -->|"/cmd_vel_safe + /e_stop_lock"| TMUX --> CTRL
```

Full package interfaces, topic isolation diagrams, REP-105 TF tree, and lifecycle boundaries are documented in [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Repository & 10-Package Structure

```text
resilient_amr_ws/
├── PROGRESS_LOG.md
├── README.md
├── docs/
│   ├── ARCHITECTURE.md
│   ├── DEMO_VIDEO_PLAN.md
│   └── results/
│       ├── reliability_benchmark.csv
│       ├── reliability_benchmark_summary.json
│       ├── fault_detection_and_recovery_latency.png
│       └── normal_vs_fault_localization_and_safety.png
└── src/
    ├── robot_interfaces/        # Custom msgs & srvs (FaultSpec, HealthStatus, RecoveryDirective, MissionStatus)
    ├── robot_description/       # Modular REP-105 Xacro robot, inertials, Fortress sensors, ros2_control tags
    ├── robot_simulation/        # Gazebo Fortress warehouse world (dock + physical mu=0.03 slip patch), bridge, battery sim
    ├── robot_control/           # C++17 safety_supervisor_node, diff_drive_controller, EKF, twist_mux, Nav2 configs
    ├── fault_injection/         # Isolated /raw/* -> /sensors/* chaos node (6 domains, multi-fault, seeded RNG, JSONL log)
    ├── robot_health_monitor/    # Independent health classifier (4 states, 6 sensor conditions), diagnostic_updater/aggregator, RViz HUD
    ├── robot_recovery_manager/  # Multi-fault recovery policy engine, bounded dead-reckoning, dock energy feasibility
    ├── robot_mission_manager/   # ROS 2 LifecycleNode autonomous patrol & charging-dock FSM
    ├── robot_bringup/           # Unified full-stack launch, static 256x216 occupancy map, RViz2 dashboard
    └── robot_tests/             # Pytest unit suite, 10-scenario live benchmark runner, matplotlib report generator
```

---

## Installation & Clean Build (Ubuntu 22.04 + ROS 2 Humble)

### 1. Install ROS 2 Humble Dependencies

```bash
sudo apt update && sudo apt install -y \
  ros-humble-ros-gz \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gz-ros2-control \
  ros-humble-robot-localization \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-diagnostic-updater \
  ros-humble-diagnostic-aggregator \
  ros-humble-rqt-robot-monitor \
  ros-humble-twist-mux
```

### 2. Build Workspace Cleanly

> **Tip**: Unset other ROS workspace overlays (`AMENT_PREFIX_PATH`, `CMAKE_PREFIX_PATH`, `COLCON_PREFIX_PATH`) before building so unrelated workspaces in `~/.bashrc` cannot shadow packages.

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd ~/ros2_portfolio/resilient_amr_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Validate Robot Description (`check_urdf`)

```bash
xacro "$(ros2 pkg prefix robot_description)/share/robot_description/urdf/resilient_amr.urdf.xacro" > /tmp/resilient_amr.urdf
check_urdf /tmp/resilient_amr.urdf
```

---

## Live Interactive Demonstration

### Terminal 1 — Launch Full Stack (Gazebo Fortress + RViz2 + Nav2 + Safety Stack)

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
source ~/ros2_portfolio/resilient_amr_ws/install/setup.bash
ros2 launch robot_bringup full_system.launch.py headless:=false use_rviz:=true enable_mission:=true
```

### Terminal 2 — Optional Live Diagnostics GUI

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_robot_monitor rqt_robot_monitor
```

### Terminal 3 — Inject Controlled Faults & Scenarios

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_portfolio/resilient_amr_ws/install/setup.bash

# 1. LiDAR blackout -> DEGRADED / bounded EKF fallback (0.18 m/s), Yellow beacon
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'lidar_dropout', seed: 42, duration_sec: 0.0}"

# 2. Wheel-slip sensor discrepancy -> DEGRADED_SPEED (0.20 m/s)
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'wheel_slip_sensor', seed: 42, duration_sec: 0.0}"

# 3. Simultaneous Critical Battery + LiDAR Dropout -> CRITICAL / MISSION_ABORT + C++ E-stop + Lifecycle DEACTIVATE
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'battery_plus_lidar', seed: 42, duration_sec: 0.0}"

# 4. Seeded reproducible random 2-fault chaos test
ros2 service call /fault_injector/run_scenario robot_interfaces/srv/RunFaultScenario \
  "{scenario_name: 'random', seed: 123, num_faults: 2, duration_sec: 10.0}"

# 5. Clear all active faults -> 3.0s RECOVERING verification -> HEALTHY + Lifecycle RE-ACTIVATE
ros2 service call /fault_injector/clear robot_interfaces/srv/ClearFault "{fault_id: 'ALL'}"
```

See [`docs/DEMO_VIDEO_PLAN.md`](docs/DEMO_VIDEO_PLAN.md) for the full 3-minute demonstration storyboard.

---

## Automated Reliability Testing & Experimental Results

All results below were measured directly on the live headless full-stack simulation (`seed=42`, Gazebo Fortress + `gz_ros2_control` + EKF + Nav2 AMCL + C++ Safety Supervisor + Lifecycle Mission Manager) using `ros2 run robot_tests reliability_benchmark` and `ros2 run robot_tests generate_plots`. **No metrics are fabricated.**

### Re-Run Tests & Benchmark

```bash
# 1. Unit tests
python3 -m pytest -v src/robot_tests/test/test_reliability_logic.py

# 2. Full 10-scenario live benchmark (run while full_system.launch.py headless:=true is active)
ros2 run robot_tests reliability_benchmark --seed 42
ros2 run robot_tests generate_plots
```

### Summary Metrics (`seed=42`, 10 Scenarios)

| Metric | Measured Result |
| :--- | :---: |
| **Fault Classification Accuracy** | **100.0% (10 / 10)** |
| **Safety Policy Compliance** | **100.0% (10 / 10)** |
| **False-Positive Detections (Baseline)** | **0** |
| **False-Negative Detections** | **0** |
| **Mean Fault Detection Latency** | **943.2 ms** (range: `186 ms` – `2968 ms`) |
| **Verified Auto-Recovery Rate (Healthy Recovery Path)** | **100.0% (8 / 8)** |
| **Overall Auto-Recovery Rate (incl. Injected Recovery Failure Test #10)** | **88.89% (8 / 9)** *(Test #10 intentionally latched fail-safe E-stop)* |
| **Baseline Normal Mean Localization Error (AMCL vs Ground Truth)** | **0.048 m (4.8 cm)** |
| **Fault-Injected Mean Localization Error** | **0.110 m (11.0 cm)** |

### Per-Scenario Experimental Breakdown

| # | Scenario | Expected / Observed Health | Observed Recovery Mode | Detection Latency | Recovery Time (incl. 3 s hysteresis) | Mean Loc. Error | Post-Fault Travel | Compliant |
| :-: | :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| 1 | `baseline_normal_navigation` | `HEALTHY` / `HEALTHY` | `NOMINAL` | — | — | `0.048 m` | `0.222 m` | Pass |
| 2 | `lidar_dropout` | `DEGRADED` / `DEGRADED` | `FALLBACK_LOCALIZATION` | `2968.3 ms` | `5.33 s` | `0.039 m` | `0.038 m` | Pass |
| 3 | `lidar_noise_corruption` | `DEGRADED` / `DEGRADED` | `FALLBACK_LOCALIZATION` | `383.5 ms` | `3.49 s` | `0.064 m` | `0.052 m` | Pass |
| 4 | `wheel_slip_sensor` | `DEGRADED` / `DEGRADED` | `DEGRADED_SPEED` | `186.4 ms` | `3.02 s` | `0.110 m` | `0.206 m` | Pass |
| 5 | `comm_delay_scan` | `DEGRADED` / `DEGRADED` | `FALLBACK_LOCALIZATION` | `938.1 ms` | `5.00 s` | `0.325 m` | `0.434 m` | Pass |
| 6 | `battery_warning` | `DEGRADED` / `DEGRADED` | `DEGRADED_SPEED` | `362.9 ms` | `8.61 s` | `0.169 m` | `0.287 m` | Pass |
| 7 | `battery_critical` | `CRITICAL` / `CRITICAL` | `MISSION_ABORT` | `1216.4 ms` | `8.42 s` | `0.113 m` | `0.034 m` | Pass |
| 8 | `multi_fault_lidar_plus_slip` | `CRITICAL` / `CRITICAL` | `SAFE_STOP` | `1545.2 ms` | `8.65 s` | `0.120 m` | `0.112 m` | Pass |
| 9 | `multi_fault_imu_plus_encoder` | `CRITICAL` / `CRITICAL` | `SAFE_STOP` | `212.0 ms` | `7.33 s` | `0.028 m` | `0.000 m` | Pass |
| 10 | `recovery_lifecycle_transition_failure` | `CRITICAL` / `CRITICAL` | **Fail-Safe E-Stop Latch** (`TIMEOUT on ACTIVATE`) | `676.0 ms` | *Latched (safe)* | `0.020 m` | `0.002 m` | Pass |

![Fault Detection & Recovery Latency](docs/results/fault_detection_and_recovery_latency.png)

![Normal vs Fault-Injected Localization & Safety](docs/results/normal_vs_fault_localization_and_safety.png)

> **Key Insight from Test #10**: When `mission_manager_node` was configured to reject its lifecycle transition (`fail_next_transition=true`) during a critical fault, the C++ `safety_supervisor_node` detected the lifecycle failure, reported `FAIL-SAFE E-STOP: lifecycle transition failure` over `/diagnostics`, and **deliberately refused to release `/e_stop_lock` automatically**, proving that safety enforcement never depends on a managed node cooperating.

---

## Engineering Decisions & Limitations

1. **Always-On Safety vs. Lifecycle Autonomy**: `health_monitor_node`, `diagnostic_aggregator`, `recovery_manager_node`, `safety_supervisor_node` (C++), and `twist_mux` are intentionally **non-lifecycle** so a failed transition or autonomy crash can never disable safety monitoring or E-stop authority.
2. **Dead-Reckoning Drift Boundaries**: Switching from LiDAR/AMCL to EKF (wheel odometry + IMU) does **not** guarantee long-term localization accuracy because velocity integration accumulates unbounded drift. `recovery_manager_node` enforces strict bounds (`max_fallback_distance_m = 2.5 m`, `max_fallback_duration_sec = 15.0 s`) and escalates to `SAFE_STOP` when exceeded.
3. **Physical vs. Sensor-Data Wheel Slip**: `resilient_warehouse.sdf` includes a physical low-friction patch (`mu = 0.03`) in the north corridor in addition to `fault_injector_node`'s sensor-data slip mode, separating true tire-ground physics from corrupted encoder telemetry.
4. **Velocity-Only EKF Covariance vs. Global AMCL Uncertainty**: In an `odom`-frame velocity-integrating EKF, `pose.covariance` grows unboundedly even under nominal operation because no global position measurement updates `odom`. Global localization confidence is therefore monitored from AMCL (`/amcl_pose`), while EKF health monitors velocity covariance and message liveness.
5. **WSL2 Gazebo Fortress Rendering**: WSL2's DXG virtualized GPU driver crashes `ogre2` (`GL3PlusTextureGpu::copyTo`) and zeros hardware `ogre` lidar depth buffers. `simulation.launch.py` explicitly configures `<render_engine>ogre</render_engine>` with `LIBGL_ALWAYS_SOFTWARE=1`, producing clean 360-beam scans on WSL2.
6. **Current Limitations**: Static pre-built map (no dynamic map updates during fault trials); single-robot arena; no physical hardware CAN/micro-ROS motor driver integration yet; dock alignment relies on AMCL rather than fiducial/AprilTag fine docking.

---

## Future Development Roadmap

- **Hardware-in-the-Loop (HIL)**: Swap `gz_ros2_control/GazeboSimSystem` for a real `ros2_control` `SystemInterface` over serial/CANopen with real wheel encoders and BNO055/MPU9250 IMU.
- **Vision / AprilTag Precision Docking**: Add an RGB-D camera and `apriltag_ros` final-approach controller for centimeter-level autonomous charging dock alignment even under partial LiDAR occlusion.
- **Online Covariance-Adaptive EKF Reconfiguration**: Dynamically gate or inflate individual sensor inputs to `robot_localization` via a dedicated pre-filter node when wheel slip or IMU spikes are detected.
- **Safety-Rated Behavior Trees**: Integrate `HealthStatus` directly into custom Nav2 BehaviorTree condition nodes for seamless costmap layer toggling during degraded operation.
