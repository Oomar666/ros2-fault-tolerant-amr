# System Architecture — Resilient Self-Healing AMR (`resilient_amr_ws`)

## 1. Environment & Compatibility Baseline

- **OS**: Ubuntu 22.04.5 LTS (`jammy`) on WSL2 (8 vCPUs, 7.6 GiB RAM, WSLg)
- **ROS 2**: Humble Hawksbill (`/opt/ros/humble`)
- **Simulator**: Gazebo Fortress (`gz sim` 6.18.0) via `ros-humble-ros-gz` (`0.244.26`)
- **Control**: `ros2_control` (`2.54.4`), `ros2_controllers` (`2.54.1`), `gz_ros2_control` (`0.7.21`)
  - Verified Fortress plugin library: `libgz_ros2_control-system.so` (`gz_ros2_control::GazeboSimROS2ControlPlugin`)
  - Verified hardware interface plugin: `gz_ros2_control/GazeboSimSystem`
- **State Estimation**: `robot_localization` (`3.5.5`, `ekf_node`) + Nav2 `amcl`
- **Navigation**: `navigation2` / `nav2_bringup` (`1.1.20`)
- **Diagnostics & Velocity Safety**: `diagnostic_updater` (`4.0.7`), `diagnostic_aggregator` (`4.0.7`), `twist_mux` (`4.3.0`)
- **Time Policy**: All nodes run with `use_sim_time:=true`, consuming `/clock` bridged from Gazebo Fortress via `ros_gz_bridge`.

---

## 2. System Architecture Diagram

```mermaid
flowchart TB
    subgraph Sim["Gazebo Fortress Simulation + ros2_control"]
        GZ["Gazebo Fortress World\n(Warehouse Loop + Charging Dock + Low-Friction Slip Zone)"]
        CTRL["gz_ros2_control\ndiff_drive_controller\n/raw/odom, /joint_states"]
        BRIDGE["ros_gz_bridge\n/clock, /raw/scan, /raw/imu, /ground_truth/odom"]
        BAT["battery_sim_node\n/raw/battery_state"]
    end

    subgraph Chaos["Fault Injection Boundary (/raw/* -> /sensors/*)"]
        FI["fault_injector_node (Python)\nServices: /fault_injector/{inject,clear,run_scenario}\nPublishes: /fault_injection/active_faults\nWrites: JSONL fault audit log"]
    end

    subgraph Estimation["State Estimation & Navigation (Lifecycle-Managed)"]
        EKF["ekf_node (robot_localization)\nFuses /sensors/odom + /sensors/imu\n-> /odometry/filtered + TF odom->base_footprint"]
        NAV2["Nav2 Stack (nav2_lifecycle_manager)\nmap_server, amcl, planner, controller, bt_navigator\n-> /cmd_vel_nav"]
    end

    subgraph Safety["Safety & Diagnostics Layer (Continuously Available)"]
        HM["health_monitor_node (Python + diagnostic_updater)\n-> /diagnostics, /health/status, /health/markers"]
        AGG["diagnostic_aggregator\n-> /diagnostics_agg"]
        SUP["safety_supervisor_node (C++)\nLifecycle verifier, transition failure handler\nVelocity clamp (/cmd_vel_nav -> /cmd_vel_safe)\nE-Stop lock (/e_stop_lock)"]
        TMUX["twist_mux\nPriority: e_stop_lock > /cmd_vel_teleop > /cmd_vel_recovery > /cmd_vel_safe\n-> /diff_drive_controller/cmd_vel_unstamped"]
    end

    subgraph Autonomy["Recovery & Mission Layer"]
        RM["recovery_manager_node (Python)\nMulti-fault policy engine, bounded EKF fallback,\nbattery reserve check, hysteresis recovery\n-> /recovery/directive"]
        MM["mission_manager_node (Python, Lifecycle-Managed)\nPatrol & Safe Dock / Abort FSM\n-> /mission/status, Nav2 NavigateToPose"]
    end

    BRIDGE --> FI
    CTRL --> FI
    BAT --> FI
    FI -->|"/sensors/scan, /sensors/odom,\n/sensors/imu, /sensors/battery_state"| EKF
    FI --> HM
    FI --> NAV2
    EKF --> NAV2
    EKF --> HM
    NAV2 -->|"/cmd_vel_nav"| SUP
    HM --> AGG
    HM -->|"/health/status"| RM
    HM -->|"/health/status"| SUP
    RM -->|"/recovery/directive"| SUP
    RM -->|"/recovery/directive"| MM
    MM -->|"NavigateToPose"| NAV2
    SUP -->|"/cmd_vel_safe & /e_stop_lock"| TMUX
    TMUX --> CTRL
```

---

## 3. Node Communication & Topic Isolation Diagram

```mermaid
flowchart LR
    subgraph Raw["Raw Sim Outputs (Untouched)"]
        RS["/raw/scan"]
        RO["/raw/odom"]
        RI["/raw/imu"]
        RB["/raw/battery_state"]
    end

    FI["fault_injector_node"]

    subgraph Prod["Monitored Sensor Bus"]
        SS["/sensors/scan"]
        SO["/sensors/odom"]
        SI["/sensors/imu"]
        SB["/sensors/battery_state"]
        AF["/fault_injection/active_faults"]
    end

    RS --> FI --> SS
    RO --> FI --> SO
    RI --> FI --> SI
    RB --> FI --> SB
    FI --> AF

    SS & SO & SI & SB --> HM["health_monitor_node"]
    SO & SI --> EKF["ekf_node"]
    SS & EKF --> NAV2["Nav2 (AMCL + Costmaps)"]
    HM -->|"/health/status"| RM["recovery_manager_node"]
    HM -->|"/diagnostics"| AGG["diagnostic_aggregator"]
    RM -->|"/recovery/directive"| SUP["safety_supervisor_node (C++)"]
    RM -->|"/recovery/directive"| MM["mission_manager_node"]
    NAV2 -->|"/cmd_vel_nav"| SUP
    SUP -->|"/cmd_vel_safe + /e_stop_lock"| TMUX["twist_mux"]
    TMUX -->|"/diff_drive_controller/cmd_vel_unstamped"| DDC["diff_drive_controller"]
```

> **Safety Design Rule**: `health_monitor_node` **never** subscribes to `/fault_injection/active_faults`. It must detect every fault purely from observable symptoms (rates, timestamps, NaN/Inf, frozen variance, covariance inflation, odometry-vs-IMU yaw discrepancy, AMCL pose uncertainty, battery voltage). `/fault_injection/active_faults` is strictly for operator transparency, RViz dashboards, and Phase 9 ground-truth test scoring.

---

## 4. TF Tree Design (REP-105 Compliant)

```text
map
 └── odom                      (published by Nav2 AMCL; held/bounded under LiDAR fallback)
      └── base_footprint       (published by robot_localization ekf_node; diff_drive_controller TF disabled)
           └── base_link       (fixed joint, z = wheel_radius = 0.08 m)
                ├── left_wheel_link   (continuous joint, state from joint_state_broadcaster)
                ├── right_wheel_link  (continuous joint, state from joint_state_broadcaster)
                ├── caster_wheel_link (fixed low-friction spherical contact)
                ├── lidar_link        (fixed joint, mounted top-front)
                ├── imu_link          (fixed joint, chassis center)
                └── beacon_link       (fixed joint, visual health indicator mast)
```

---

## 5. Lifecycle vs. Continuously-Available Safety Boundary

| Node | Lifecycle Managed? | Justification |
| :--- | :---: | :--- |
| `health_monitor_node` | **No (Always-On)** | Safety observer must remain continuously active even if managed nodes crash or fail lifecycle transitions. |
| `diagnostic_aggregator` | **No (Always-On)** | Must keep publishing `/diagnostics_agg` for operator visibility during faults. |
| `safety_supervisor_node` (C++) | **No (Always-On)** | Safety-critical velocity gate, E-stop lock owner, and lifecycle transition supervisor; must never be blocked by a failing managed node. |
| `twist_mux` | **No (Always-On)** | Hardware-style velocity arbiter ensuring `/e_stop_lock` always overrides navigation commands. |
| `recovery_manager_node` | **No (Always-On)** | Policy engine must stay live to issue `SAFE_STOP` / `MISSION_ABORT` and verify recovery. |
| `Nav2 stack` (`map_server`, `amcl`, `planner_server`, `controller_server`, `bt_navigator`, `behavior_server`, `velocity_smoother`) | **Yes (`nav2_lifecycle_manager`)** | Standard ROS 2 lifecycle-managed autonomy pipeline; supervised and verified by `safety_supervisor_node`. |
| `mission_manager_node` | **Yes (`LifecycleNode`)** | Operational mission executor cleanly activated/deactivated/cleaned-up on safe stop, abort, and verified recovery. |

---

## 6. Package-by-Package Specification

| Package | Build | Nodes | Key Topics (Pub / Sub) | Services / Actions | Key Parameters | Dependencies |
| :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| `robot_interfaces` | `ament_cmake` | None | Defines `FaultSpec`, `ActiveFaults`, `SensorHealth`, `HealthStatus`, `RecoveryDirective`, `MissionStatus` | `InjectFault`, `ClearFault`, `RunFaultScenario` | — | `std_msgs`, `builtin_interfaces`, `rosidl_default_generators` |
| `robot_description` | `ament_cmake` | `robot_state_publisher` (launched) | `/robot_description`, `/tf_static` | — | `use_sim_time` | `xacro`, `urdf`, `robot_state_publisher` |
| `robot_simulation` | `ament_cmake` | `battery_sim_node`, `gz sim`, `ros_gz_bridge` | `/clock`, `/raw/scan`, `/raw/imu`, `/raw/battery_state`, `/ground_truth/odom` | — | `nominal_voltage`, `drain_rate_idle`, `drain_rate_motion`, `dock_pose` | `ros_gz_sim`, `ros_gz_bridge`, `sensor_msgs`, `nav_msgs` |
| `robot_control` | `ament_cmake` | `controller_manager` (`diff_drive_controller`, `joint_state_broadcaster`), `ekf_node`, `twist_mux`, `safety_supervisor_node` (C++) | Sub: `/cmd_vel_nav`, `/recovery/directive`, `/health/status`; Pub: `/cmd_vel_safe`, `/e_stop_lock`, `/odometry/filtered`, `/raw/odom` | Client: `lifecycle_msgs/srv/ChangeState`, `GetState` | `max_linear_vel_nominal`, `max_angular_vel_nominal`, `cmd_timeout_sec`, `supervised_nodes` | `rclcpp`, `lifecycle_msgs`, `geometry_msgs`, `std_msgs`, `robot_interfaces`, `ros2_control`, `robot_localization`, `twist_mux` |
| `fault_injection` | `ament_python` | `fault_injector_node` | Sub: `/raw/*`; Pub: `/sensors/*`, `/fault_injection/active_faults` | Srv: `/fault_injector/inject`, `/fault_injector/clear`, `/fault_injector/run_scenario` | `audit_log_path`, `default_seed` | `rclpy`, `sensor_msgs`, `nav_msgs`, `robot_interfaces` |
| `robot_health_monitor` | `ament_python` | `health_monitor_node`, `diagnostic_aggregator` | Sub: `/sensors/*`, `/odometry/filtered`, `/amcl_pose`; Pub: `/health/status`, `/diagnostics`, `/diagnostics_agg`, `/health/markers` | — | Sensor timeouts, stale delay limits, covariance thresholds, slip threshold, battery thresholds, recovery stability window | `rclpy`, `diagnostic_updater`, `diagnostic_msgs`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`, `robot_interfaces` |
| `robot_recovery_manager` | `ament_python` | `recovery_manager_node` | Sub: `/health/status`, `/odometry/filtered`, `/amcl_pose`; Pub: `/recovery/directive` | — | Velocity derating tiers, `max_fallback_distance_m`, `max_fallback_uncertainty_m`, `dock_pose`, `battery_wh_per_meter` | `rclpy`, `nav_msgs`, `geometry_msgs`, `robot_interfaces` |
| `robot_mission_manager` | `ament_python` | `mission_manager_node` (Lifecycle) | Sub: `/health/status`, `/recovery/directive`, `/odometry/filtered`; Pub: `/mission/status` | Action Client: `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | `waypoints`, `dock_pose`, `energy_margin_factor` | `rclpy`, `nav2_msgs`, `geometry_msgs`, `robot_interfaces` |
| `robot_bringup` | `ament_cmake` | Launch orchestrators only | — | — | `headless`, `use_rviz`, `world`, `map` | All workspace packages + `nav2_bringup` |
| `robot_tests` | `ament_python` | `reliability_benchmark_runner` + `pytest` suites | Sub: `/health/status`, `/recovery/directive`, `/mission/status`, `/ground_truth/odom`, `/amcl_pose`, `/fault_injection/active_faults` | Client: `/fault_injector/*` | `seed`, `output_dir`, scenario YAML | `rclpy`, `pytest`, `numpy`, `matplotlib`, `robot_interfaces` |
