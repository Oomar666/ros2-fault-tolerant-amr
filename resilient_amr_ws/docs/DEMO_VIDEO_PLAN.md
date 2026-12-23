# Portfolio Demonstration Video Plan — Resilient Self-Healing AMR

**Target Duration:** 3 minutes 00 seconds (1080p, 30 fps)
**Screen Layout:** 3-pane split screen:
- **Left (50%)**: RViz2 (`resilient_amr_demo.rviz`) showing Map, RobotModel, `/sensors/scan`, AMCL covariance, Nav2 path, and the color-coded 3D Health Beacon & HUD.
- **Top-Right (25%)**: Gazebo Fortress 3D view showing warehouse, charging dock (green pad), and physical low-friction slip patch (ice-blue zone).
- **Bottom-Right (25%)**: `rqt_robot_monitor` (`/diagnostics_agg`) + live terminal executing ROS 2 fault-injection service calls.

---

## Scene-by-Scene Storyboard

| Time | Scene | Terminal Action | Visual Highlight |
| :---: | :--- | :--- | :--- |
| **0:00 – 0:25** | **1. Nominal Autonomy** | Launch `full_system.launch.py` | Robot patrols warehouse via Nav2 + EKF + `ros2_control`. Beacon is **GREEN (`HEALTHY`)**, `rqt_robot_monitor` all-OK, speed `0.50 m/s`. |
| **0:25 – 0:55** | **2. LiDAR Dropout & Bounded EKF Fallback** | `RunFaultScenario(scenario_name="lidar_dropout")` | Red `/sensors/scan` disappears in RViz2; Health Monitor flags `DEGRADED (lidar_stopped)`; Recovery Manager drops speed to `0.18 m/s` under bounded EKF fallback; beacon turns **YELLOW**. |
| **0:55 – 1:20** | **3. Verified Hysteresis Recovery** | `ClearFault(fault_id="ALL")` | LiDAR returns; beacon turns **CYAN (`RECOVERING`)** for the 3.0 s stability window, then returns **GREEN (`HEALTHY`)** and resumes full speed. |
| **1:20 – 1:45** | **4. Wheel Slip (Sensor vs. Physical)** | `RunFaultScenario(scenario_name="wheel_slip_sensor")` + drive over ice-blue patch (`mu=0.03`) | Odom-vs-IMU yaw discrepancy detected (`CONDITION_PLAUSIBLE_UNRELIABLE`); speed clamped to `0.20 m/s`. |
| **1:45 – 2:20** | **5. Simultaneous Multi-Fault Safety Override** | `RunFaultScenario(scenario_name="battery_plus_lidar")` | Critical battery + missing LiDAR → autonomous docking declared **unsafe** → `CRITICAL / MISSION_ABORT`, C++ `safety_supervisor_node` latches `/e_stop_lock=True`, deactivates Lifecycle `mission_manager_node`, beacon turns **RED**, robot halts immediately. |
| **2:20 – 2:45** | **6. Lifecycle Recovery & Reactivation** | `ClearFault(fault_id="ALL")` | After 3.0 s clean verification, C++ `safety_supervisor_node` verifies lifecycle `ACTIVATE` on `mission_manager_node`, releases E-stop, and patrol resumes. |
| **2:45 – 3:00** | **7. Quantitative Benchmark Summary** | Show `docs/results/*.png` | Highlight 100% classification & safety compliance, 0 FP/FN, 4.8 cm baseline localization accuracy, and intentional fail-safe latch on Test #10. |
