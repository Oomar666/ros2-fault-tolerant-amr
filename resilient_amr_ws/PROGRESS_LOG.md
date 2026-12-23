# Project Progress Log — Resilient Self-Healing AMR (`resilient_amr_ws`)

## Current Configuration
- **Workspace**: `/home/mar/ros2_portfolio/resilient_amr_ws`
- **OS**: Ubuntu 22.04.5 LTS (`jammy`) on WSL2 (8 vCPUs, 7.6 GiB RAM, WSLg active)
- **ROS 2**: Humble Hawksbill (`/opt/ros/humble`)
- **Simulator**: Gazebo Fortress (`gz sim` 6.18.0) + `ros-humble-ros-gz` (`0.244.26`)
- **Control & Navigation**: `ros2_control` (`2.54.4`), `gz_ros2_control` (`0.7.21`), `robot_localization` (`3.5.5`), `navigation2` (`1.1.20`), `twist_mux` (`4.3.0`)
- **Diagnostics**: `diagnostic_updater` (`4.0.7`), `diagnostic_aggregator` (`4.0.7`), `rqt_robot_monitor` (`1.0.6`)

## Resolved Engineering & Environment Findings
1. **`.bashrc` Overlay Isolation**: Line 119 of `~/.bashrc` auto-sources `~/rosws2/install/setup.bash`. All builds and launches unset `AMENT_PREFIX_PATH`/`CMAKE_PREFIX_PATH`/`COLCON_PREFIX_PATH` before sourcing `/opt/ros/humble/setup.bash`.
2. **WSL2 Gazebo Fortress LiDAR**: WSL2 DXG crashes `ogre2` (`GL3PlusTextureGpu::copyTo`) and returns zeroed depth buffers under hardware `ogre`. Resolved cleanly with `<render_engine>ogre</render_engine>` + `LIBGL_ALWAYS_SOFTWARE=1` in `simulation.launch.py`.
3. **REP-149 `package.xml` Ordering**: Fixed `<member_of_group>` placement after `<test_depend>` in `robot_interfaces/package.xml`.
4. **EKF vs. AMCL Localization Uncertainty**: Velocity-only `odom`-frame EKF pose covariance grows unboundedly by design; updated `health_monitor_node` to evaluate global localization uncertainty from AMCL (`/amcl_pose`) and EKF health from velocity covariance + liveness.

## Phase Checklist (10 / 10 Complete)
- [x] **Phase 1 — Environment inspection and architecture**: Verified Humble + Fortress + control/nav/diagnostics packages; created `resilient_amr_ws`, `robot_interfaces` (6 msgs, 3 srvs), `docs/ARCHITECTURE.md`, and `PROGRESS_LOG.md`.
- [x] **Phase 2 — Robot Xacro and Gazebo simulation**: Built `robot_description` (REP-105 modular Xacro, `check_urdf` clean) and `robot_simulation` (Gazebo Fortress warehouse with dock & physical low-friction slip patch `mu=0.03`, `ros_gz_bridge`, battery simulator). Validated all 5 `/raw/*` topics live.
- [x] **Phase 3 — Basic differential-drive control and navigation**: Built `robot_control` (`gz_ros2_control` `diff_drive_controller`, `robot_localization` EKF, `twist_mux`, Nav2 params) and `robot_bringup` (exact SDF-derived 256×216 map + `base_navigation.launch.py`). Validated live autonomous Nav2 navigation (`status=4 SUCCEEDED`, `goal_err=0.238 m`).
- [x] **Phase 4 — Fault injection framework**: Built `fault_injection` (`/raw/* -> /sensors/*` isolation, all 6 fault domains, simultaneous faults, named presets, seeded RNG repeatability, `/fault_injection/active_faults`, JSONL audit log). Validated end-to-end.
- [x] **Phase 5 — Health monitoring and diagnostics**: Built `robot_health_monitor` (`health_monitor_node` + `diagnostic_updater` + `diagnostic_aggregator` config + RViz2 beacon/HUD). Validated all 7 checks (nominal, stopped, stale, frozen/invalid, plausible-unreliable slip, multi-fault CRITICAL, `RECOVERING -> HEALTHY` hysteresis).
- [x] **Phase 6 — Lifecycle management and supervisory watchdog**: Built C++17 `safety_supervisor_node` in `robot_control` (`-Wall -Wextra -Wpedantic`, 0 warnings). Validated velocity clamping, `/e_stop_lock`, lifecycle transition failure fail-safe latching, and independent dead-man watchdog timeout.
- [x] **Phase 7 — Fault classification and recovery policies**: Built `robot_recovery_manager` covering all 5 scenarios + multi-fault safety matrix, bounded EKF drift limits, battery dock feasibility, and hysteresis recovery. Validated all 7 policy checks.
- [x] **Phase 8 — Degraded operation and mission management**: Built Lifecycle-managed `robot_mission_manager` + unified `robot_bringup/launch/full_system.launch.py` & `resilient_amr_demo.rviz`. Validated complete 15-node live stack end-to-end.
- [x] **Phase 9 — Automated reliability testing**: Built `robot_tests` (`pytest` unit suite 4/4 passed + live 10-scenario headless Gazebo Fortress benchmark `seed=42`: 100% classification accuracy, 100% safety compliance, 0 FP, 0 FN, 4.8 cm baseline localization error, intentional fail-safe latch on recovery-mechanism failure Test #10) + generated matplotlib report plots.
- [x] **Phase 10 — Visualization, documentation, and portfolio demonstration**: Finalized polished benchmark plots, RViz2 dashboard, `README.md`, `docs/ARCHITECTURE.md`, `docs/DEMO_VIDEO_PLAN.md`, and final full-workspace build & test verification.
