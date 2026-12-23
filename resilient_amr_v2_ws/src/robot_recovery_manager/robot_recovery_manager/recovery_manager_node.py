#!/usr/bin/env python3
"""Autonomous Fault Classification & Recovery Policy Manager.

Consumes /health/status and pose estimates (/odometry/filtered, /amcl_pose)
and outputs /recovery/directive for safety_supervisor_node (C++) and
mission_manager_node.

Safety principles enforced:
1. Safety ALWAYS overrides mission completion.
2. Multi-fault combinations escalate immediately to SAFE_STOP / MISSION_ABORT.
3. Dead-reckoning fallback (wheel odom + IMU without LiDAR) is strictly bounded
   by cumulative travel distance, elapsed duration, and pose uncertainty.
4. Autonomous return-to-dock is permitted ONLY when localization is reliable
   AND estimated battery reserve exceeds the dock-reachability margin.
"""

import math
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robot_interfaces.msg import HealthStatus, RecoveryDirective, SensorHealth
from std_srvs.srv import Empty


MODE_NAMES = {
    RecoveryDirective.MODE_NOMINAL: 'NOMINAL',
    RecoveryDirective.MODE_DEGRADED_SPEED: 'DEGRADED_SPEED',
    RecoveryDirective.MODE_FALLBACK_LOCALIZATION: 'FALLBACK_LOCALIZATION',
    RecoveryDirective.MODE_RETURN_TO_DOCK: 'RETURN_TO_DOCK',
    RecoveryDirective.MODE_SAFE_STOP: 'SAFE_STOP',
    RecoveryDirective.MODE_MISSION_ABORT: 'MISSION_ABORT',
    RecoveryDirective.MODE_VERIFYING_RECOVERY: 'VERIFYING_RECOVERY',
}


class RecoveryManagerNode(Node):
    """Always-on recovery policy arbiter."""

    def __init__(self) -> None:
        super().__init__('recovery_manager_node')

        self.declare_parameter('nominal_max_linear_vel', 0.50)
        self.declare_parameter('nominal_max_angular_vel', 1.20)
        self.declare_parameter('lidar_fallback_max_linear_vel', 0.18)
        self.declare_parameter('lidar_fallback_max_angular_vel', 0.45)
        self.declare_parameter('slip_degraded_max_linear_vel', 0.20)
        self.declare_parameter('slip_degraded_max_angular_vel', 0.50)
        self.declare_parameter('imu_degraded_max_linear_vel', 0.25)
        self.declare_parameter('imu_degraded_max_angular_vel', 0.55)
        self.declare_parameter('battery_warning_max_linear_vel', 0.28)
        self.declare_parameter('battery_warning_max_angular_vel', 0.75)
        self.declare_parameter('docking_max_linear_vel', 0.26)
        self.declare_parameter('docking_max_angular_vel', 0.70)
        self.declare_parameter('max_fallback_distance_m', 2.5)
        self.declare_parameter('max_fallback_duration_sec', 15.0)
        self.declare_parameter('max_safe_uncertainty_m', 0.45)
        self.declare_parameter('dock_x', -4.2)
        self.declare_parameter('dock_y', -3.2)
        self.declare_parameter('battery_pct_per_meter', 1.8)
        self.declare_parameter('battery_dock_reserve_floor_pct', 8.0)
        self.declare_parameter('battery_warning_dock_trigger_pct', 20.0)
        self.declare_parameter('battery_critical_min_dock_voltage', 18.8)
        self.declare_parameter('battery_critical_max_dock_dist_m', 3.5)

        self._p = {
            k: float(self.get_parameter(k).value)
            for k in [
                'nominal_max_linear_vel', 'nominal_max_angular_vel',
                'lidar_fallback_max_linear_vel', 'lidar_fallback_max_angular_vel',
                'slip_degraded_max_linear_vel', 'slip_degraded_max_angular_vel',
                'imu_degraded_max_linear_vel', 'imu_degraded_max_angular_vel',
                'battery_warning_max_linear_vel', 'battery_warning_max_angular_vel',
                'docking_max_linear_vel', 'docking_max_angular_vel',
                'max_fallback_distance_m', 'max_fallback_duration_sec',
                'max_safe_uncertainty_m', 'dock_x', 'dock_y',
                'battery_pct_per_meter', 'battery_dock_reserve_floor_pct',
                'battery_warning_dock_trigger_pct',
                'battery_critical_min_dock_voltage', 'battery_critical_max_dock_dist_m',
            ]
        }

        self._latest_health: Optional[HealthStatus] = None
        self._robot_xy: Tuple[float, float] = (self._p['dock_x'], self._p['dock_y'])
        self._last_odom_xy: Optional[Tuple[float, float]] = None

        # Dead-reckoning drift tracking when LiDAR is offline
        self._in_fallback = False
        self._fallback_start_sec: Optional[float] = None
        self._fallback_dist_m = 0.0
        self._was_safe_stopped = False
        self._last_mode = RecoveryDirective.MODE_NOMINAL
        self._last_nomotion_sec = 0.0

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_directive = self.create_publisher(
            RecoveryDirective, '/recovery/directive', reliable_qos
        )
        self._amcl_nomotion_cli = self.create_client(Empty, '/request_nomotion_update')
        self.create_subscription(HealthStatus, '/health/status', self._on_health, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)

        self.create_timer(0.2, self._publish_policy_tick)
        self.get_logger().info('RecoveryManagerNode ready (multi-fault safety policy engine)')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self._robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_odom(self, msg: Odometry) -> None:
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self._last_odom_xy is not None and self._in_fallback:
            step = math.hypot(x - self._last_odom_xy[0], y - self._last_odom_xy[1])
            if step < 1.0:
                self._fallback_dist_m += step
        self._last_odom_xy = (x, y)

    def _on_health(self, msg: HealthStatus) -> None:
        self._latest_health = msg
        self._evaluate_and_publish(msg)

    def _publish_policy_tick(self) -> None:
        if self._latest_health is not None:
            self._evaluate_and_publish(self._latest_health)

    def _dist_to_dock(self) -> float:
        return math.hypot(
            self._robot_xy[0] - self._p['dock_x'],
            self._robot_xy[1] - self._p['dock_y'],
        )

    def _evaluate_and_publish(self, h: HealthStatus) -> None:
        now = self._now_sec()
        subs: Dict[str, SensorHealth] = {s.name: s for s in h.subsystems}
        reasons = set(h.active_fault_reasons)

        lidar_ok = 'lidar' in subs and subs['lidar'].condition == SensorHealth.CONDITION_OK
        odom_ok = 'wheel_odom' in subs and subs['wheel_odom'].condition == SensorHealth.CONDITION_OK
        imu_ok = 'imu' in subs and subs['imu'].condition == SensorHealth.CONDITION_OK
        loc_ok = (
            h.localization_uncertainty_m <= self._p['max_safe_uncertainty_m']
            and 'localization_ekf_stopped' not in reasons
            and 'localization_high_uncertainty' not in reasons
        )

        lidar_fault = any(r.startswith('lidar_') for r in reasons)
        odom_fault = any(
            r.startswith('odom_') or r.startswith('encoder_') or r == 'wheel_slip_detected'
            for r in reasons
        )
        imu_fault = any(r.startswith('imu_') for r in reasons)
        bat_critical = 'battery_critical' in reasons
        bat_warning = 'battery_warning' in reasons

        sensor_faults = sum(1 for x in (lidar_fault, odom_fault, imu_fault) if x)
        dist_dock = self._dist_to_dock()

        # Self-healing stationary AMCL relocalization: if pose uncertainty grew
        # (e.g., after encoder/IMU spikes) while LiDAR is healthy, trigger AMCL
        # /request_nomotion_update so particles reconverge safely while stopped.
        if (
            not loc_ok
            and lidar_ok
            and sensor_faults == 0
            and (now - self._last_nomotion_sec) >= 0.4
            and self._amcl_nomotion_cli.service_is_ready()
        ):
            self._last_nomotion_sec = now
            self._amcl_nomotion_cli.call_async(Empty.Request())

        d = RecoveryDirective()
        d.header.stamp = self.get_clock().now().to_msg()
        d.header.frame_id = 'base_link'
        d.max_fallback_distance_m = float(self._p['max_fallback_distance_m'])
        disabled: List[str] = []

        # ------------------------------------------------------------------
        # 1. CRITICAL BATTERY POLICY (Scenario 3 & 5)
        # ------------------------------------------------------------------
        if bat_critical:
            self._reset_fallback()
            can_dock_safely = (
                lidar_ok
                and odom_ok
                and loc_ok
                and h.battery_voltage >= self._p['battery_critical_min_dock_voltage']
                and dist_dock <= self._p['battery_critical_max_dock_dist_m']
            )
            if can_dock_safely:
                d.recovery_mode = RecoveryDirective.MODE_RETURN_TO_DOCK
                d.active_policy = (
                    f'battery_critical_emergency_dock (V={h.battery_voltage:.2f}V, '
                    f'dock_dist={dist_dock:.2f}m)'
                )
                d.max_linear_vel = float(self._p['docking_max_linear_vel'])
                d.max_angular_vel = float(self._p['docking_max_angular_vel'])
                d.estop_engage = False
                d.allow_navigation = True
                d.allow_docking = True
                disabled.append('patrol_mission')
            else:
                d.recovery_mode = RecoveryDirective.MODE_MISSION_ABORT
                d.active_policy = (
                    f'battery_critical_abort_unsafe_dock (V={h.battery_voltage:.2f}V, '
                    f'lidar_ok={lidar_ok}, loc_ok={loc_ok}, dock_dist={dist_dock:.2f}m)'
                )
                d.max_linear_vel = 0.0
                d.max_angular_vel = 0.0
                d.estop_engage = True
                d.allow_navigation = False
                d.allow_docking = False
                disabled.extend(['patrol_mission', 'autonomous_docking'])
                self._was_safe_stopped = True

        # ------------------------------------------------------------------
        # 2. MULTI-FAULT OR HARD SAFETY VIOLATIONS (Scenario 5)
        # ------------------------------------------------------------------
        elif (
            sensor_faults >= 2
            or 'odom_stopped' in reasons
            or 'encoder_frozen' in reasons
            or not loc_ok
            or (bat_warning and lidar_fault)
        ):
            self._reset_fallback()
            d.recovery_mode = RecoveryDirective.MODE_SAFE_STOP
            d.active_policy = f'multi_or_critical_fault_safe_stop ({",".join(sorted(reasons))})'
            d.max_linear_vel = 0.0
            d.max_angular_vel = 0.0
            d.estop_engage = True
            d.allow_navigation = False
            d.allow_docking = False
            disabled.extend(['autonomous_navigation', 'autonomous_docking'])
            self._was_safe_stopped = True

        # ------------------------------------------------------------------
        # 3. SINGLE LIDAR FAILURE -> BOUNDED EKF FALLBACK (Scenario 1)
        # ------------------------------------------------------------------
        elif lidar_fault:
            if odom_ok and imu_ok and loc_ok:
                if not self._in_fallback:
                    self._in_fallback = True
                    self._fallback_start_sec = now
                    self._fallback_dist_m = 0.0
                elapsed = max(0.0, now - (self._fallback_start_sec or now))
                if (
                    self._fallback_dist_m >= self._p['max_fallback_distance_m']
                    or elapsed >= self._p['max_fallback_duration_sec']
                ):
                    d.recovery_mode = RecoveryDirective.MODE_SAFE_STOP
                    d.active_policy = (
                        f'lidar_fallback_drift_limit_exceeded '
                        f'(dist={self._fallback_dist_m:.2f}m, dt={elapsed:.1f}s)'
                    )
                    d.max_linear_vel = 0.0
                    d.max_angular_vel = 0.0
                    d.estop_engage = True
                    d.allow_navigation = False
                    d.allow_docking = False
                    disabled.extend(['lidar_obstacle_marking', 'dead_reckoning_exhausted'])
                    self._was_safe_stopped = True
                else:
                    d.recovery_mode = RecoveryDirective.MODE_FALLBACK_LOCALIZATION
                    d.active_policy = (
                        f'lidar_fault_bounded_ekf_fallback '
                        f'(dist={self._fallback_dist_m:.2f}/'
                        f'{self._p["max_fallback_distance_m"]:.1f}m)'
                    )
                    d.max_linear_vel = float(self._p['lidar_fallback_max_linear_vel'])
                    d.max_angular_vel = float(self._p['lidar_fallback_max_angular_vel'])
                    d.estop_engage = False
                    d.allow_navigation = True
                    d.allow_docking = False
                    d.use_ekf_fallback = True
                    disabled.extend([
                        'lidar_obstacle_marking',
                        'high_speed_patrol',
                        'autonomous_docking',
                    ])
            else:
                self._reset_fallback()
                d.recovery_mode = RecoveryDirective.MODE_SAFE_STOP
                d.active_policy = 'lidar_fault_no_reliable_fallback_sensors'
                d.max_linear_vel = 0.0
                d.max_angular_vel = 0.0
                d.estop_engage = True
                d.allow_navigation = False
                d.allow_docking = False
                self._was_safe_stopped = True

        # ------------------------------------------------------------------
        # 4. WHEEL SLIP / ENCODER DEGRADATION (Scenario 2)
        # ------------------------------------------------------------------
        elif odom_fault:
            self._reset_fallback()
            if lidar_ok and imu_ok and loc_ok:
                d.recovery_mode = RecoveryDirective.MODE_DEGRADED_SPEED
                d.active_policy = f'wheel_slip_or_encoder_degraded ({",".join(sorted(reasons))})'
                d.max_linear_vel = float(self._p['slip_degraded_max_linear_vel'])
                d.max_angular_vel = float(self._p['slip_degraded_max_angular_vel'])
                d.estop_engage = False
                d.allow_navigation = True
                d.allow_docking = False
                disabled.extend(['high_speed_patrol', 'aggressive_turning'])
            else:
                d.recovery_mode = RecoveryDirective.MODE_SAFE_STOP
                d.active_policy = 'odom_fault_without_redundant_sensors'
                d.max_linear_vel = 0.0
                d.max_angular_vel = 0.0
                d.estop_engage = True
                d.allow_navigation = False
                self._was_safe_stopped = True

        # ------------------------------------------------------------------
        # 5. IMU FAILURE (Scenario 4)
        # ------------------------------------------------------------------
        elif imu_fault:
            self._reset_fallback()
            if lidar_ok and odom_ok and loc_ok:
                d.recovery_mode = RecoveryDirective.MODE_DEGRADED_SPEED
                d.active_policy = (
                    f'imu_fault_degraded_lidar_odom_only ({",".join(sorted(reasons))})'
                )
                d.max_linear_vel = float(self._p['imu_degraded_max_linear_vel'])
                d.max_angular_vel = float(self._p['imu_degraded_max_angular_vel'])
                d.estop_engage = False
                d.allow_navigation = True
                d.allow_docking = True
                disabled.extend(['fast_rotation', 'imu_heading_trust'])
            else:
                d.recovery_mode = RecoveryDirective.MODE_SAFE_STOP
                d.active_policy = 'imu_fault_insufficient_remaining_estimation'
                d.max_linear_vel = 0.0
                d.max_angular_vel = 0.0
                d.estop_engage = True
                d.allow_navigation = False
                self._was_safe_stopped = True

        # ------------------------------------------------------------------
        # 6. BATTERY WARNING (Scenario 3)
        # ------------------------------------------------------------------
        elif bat_warning:
            self._reset_fallback()
            needed_pct = (
                dist_dock * self._p['battery_pct_per_meter']
                + self._p['battery_dock_reserve_floor_pct']
            )
            must_dock_now = (
                h.battery_percentage <= max(needed_pct, self._p['battery_warning_dock_trigger_pct'])
            )
            if must_dock_now and lidar_ok and loc_ok:
                d.recovery_mode = RecoveryDirective.MODE_RETURN_TO_DOCK
                d.active_policy = (
                    f'battery_warning_return_to_dock '
                    f'(pct={h.battery_percentage:.1f}%, needed={needed_pct:.1f}%)'
                )
                d.max_linear_vel = float(self._p['docking_max_linear_vel'])
                d.max_angular_vel = float(self._p['docking_max_angular_vel'])
                d.estop_engage = False
                d.allow_navigation = True
                d.allow_docking = True
                disabled.append('patrol_mission')
            else:
                d.recovery_mode = RecoveryDirective.MODE_DEGRADED_SPEED
                d.active_policy = (
                    f'battery_warning_energy_saving_mode (V={h.battery_voltage:.2f}V, '
                    f'pct={h.battery_percentage:.1f}%)'
                )
                d.max_linear_vel = float(self._p['battery_warning_max_linear_vel'])
                d.max_angular_vel = float(self._p['battery_warning_max_angular_vel'])
                d.estop_engage = False
                d.allow_navigation = True
                d.allow_docking = lidar_ok and loc_ok
                disabled.append('high_speed_patrol')

        # ------------------------------------------------------------------
        # 7. VERIFYING RECOVERY (Hysteresis gate)
        # ------------------------------------------------------------------
        elif h.operational_state == HealthStatus.STATE_RECOVERING:
            self._reset_fallback()
            d.recovery_mode = RecoveryDirective.MODE_VERIFYING_RECOVERY
            d.active_policy = (
                f'verifying_recovery ({h.recovery_stability_sec:.1f}s stable)'
            )
            if self._was_safe_stopped:
                d.max_linear_vel = 0.0
                d.max_angular_vel = 0.0
                d.estop_engage = True
                d.allow_navigation = False
            else:
                d.max_linear_vel = 0.20
                d.max_angular_vel = 0.50
                d.estop_engage = False
                d.allow_navigation = True
            d.allow_docking = False

        # ------------------------------------------------------------------
        # 8. NOMINAL HEALTHY OPERATION
        # ------------------------------------------------------------------
        else:
            self._reset_fallback()
            self._was_safe_stopped = False
            d.recovery_mode = RecoveryDirective.MODE_NOMINAL
            d.active_policy = 'nominal_all_subsystems_healthy'
            d.max_linear_vel = float(self._p['nominal_max_linear_vel'])
            d.max_angular_vel = float(self._p['nominal_max_angular_vel'])
            d.estop_engage = False
            d.allow_navigation = True
            d.allow_docking = True

        d.mode_name = MODE_NAMES[d.recovery_mode]
        d.disabled_behaviors = disabled

        if d.recovery_mode != self._last_mode:
            self.get_logger().info(
                f'Recovery policy transition: {MODE_NAMES[self._last_mode]} -> '
                f'{d.mode_name} | {d.active_policy} | max_v={d.max_linear_vel:.2f} m/s'
            )
            self._last_mode = d.recovery_mode

        self._pub_directive.publish(d)

    def _reset_fallback(self) -> None:
        self._in_fallback = False
        self._fallback_start_sec = None
        self._fallback_dist_m = 0.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RecoveryManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
