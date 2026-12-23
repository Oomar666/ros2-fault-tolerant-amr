#!/usr/bin/env python3
"""Centralized Robot Health Monitor and ROS 2 Diagnostics Node.

Monitors sensor streams (/sensors/scan, /sensors/odom, /sensors/imu,
/sensors/battery_state), state estimation (/odometry/filtered, /amcl_pose),
commanded velocity (/diff_drive_controller/cmd_vel_unstamped), and Nav2
lifecycle liveness. Never subscribes to /fault_injection/active_faults.

Distinguishes per subsystem:
  - CONDITION_OK
  - CONDITION_STOPPED
  - CONDITION_STALE
  - CONDITION_INVALID
  - CONDITION_PLAUSIBLE_UNRELIABLE
  - CONDITION_WARNING

Classifies overall robot operational state into:
  HEALTHY | DEGRADED | CRITICAL | RECOVERING
"""

from collections import deque
import math
from typing import Deque, Dict, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticStatus
import diagnostic_updater
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robot_interfaces.msg import HealthStatus, SensorHealth
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


STATE_NAMES = {
    HealthStatus.STATE_HEALTHY: 'HEALTHY',
    HealthStatus.STATE_DEGRADED: 'DEGRADED',
    HealthStatus.STATE_CRITICAL: 'CRITICAL',
    HealthStatus.STATE_RECOVERING: 'RECOVERING',
}

COND_NAMES = {
    SensorHealth.CONDITION_OK: 'OK',
    SensorHealth.CONDITION_STOPPED: 'STOPPED',
    SensorHealth.CONDITION_STALE: 'STALE',
    SensorHealth.CONDITION_INVALID: 'INVALID',
    SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE: 'PLAUSIBLE_UNRELIABLE',
    SensorHealth.CONDITION_WARNING: 'WARNING',
}


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _rate_hz(timestamps: Deque[float], now: float, window: float = 2.0) -> float:
    while timestamps and (now - timestamps[0]) > window:
        timestamps.popleft()
    if len(timestamps) < 2:
        return 0.0
    span = timestamps[-1] - timestamps[0]
    if span <= 1e-6:
        return 0.0
    return float(len(timestamps) - 1) / span


class HealthMonitorNode(Node):
    """Always-on robot health watchdog with ROS 2 diagnostic_updater support."""

    def __init__(self) -> None:
        super().__init__('health_monitor_node')

        # Declare all configurable thresholds
        self.declare_parameter('nominal_rate_hz', 5.0)
        self.declare_parameter('degraded_rate_hz', 10.0)
        self.declare_parameter('lidar_timeout_sec', 0.8)
        self.declare_parameter('odom_timeout_sec', 0.6)
        self.declare_parameter('imu_timeout_sec', 0.6)
        self.declare_parameter('battery_timeout_sec', 3.0)
        self.declare_parameter('ekf_timeout_sec', 1.0)
        self.declare_parameter('max_stamp_delay_sec', 0.65)
        self.declare_parameter('min_lidar_rate_hz', 5.0)
        self.declare_parameter('min_odom_rate_hz', 10.0)
        self.declare_parameter('min_imu_rate_hz', 15.0)
        self.declare_parameter('max_lidar_nan_ratio', 0.12)
        self.declare_parameter('max_lidar_diff_stddev', 0.45)
        self.declare_parameter('max_odom_twist_cov', 0.20)
        self.declare_parameter('max_imu_ang_vel_radps', 3.2)
        self.declare_parameter('max_imu_cov', 0.30)
        self.declare_parameter('max_odom_lin_vel_mps', 1.6)
        self.declare_parameter('max_odom_ang_vel_radps', 3.2)
        self.declare_parameter('yaw_discrepancy_threshold_radps', 0.45)
        self.declare_parameter('max_localization_uncertainty_m', 0.55)
        self.declare_parameter('battery_warning_voltage', 21.0)
        self.declare_parameter('battery_critical_voltage', 19.4)
        self.declare_parameter('battery_warning_pct', 25.0)
        self.declare_parameter('battery_critical_pct', 12.0)
        self.declare_parameter('recovery_stability_window_sec', 3.0)
        self.declare_parameter('monitor_nav2', True)

        self._p = {
            name: self.get_parameter(name).value
            for name in [
                'lidar_timeout_sec', 'odom_timeout_sec', 'imu_timeout_sec',
                'battery_timeout_sec', 'ekf_timeout_sec', 'max_stamp_delay_sec',
                'min_lidar_rate_hz', 'min_odom_rate_hz', 'min_imu_rate_hz',
                'max_lidar_nan_ratio', 'max_lidar_diff_stddev', 'max_odom_twist_cov',
                'max_imu_ang_vel_radps', 'max_imu_cov', 'max_odom_lin_vel_mps',
                'max_odom_ang_vel_radps', 'yaw_discrepancy_threshold_radps',
                'max_localization_uncertainty_m', 'battery_warning_voltage',
                'battery_critical_voltage', 'battery_warning_pct',
                'battery_critical_pct', 'recovery_stability_window_sec',
                'monitor_nav2',
            ]
        }

        # Per-sensor rolling telemetry state
        self._start_time: Optional[float] = None
        self._tick_count = 0

        self._scan_times: Deque[float] = deque(maxlen=60)
        self._scan_last_rx: Optional[float] = None
        self._scan_last_delay = 0.0
        self._scan_nan_ratio = 0.0
        self._scan_diff_std = 0.0
        self._scan_empty = False

        self._odom_times: Deque[float] = deque(maxlen=120)
        self._odom_last_rx: Optional[float] = None
        self._odom_last_delay = 0.0
        self._odom_vx = 0.0
        self._odom_wz = 0.0
        self._odom_max_cov = 0.0
        self._odom_invalid = False
        self._odom_samples: Deque[Tuple[float, float, float, float]] = deque(maxlen=15)

        self._imu_times: Deque[float] = deque(maxlen=180)
        self._imu_last_rx: Optional[float] = None
        self._imu_last_delay = 0.0
        self._imu_wz = 0.0
        self._imu_max_cov = 0.0
        self._imu_invalid = False
        self._imu_spike_until = 0.0
        self._imu_samples: Deque[Tuple[float, float]] = deque(maxlen=15)

        self._bat_last_rx: Optional[float] = None
        self._bat_last_delay = 0.0
        self._bat_voltage = 25.0
        self._bat_pct = 100.0

        self._ekf_last_rx: Optional[float] = None
        self._ekf_cov_m = 0.0
        self._amcl_last_rx: Optional[float] = None
        self._amcl_cov_m = 0.0

        self._cmd_vx = 0.0
        self._cmd_wz = 0.0
        self._cmd_last_rx: Optional[float] = None

        self._yaw_disc_history: Deque[float] = deque(maxlen=10)
        self._odom_spike_until = 0.0

        # Non-blocking Nav2 lifecycle check state
        self._nav_healthy = True
        self._nav_check_pending = False
        self._nav_cli = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active')

        # Operational state machine
        self._op_state = HealthStatus.STATE_HEALTHY
        self._recovery_start_sec: Optional[float] = None
        self._latest_status = HealthStatus()
        self._latest_subsystems: Dict[str, SensorHealth] = {}

        # Publishers
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_health = self.create_publisher(HealthStatus, '/health/status', reliable_qos)
        self._pub_markers = self.create_publisher(MarkerArray, '/health/markers', reliable_qos)

        # Subscriptions (strictly independent of /fault_injection/*)
        self.create_subscription(LaserScan, '/sensors/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sensors/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/sensors/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            BatteryState, '/sensors/battery_state', self._on_battery, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, '/odometry/filtered', self._on_ekf, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.create_subscription(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', self._on_cmd_vel, 10
        )

        # ROS 2 diagnostic_updater
        self._diag = diagnostic_updater.Updater(self)
        self._diag.setHardwareID('resilient_amr_v2')
        self._diag.add('LiDAR Sensor', lambda stat: self._fill_diag(stat, 'lidar'))
        self._diag.add('Wheel Odometry', lambda stat: self._fill_diag(stat, 'wheel_odom'))
        self._diag.add('IMU Sensor', lambda stat: self._fill_diag(stat, 'imu'))
        self._diag.add(
            'Localization Confidence',
            lambda stat: self._fill_diag(stat, 'localization'),
        )
        self._diag.add('Battery Power', lambda stat: self._fill_diag(stat, 'battery'))
        self._diag.add('Operational State', self._fill_overall_diag)

        # 10 Hz base timer (publishes 5 Hz in HEALTHY, 10 Hz in DEGRADED/CRITICAL/RECOVERING)
        self.create_timer(0.1, self._evaluate_tick)
        # 0.5 Hz non-blocking Nav2 lifecycle heartbeat check
        self.create_timer(2.0, self._poll_nav2_async)

        self.get_logger().info('HealthMonitorNode started (independent diagnostics + RViz beacon)')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    # Sensor callbacks
    # ------------------------------------------------------------------
    def _on_scan(self, msg: LaserScan) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._scan_last_rx = now
        self._scan_times.append(now)
        self._scan_last_delay = abs(now - _stamp_to_sec(msg.header.stamp))

        n = len(msg.ranges)
        if n == 0:
            self._scan_empty = True
            self._scan_nan_ratio = 1.0
            return
        self._scan_empty = False
        arr = np.asarray(msg.ranges, dtype=np.float64)
        finite_mask = np.isfinite(arr)
        self._scan_nan_ratio = float(np.sum(~finite_mask)) / float(n)
        finite = arr[finite_mask]
        if finite.size >= 10:
            # High-frequency local roughness detects injected Gaussian range noise
            diffs = np.abs(np.diff(finite))
            # Exclude genuine obstacle edges (> 1.5 m jump) to avoid false positives on corners
            local_diffs = diffs[diffs < 1.5]
            self._scan_diff_std = float(np.std(local_diffs)) if local_diffs.size > 5 else 0.0
        else:
            self._scan_diff_std = 0.0

    def _on_odom(self, msg: Odometry) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._odom_last_rx = now
        self._odom_times.append(now)
        self._odom_last_delay = abs(now - _stamp_to_sec(msg.header.stamp))

        vx = msg.twist.twist.linear.x
        wz = msg.twist.twist.angular.z
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        self._odom_invalid = not all(math.isfinite(v) for v in (vx, wz, px, py))
        if not self._odom_invalid:
            self._odom_vx = float(vx)
            self._odom_wz = float(wz)
            self._odom_max_cov = float(max(msg.twist.covariance[0], msg.twist.covariance[35]))
            self._odom_samples.append((px, py, vx, wz))
            if (
                abs(vx) > self._p['max_odom_lin_vel_mps']
                or abs(wz) > self._p['max_odom_ang_vel_radps']
            ):
                self._odom_spike_until = now + 1.5

    def _on_imu(self, msg: Imu) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._imu_last_rx = now
        self._imu_times.append(now)
        self._imu_last_delay = abs(now - _stamp_to_sec(msg.header.stamp))

        wz = msg.angular_velocity.z
        az = msg.linear_acceleration.z
        self._imu_invalid = not (math.isfinite(wz) and math.isfinite(az))
        if not self._imu_invalid:
            self._imu_wz = float(wz)
            self._imu_max_cov = float(max(
                msg.angular_velocity_covariance[0],
                msg.angular_velocity_covariance[4],
                msg.angular_velocity_covariance[8],
            ))
            self._imu_samples.append((float(wz), float(az)))
            if abs(wz) > self._p['max_imu_ang_vel_radps']:
                self._imu_spike_until = now + 1.5

    def _on_battery(self, msg: BatteryState) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._bat_last_rx = now
        self._bat_last_delay = abs(now - _stamp_to_sec(msg.header.stamp))
        if math.isfinite(msg.voltage):
            self._bat_voltage = float(msg.voltage)
        if math.isfinite(msg.percentage):
            pct = float(msg.percentage)
            self._bat_pct = pct * 100.0 if pct <= 1.05 else pct

    def _on_ekf(self, msg: Odometry) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._ekf_last_rx = now
        # Velocity-integrating odom-frame EKF pose covariance grows unboundedly by design;
        # track velocity covariance here and use AMCL for map-frame pose uncertainty.
        vel_cov = max(0.0, msg.twist.covariance[0]) + max(0.0, msg.twist.covariance[35])
        self._ekf_cov_m = math.sqrt(vel_cov)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._amcl_last_rx = now
        cov_xy = max(0.0, msg.pose.covariance[0]) + max(0.0, msg.pose.covariance[7])
        self._amcl_cov_m = math.sqrt(cov_xy)

    def _on_cmd_vel(self, msg: Twist) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        self._cmd_last_rx = now
        self._cmd_vx = float(msg.linear.x)
        self._cmd_wz = float(msg.angular.z)

    def _poll_nav2_async(self) -> None:
        if not self._p['monitor_nav2'] or self._nav_check_pending:
            return
        if not self._nav_cli.service_is_ready():
            return
        self._nav_check_pending = True
        fut = self._nav_cli.call_async(Trigger.Request())
        fut.add_done_callback(self._on_nav2_poll_done)

    def _on_nav2_poll_done(self, fut) -> None:
        self._nav_check_pending = False
        try:
            res = fut.result()
            self._nav_healthy = bool(res.success)
        except Exception:
            self._nav_healthy = False

    # ------------------------------------------------------------------
    # Per-subsystem evaluators
    # ------------------------------------------------------------------
    def _eval_lidar(self, now: float) -> Tuple[SensorHealth, Optional[str]]:
        sh = SensorHealth(name='lidar')
        sh.measured_rate_hz = float(_rate_hz(self._scan_times, now))
        sh.stamp_delay_sec = float(self._scan_last_delay)

        if self._scan_last_rx is None or (now - self._scan_last_rx) > self._p['lidar_timeout_sec']:
            sh.condition = SensorHealth.CONDITION_STOPPED
            sh.trust_score = 0.0
            sh.detail = 'No /sensors/scan received within timeout'
            return sh, 'lidar_stopped'

        if self._scan_last_delay > self._p['max_stamp_delay_sec']:
            sh.condition = SensorHealth.CONDITION_STALE
            sh.trust_score = 0.1
            sh.detail = f'Stale scan stamp delay={self._scan_last_delay:.2f}s'
            return sh, 'lidar_stale'

        if self._scan_empty or self._scan_nan_ratio > self._p['max_lidar_nan_ratio']:
            sh.condition = SensorHealth.CONDITION_INVALID
            sh.trust_score = 0.15
            sh.detail = f'Corrupted scan (NaN ratio={self._scan_nan_ratio:.2f})'
            return sh, 'lidar_invalid'

        if self._scan_diff_std > self._p['max_lidar_diff_stddev']:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.35
            sh.detail = f'High range noise (local diff std={self._scan_diff_std:.2f}m)'
            return sh, 'lidar_noisy'

        if len(self._scan_times) >= 3 and sh.measured_rate_hz < self._p['min_lidar_rate_hz']:
            sh.condition = SensorHealth.CONDITION_WARNING
            sh.trust_score = 0.55
            sh.detail = f'Intermittent scan rate ({sh.measured_rate_hz:.1f} Hz)'
            return sh, 'lidar_intermittent'

        sh.condition = SensorHealth.CONDITION_OK
        sh.trust_score = 1.0
        sh.detail = f'Nominal ({sh.measured_rate_hz:.1f} Hz)'
        return sh, None

    def _eval_imu(self, now: float) -> Tuple[SensorHealth, Optional[str]]:
        sh = SensorHealth(name='imu')
        sh.measured_rate_hz = float(_rate_hz(self._imu_times, now))
        sh.stamp_delay_sec = float(self._imu_last_delay)

        if self._imu_last_rx is None or (now - self._imu_last_rx) > self._p['imu_timeout_sec']:
            sh.condition = SensorHealth.CONDITION_STOPPED
            sh.trust_score = 0.0
            sh.detail = 'No /sensors/imu received within timeout'
            return sh, 'imu_stopped'

        if self._imu_last_delay > self._p['max_stamp_delay_sec']:
            sh.condition = SensorHealth.CONDITION_STALE
            sh.trust_score = 0.1
            sh.detail = f'Stale IMU timestamp delay={self._imu_last_delay:.2f}s'
            return sh, 'imu_stale'

        if self._imu_invalid or now < self._imu_spike_until:
            sh.condition = SensorHealth.CONDITION_INVALID
            sh.trust_score = 0.05
            sh.detail = f'Invalid/spike IMU reading (wz={self._imu_wz:.2f} rad/s)'
            return sh, 'imu_invalid_spike'

        if len(self._imu_samples) >= 10:
            wz_arr = np.array([s[0] for s in self._imu_samples])
            az_arr = np.array([s[1] for s in self._imu_samples])
            if np.ptp(wz_arr) < 1e-9 and np.ptp(az_arr) < 1e-9:
                sh.condition = SensorHealth.CONDITION_INVALID
                sh.trust_score = 0.05
                sh.detail = 'Frozen constant IMU readings (zero variance)'
                return sh, 'imu_frozen'
            if float(np.std(wz_arr)) > 0.28:
                sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
                sh.trust_score = 0.25
                sh.detail = f'Excessive IMU gyro noise (std={float(np.std(wz_arr)):.2f} rad/s)'
                return sh, 'imu_noisy'

        if self._imu_max_cov > self._p['max_imu_cov']:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.30
            sh.detail = f'High IMU covariance ({self._imu_max_cov:.2f})'
            return sh, 'imu_high_covariance'

        if len(self._imu_times) >= 5 and sh.measured_rate_hz < self._p['min_imu_rate_hz']:
            sh.condition = SensorHealth.CONDITION_WARNING
            sh.trust_score = 0.60
            sh.detail = f'Reduced IMU rate ({sh.measured_rate_hz:.1f} Hz)'
            return sh, 'imu_low_rate'

        sh.condition = SensorHealth.CONDITION_OK
        sh.trust_score = 1.0
        sh.detail = f'Nominal ({sh.measured_rate_hz:.1f} Hz)'
        return sh, None

    def _eval_odom(
        self, now: float, imu_healthy: bool
    ) -> Tuple[SensorHealth, Optional[str], float]:
        sh = SensorHealth(name='wheel_odom')
        sh.measured_rate_hz = float(_rate_hz(self._odom_times, now))
        sh.stamp_delay_sec = float(self._odom_last_delay)

        yaw_disc = abs(self._odom_wz - self._imu_wz) if imu_healthy else 0.0
        self._yaw_disc_history.append(yaw_disc)
        mean_disc = float(np.mean(self._yaw_disc_history)) if self._yaw_disc_history else 0.0

        if self._odom_last_rx is None or (now - self._odom_last_rx) > self._p['odom_timeout_sec']:
            sh.condition = SensorHealth.CONDITION_STOPPED
            sh.trust_score = 0.0
            sh.detail = 'No /sensors/odom received within timeout'
            return sh, 'odom_stopped', mean_disc

        if self._odom_last_delay > self._p['max_stamp_delay_sec']:
            sh.condition = SensorHealth.CONDITION_STALE
            sh.trust_score = 0.1
            sh.detail = f'Stale odometry timestamp delay={self._odom_last_delay:.2f}s'
            return sh, 'odom_stale', mean_disc

        if self._odom_invalid or now < self._odom_spike_until:
            sh.condition = SensorHealth.CONDITION_INVALID
            sh.trust_score = 0.1
            sh.detail = f'Encoder spike/NaN (vx={self._odom_vx:.2f}, wz={self._odom_wz:.2f})'
            return sh, 'encoder_invalid_spike', mean_disc

        # Detect frozen encoder while sustained linear motion is commanded
        cmd_active = (
            self._cmd_last_rx is not None
            and (now - self._cmd_last_rx) < 0.5
            and abs(self._cmd_vx) > 0.12
        )
        if cmd_active and len(self._odom_samples) >= 15:
            arr = np.array(self._odom_samples)
            if np.max(np.ptp(arr, axis=0)) < 1e-7:
                sh.condition = SensorHealth.CONDITION_INVALID
                sh.trust_score = 0.05
                sh.detail = 'Frozen wheel encoder values while velocity commanded'
                return sh, 'encoder_frozen', mean_disc

        # Plausible-but-unreliable checks: yaw discrepancy (slip) or covariance inflation
        if imu_healthy and mean_disc > self._p['yaw_discrepancy_threshold_radps']:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.25
            sh.detail = f'Wheel slip / odom-IMU yaw mismatch ({mean_disc:.2f} rad/s)'
            return sh, 'wheel_slip_detected', mean_disc

        if self._odom_max_cov > self._p['max_odom_twist_cov']:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.30
            sh.detail = f'High wheel odometry covariance ({self._odom_max_cov:.2f})'
            return sh, 'encoder_high_covariance', mean_disc

        # Commanded vs measured linear velocity mismatch (physical wheel slip check)
        if cmd_active and abs(self._cmd_vx) > 0.18 and abs(self._odom_vx - self._cmd_vx) > 0.35:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.35
            sh.detail = (
                f'Cmd/odom linear discrepancy (cmd={self._cmd_vx:.2f}, odom={self._odom_vx:.2f})'
            )
            return sh, 'wheel_slip_detected', mean_disc

        if len(self._odom_times) >= 5 and sh.measured_rate_hz < self._p['min_odom_rate_hz']:
            sh.condition = SensorHealth.CONDITION_WARNING
            sh.trust_score = 0.60
            sh.detail = f'Reduced odometry rate ({sh.measured_rate_hz:.1f} Hz)'
            return sh, 'odom_low_rate', mean_disc

        sh.condition = SensorHealth.CONDITION_OK
        sh.trust_score = 1.0
        sh.detail = f'Nominal ({sh.measured_rate_hz:.1f} Hz)'
        return sh, None, mean_disc

    def _eval_localization(self, now: float) -> Tuple[SensorHealth, Optional[str], float]:
        sh = SensorHealth(name='localization')
        # Prefer global AMCL pose std-dev when available; fall back to EKF velocity std-dev
        unc = self._amcl_cov_m if self._amcl_last_rx is not None else self._ekf_cov_m
        sh.measured_rate_hz = 0.0
        sh.stamp_delay_sec = 0.0

        if self._ekf_last_rx is not None and (now - self._ekf_last_rx) > self._p['ekf_timeout_sec']:
            sh.condition = SensorHealth.CONDITION_STOPPED
            sh.trust_score = 0.0
            sh.detail = 'EKF /odometry/filtered timed out'
            return sh, 'localization_ekf_stopped', unc

        if unc > self._p['max_localization_uncertainty_m']:
            sh.condition = SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE
            sh.trust_score = 0.20
            sh.detail = f'High pose uncertainty ({unc:.2f} m)'
            return sh, 'localization_high_uncertainty', unc

        sh.condition = SensorHealth.CONDITION_OK
        sh.trust_score = max(0.5, 1.0 - unc)
        sh.detail = f'Nominal (std={unc:.3f} m)'
        return sh, None, unc

    def _eval_battery(self, now: float) -> Tuple[SensorHealth, Optional[str]]:
        sh = SensorHealth(name='battery')
        sh.stamp_delay_sec = float(self._bat_last_delay)
        if self._bat_last_rx is None or (now - self._bat_last_rx) > self._p['battery_timeout_sec']:
            sh.condition = SensorHealth.CONDITION_STOPPED
            sh.trust_score = 0.2
            sh.detail = 'No /sensors/battery_state received'
            return sh, 'battery_telemetry_stopped'

        if (
            self._bat_voltage <= self._p['battery_critical_voltage']
            or self._bat_pct <= self._p['battery_critical_pct']
        ):
            sh.condition = SensorHealth.CONDITION_INVALID
            sh.trust_score = 0.0
            sh.detail = f'CRITICAL battery ({self._bat_voltage:.2f}V / {self._bat_pct:.1f}%)'
            return sh, 'battery_critical'

        if (
            self._bat_voltage <= self._p['battery_warning_voltage']
            or self._bat_pct <= self._p['battery_warning_pct']
        ):
            sh.condition = SensorHealth.CONDITION_WARNING
            sh.trust_score = 0.45
            sh.detail = f'Low battery warning ({self._bat_voltage:.2f}V / {self._bat_pct:.1f}%)'
            return sh, 'battery_warning'

        sh.condition = SensorHealth.CONDITION_OK
        sh.trust_score = 1.0
        sh.detail = f'Nominal ({self._bat_voltage:.2f}V / {self._bat_pct:.1f}%)'
        return sh, None

    # ------------------------------------------------------------------
    # Main evaluation loop
    # ------------------------------------------------------------------
    def _evaluate_tick(self) -> None:
        now = self._now_sec()
        if now <= 0.0:
            return
        if self._start_time is None:
            self._start_time = now
            return

        # Allow brief startup settle before declaring stopped sensors
        if (now - self._start_time) < 1.5:
            return

        self._tick_count += 1
        # Adaptive rate: 5 Hz in HEALTHY, 10 Hz in DEGRADED/CRITICAL/RECOVERING
        if self._op_state == HealthStatus.STATE_HEALTHY and (self._tick_count % 2 != 0):
            return

        lidar_sh, lidar_fault = self._eval_lidar(now)
        imu_sh, imu_fault = self._eval_imu(now)
        imu_healthy = imu_sh.condition == SensorHealth.CONDITION_OK
        odom_sh, odom_fault, yaw_disc = self._eval_odom(now, imu_healthy)
        loc_sh, loc_fault, unc_m = self._eval_localization(now)
        bat_sh, bat_fault = self._eval_battery(now)

        subsystems = [lidar_sh, odom_sh, imu_sh, loc_sh, bat_sh]
        self._latest_subsystems = {s.name: s for s in subsystems}
        reasons = [r for r in (lidar_fault, odom_fault, imu_fault, loc_fault, bat_fault) if r]
        if self._p['monitor_nav2'] and not self._nav_healthy:
            reasons.append('nav2_inactive')

        # Classify instantaneous severity
        critical_reasons = {
            'battery_critical',
            'odom_stopped',
            'encoder_frozen',
            'localization_ekf_stopped',
            'localization_high_uncertainty',
        }
        sensor_fault_count = sum(
            1 for f in (lidar_fault, odom_fault, imu_fault) if f is not None
        )

        is_critical = (
            any(r in critical_reasons for r in reasons)
            or sensor_fault_count >= 2
            or (bat_fault == 'battery_critical')
            or (bat_fault == 'battery_warning' and lidar_fault is not None)
        )
        is_degraded = (not is_critical) and (len(reasons) > 0)

        # Operational state machine with hysteresis verification (RECOVERING)
        stability_sec = 0.0
        if is_critical:
            self._op_state = HealthStatus.STATE_CRITICAL
            self._recovery_start_sec = None
        elif is_degraded:
            self._op_state = HealthStatus.STATE_DEGRADED
            self._recovery_start_sec = None
        else:
            if self._op_state in (
                HealthStatus.STATE_DEGRADED,
                HealthStatus.STATE_CRITICAL,
                HealthStatus.STATE_RECOVERING,
            ):
                if self._recovery_start_sec is None:
                    self._recovery_start_sec = now
                stability_sec = now - self._recovery_start_sec
                if stability_sec >= self._p['recovery_stability_window_sec']:
                    self._op_state = HealthStatus.STATE_HEALTHY
                    self._recovery_start_sec = None
                else:
                    self._op_state = HealthStatus.STATE_RECOVERING
            else:
                self._op_state = HealthStatus.STATE_HEALTHY

        msg = HealthStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.operational_state = self._op_state
        msg.state_name = STATE_NAMES[self._op_state]
        msg.active_fault_reasons = reasons
        msg.subsystems = subsystems
        msg.battery_voltage = float(self._bat_voltage)
        msg.battery_percentage = float(self._bat_pct)
        msg.localization_uncertainty_m = float(unc_m)
        msg.odom_imu_yaw_discrepancy = float(yaw_disc)
        msg.recovery_stability_sec = float(stability_sec)
        msg.nav_healthy = bool(self._nav_healthy)
        msg.safety_stop_recommended = bool(self._op_state == HealthStatus.STATE_CRITICAL)

        self._latest_status = msg
        self._pub_health.publish(msg)
        self._publish_markers(msg)
        self._diag.update()

    # ------------------------------------------------------------------
    # ROS 2 diagnostic_updater callbacks & RViz2 visual beacon
    # ------------------------------------------------------------------
    def _fill_diag(self, stat: diagnostic_updater.DiagnosticStatusWrapper, key: str):
        sh = self._latest_subsystems.get(key)
        if sh is None:
            stat.summary(DiagnosticStatus.STALE, 'Waiting for telemetry')
            return stat
        if sh.condition == SensorHealth.CONDITION_OK:
            stat.summary(DiagnosticStatus.OK, sh.detail)
        elif sh.condition in (
            SensorHealth.CONDITION_WARNING,
            SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE,
        ):
            stat.summary(DiagnosticStatus.WARN, sh.detail)
        elif sh.condition == SensorHealth.CONDITION_STOPPED:
            stat.summary(DiagnosticStatus.STALE, sh.detail)
        else:
            stat.summary(DiagnosticStatus.ERROR, sh.detail)
        stat.add('condition', COND_NAMES.get(sh.condition, 'UNKNOWN'))
        stat.add('rate_hz', f'{sh.measured_rate_hz:.2f}')
        stat.add('stamp_delay_sec', f'{sh.stamp_delay_sec:.3f}')
        stat.add('trust_score', f'{sh.trust_score:.2f}')
        return stat

    def _fill_overall_diag(self, stat: diagnostic_updater.DiagnosticStatusWrapper):
        st = self._latest_status
        if st.operational_state == HealthStatus.STATE_HEALTHY:
            stat.summary(DiagnosticStatus.OK, 'HEALTHY')
        elif st.operational_state in (HealthStatus.STATE_DEGRADED, HealthStatus.STATE_RECOVERING):
            stat.summary(
                DiagnosticStatus.WARN,
                f'{st.state_name}: {", ".join(st.active_fault_reasons) or "verifying"}',
            )
        else:
            stat.summary(
                DiagnosticStatus.ERROR,
                f'CRITICAL: {", ".join(st.active_fault_reasons)}',
            )
        stat.add('state', st.state_name)
        stat.add('battery_v', f'{st.battery_voltage:.2f}')
        stat.add('localization_std_m', f'{st.localization_uncertainty_m:.3f}')
        stat.add('yaw_discrepancy_radps', f'{st.odom_imu_yaw_discrepancy:.3f}')
        return stat

    def _publish_markers(self, status: HealthStatus) -> None:
        colors = {
            HealthStatus.STATE_HEALTHY: (0.10, 0.85, 0.25, 0.95),
            HealthStatus.STATE_DEGRADED: (0.95, 0.75, 0.10, 0.95),
            HealthStatus.STATE_CRITICAL: (0.95, 0.15, 0.15, 0.98),
            HealthStatus.STATE_RECOVERING: (0.15, 0.75, 0.95, 0.95),
        }
        r, g, b, a = colors.get(status.operational_state, (1.0, 1.0, 1.0, 1.0))

        beacon = Marker()
        beacon.header.frame_id = 'beacon_link'
        beacon.header.stamp = status.header.stamp
        beacon.ns = 'health_beacon'
        beacon.id = 0
        beacon.type = Marker.SPHERE
        beacon.action = Marker.ADD
        beacon.scale.x = beacon.scale.y = beacon.scale.z = 0.14
        beacon.color.r, beacon.color.g, beacon.color.b, beacon.color.a = r, g, b, a

        label = Marker()
        label.header.frame_id = 'beacon_link'
        label.header.stamp = status.header.stamp
        label.ns = 'health_beacon'
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.z = 0.22
        label.scale.z = 0.12
        label.color.r, label.color.g, label.color.b, label.color.a = r, g, b, 1.0
        faults_str = (
            ', '.join(status.active_fault_reasons) if status.active_fault_reasons else 'nominal'
        )
        label.text = f'{status.state_name} | {status.battery_voltage:.1f}V\n[{faults_str}]'

        self._pub_markers.publish(MarkerArray(markers=[beacon, label]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HealthMonitorNode()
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
