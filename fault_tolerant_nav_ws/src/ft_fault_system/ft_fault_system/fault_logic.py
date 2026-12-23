"""Pure-Python health watchdog evaluation logic and state transitions."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


NOMINAL = 'NOMINAL'
DEGRADED_IMU_FALLBACK = 'DEGRADED_IMU_FALLBACK'
EMERGENCY_DOCK = 'EMERGENCY_DOCK'


@dataclass
class WatchdogConfig:
    scan_timeout_sec: float = 0.55
    scan_stale_sec: float = 0.55
    yaw_rate_diff_threshold: float = 0.45
    odom_cov_threshold: float = 0.50
    slip_confirm_count: int = 2
    battery_emergency_pct: float = 20.0
    battery_recovery_pct: float = 30.0
    nominal_recovery_hold_sec: float = 0.6


class HealthEvaluator:
    """Deterministic state machine for robot sensor and battery health monitoring."""

    def __init__(self, config: Optional[WatchdogConfig] = None):
        self.cfg = config or WatchdogConfig()
        self.state: str = NOMINAL
        self._slip_counter: int = 0
        self._clean_since: Optional[float] = None

    def reset(self) -> None:
        self.state = NOMINAL
        self._slip_counter = 0
        self._clean_since = None

    def evaluate(
        self,
        now_sec: float,
        last_scan_rx_sec: Optional[float],
        last_scan_stamp_sec: Optional[float],
        odom_yaw_rate: float,
        imu_yaw_rate: float,
        odom_cov_max: float,
        battery_pct: float,
    ) -> Tuple[str, List[str], Dict[str, float]]:
        """Evaluate sensor health and return (state, active_fault_reasons, metrics)."""
        reasons: List[str] = []

        scan_rx_age = (now_sec - last_scan_rx_sec) if last_scan_rx_sec is not None else 0.0
        scan_stamp_age = (now_sec - last_scan_stamp_sec) if last_scan_stamp_sec is not None else 0.0
        yaw_rate_diff = abs(odom_yaw_rate - imu_yaw_rate)

        # 1. Battery emergency check (highest priority)
        battery_low = battery_pct <= self.cfg.battery_emergency_pct
        if self.state == EMERGENCY_DOCK and battery_pct < self.cfg.battery_recovery_pct:
            battery_low = True
        if battery_low:
            reasons.append('LOW_BATTERY')

        # 2. LiDAR blackout / stale timestamp check
        if last_scan_rx_sec is not None and scan_rx_age > self.cfg.scan_timeout_sec:
            reasons.append('LIDAR_TIMEOUT')
        elif last_scan_stamp_sec is not None and scan_stamp_age > self.cfg.scan_stale_sec:
            reasons.append('LIDAR_STALE_TIMESTAMP')

        # 3. Wheel-slip check (odom vs IMU yaw rate + odom covariance spike)
        slip_instant = (
            yaw_rate_diff > self.cfg.yaw_rate_diff_threshold
            or odom_cov_max > self.cfg.odom_cov_threshold
        )
        if slip_instant:
            self._slip_counter += 1
        else:
            self._slip_counter = 0

        if self._slip_counter >= self.cfg.slip_confirm_count:
            reasons.append('WHEEL_SLIP_DETECTED')

        # State transition logic with hysteresis
        if battery_low:
            self.state = EMERGENCY_DOCK
            self._clean_since = None
        elif reasons:
            self.state = DEGRADED_IMU_FALLBACK
            self._clean_since = None
        else:
            if self.state == NOMINAL:
                self._clean_since = None
            else:
                if self._clean_since is None:
                    self._clean_since = now_sec
                if (now_sec - self._clean_since) >= self.cfg.nominal_recovery_hold_sec:
                    self.state = NOMINAL
                    self._clean_since = None

        metrics = {
            'scan_rx_age_sec': round(scan_rx_age, 4),
            'scan_stamp_age_sec': round(scan_stamp_age, 4),
            'yaw_rate_diff_rads': round(yaw_rate_diff, 4),
            'odom_cov_max': round(odom_cov_max, 4),
            'battery_pct': round(battery_pct, 2),
        }
        return self.state, reasons, metrics
