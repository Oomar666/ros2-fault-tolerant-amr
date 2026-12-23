"""Unit and ROS 2 Lifecycle integration tests for the Health Watchdog."""

import time
import pytest
import rclpy
from rclpy.lifecycle import TransitionCallbackReturn
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import String

from ft_fault_system.fault_logic import (
    DEGRADED_IMU_FALLBACK,
    EMERGENCY_DOCK,
    NOMINAL,
    HealthEvaluator,
    WatchdogConfig,
)
from ft_fault_system.health_watchdog_node import HealthWatchdogNode


def test_nominal_stays_nominal():
    ev = HealthEvaluator(WatchdogConfig())
    state, reasons, _ = ev.evaluate(
        now_sec=10.0,
        last_scan_rx_sec=9.9,
        last_scan_stamp_sec=9.9,
        odom_yaw_rate=0.2,
        imu_yaw_rate=0.18,
        odom_cov_max=0.01,
        battery_pct=92.0,
    )
    assert state == NOMINAL
    assert reasons == []


def test_lidar_blackout_and_recovery():
    cfg = WatchdogConfig(scan_timeout_sec=0.5, nominal_recovery_hold_sec=0.5)
    ev = HealthEvaluator(cfg)

    state, reasons, _ = ev.evaluate(
        now_sec=10.6,
        last_scan_rx_sec=10.0,
        last_scan_stamp_sec=10.0,
        odom_yaw_rate=0.0,
        imu_yaw_rate=0.0,
        odom_cov_max=0.01,
        battery_pct=90.0,
    )
    assert state == DEGRADED_IMU_FALLBACK
    assert 'LIDAR_TIMEOUT' in reasons

    # Clean scan resumes -> must hold for nominal_recovery_hold_sec
    state, _, _ = ev.evaluate(11.0, 10.95, 10.95, 0.0, 0.0, 0.01, 90.0)
    assert state == DEGRADED_IMU_FALLBACK
    state, _, _ = ev.evaluate(11.55, 11.5, 11.5, 0.0, 0.0, 0.01, 90.0)
    assert state == NOMINAL


def test_lidar_stale_timestamp():
    cfg = WatchdogConfig(scan_timeout_sec=0.5, scan_stale_sec=0.5)
    ev = HealthEvaluator(cfg)

    state, reasons, _ = ev.evaluate(
        now_sec=20.0,
        last_scan_rx_sec=19.95,
        last_scan_stamp_sec=19.0,
        odom_yaw_rate=0.0,
        imu_yaw_rate=0.0,
        odom_cov_max=0.01,
        battery_pct=90.0,
    )
    assert state == DEGRADED_IMU_FALLBACK
    assert 'LIDAR_STALE_TIMESTAMP' in reasons


def test_wheel_slip_debounce_and_covariance():
    cfg = WatchdogConfig(yaw_rate_diff_threshold=0.45, slip_confirm_count=2)
    ev = HealthEvaluator(cfg)

    # First spike should be debounced
    state, reasons, _ = ev.evaluate(5.0, 4.95, 4.95, 1.5, 0.0, 0.01, 90.0)
    assert state == NOMINAL
    assert reasons == []

    # Second consecutive spike triggers DEGRADED_IMU_FALLBACK
    state, reasons, _ = ev.evaluate(5.05, 5.0, 5.0, 1.5, 0.0, 0.01, 90.0)
    assert state == DEGRADED_IMU_FALLBACK
    assert 'WHEEL_SLIP_DETECTED' in reasons


def test_low_battery_emergency_priority_and_hysteresis():
    cfg = WatchdogConfig(battery_emergency_pct=20.0, battery_recovery_pct=30.0, nominal_recovery_hold_sec=0.2)
    ev = HealthEvaluator(cfg)

    # Even with LiDAR timeout, low battery must preempt into EMERGENCY_DOCK
    state, reasons, _ = ev.evaluate(10.0, 8.0, 8.0, 0.0, 0.0, 0.01, 15.0)
    assert state == EMERGENCY_DOCK
    assert 'LOW_BATTERY' in reasons

    # Battery at 25% (below 30% recovery threshold) remains in EMERGENCY_DOCK
    state, _, _ = ev.evaluate(10.5, 10.45, 10.45, 0.0, 0.0, 0.01, 25.0)
    assert state == EMERGENCY_DOCK

    # Battery restored to 95% recovers after hold window
    ev.evaluate(11.0, 10.95, 10.95, 0.0, 0.0, 0.01, 95.0)
    state, _, _ = ev.evaluate(11.3, 11.25, 11.25, 0.0, 0.0, 0.01, 95.0)
    assert state == NOMINAL


def test_lifecycle_watchdog_node_integration():
    rclpy.init()
    watchdog = HealthWatchdogNode('test_health_watchdog')
    helper = rclpy.create_node('test_watchdog_helper')

    received_states = []
    helper.create_subscription(String, '/health/state', lambda m: received_states.append(m.data), 10)
    scan_pub = helper.create_publisher(LaserScan, '/scan', 10)
    odom_pub = helper.create_publisher(Odometry, '/odom_filtered', 10)
    imu_pub = helper.create_publisher(Imu, '/imu/data', 10)
    bat_pub = helper.create_publisher(BatteryState, '/battery_state', 10)

    try:
        # Lifecycle transitions: unconfigured -> inactive -> active
        assert watchdog.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert watchdog.trigger_activate() == TransitionCallbackReturn.SUCCESS

        def spin_both(duration: float):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(watchdog, timeout_sec=0.01)
                rclpy.spin_once(helper, timeout_sec=0.01)

        # Publish nominal sensor data
        now_msg = helper.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp = now_msg
        odom = Odometry()
        imu = Imu()
        bat = BatteryState()
        bat.percentage = 0.90

        for _ in range(4):
            scan.header.stamp = helper.get_clock().now().to_msg()
            scan_pub.publish(scan)
            odom_pub.publish(odom)
            imu_pub.publish(imu)
            bat_pub.publish(bat)
            spin_both(0.06)

        assert received_states and received_states[-1] == NOMINAL

        # Trigger low battery emergency
        bat.percentage = 0.10
        bat_pub.publish(bat)
        spin_both(0.20)
        assert received_states[-1] == EMERGENCY_DOCK

        # Lifecycle transitions: active -> inactive -> unconfigured
        assert watchdog.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert watchdog.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    finally:
        helper.destroy_node()
        watchdog.destroy_node()
        rclpy.shutdown()
