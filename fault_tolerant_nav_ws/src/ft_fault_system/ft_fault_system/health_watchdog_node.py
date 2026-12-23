"""ROS 2 Lifecycle Health Monitor & Watchdog Node."""

import json
from typing import Optional

import rclpy
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from ft_fault_system.fault_logic import (
    DEGRADED_IMU_FALLBACK,
    EMERGENCY_DOCK,
    NOMINAL,
    HealthEvaluator,
    WatchdogConfig,
)


class HealthWatchdogNode(LifecycleNode):
    """Monitors /scan, /odom_filtered vs /imu/data, and /battery_state."""

    def __init__(self, node_name: str = 'health_watchdog_node'):
        super().__init__(node_name)

        self.declare_parameter('auto_activate', True)
        self.declare_parameter('scan_timeout_sec', 0.55)
        self.declare_parameter('scan_stale_sec', 0.55)
        self.declare_parameter('yaw_rate_diff_threshold', 0.45)
        self.declare_parameter('odom_cov_threshold', 0.50)
        self.declare_parameter('slip_confirm_count', 2)
        self.declare_parameter('battery_emergency_pct', 20.0)
        self.declare_parameter('battery_recovery_pct', 30.0)
        self.declare_parameter('nominal_recovery_hold_sec', 0.6)

        self.evaluator: Optional[HealthEvaluator] = None
        self.state_pub = None
        self.diag_pub = None
        self.marker_pub = None
        self.scan_sub = None
        self.odom_sub = None
        self.imu_sub = None
        self.battery_sub = None
        self.eval_timer = None

        self._last_scan_rx_sec: Optional[float] = None
        self._last_scan_stamp_sec: Optional[float] = None
        self._odom_yaw_rate: float = 0.0
        self._imu_yaw_rate: float = 0.0
        self._odom_cov_max: float = 0.0
        self._battery_pct: float = 100.0
        self._last_published_state: str = NOMINAL

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f'Configuring {self.get_name()} (from {state.label})')

        cfg = WatchdogConfig(
            scan_timeout_sec=float(self.get_parameter('scan_timeout_sec').value),
            scan_stale_sec=float(self.get_parameter('scan_stale_sec').value),
            yaw_rate_diff_threshold=float(self.get_parameter('yaw_rate_diff_threshold').value),
            odom_cov_threshold=float(self.get_parameter('odom_cov_threshold').value),
            slip_confirm_count=int(self.get_parameter('slip_confirm_count').value),
            battery_emergency_pct=float(self.get_parameter('battery_emergency_pct').value),
            battery_recovery_pct=float(self.get_parameter('battery_recovery_pct').value),
            nominal_recovery_hold_sec=float(self.get_parameter('nominal_recovery_hold_sec').value),
        )
        self.evaluator = HealthEvaluator(cfg)

        self.state_pub = self.create_lifecycle_publisher(String, '/health/state', 10)
        self.diag_pub = self.create_lifecycle_publisher(String, '/health/diagnostics', 10)
        self.marker_pub = self.create_lifecycle_publisher(MarkerArray, '/health/markers', 10)

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom_filtered', self._odom_cb, qos_profile_sensor_data
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data
        )
        self.battery_sub = self.create_subscription(
            BatteryState, '/battery_state', self._battery_cb, 10
        )

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f'Activating {self.get_name()} (from {state.label})')
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret

        self.eval_timer = self.create_timer(0.05, self._evaluate_cb)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f'Deactivating {self.get_name()} (from {state.label})')
        if self.eval_timer is not None:
            self.eval_timer.cancel()
            self.destroy_timer(self.eval_timer)
            self.eval_timer = None
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f'Cleaning up {self.get_name()} (from {state.label})')
        for sub in (self.scan_sub, self.odom_sub, self.imu_sub, self.battery_sub):
            if sub is not None:
                self.destroy_subscription(sub)
        self.scan_sub = self.odom_sub = self.imu_sub = self.battery_sub = None
        for pub in (self.state_pub, self.diag_pub, self.marker_pub):
            if pub is not None:
                self.destroy_publisher(pub)
        self.state_pub = self.diag_pub = self.marker_pub = None
        self.evaluator = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(f'Shutting down {self.get_name()} (from {state.label})')
        if self.eval_timer is not None:
            self.eval_timer.cancel()
            self.destroy_timer(self.eval_timer)
            self.eval_timer = None
        return TransitionCallbackReturn.SUCCESS

    def _scan_cb(self, msg: LaserScan) -> None:
        self._last_scan_rx_sec = self._now_sec()
        self._last_scan_stamp_sec = (
            float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        )

    def _odom_cb(self, msg: Odometry) -> None:
        self._odom_yaw_rate = float(msg.twist.twist.angular.z)
        cov_samples = [
            msg.pose.covariance[0],
            msg.pose.covariance[7],
            msg.pose.covariance[35],
            msg.twist.covariance[0],
            msg.twist.covariance[35],
        ]
        self._odom_cov_max = float(max(cov_samples))

    def _imu_cb(self, msg: Imu) -> None:
        self._imu_yaw_rate = float(msg.angular_velocity.z)

    def _battery_cb(self, msg: BatteryState) -> None:
        pct = float(msg.percentage)
        self._battery_pct = pct * 100.0 if pct <= 1.0 else pct

    def _evaluate_cb(self) -> None:
        if self.evaluator is None:
            return

        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return

        robot_state, reasons, metrics = self.evaluator.evaluate(
            now_sec=now_sec,
            last_scan_rx_sec=self._last_scan_rx_sec,
            last_scan_stamp_sec=self._last_scan_stamp_sec,
            odom_yaw_rate=self._odom_yaw_rate,
            imu_yaw_rate=self._imu_yaw_rate,
            odom_cov_max=self._odom_cov_max,
            battery_pct=self._battery_pct,
        )

        if robot_state != self._last_published_state:
            self.get_logger().warn(
                f'Health state transition: {self._last_published_state} -> {robot_state} '
                f'(reasons={reasons}, metrics={metrics})'
            )
            self._last_published_state = robot_state

        state_msg = String()
        state_msg.data = robot_state
        self.state_pub.publish(state_msg)

        diag_msg = String()
        diag_msg.data = json.dumps({
            'state': robot_state,
            'reasons': reasons,
            'metrics': metrics,
        })
        self.diag_pub.publish(diag_msg)

        self._publish_markers(robot_state, reasons)

    def _publish_markers(self, robot_state: str, reasons) -> None:
        now_msg = self.get_clock().now().to_msg()
        markers = MarkerArray()

        if robot_state == NOMINAL:
            r, g, b = 0.12, 0.88, 0.25
            label = 'NOMINAL'
        elif robot_state == DEGRADED_IMU_FALLBACK:
            r, g, b = 0.98, 0.78, 0.10
            reason_txt = ','.join(reasons) if reasons else 'SENSOR_FAULT'
            label = f'DEGRADED_IMU_FALLBACK\n[{reason_txt}]'
        else:
            r, g, b = 0.95, 0.15, 0.15
            label = 'EMERGENCY_DOCK\n[LOW_BATTERY]'

        beacon = Marker()
        beacon.header.frame_id = 'health_beacon_link'
        beacon.header.stamp = now_msg
        beacon.ns = 'health_beacon'
        beacon.id = 0
        beacon.type = Marker.SPHERE
        beacon.action = Marker.ADD
        beacon.pose.position.x = 0.0
        beacon.pose.position.y = 0.0
        beacon.pose.position.z = 0.08
        beacon.pose.orientation.w = 1.0
        beacon.scale.x = 0.14
        beacon.scale.y = 0.14
        beacon.scale.z = 0.14
        beacon.color.r = r
        beacon.color.g = g
        beacon.color.b = b
        beacon.color.a = 0.95

        text = Marker()
        text.header.frame_id = 'health_beacon_link'
        text.header.stamp = now_msg
        text.ns = 'health_beacon'
        text.id = 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = 0.0
        text.pose.position.y = 0.0
        text.pose.position.z = 0.34
        text.pose.orientation.w = 1.0
        text.scale.z = 0.14
        text.color.r = r
        text.color.g = g
        text.color.b = b
        text.color.a = 1.0
        text.text = label

        markers.markers = [beacon, text]
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = HealthWatchdogNode()
    try:
        if bool(node.get_parameter('auto_activate').value):
            node.trigger_configure()
            node.trigger_activate()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
