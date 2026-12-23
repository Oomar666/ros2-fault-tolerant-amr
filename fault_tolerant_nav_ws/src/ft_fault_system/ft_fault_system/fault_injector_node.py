"""Fault Injection Node for chaos engineering tests on the autonomous robot."""

import copy
import json
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class FaultInjectorNode(Node):
    """Proxies /scan_raw -> /scan and /odom -> /odom_filtered with controllable faults."""

    def __init__(self):
        super().__init__('fault_injector_node')

        # Active fault flags
        self.lidar_blackout = False
        self.lidar_stale = False
        self.wheel_slip = False
        self.low_battery = False

        self._frozen_scan_stamp = None
        self._battery_pct = 95.0

        # Publishers
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom_filtered', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.status_pub = self.create_publisher(String, '/fault_injector/active_fault', 10)

        # Subscribers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan_raw', self._scan_cb, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._odom_cb, qos_profile_sensor_data
        )
        self.cmd_sub = self.create_subscription(
            String, '/fault_injector/command', self._command_cb, 10
        )

        # Services
        self.create_service(SetBool, '/fault_injector/inject_lidar_blackout', self._srv_lidar_blackout)
        self.create_service(SetBool, '/fault_injector/inject_lidar_stale', self._srv_lidar_stale)
        self.create_service(SetBool, '/fault_injector/inject_wheel_slip', self._srv_wheel_slip)
        self.create_service(SetBool, '/fault_injector/inject_low_battery', self._srv_low_battery)
        self.create_service(Trigger, '/fault_injector/clear_all', self._srv_clear_all)

        # 10 Hz battery and fault status publisher
        self.create_timer(0.1, self._publish_status_and_battery)
        self.get_logger().info('FaultInjectorNode ready (proxying /scan_raw->/scan, /odom->/odom_filtered)')

    def _scan_cb(self, msg: LaserScan) -> None:
        if self.lidar_blackout:
            return

        out_msg = copy.deepcopy(msg)
        if self.lidar_stale:
            if self._frozen_scan_stamp is None:
                self._frozen_scan_stamp = copy.deepcopy(msg.header.stamp)
            out_msg.header.stamp = self._frozen_scan_stamp
        else:
            self._frozen_scan_stamp = None

        self.scan_pub.publish(out_msg)

    def _odom_cb(self, msg: Odometry) -> None:
        out_msg = copy.deepcopy(msg)
        if self.wheel_slip:
            # Inject large yaw-rate spike + covariance spike simulating wheel slip
            slip_bias = 1.85 + random.uniform(-0.25, 0.25)
            out_msg.twist.twist.angular.z += slip_bias
            out_msg.twist.twist.linear.x += random.uniform(-0.35, 0.35)
            out_msg.twist.covariance[35] = 2.5
            out_msg.pose.covariance[0] = 2.5
            out_msg.pose.covariance[35] = 2.5
        self.odom_pub.publish(out_msg)

    def _publish_status_and_battery(self) -> None:
        now = self.get_clock().now().to_msg()

        bat = BatteryState()
        bat.header.stamp = now
        bat.header.frame_id = 'base_link'
        if self.low_battery:
            self._battery_pct = 12.0
            bat.voltage = 19.2
            bat.current = -4.5
        else:
            self._battery_pct = max(80.0, self._battery_pct - 0.0005)
            bat.voltage = 24.4
            bat.current = -1.8
        bat.percentage = self._battery_pct / 100.0
        bat.present = True
        self.battery_pub.publish(bat)

        active = []
        if self.lidar_blackout:
            active.append('lidar_blackout')
        if self.lidar_stale:
            active.append('lidar_stale')
        if self.wheel_slip:
            active.append('wheel_slip')
        if self.low_battery:
            active.append('low_battery')

        status_msg = String()
        status_msg.data = ','.join(active) if active else 'none'
        self.status_pub.publish(status_msg)

    def _clear_all(self) -> None:
        self.lidar_blackout = False
        self.lidar_stale = False
        self.wheel_slip = False
        self.low_battery = False
        self._frozen_scan_stamp = None
        self._battery_pct = 95.0

    def _command_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        cmd = raw.lower()
        try:
            parsed = json.loads(raw)
            if isinstance(parsed, dict) and 'fault' in parsed:
                cmd = str(parsed['fault']).lower()
        except json.JSONDecodeError:
            pass

        if cmd in ('clear', 'none', 'reset'):
            self._clear_all()
        elif cmd == 'lidar_blackout':
            self.lidar_blackout = True
        elif cmd == 'lidar_stale':
            self.lidar_stale = True
            self._frozen_scan_stamp = None
        elif cmd == 'wheel_slip':
            self.wheel_slip = True
        elif cmd == 'low_battery':
            self.low_battery = True
        else:
            self.get_logger().warn(f'Unknown fault command: {raw}')
            return
        self.get_logger().info(f'Fault command applied: {cmd}')

    def _srv_lidar_blackout(self, req: SetBool.Request, res: SetBool.Response):
        self.lidar_blackout = bool(req.data)
        res.success = True
        res.message = f'lidar_blackout={self.lidar_blackout}'
        self.get_logger().info(res.message)
        return res

    def _srv_lidar_stale(self, req: SetBool.Request, res: SetBool.Response):
        self.lidar_stale = bool(req.data)
        if not self.lidar_stale:
            self._frozen_scan_stamp = None
        res.success = True
        res.message = f'lidar_stale={self.lidar_stale}'
        self.get_logger().info(res.message)
        return res

    def _srv_wheel_slip(self, req: SetBool.Request, res: SetBool.Response):
        self.wheel_slip = bool(req.data)
        res.success = True
        res.message = f'wheel_slip={self.wheel_slip}'
        self.get_logger().info(res.message)
        return res

    def _srv_low_battery(self, req: SetBool.Request, res: SetBool.Response):
        self.low_battery = bool(req.data)
        if not self.low_battery:
            self._battery_pct = 95.0
        res.success = True
        res.message = f'low_battery={self.low_battery}'
        self.get_logger().info(res.message)
        return res

    def _srv_clear_all(self, _req: Trigger.Request, res: Trigger.Response):
        self._clear_all()
        res.success = True
        res.message = 'All faults cleared'
        self.get_logger().info(res.message)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = FaultInjectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
