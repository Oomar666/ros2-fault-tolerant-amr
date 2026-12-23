#!/usr/bin/env python3
"""Realistic 24V AMR battery discharge and dock-charging simulator.

Publishes clean simulated battery telemetry to /raw/battery_state.
Fault injection (gradual drain override, voltage drops, critical battery)
is performed downstream by fault_injector_node on /sensors/battery_state.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState


class BatterySimNode(Node):
    """Simulates a 6S Li-ion (25.2V full, 18.0V empty) AMR battery pack."""

    def __init__(self) -> None:
        super().__init__('battery_sim_node')

        self.declare_parameter('full_voltage', 25.2)
        self.declare_parameter('empty_voltage', 18.0)
        self.declare_parameter('capacity_ah', 10.0)
        self.declare_parameter('initial_soc', 0.95)
        self.declare_parameter('idle_current_a', 1.2)
        self.declare_parameter('motion_current_per_mps', 4.5)
        self.declare_parameter('turn_current_per_radps', 1.5)
        self.declare_parameter('charge_current_a', 6.0)
        self.declare_parameter('dock_x', -4.2)
        self.declare_parameter('dock_y', -3.2)
        self.declare_parameter('dock_radius_m', 0.55)
        self.declare_parameter('publish_rate_hz', 2.0)

        self._full_v = float(self.get_parameter('full_voltage').value)
        self._empty_v = float(self.get_parameter('empty_voltage').value)
        self._capacity_ah = float(self.get_parameter('capacity_ah').value)
        self._soc = max(0.0, min(1.0, float(self.get_parameter('initial_soc').value)))
        self._idle_a = float(self.get_parameter('idle_current_a').value)
        self._motion_a = float(self.get_parameter('motion_current_per_mps').value)
        self._turn_a = float(self.get_parameter('turn_current_per_radps').value)
        self._charge_a = float(self.get_parameter('charge_current_a').value)
        self._dock_x = float(self.get_parameter('dock_x').value)
        self._dock_y = float(self.get_parameter('dock_y').value)
        self._dock_r = float(self.get_parameter('dock_radius_m').value)

        self._lin_speed = 0.0
        self._ang_speed = 0.0
        self._robot_x = self._dock_x
        self._robot_y = self._dock_y
        self._last_time = None

        self._pub = self.create_publisher(BatteryState, '/raw/battery_state', 10)
        self._odom_sub = self.create_subscription(
            Odometry, '/ground_truth/odom', self._on_odom, 10
        )

        rate = float(self.get_parameter('publish_rate_hz').value)
        self._timer = self.create_timer(1.0 / max(rate, 0.5), self._step_and_publish)
        self.get_logger().info(
            f'Battery simulator started: SoC={self._soc * 100.0:.1f}%, '
            f'dock=({self._dock_x:.2f}, {self._dock_y:.2f})'
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._robot_x = msg.pose.pose.position.x
        self._robot_y = msg.pose.pose.position.y
        self._lin_speed = math.hypot(
            msg.twist.twist.linear.x, msg.twist.twist.linear.y
        )
        self._ang_speed = abs(msg.twist.twist.angular.z)

    def _step_and_publish(self) -> None:
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self._last_time is None:
            self._last_time = now
            return

        dt = (now - self._last_time).nanoseconds * 1e-9
        self._last_time = now
        if dt <= 0.0 or dt > 5.0:
            return

        dist_to_dock = math.hypot(
            self._robot_x - self._dock_x, self._robot_y - self._dock_y
        )
        at_dock = dist_to_dock <= self._dock_r and self._lin_speed < 0.05

        if at_dock and self._soc < 0.995:
            current_a = self._charge_a
            status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
            delta_ah = (current_a * dt) / 3600.0
            self._soc = min(1.0, self._soc + delta_ah / self._capacity_ah)
        elif at_dock and self._soc >= 0.995:
            current_a = 0.0
            status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            draw_a = (
                self._idle_a
                + self._motion_a * self._lin_speed
                + self._turn_a * self._ang_speed
            )
            current_a = -draw_a
            status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            delta_ah = (draw_a * dt) / 3600.0
            self._soc = max(0.0, self._soc - delta_ah / self._capacity_ah)

        # Open-circuit voltage curve minus slight internal resistance sag under load
        ocv = self._empty_v + (self._full_v - self._empty_v) * self._soc
        sag = 0.04 * abs(current_a) if current_a < 0.0 else 0.0
        voltage = max(self._empty_v - 1.0, ocv - sag)

        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'battery_link'
        msg.voltage = float(voltage)
        msg.current = float(current_a)
        msg.charge = float(self._soc * self._capacity_ah)
        msg.capacity = float(self._capacity_ah)
        msg.design_capacity = float(self._capacity_ah)
        msg.percentage = float(self._soc)
        msg.power_supply_status = status
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True
        msg.location = 'rear_chassis_bay'

        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BatterySimNode()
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
