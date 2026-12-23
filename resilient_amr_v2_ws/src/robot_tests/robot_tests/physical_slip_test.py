#!/usr/bin/env python3
"""Scenario 12: Live Gazebo Physical Low-Friction Slip Patch Evaluation (mu=0.03).

Compares true physics-engine tire slip on the north-corridor ice patch (0.5, 3.0)
against commanded wheel velocity, wheel encoder odometry (/raw/odom), IMU yaw rate
(/raw/imu), and true world motion (/ground_truth/odom).
"""

import argparse
import json
import math
import os
import time
from typing import List

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class PhysicalSlipEvaluator(Node):
    """Commands curved motion on the mu=0.03 patch and logs traction loss."""

    def __init__(self) -> None:
        super().__init__('physical_slip_evaluator')
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.gt_vx = 0.0
        self.gt_wz = 0.0
        self.imu_wz = 0.0
        self.samples_ready = False

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.create_subscription(Odometry, '/raw/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10)
        self.create_subscription(Imu, '/raw/imu', self._on_imu, qos_profile_sensor_data)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_vx = float(msg.twist.twist.linear.x)
        self.odom_wz = float(msg.twist.twist.angular.z)
        self.samples_ready = True

    def _on_gt(self, msg: Odometry) -> None:
        self.gt_vx = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.gt_wz = float(msg.twist.twist.angular.z)

    def _on_imu(self, msg: Imu) -> None:
        self.imu_wz = float(msg.angular_velocity.z)

    def run_trial(self, duration_sec: float = 4.0) -> dict:
        t_wait = time.time()
        while time.time() - t_wait < 15.0 and not self.samples_ready:
            rclpy.spin_once(self, timeout_sec=0.1)

        lin_slips: List[float] = []
        yaw_slips: List[float] = []
        odom_v_list: List[float] = []
        gt_v_list: List[float] = []

        cmd = Twist()
        cmd.linear.x = 0.55
        cmd.angular.z = 0.85

        t0 = time.time()
        while time.time() - t0 < duration_sec:
            self.pub_cmd.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.04)
            if time.time() - t0 > 0.8:
                lin_slips.append(abs(self.odom_vx - self.gt_vx))
                yaw_slips.append(abs(self.odom_wz - self.imu_wz))
                odom_v_list.append(abs(self.odom_vx))
                gt_v_list.append(abs(self.gt_vx))
            time.sleep(0.05)

        self.pub_cmd.publish(Twist())
        return {
            'scenario': 'physical_low_friction_slip_patch_mu_0.03',
            'spawn_pose': [0.5, 3.0, 0.0],
            'cmd_linear_mps': cmd.linear.x,
            'cmd_angular_radps': cmd.angular.z,
            'mean_wheel_odom_speed_mps': round(
                sum(odom_v_list) / max(1, len(odom_v_list)), 4
            ),
            'mean_ground_truth_speed_mps': round(
                sum(gt_v_list) / max(1, len(gt_v_list)), 4
            ),
            'mean_linear_slip_error_mps': round(
                sum(lin_slips) / max(1, len(lin_slips)), 4
            ),
            'max_linear_slip_error_mps': round(max(lin_slips) if lin_slips else 0.0, 4),
            'mean_odom_imu_yaw_slip_radps': round(
                sum(yaw_slips) / max(1, len(yaw_slips)), 4
            ),
            'max_odom_imu_yaw_slip_radps': round(max(yaw_slips) if yaw_slips else 0.0, 4),
            'physical_slip_observed': (
                (max(lin_slips) if lin_slips else 0.0) > 0.10
                or (max(yaw_slips) if yaw_slips else 0.0) > 0.15
            ),
        }


def main() -> None:
    parser = argparse.ArgumentParser(description='Evaluate physical wheel slip on mu=0.03 patch')
    parser.add_argument(
        '--output-dir',
        type=str,
        default='/home/mar/ros2_portfolio/resilient_amr_v2_ws/docs/results',
    )
    args, _ = parser.parse_known_args()
    os.makedirs(args.output_dir, exist_ok=True)

    rclpy.init()
    node = PhysicalSlipEvaluator()
    try:
        result = node.run_trial()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    out_path = os.path.join(args.output_dir, 'physical_slip_result.json')
    with open(out_path, 'w', encoding='utf-8') as fh:
        json.dump(result, fh, indent=2)
    print('=== SCENARIO 12: PHYSICAL LOW-FRICTION SLIP RESULT ===')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
