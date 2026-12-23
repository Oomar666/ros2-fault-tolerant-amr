"""Automated 20-trial randomized fault-injection benchmark runner and plotter."""

import argparse
import csv
import json
import math
import os
import random
import time
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from ft_fault_system.fault_logic import (
    DEGRADED_IMU_FALLBACK,
    EMERGENCY_DOCK,
    NOMINAL,
)


# World geometry for ground-truth collision checks (robot bounding radius ~0.27 m)
ROBOT_RADIUS = 0.27
PILLARS = [
    (3.0, 1.5, 0.32),
    (3.0, -1.5, 0.32),
    (5.8, 0.0, 0.38),
]
BOXES = [
    (1.2, -2.8, 0.35, 0.35),
    (5.8, 2.9, 0.35, 0.35),
    (-1.65, 0.0, 0.125, 0.55),
]


class BenchmarkRunnerNode(Node):
    def __init__(self):
        super().__init__('benchmark_runner_node')

        self.health_state: str = ''
        self.nav_status: Dict = {}
        self.gt_x: float = 0.0
        self.gt_y: float = 0.0
        self.gt_ready: bool = False
        self.raw_scan_min: float = 10.0

        self.create_subscription(String, '/health/state', self._health_cb, 10)
        self.create_subscription(String, '/nav/status', self._nav_cb, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self._raw_scan_cb, qos_profile_sensor_data)

        self.srv_lidar_blackout = self.create_client(SetBool, '/fault_injector/inject_lidar_blackout')
        self.srv_lidar_stale = self.create_client(SetBool, '/fault_injector/inject_lidar_stale')
        self.srv_wheel_slip = self.create_client(SetBool, '/fault_injector/inject_wheel_slip')
        self.srv_low_battery = self.create_client(SetBool, '/fault_injector/inject_low_battery')
        self.srv_clear_all = self.create_client(Trigger, '/fault_injector/clear_all')

    def _health_cb(self, msg: String) -> None:
        self.health_state = msg.data

    def _nav_cb(self, msg: String) -> None:
        try:
            self.nav_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _gt_cb(self, msg: Odometry) -> None:
        self.gt_x = float(msg.pose.pose.position.x)
        self.gt_y = float(msg.pose.pose.position.y)
        self.gt_ready = True

    def _raw_scan_cb(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if math.isfinite(r) and r >= msg.range_min]
        self.raw_scan_min = min(valid) if valid else 10.0

    def is_colliding(self) -> bool:
        if not self.gt_ready:
            return False
        # Outer walls: X in [-2.9, 8.9], Y in [-3.9, 3.9]
        if self.gt_x < -2.9 + ROBOT_RADIUS or self.gt_x > 8.9 - ROBOT_RADIUS:
            return True
        if self.gt_y < -3.9 + ROBOT_RADIUS or self.gt_y > 3.9 - ROBOT_RADIUS:
            return True
        for ox, oy, rad in PILLARS:
            if math.hypot(self.gt_x - ox, self.gt_y - oy) < (rad + ROBOT_RADIUS):
                return True
        for bx, by, hx, hy in BOXES:
            dx = max(abs(self.gt_x - bx) - hx, 0.0)
            dy = max(abs(self.gt_y - by) - hy, 0.0)
            if math.hypot(dx, dy) < ROBOT_RADIUS:
                return True
        return False

    def spin_for(self, seconds: float, check_collision: bool = False) -> int:
        end = time.monotonic() + seconds
        collisions = 0
        in_collision = False
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if check_collision:
                col = self.is_colliding()
                if col and not in_collision:
                    collisions += 1
                in_collision = col
        return collisions

    def wait_for_services(self, timeout_sec: float = 20.0) -> bool:
        clients = [
            self.srv_lidar_blackout,
            self.srv_lidar_stale,
            self.srv_wheel_slip,
            self.srv_low_battery,
            self.srv_clear_all,
        ]
        deadline = time.monotonic() + timeout_sec
        for client in clients:
            while not client.wait_for_service(timeout_sec=0.5):
                if time.monotonic() > deadline:
                    return False
        return True

    def call_set_bool(self, client, value: bool) -> bool:
        req = SetBool.Request()
        req.data = value
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.done() and future.result() is not None and future.result().success

    def clear_all_faults(self) -> bool:
        req = Trigger.Request()
        future = self.srv_clear_all.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.done() and future.result() is not None and future.result().success

    def wait_for_state(self, target_state: str, timeout_sec: float) -> Tuple[bool, float, int]:
        t0 = time.monotonic()
        collisions = 0
        in_col = False
        while (time.monotonic() - t0) < timeout_sec and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            col = self.is_colliding()
            if col and not in_col:
                collisions += 1
            in_col = col
            if self.health_state == target_state:
                return True, (time.monotonic() - t0) * 1000.0, collisions
        return False, (time.monotonic() - t0) * 1000.0, collisions

    def run_trials(self, num_trials: int = 20, seed: int = 42) -> List[Dict]:
        if not self.wait_for_services():
            raise RuntimeError('Fault injector services did not become available in time.')

        # Wait until system is live and NOMINAL
        self.clear_all_faults()
        ok, _, _ = self.wait_for_state(NOMINAL, timeout_sec=15.0)
        if not ok:
            raise RuntimeError(f'Watchdog did not reach NOMINAL state (got {self.health_state!r}).')

        # Let robot start patrolling away from dock
        self.get_logger().info('Warming up patrol for 1.5 seconds...')
        self.spin_for(1.5)

        rng = random.Random(seed)
        # Balanced randomized schedule across all 3 fault categories (20 trials)
        fault_pool = (
            ['lidar_blackout'] * 5
            + ['lidar_stale'] * 3
            + ['wheel_slip'] * 7
            + ['low_battery'] * 5
        )
        while len(fault_pool) < num_trials:
            fault_pool.append(rng.choice(['lidar_blackout', 'wheel_slip', 'low_battery']))
        fault_pool = fault_pool[:num_trials]
        rng.shuffle(fault_pool)

        results: List[Dict] = []

        for idx, fault_type in enumerate(fault_pool, start=1):
            trial_start = time.monotonic()
            self.clear_all_faults()
            self.wait_for_state(NOMINAL, timeout_sec=6.0)
            # Brief randomized patrol interval before fault injection
            self.spin_for(rng.uniform(0.6, 1.1))

            expected_state = (
                EMERGENCY_DOCK if fault_type == 'low_battery' else DEGRADED_IMU_FALLBACK
            )

            self.get_logger().info(f'[Trial {idx:02d}/{num_trials}] Injecting {fault_type}...')
            if fault_type == 'lidar_blackout':
                self.call_set_bool(self.srv_lidar_blackout, True)
            elif fault_type == 'lidar_stale':
                self.call_set_bool(self.srv_lidar_stale, True)
            elif fault_type == 'wheel_slip':
                self.call_set_bool(self.srv_wheel_slip, True)
            elif fault_type == 'low_battery':
                self.call_set_bool(self.srv_low_battery, True)

            detected, latency_ms, col_detect = self.wait_for_state(expected_state, timeout_sec=5.0)
            detected_state = self.health_state
            total_collisions = col_detect

            speed_reduced = False
            recovery_ok = False

            if detected:
                if fault_type == 'low_battery':
                    # Wait for autonomous safe return to charging dock
                    dock_deadline = time.monotonic() + 28.0
                    in_col = False
                    docked_ok = False
                    while time.monotonic() < dock_deadline and rclpy.ok():
                        rclpy.spin_once(self, timeout_sec=0.05)
                        col = self.is_colliding()
                        if col and not in_col:
                            total_collisions += 1
                        in_col = col
                        gt_dock_dist = math.hypot(self.gt_x, self.gt_y)
                        if self.nav_status.get('docked', False) or gt_dock_dist <= 0.65:
                            docked_ok = True
                            break
                    speed_reduced = self.nav_status.get('speed_limit', 1.0) <= 0.45
                    self.clear_all_faults()
                    recovered_nom, _, col_rec = self.wait_for_state(NOMINAL, timeout_sec=5.0)
                    total_collisions += col_rec
                    recovery_ok = docked_ok and recovered_nom and (total_collisions == 0)
                else:
                    # Observe degraded IMU-fallback navigation for 1.5 seconds
                    col_deg = self.spin_for(1.5, check_collision=True)
                    total_collisions += col_deg
                    speed_reduced = self.nav_status.get('speed_limit', 1.0) <= 0.26
                    self.clear_all_faults()
                    recovered_nom, _, col_rec = self.wait_for_state(NOMINAL, timeout_sec=5.0)
                    total_collisions += col_rec
                    recovery_ok = speed_reduced and recovered_nom and (total_collisions == 0)
            else:
                self.clear_all_faults()
                self.wait_for_state(NOMINAL, timeout_sec=5.0)

            duration_sec = time.monotonic() - trial_start
            row = {
                'trial_id': idx,
                'fault_type': fault_type,
                'expected_state': expected_state,
                'detected_state': detected_state,
                'detection_latency_ms': round(latency_ms, 2),
                'speed_reduction_verified': bool(speed_reduced),
                'recovery_success': bool(recovery_ok),
                'collision_count': int(total_collisions),
                'duration_sec': round(duration_sec, 2),
            }
            results.append(row)
            self.get_logger().info(
                f'  -> detected={detected_state} latency={row["detection_latency_ms"]}ms '
                f'recovery={row["recovery_success"]} collisions={row["collision_count"]}'
            )

        self.clear_all_faults()
        return results


def save_csv(results: List[Dict], csv_path: str) -> None:
    os.makedirs(os.path.dirname(csv_path), exist_ok=True)
    fieldnames = [
        'trial_id',
        'fault_type',
        'expected_state',
        'detected_state',
        'detection_latency_ms',
        'speed_reduction_verified',
        'recovery_success',
        'collision_count',
        'duration_sec',
    ]
    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(results)


def generate_plot(results: List[Dict], plot_path: str) -> None:
    os.makedirs(os.path.dirname(plot_path), exist_ok=True)

    categories = [
        ('lidar_blackout', 'LiDAR\nBlackout'),
        ('lidar_stale', 'LiDAR\nStale Stamp'),
        ('wheel_slip', 'Wheel Slip\nSpike'),
        ('low_battery', 'Low Battery\nEmergency'),
    ]
    present = [(k, lbl) for k, lbl in categories if any(r['fault_type'] == k for r in results)]
    labels = [lbl for _, lbl in present]

    lat_means = []
    lat_stds = []
    lat_points = []
    rec_rates = []
    col_totals = []

    for key, _ in present:
        subset = [r for r in results if r['fault_type'] == key]
        lats = [r['detection_latency_ms'] for r in subset]
        lat_means.append(float(np.mean(lats)))
        lat_stds.append(float(np.std(lats)))
        lat_points.append(lats)
        rec_rates.append(100.0 * sum(1 for r in subset if r['recovery_success']) / len(subset))
        col_totals.append(sum(r['collision_count'] for r in subset))

    plt.style.use('seaborn-v0_8-darkgrid' if 'seaborn-v0_8-darkgrid' in plt.style.available else 'ggplot')
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 5.2), dpi=150)

    x = np.arange(len(labels))
    colors = ['#e67e22', '#f39c12', '#3498db', '#e74c3c'][:len(labels)]

    # Left panel: Detection Latency (ms)
    bars1 = ax1.bar(x, lat_means, yerr=lat_stds, capsize=5, color=colors, alpha=0.82, edgecolor='#2c3e50')
    for i, pts in enumerate(lat_points):
        jitter = np.linspace(-0.12, 0.12, len(pts)) if len(pts) > 1 else [0.0]
        ax1.scatter(np.full(len(pts), x[i]) + jitter, pts, color='#1a252f', s=28, zorder=5)
    for bar, mean_val in zip(bars1, lat_means):
        ax1.text(
            bar.get_x() + bar.get_width() / 2.0,
            bar.get_height() + max(lat_stds) * 0.2 + 20,
            f'{mean_val:.0f} ms',
            ha='center',
            va='bottom',
            fontsize=9.5,
            fontweight='bold',
        )
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, fontsize=9.5)
    ax1.set_ylabel('Detection Latency (ms)', fontsize=10.5, fontweight='bold')
    ax1.set_title('Fault Detection Latency by Mode', fontsize=12, fontweight='bold')
    ax1.set_ylim(0, max(max(p) for p in lat_points) * 1.28 + 50)

    # Right panel: Recovery Success Rate (%) & Collision Count
    bars2 = ax2.bar(x, rec_rates, color='#2ecc71', alpha=0.85, edgecolor='#1e8449', label='Recovery Rate (%)')
    for bar, rate, cols in zip(bars2, rec_rates, col_totals):
        ax2.text(
            bar.get_x() + bar.get_width() / 2.0,
            min(rate + 3.0, 104.0),
            f'{rate:.0f}%\n({cols} col)',
            ha='center',
            va='bottom',
            fontsize=9.5,
            fontweight='bold',
        )
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=9.5)
    ax2.set_ylabel('Recovery Success Rate (%)', fontsize=10.5, fontweight='bold')
    ax2.set_title(f'Recovery Success & Collisions (N={len(results)} Trials)', fontsize=12, fontweight='bold')
    ax2.set_ylim(0, 120)

    overall_rec = 100.0 * sum(1 for r in results if r['recovery_success']) / len(results)
    overall_lat = float(np.mean([r['detection_latency_ms'] for r in results]))
    overall_cols = sum(r['collision_count'] for r in results)
    fig.suptitle(
        f'Fault-Tolerant Autonomous Robot Benchmark  |  Mean Latency: {overall_lat:.1f} ms  |  '
        f'Recovery: {overall_rec:.1f}%  |  Total Collisions: {overall_cols}',
        fontsize=12.5,
        fontweight='bold',
        y=0.98,
    )

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    plt.savefig(plot_path)
    plt.close(fig)


def main(args=None):
    parser = argparse.ArgumentParser(description='Run 20-trial fault-injection benchmark.')
    parser.add_argument('--trials', type=int, default=20, help='Number of randomized trials')
    parser.add_argument('--seed', type=int, default=42, help='Random seed')
    parser.add_argument(
        '--output-dir',
        type=str,
        default=os.path.expanduser('~/ros2_portfolio/fault_tolerant_nav_ws/docs/results'),
        help='Directory to write fault_benchmark.csv and fault_recovery_plot.png',
    )
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = BenchmarkRunnerNode()
    try:
        results = node.run_trials(num_trials=parsed.trials, seed=parsed.seed)
        csv_path = os.path.join(parsed.output_dir, 'fault_benchmark.csv')
        plot_path = os.path.join(parsed.output_dir, 'fault_recovery_plot.png')
        save_csv(results, csv_path)
        generate_plot(results, plot_path)
        node.get_logger().info(f'Saved CSV to {csv_path}')
        node.get_logger().info(f'Saved plot to {plot_path}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
