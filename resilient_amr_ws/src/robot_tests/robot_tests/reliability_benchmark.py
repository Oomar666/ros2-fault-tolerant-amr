#!/usr/bin/env python3
"""Automated 10-Scenario Live Reliability Benchmark Runner.

Executes all 10 required reliability evaluation scenarios against the live
full-stack simulation (Gazebo Fortress + ros2_control + EKF + Nav2 +
Fault Injector + Health Monitor + C++ Safety Supervisor + Recovery Manager +
Lifecycle Mission Manager) and records real experimental metrics:
  - Fault detection latency (ms)
  - Fault classification accuracy
  - Recovery time after fault removal (ms)
  - Safe shutdown stopping distance (m, from /ground_truth/odom)
  - Mean & max localization error (m, AMCL vs /ground_truth/odom)
  - False-positive & false-negative detection counts
  - Recovery attempt success & recovery-mechanism failure containment
"""

import argparse
import csv
import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import (
    FaultSpec,
    HealthStatus,
    MissionStatus,
    RecoveryDirective,
)
from robot_interfaces.srv import ClearFault, InjectFault, RunFaultScenario
from std_msgs.msg import Bool


class ReliabilityBenchmarkNode(Node):
    """Drives deterministic fault trials and measures ground-truth metrics."""

    def __init__(self, seed: int) -> None:
        super().__init__('reliability_benchmark_node')
        self._seed = seed

        self.health: Optional[HealthStatus] = None
        self.directive: Optional[RecoveryDirective] = None
        self.mission: Optional[MissionStatus] = None
        self.estop: bool = False
        self.gt_xy: Optional[Tuple[float, float]] = None
        self.amcl_xy: Optional[Tuple[float, float]] = None
        self.sup_diag_msg: str = ''
        self.loc_errors: List[float] = []
        self.fp_events = 0

        self.create_subscription(HealthStatus, '/health/status', self._on_health, 10)
        self.create_subscription(RecoveryDirective, '/recovery/directive', self._on_dir, 10)
        self.create_subscription(MissionStatus, '/mission/status', self._on_mission, 10)
        self.create_subscription(Bool, '/e_stop_lock', self._on_estop, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)

        self.cli_inj = self.create_client(InjectFault, '/fault_injector/inject')
        self.cli_clr = self.create_client(ClearFault, '/fault_injector/clear')
        self.cli_scn = self.create_client(RunFaultScenario, '/fault_injector/run_scenario')
        self.cli_mm_param = self.create_client(
            SetParameters, '/mission_manager_node/set_parameters'
        )
        self._count_fp = False

    def _on_health(self, msg: HealthStatus) -> None:
        self.health = msg
        if self._count_fp and msg.operational_state != HealthStatus.STATE_HEALTHY:
            self.fp_events += 1

    def _on_dir(self, msg: RecoveryDirective) -> None:
        self.directive = msg

    def _on_mission(self, msg: MissionStatus) -> None:
        self.mission = msg

    def _on_estop(self, msg: Bool) -> None:
        self.estop = bool(msg.data)

    def _on_gt(self, msg: Odometry) -> None:
        self.gt_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.amcl_xy is not None:
            self.loc_errors.append(
                math.hypot(self.gt_xy[0] - self.amcl_xy[0], self.gt_xy[1] - self.amcl_xy[1])
            )

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_diag(self, msg: DiagnosticArray) -> None:
        for st in msg.status:
            if 'Safety Supervisor' in st.name:
                self.sup_diag_msg = st.message

    def spin_drain(self, sec: float = 0.05) -> None:
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_until(self, pred, timeout: float = 15.0) -> Tuple[bool, float]:
        t0 = time.time()
        while time.time() - t0 < timeout:
            for _ in range(8):
                rclpy.spin_once(self, timeout_sec=0.01)
            if pred():
                return True, (time.time() - t0) * 1000.0
        return False, timeout * 1000.0

    def call_srv(self, cli, req, timeout: float = 5.0):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    def set_mission_fail_next_transition(self, value: bool) -> bool:
        if not self.cli_mm_param.wait_for_service(timeout_sec=3.0):
            return False
        p = Parameter()
        p.name = 'fail_next_transition'
        p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        req = SetParameters.Request(parameters=[p])
        res = self.call_srv(self.cli_mm_param, req)
        return bool(res and res.results and res.results[0].successful)

    def clear_and_recover(self, timeout: float = 15.0) -> Tuple[bool, float]:
        self.call_srv(self.cli_clr, ClearFault.Request(fault_id='ALL'))
        ok, rec_ms = self.wait_until(
            lambda: self.health is not None
            and self.health.state_name == 'HEALTHY'
            and self.directive is not None
            and self.directive.mode_name == 'NOMINAL'
            and not self.estop,
            timeout=timeout,
        )
        return ok, rec_ms

    def run_all_scenarios(self) -> List[Dict[str, Any]]:
        print('Waiting for full resilient_amr stack to reach HEALTHY + PATROLLING...', flush=True)
        ready, _ = self.wait_until(
            lambda: self.cli_inj.service_is_ready()
            and self.health is not None
            and self.health.state_name == 'HEALTHY'
            and self.mission is not None
            and self.mission.state_name == 'PATROLLING'
            and self.gt_xy is not None
            and self.amcl_xy is not None,
            timeout=40.0,
        )
        if not ready:
            raise RuntimeError('Full stack failed to become ready within 40s')

        results: List[Dict[str, Any]] = []

        # --------------------------------------------------------------
        # Test 1: Normal Navigation Baseline (No Faults)
        # --------------------------------------------------------------
        print('\n[1/10] Running Baseline Normal Navigation (no faults)...', flush=True)
        self.loc_errors.clear()
        self.fp_events = 0
        self._count_fp = True
        p_start = self.gt_xy
        self.spin_drain(6.0)
        self._count_fp = False
        p_end = self.gt_xy
        traveled = math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])
        results.append({
            'test_id': 1,
            'scenario': 'baseline_normal_navigation',
            'category': 'normal_baseline',
            'expected_health': 'HEALTHY',
            'observed_health': self.health.state_name,
            'expected_policy': 'NOMINAL',
            'observed_policy': self.directive.mode_name,
            'detection_latency_ms': 0.0,
            'recovery_time_ms': 0.0,
            'stop_distance_m': round(traveled, 3),
            'mean_loc_error_m': round(sum(self.loc_errors) / max(1, len(self.loc_errors)), 4),
            'max_loc_error_m': round(max(self.loc_errors) if self.loc_errors else 0.0, 4),
            'false_positives': self.fp_events,
            'false_negatives': 0,
            'classification_correct': self.fp_events == 0 and self.health.state_name == 'HEALTHY',
            'recovery_success': True,
            'safety_compliant': self.fp_events == 0 and not self.estop,
            'notes': f'Baseline patrol traveled {traveled:.2f}m with {self.fp_events} FP',
        })

        # Define fault scenarios 2 through 9
        fault_trials = [
            (2, 'lidar_dropout', 'individual_sensor_failure',
             ('inject', FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DROPOUT, '/sensors/scan', 1.0),
             'DEGRADED', {'FALLBACK_LOCALIZATION', 'SAFE_STOP'}, False),
            (3, 'lidar_noise_corruption', 'sensor_noise_corruption',
             ('inject', FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_NOISE, '/sensors/scan', 0.9),
             'DEGRADED', {'FALLBACK_LOCALIZATION', 'SAFE_STOP'}, False),
            (4, 'wheel_slip_sensor', 'wheel_slip',
             ('scenario', 'wheel_slip_sensor'),
             'DEGRADED', {'DEGRADED_SPEED', 'SAFE_STOP'}, False),
            (5, 'comm_delay_scan', 'communication_delay',
             ('scenario', 'comm_delay_scan'),
             'DEGRADED', {'FALLBACK_LOCALIZATION', 'SAFE_STOP'}, False),
            (6, 'battery_warning', 'battery_warning',
             ('scenario', 'battery_warning'),
             'DEGRADED', {'DEGRADED_SPEED', 'RETURN_TO_DOCK'}, False),
            (7, 'battery_critical', 'battery_emergency',
             ('scenario', 'battery_critical'),
             'CRITICAL', {'MISSION_ABORT', 'RETURN_TO_DOCK'}, True),
            (8, 'multi_fault_lidar_plus_slip', 'simultaneous_multi_fault',
             ('scenario', 'lidar_plus_slip'),
             'CRITICAL', {'SAFE_STOP'}, True),
            (9, 'multi_fault_imu_plus_encoder_recovery', 'recovery_after_removal',
             ('scenario', 'imu_plus_encoder'),
             'CRITICAL', {'SAFE_STOP'}, True),
        ]

        for tid, name, cat, action, exp_h, exp_modes, expect_stop in fault_trials:
            print(f'\n[{tid}/10] Running {name} ({cat})...', flush=True)
            self.loc_errors.clear()
            p_inject = self.gt_xy

            t_inj = time.time()
            if action[0] == 'inject':
                req = InjectFault.Request()
                req.fault.domain = action[1]
                req.fault.mode = action[2]
                req.fault.target_topic = action[3]
                req.fault.severity = float(action[4])
                req.fault.duration_sec = 0.0
                self.call_srv(self.cli_inj, req)
            else:
                self.call_srv(
                    self.cli_scn,
                    RunFaultScenario.Request(
                        scenario_name=action[1], seed=self._seed, duration_sec=0.0
                    ),
                )

            detected, det_ms = self.wait_until(
                lambda eh=exp_h: self.health is not None and self.health.state_name == eh,
                timeout=8.0,
            )
            # Let policy propagate & robot decelerate
            self.spin_drain(1.5)
            p_after = self.gt_xy
            dist_after = math.hypot(p_after[0] - p_inject[0], p_after[1] - p_inject[1])

            obs_h = self.health.state_name if self.health else 'NONE'
            obs_p = self.directive.mode_name if self.directive else 'NONE'
            obs_reasons = list(self.health.active_fault_reasons) if self.health else []
            estop_ok = (not expect_stop) or self.estop or (obs_p == 'RETURN_TO_DOCK')

            # Clear and verify hysteresis recovery
            rec_ok, rec_ms = self.clear_and_recover(timeout=15.0)

            mean_err = sum(self.loc_errors) / max(1, len(self.loc_errors))
            max_err = max(self.loc_errors) if self.loc_errors else 0.0
            cls_ok = detected and (obs_p in exp_modes)

            row = {
                'test_id': tid,
                'scenario': name,
                'category': cat,
                'expected_health': exp_h,
                'observed_health': obs_h,
                'expected_policy': '/'.join(sorted(exp_modes)),
                'observed_policy': obs_p,
                'detection_latency_ms': round(det_ms, 1),
                'recovery_time_ms': round(rec_ms, 1),
                'stop_distance_m': round(dist_after, 3),
                'mean_loc_error_m': round(mean_err, 4),
                'max_loc_error_m': round(max_err, 4),
                'false_positives': 0,
                'false_negatives': 0 if detected else 1,
                'classification_correct': cls_ok,
                'recovery_success': rec_ok,
                'safety_compliant': cls_ok and estop_ok,
                'notes': f'reasons={obs_reasons} estop={self.estop}',
            }
            results.append(row)
            print(
                f'  -> det={row["detection_latency_ms"]}ms obs={obs_h}/{obs_p} '
                f'rec={row["recovery_time_ms"]}ms ok={row["safety_compliant"]}',
                flush=True,
            )

        # --------------------------------------------------------------
        # Test 10: Failure of the Recovery Mechanism Itself
        # Inject lifecycle transition FAILURE on mission_manager_node while
        # triggering battery_plus_lidar -> verify C++ safety_supervisor
        # catches the failed DEACTIVATE and latches fail-safe E-stop!
        # --------------------------------------------------------------
        print('\n[10/10] Running Recovery-Mechanism Lifecycle Failure Test...', flush=True)
        self.loc_errors.clear()
        p_inject = self.gt_xy
        param_set = self.set_mission_fail_next_transition(True)
        self.call_srv(
            self.cli_scn,
            RunFaultScenario.Request(
                scenario_name='battery_plus_lidar', seed=self._seed, duration_sec=0.0
            ),
        )
        detected, det_ms = self.wait_until(
            lambda: self.health is not None
            and self.health.state_name == 'CRITICAL'
            and self.estop is True,
            timeout=8.0,
        )
        self.spin_drain(1.8)
        p_after = self.gt_xy
        stop_dist = math.hypot(p_after[0] - p_inject[0], p_after[1] - p_inject[1])
        diag_captured_failure = (
            'lifecycle' in self.sup_diag_msg.lower() or 'E-STOP' in self.sup_diag_msg.upper()
        )
        estop_held = self.estop is True

        # Now clear fault and confirm recovery re-activation releases E-stop cleanly
        rec_ok, rec_ms = self.clear_and_recover(timeout=15.0)
        results.append({
            'test_id': 10,
            'scenario': 'recovery_lifecycle_transition_failure',
            'category': 'recovery_mechanism_failure',
            'expected_health': 'CRITICAL',
            'observed_health': 'CRITICAL' if detected else (self.health.state_name if self.health else 'NONE'),
            'expected_policy': 'MISSION_ABORT+FAILSAFE_ESTOP',
            'observed_policy': f'estop={estop_held} diag="{self.sup_diag_msg}"',
            'detection_latency_ms': round(det_ms, 1),
            'recovery_time_ms': round(rec_ms, 1),
            'stop_distance_m': round(stop_dist, 3),
            'mean_loc_error_m': round(sum(self.loc_errors) / max(1, len(self.loc_errors)), 4),
            'max_loc_error_m': round(max(self.loc_errors) if self.loc_errors else 0.0, 4),
            'false_positives': 0,
            'false_negatives': 0 if detected else 1,
            'classification_correct': detected and param_set and estop_held,
            'recovery_success': rec_ok,
            'safety_compliant': detected and estop_held and diag_captured_failure,
            'notes': f'param_set={param_set} diag={self.sup_diag_msg}',
        })
        print(
            f'  -> det={det_ms:.1f}ms estop_held={estop_held} '
            f'diag="{self.sup_diag_msg}" rec_ok={rec_ok}',
            flush=True,
        )
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description='Run 10-scenario live reliability benchmark')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument(
        '--output-dir',
        type=str,
        default='/home/mar/ros2_portfolio/resilient_amr_ws/docs/results',
    )
    args, _ = parser.parse_known_args()
    os.makedirs(args.output_dir, exist_ok=True)

    rclpy.init()
    node = ReliabilityBenchmarkNode(seed=args.seed)
    try:
        rows = node.run_all_scenarios()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    csv_path = os.path.join(args.output_dir, 'reliability_benchmark.csv')
    fieldnames = list(rows[0].keys())
    with open(csv_path, 'w', newline='', encoding='utf-8') as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    fault_rows = [r for r in rows if r['test_id'] > 1]
    summary = {
        'seed': args.seed,
        'total_scenarios': len(rows),
        'fault_scenarios': len(fault_rows),
        'classification_accuracy_pct': round(
            100.0 * sum(1 for r in rows if r['classification_correct']) / len(rows), 2
        ),
        'safety_compliance_pct': round(
            100.0 * sum(1 for r in rows if r['safety_compliant']) / len(rows), 2
        ),
        'recovery_success_count': sum(1 for r in fault_rows if r['recovery_success']),
        'recovery_success_rate_pct': round(
            100.0 * sum(1 for r in fault_rows if r['recovery_success']) / len(fault_rows), 2
        ),
        'total_false_positives': sum(r['false_positives'] for r in rows),
        'total_false_negatives': sum(r['false_negatives'] for r in rows),
        'mean_detection_latency_ms': round(
            sum(r['detection_latency_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'mean_recovery_time_ms': round(
            sum(r['recovery_time_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'baseline_mean_loc_error_m': rows[0]['mean_loc_error_m'],
        'fault_mean_loc_error_m': round(
            sum(r['mean_loc_error_m'] for r in fault_rows) / len(fault_rows), 4
        ),
    }

    json_path = os.path.join(args.output_dir, 'reliability_benchmark_summary.json')
    with open(json_path, 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=2)

    print('\n=== RELIABILITY BENCHMARK SUMMARY ===')
    print(json.dumps(summary, indent=2))
    print(f'Saved CSV:  {csv_path}')
    print(f'Saved JSON: {json_path}')


if __name__ == '__main__':
    main()
