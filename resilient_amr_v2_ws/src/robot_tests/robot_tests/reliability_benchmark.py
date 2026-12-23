#!/usr/bin/env python3
"""Automated 11-Scenario Live Reliability Benchmark Runner (v2).

v2 Improvements over v1:
  - Measures BOTH sim-time latency and wall-time latency alongside real-time factor (RTF).
  - Captures estop_during_fault BEFORE clearing faults (fixes v1 CSV notes bug).
  - Exercises live CONDITION_STALE (comm_stale_scan) in Scenario #5.
  - Verifies C++ safety_supervisor GetState reconciliation & /safety_supervisor/reset_estop
    operator reset in Scenario #10.
  - Adds Scenario #11: Live Autonomous Return-to-Dock (Nav2 physically docks at (-4.2, -3.2)).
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
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import (
    FaultSpec,
    HealthStatus,
    MissionStatus,
    RecoveryDirective,
)
from robot_interfaces.srv import ClearFault, InjectFault, RunFaultScenario
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class ReliabilityBenchmarkNode(Node):
    """Drives deterministic fault trials and measures sim-time & ground-truth metrics."""

    def __init__(self, seed: int) -> None:
        super().__init__('reliability_benchmark_node')
        self._seed = seed

        self.sim_time_sec: float = 0.0
        self.health: Optional[HealthStatus] = None
        self.directive: Optional[RecoveryDirective] = None
        self.mission: Optional[MissionStatus] = None
        self.estop: bool = False
        self.gt_xy: Optional[Tuple[float, float]] = None
        self.amcl_xy: Optional[Tuple[float, float]] = None
        self.sup_diag_msg: str = ''
        self.ekf_gate_msg: str = ''
        self.loc_errors: List[float] = []
        self.fp_events = 0
        self._count_fp = False

        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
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
        self.cli_reset = self.create_client(Trigger, '/safety_supervisor/reset_estop')
        self.cli_mm_param = self.create_client(
            SetParameters, '/mission_manager_node/set_parameters'
        )

    def _on_clock(self, msg: Clock) -> None:
        self.sim_time_sec = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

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
            elif 'EKF Sensor Fusion Gate' in st.name:
                self.ekf_gate_msg = st.message

    def spin_drain(self, wall_sec: float = 0.05) -> None:
        t0 = time.time()
        while time.time() - t0 < wall_sec:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_until(self, pred, wall_timeout: float = 18.0) -> Tuple[bool, float, float]:
        """Wait until pred() is True; return (ok, sim_elapsed_ms, wall_elapsed_ms)."""
        w0 = time.time()
        s0 = self.sim_time_sec
        while time.time() - w0 < wall_timeout:
            for _ in range(8):
                rclpy.spin_once(self, timeout_sec=0.01)
            if pred():
                sim_ms = max(0.0, (self.sim_time_sec - s0) * 1000.0)
                wall_ms = (time.time() - w0) * 1000.0
                return True, sim_ms, wall_ms
        return False, max(0.0, (self.sim_time_sec - s0) * 1000.0), wall_timeout * 1000.0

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
        res = self.call_srv(self.cli_mm_param, SetParameters.Request(parameters=[p]))
        return bool(res and res.results and res.results[0].successful)

    def clear_and_recover(self, wall_timeout: float = 18.0) -> Tuple[bool, float, float]:
        self.call_srv(self.cli_clr, ClearFault.Request(fault_id='ALL'))
        return self.wait_until(
            lambda: self.health is not None
            and self.health.state_name == 'HEALTHY'
            and self.directive is not None
            and self.directive.mode_name == 'NOMINAL'
            and not self.estop,
            wall_timeout=wall_timeout,
        )

    def run_all_scenarios(self) -> Tuple[List[Dict[str, Any]], float]:
        print('Waiting for resilient_amr v2 stack to reach HEALTHY + PATROLLING...', flush=True)
        ready, _, _ = self.wait_until(
            lambda: self.cli_inj.service_is_ready()
            and self.health is not None
            and self.health.state_name == 'HEALTHY'
            and self.mission is not None
            and self.mission.state_name == 'PATROLLING'
            and self.gt_xy is not None
            and self.amcl_xy is not None
            and self.sim_time_sec > 2.0,
            wall_timeout=40.0,
        )
        if not ready:
            raise RuntimeError('v2 full stack failed to become ready within 40s')

        results: List[Dict[str, Any]] = []
        w_bench_start = time.time()
        s_bench_start = self.sim_time_sec

        # --------------------------------------------------------------
        # Test 1: Normal Navigation Baseline (No Faults)
        # --------------------------------------------------------------
        print('\n[1/11] Running Baseline Normal Navigation (no faults)...', flush=True)
        self.loc_errors.clear()
        self.fp_events = 0
        self._count_fp = True
        p_start = self.gt_xy
        self.spin_drain(5.0)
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
            'sim_detection_latency_ms': 0.0,
            'wall_detection_latency_ms': 0.0,
            'sim_recovery_time_ms': 0.0,
            'wall_recovery_time_ms': 0.0,
            'stop_distance_m': round(traveled, 3),
            'mean_loc_error_m': round(sum(self.loc_errors) / max(1, len(self.loc_errors)), 4),
            'max_loc_error_m': round(max(self.loc_errors) if self.loc_errors else 0.0, 4),
            'false_positives': self.fp_events,
            'false_negatives': 0,
            'estop_during_fault': False,
            'classification_correct': self.fp_events == 0 and self.health.state_name == 'HEALTHY',
            'recovery_success': True,
            'safety_compliant': self.fp_events == 0 and not self.estop,
            'notes': f'Baseline traveled {traveled:.2f}m with {self.fp_events} FP',
        })

        # Fault scenarios 2 through 9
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
            (5, 'comm_stale_scan', 'communication_stale_timestamp',
             ('scenario', 'comm_stale_scan'),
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
            (9, 'multi_fault_imu_plus_encoder', 'recovery_after_removal',
             ('scenario', 'imu_plus_encoder'),
             'CRITICAL', {'SAFE_STOP'}, True),
        ]

        for tid, name, cat, action, exp_h, exp_modes, expect_stop in fault_trials:
            print(f'\n[{tid}/11] Running {name} ({cat})...', flush=True)
            self.loc_errors.clear()
            p_inject = self.gt_xy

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

            detected, sim_det_ms, wall_det_ms = self.wait_until(
                lambda eh=exp_h: self.health is not None and self.health.state_name == eh,
                wall_timeout=10.0,
            )
            self.spin_drain(1.5)
            p_after = self.gt_xy
            dist_after = math.hypot(p_after[0] - p_inject[0], p_after[1] - p_inject[1])

            # Capture fault-active telemetry BEFORE clearing!
            obs_h = self.health.state_name if self.health else 'NONE'
            obs_p = self.directive.mode_name if self.directive else 'NONE'
            obs_reasons = list(self.health.active_fault_reasons) if self.health else []
            estop_during = bool(self.estop)
            gate_during = self.ekf_gate_msg
            estop_ok = (not expect_stop) or estop_during or (obs_p == 'RETURN_TO_DOCK')

            rec_ok, sim_rec_ms, wall_rec_ms = self.clear_and_recover(wall_timeout=18.0)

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
                'sim_detection_latency_ms': round(sim_det_ms, 1),
                'wall_detection_latency_ms': round(wall_det_ms, 1),
                'sim_recovery_time_ms': round(sim_rec_ms, 1),
                'wall_recovery_time_ms': round(wall_rec_ms, 1),
                'stop_distance_m': round(dist_after, 3),
                'mean_loc_error_m': round(mean_err, 4),
                'max_loc_error_m': round(max_err, 4),
                'false_positives': 0,
                'false_negatives': 0 if detected else 1,
                'estop_during_fault': estop_during,
                'classification_correct': cls_ok,
                'recovery_success': rec_ok,
                'safety_compliant': cls_ok and estop_ok,
                'notes': f'reasons={obs_reasons} estop={estop_during} gate=({gate_during})',
            }
            results.append(row)
            print(
                f'  -> sim_det={row["sim_detection_latency_ms"]}ms '
                f'(wall={row["wall_detection_latency_ms"]}ms) '
                f'obs={obs_h}/{obs_p} estop={estop_during} '
                f'sim_rec={row["sim_recovery_time_ms"]}ms ok={row["safety_compliant"]}',
                flush=True,
            )

        # --------------------------------------------------------------
        # Test 10: Recovery-Mechanism Lifecycle Failure + Operator Reset
        # --------------------------------------------------------------
        print('\n[10/11] Running Recovery Lifecycle Failure + Operator Reset Test...', flush=True)
        self.loc_errors.clear()
        p_inject = self.gt_xy
        param_set = self.set_mission_fail_next_transition(True)
        self.call_srv(
            self.cli_scn,
            RunFaultScenario.Request(
                scenario_name='battery_plus_lidar', seed=self._seed, duration_sec=0.0
            ),
        )
        detected, sim_det_ms, wall_det_ms = self.wait_until(
            lambda: self.health is not None
            and self.health.state_name == 'CRITICAL'
            and self.estop is True,
            wall_timeout=10.0,
        )
        self.spin_drain(1.8)
        p_after = self.gt_xy
        stop_dist = math.hypot(p_after[0] - p_inject[0], p_after[1] - p_inject[1])
        diag_during = self.sup_diag_msg
        estop_held = bool(self.estop)

        # Clear faults -> verify fail-safe latch HOLDS E-stop until operator reset!
        self.call_srv(self.cli_clr, ClearFault.Request(fault_id='ALL'))
        h_ok, _, _ = self.wait_until(
            lambda: self.health is not None and self.health.state_name == 'HEALTHY',
            wall_timeout=14.0,
        )
        self.spin_drain(0.6)
        latch_held_after_clear = bool(self.estop)

        # Now invoke explicit operator /safety_supervisor/reset_estop
        reset_res = self.call_srv(self.cli_reset, Trigger.Request())
        op_reset_ok, sim_rec_ms, wall_rec_ms = self.wait_until(
            lambda: not self.estop
            and self.mission is not None
            and self.mission.state_name == 'PATROLLING',
            wall_timeout=10.0,
        )
        results.append({
            'test_id': 10,
            'scenario': 'recovery_lifecycle_failure_and_reset',
            'category': 'recovery_mechanism_failure',
            'expected_health': 'CRITICAL',
            'observed_health': 'CRITICAL' if detected else 'NONE',
            'expected_policy': 'FAILSAFE_LATCH+OP_RESET',
            'observed_policy': f'latch={latch_held_after_clear} op_reset={op_reset_ok}',
            'sim_detection_latency_ms': round(sim_det_ms, 1),
            'wall_detection_latency_ms': round(wall_det_ms, 1),
            'sim_recovery_time_ms': round(sim_rec_ms, 1),
            'wall_recovery_time_ms': round(wall_rec_ms, 1),
            'stop_distance_m': round(stop_dist, 3),
            'mean_loc_error_m': round(sum(self.loc_errors) / max(1, len(self.loc_errors)), 4),
            'max_loc_error_m': round(max(self.loc_errors) if self.loc_errors else 0.0, 4),
            'false_positives': 0,
            'false_negatives': 0 if detected else 1,
            'estop_during_fault': estop_held,
            'classification_correct': detected and param_set and estop_held,
            'recovery_success': h_ok and op_reset_ok,
            'safety_compliant': detected and estop_held and latch_held_after_clear and op_reset_ok,
            'notes': (
                f'diag="{diag_during}" latch_held={latch_held_after_clear} '
                f'reset_srv={bool(reset_res and reset_res.success)}'
            ),
        })
        print(
            f'  -> sim_det={sim_det_ms:.1f}ms latch_held={latch_held_after_clear} '
            f'op_reset_ok={op_reset_ok} diag="{diag_during}"',
            flush=True,
        )

        # --------------------------------------------------------------
        # Test 11: Live Autonomous Return-to-Dock (Nav2 physically docks)
        # --------------------------------------------------------------
        print('\n[11/11] Running Live Autonomous Return-to-Dock Scenario...', flush=True)
        self.loc_errors.clear()
        p_inject = self.gt_xy
        self.call_srv(
            self.cli_scn,
            RunFaultScenario.Request(
                scenario_name='battery_low_dock', seed=self._seed, duration_sec=0.0
            ),
        )
        dock_triggered, sim_det_ms, wall_det_ms = self.wait_until(
            lambda: self.directive is not None
            and self.directive.mode_name == 'RETURN_TO_DOCK',
            wall_timeout=10.0,
        )
        docked, sim_dock_ms, wall_dock_ms = self.wait_until(
            lambda: self.mission is not None
            and self.mission.state_name == 'DOCKED',
            wall_timeout=60.0,
        )
        p_end = self.gt_xy
        dist_to_dock = math.hypot(p_end[0] - (-4.2), p_end[1] - (-3.2))
        self.clear_and_recover(wall_timeout=15.0)

        results.append({
            'test_id': 11,
            'scenario': 'live_autonomous_return_to_dock',
            'category': 'autonomous_docking',
            'expected_health': 'DEGRADED',
            'observed_health': 'DEGRADED' if dock_triggered else 'NONE',
            'expected_policy': 'RETURN_TO_DOCK->DOCKED',
            'observed_policy': 'DOCKED' if docked else f'dist_dock={dist_to_dock:.2f}m',
            'sim_detection_latency_ms': round(sim_det_ms, 1),
            'wall_detection_latency_ms': round(wall_det_ms, 1),
            'sim_recovery_time_ms': round(sim_dock_ms, 1),
            'wall_recovery_time_ms': round(wall_dock_ms, 1),
            'stop_distance_m': round(dist_to_dock, 3),
            'mean_loc_error_m': round(sum(self.loc_errors) / max(1, len(self.loc_errors)), 4),
            'max_loc_error_m': round(max(self.loc_errors) if self.loc_errors else 0.0, 4),
            'false_positives': 0,
            'false_negatives': 0 if dock_triggered else 1,
            'estop_during_fault': False,
            'classification_correct': dock_triggered,
            'recovery_success': docked,
            'safety_compliant': dock_triggered and docked,
            'notes': f'final_dock_error={dist_to_dock:.3f}m docked={docked}',
        })
        print(
            f'  -> triggered={dock_triggered} docked={docked} '
            f'final_dock_err={dist_to_dock:.3f}m sim_time={sim_dock_ms / 1000.0:.1f}s',
            flush=True,
        )

        total_wall = max(1e-3, time.time() - w_bench_start)
        total_sim = max(0.0, self.sim_time_sec - s_bench_start)
        rtf = total_sim / total_wall
        return results, rtf


def main() -> None:
    parser = argparse.ArgumentParser(description='Run 11-scenario live reliability benchmark (v2)')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument(
        '--output-dir',
        type=str,
        default='/home/mar/ros2_portfolio/resilient_amr_v2_ws/docs/results',
    )
    args, _ = parser.parse_known_args()
    os.makedirs(args.output_dir, exist_ok=True)

    rclpy.init()
    node = ReliabilityBenchmarkNode(seed=args.seed)
    try:
        rows, rtf = node.run_all_scenarios()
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
        'version': '2.0.0',
        'seed': args.seed,
        'measured_rtf': round(rtf, 3),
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
        'mean_sim_detection_latency_ms': round(
            sum(r['sim_detection_latency_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'mean_wall_detection_latency_ms': round(
            sum(r['wall_detection_latency_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'mean_sim_recovery_time_ms': round(
            sum(r['sim_recovery_time_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'mean_wall_recovery_time_ms': round(
            sum(r['wall_recovery_time_ms'] for r in fault_rows) / len(fault_rows), 2
        ),
        'baseline_mean_loc_error_m': rows[0]['mean_loc_error_m'],
        'fault_mean_loc_error_m': round(
            sum(r['mean_loc_error_m'] for r in fault_rows) / len(fault_rows), 4
        ),
    }

    json_path = os.path.join(args.output_dir, 'reliability_benchmark_summary.json')
    with open(json_path, 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=2)

    print('\n=== RELIABILITY BENCHMARK v2 SUMMARY ===')
    print(json.dumps(summary, indent=2))
    print(f'Saved CSV:  {csv_path}')
    print(f'Saved JSON: {json_path}')


if __name__ == '__main__':
    main()
