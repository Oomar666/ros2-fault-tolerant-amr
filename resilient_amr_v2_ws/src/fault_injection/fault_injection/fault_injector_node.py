#!/usr/bin/env python3
"""Controlled ROS 2 Chaos Engineering & Fault Injection Node.

Isolates clean simulation telemetry (/raw/*) from the monitored sensor bus (/sensors/*):
  /raw/scan          -> /sensors/scan
  /raw/odom          -> /sensors/odom
  /raw/imu           -> /sensors/imu
  /raw/battery_state -> /sensors/battery_state

Never silently corrupts production data: every active fault, its affected topic,
severity, duration, and RNG seed is broadcast on /fault_injection/active_faults
and appended to a structured JSONL audit log.
"""

from collections import deque
import copy
import json
import math
import os
import random
from typing import Deque, Dict, List, Optional, Tuple

from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robot_interfaces.msg import ActiveFaults, FaultSpec
from robot_interfaces.srv import ClearFault, InjectFault, RunFaultScenario
from sensor_msgs.msg import BatteryState, Imu, LaserScan


DOMAIN_DEFAULT_TOPIC = {
    FaultSpec.DOMAIN_LIDAR: '/sensors/scan',
    FaultSpec.DOMAIN_ENCODER: '/sensors/odom',
    FaultSpec.DOMAIN_WHEEL_SLIP: '/sensors/odom',
    FaultSpec.DOMAIN_IMU: '/sensors/imu',
    FaultSpec.DOMAIN_BATTERY: '/sensors/battery_state',
    FaultSpec.DOMAIN_COMM: '/sensors/scan',
}

VALID_MODES_BY_DOMAIN = {
    FaultSpec.DOMAIN_LIDAR: {
        FaultSpec.MODE_DROPOUT,
        FaultSpec.MODE_DELAY,
        FaultSpec.MODE_INTERMITTENT,
        FaultSpec.MODE_NOISE,
        FaultSpec.MODE_STALE,
    },
    FaultSpec.DOMAIN_ENCODER: {
        FaultSpec.MODE_NOISE,
        FaultSpec.MODE_SPIKE,
        FaultSpec.MODE_FROZEN,
        FaultSpec.MODE_INCONSISTENT,
        FaultSpec.MODE_DROPOUT,
    },
    FaultSpec.DOMAIN_WHEEL_SLIP: {
        FaultSpec.MODE_SLIP,
    },
    FaultSpec.DOMAIN_IMU: {
        FaultSpec.MODE_STALE,
        FaultSpec.MODE_NOISE,
        FaultSpec.MODE_FROZEN,
        FaultSpec.MODE_SPIKE,
        FaultSpec.MODE_DROPOUT,
    },
    FaultSpec.DOMAIN_BATTERY: {
        FaultSpec.MODE_GRADUAL_DRAIN,
        FaultSpec.MODE_VOLTAGE_DROP,
        FaultSpec.MODE_CRITICAL_BATTERY,
    },
    FaultSpec.DOMAIN_COMM: {
        FaultSpec.MODE_DELAY,
        FaultSpec.MODE_PACKET_LOSS,
        FaultSpec.MODE_DROPOUT,
        FaultSpec.MODE_STALE,
    },
}

PRESET_SCENARIOS: Dict[str, List[Tuple[str, str, str, float, str]]] = {
    'lidar_dropout': [
        (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DROPOUT, '/sensors/scan', 1.0,
         'Complete 2D LiDAR blackout'),
    ],
    'lidar_plus_slip': [
        (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DROPOUT, '/sensors/scan', 1.0,
         'LiDAR blackout combined with wheel slip'),
        (FaultSpec.DOMAIN_WHEEL_SLIP, FaultSpec.MODE_SLIP, '/sensors/odom', 0.85,
         'Simulated wheel traction loss discrepancy'),
    ],
    'imu_plus_encoder': [
        (FaultSpec.DOMAIN_IMU, FaultSpec.MODE_SPIKE, '/sensors/imu', 0.9,
         'Unrealistic IMU angular velocity spikes'),
        (FaultSpec.DOMAIN_ENCODER, FaultSpec.MODE_NOISE, '/sensors/odom', 0.85,
         'High wheel encoder measurement noise'),
    ],
    'battery_plus_lidar': [
        (FaultSpec.DOMAIN_BATTERY, FaultSpec.MODE_CRITICAL_BATTERY, '/sensors/battery_state', 0.9,
         'Critical battery voltage collapse'),
        (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DROPOUT, '/sensors/scan', 1.0,
         'Simultaneous LiDAR dropout preventing safe autonomous docking'),
    ],
    'battery_warning': [
        (FaultSpec.DOMAIN_BATTERY, FaultSpec.MODE_VOLTAGE_DROP, '/sensors/battery_state', 0.35,
         'Low-battery warning voltage drop (~20.7V)'),
    ],
    'battery_low_dock': [
        (FaultSpec.DOMAIN_BATTERY, FaultSpec.MODE_VOLTAGE_DROP, '/sensors/battery_state', 0.72,
         'Low-battery return-to-dock trigger (~19.7V / ~23% SoC)'),
    ],
    'battery_critical': [
        (FaultSpec.DOMAIN_BATTERY, FaultSpec.MODE_CRITICAL_BATTERY, '/sensors/battery_state', 0.9,
         'Critical battery emergency (~18.5V)'),
    ],
    'comm_delay_scan': [
        (FaultSpec.DOMAIN_COMM, FaultSpec.MODE_DELAY, '/sensors/scan', 0.8,
         'Communication delay causing LiDAR message buffering timeout'),
    ],
    'comm_stale_scan': [
        (FaultSpec.DOMAIN_COMM, FaultSpec.MODE_STALE, '/sensors/scan', 0.5,
         'Communication timestamp lag causing stale LiDAR headers'),
    ],
    'wheel_slip_sensor': [
        (FaultSpec.DOMAIN_WHEEL_SLIP, FaultSpec.MODE_SLIP, '/sensors/odom', 0.85,
         'Sensor-data wheel slip discrepancy (distinct from Gazebo low-friction physics)'),
    ],
}


def _time_to_sec(t: TimeMsg) -> float:
    return float(t.sec) + float(t.nanosec) * 1e-9


def _sec_to_time(sec: float) -> TimeMsg:
    sec = max(0.0, sec)
    whole = int(math.floor(sec))
    nsec = int(round((sec - whole) * 1e9))
    if nsec >= 1_000_000_000:
        whole += 1
        nsec -= 1_000_000_000
    return TimeMsg(sec=whole, nanosec=nsec)


class FaultInjectorNode(Node):
    """Proxies /raw/* to /sensors/* and applies composable, auditable faults."""

    def __init__(self) -> None:
        super().__init__('fault_injector_node')

        self.declare_parameter('default_seed', 42)
        self.declare_parameter(
            'audit_log_path',
            os.path.expanduser('~/.ros/resilient_amr_fault_audit.jsonl'),
        )

        self._seed = int(self.get_parameter('default_seed').value)
        self._rng = random.Random(self._seed)
        self._audit_log_path = str(self.get_parameter('audit_log_path').value)
        os.makedirs(os.path.dirname(self._audit_log_path), exist_ok=True)

        self._fault_counter = 0
        self._active_faults: Dict[str, FaultSpec] = {}
        self._scenario_name = 'none'

        # State buffers for frozen / delay / gradual drain faults
        self._frozen_odom: Optional[Odometry] = None
        self._frozen_imu: Optional[Imu] = None
        self._drain_start_soc: Optional[float] = None
        self._drain_start_sim_sec: Optional[float] = None
        self._delay_queues: Dict[str, Deque[Tuple[float, object]]] = {
            '/sensors/scan': deque(maxlen=100),
            '/sensors/odom': deque(maxlen=150),
            '/sensors/imu': deque(maxlen=250),
            '/sensors/battery_state': deque(maxlen=50),
        }

        # Reliable output QoS matches both Reliable (EKF) and Best-Effort (AMCL/Costmap) subs
        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._pub_scan = self.create_publisher(LaserScan, '/sensors/scan', reliable_qos)
        self._pub_odom = self.create_publisher(Odometry, '/sensors/odom', reliable_qos)
        self._pub_imu = self.create_publisher(Imu, '/sensors/imu', reliable_qos)
        self._pub_bat = self.create_publisher(BatteryState, '/sensors/battery_state', reliable_qos)
        self._pub_active = self.create_publisher(
            ActiveFaults, '/fault_injection/active_faults', reliable_qos
        )

        # Subscribe to isolated /raw/* streams
        self.create_subscription(LaserScan, '/raw/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/raw/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, '/raw/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            BatteryState, '/raw/battery_state', self._on_battery, qos_profile_sensor_data
        )

        # Control services
        self.create_service(InjectFault, '/fault_injector/inject', self._srv_inject)
        self.create_service(ClearFault, '/fault_injector/clear', self._srv_clear)
        self.create_service(RunFaultScenario, '/fault_injector/run_scenario', self._srv_scenario)

        # 20 Hz maintenance timer for fault expiry + delay queue flushing
        self.create_timer(0.05, self._maintenance_tick)
        # 2 Hz transparent status broadcast
        self.create_timer(0.5, self._publish_active_faults)

        self.get_logger().info(
            f'FaultInjectorNode ready (seed={self._seed}, audit_log={self._audit_log_path})'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _audit(self, event: str, payload: dict) -> None:
        record = {'sim_time': round(self._now_sec(), 4), 'event': event, **payload}
        try:
            with open(self._audit_log_path, 'a', encoding='utf-8') as fh:
                fh.write(json.dumps(record) + '\n')
        except OSError as exc:
            self.get_logger().warn(f'Failed writing fault audit log: {exc}')

    def _faults_for(self, topic: str, domains: Tuple[str, ...]) -> List[FaultSpec]:
        matches = []
        for f in self._active_faults.values():
            if f.domain in domains and (f.target_topic in (topic, 'ALL', '')):
                matches.append(f)
        return matches

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _validate_and_add(self, spec: FaultSpec) -> Tuple[bool, str, str]:
        domain = spec.domain.strip().lower()
        mode = spec.mode.strip().lower()
        if domain not in VALID_MODES_BY_DOMAIN:
            return False, '', f'Unsupported domain "{domain}"'
        if mode not in VALID_MODES_BY_DOMAIN[domain]:
            return False, '', f'Unsupported mode "{mode}" for domain "{domain}"'

        fault = FaultSpec()
        self._fault_counter += 1
        fault.fault_id = spec.fault_id.strip() or f'{domain}_{mode}_{self._fault_counter}'
        fault.domain = domain
        fault.mode = mode
        fault.target_topic = spec.target_topic.strip() or DOMAIN_DEFAULT_TOPIC[domain]
        fault.severity = float(max(0.0, min(1.0, spec.severity if spec.severity > 0.0 else 0.8)))
        fault.duration_sec = float(max(0.0, spec.duration_sec))
        fault.start_time = self.get_clock().now().to_msg()
        fault.description = (
            spec.description.strip()
            or f'Injected {domain}:{mode} (sev={fault.severity:.2f}) on {fault.target_topic}'
        )

        # Reset stateful latches when injecting fresh frozen/drain faults
        if domain == FaultSpec.DOMAIN_ENCODER and mode == FaultSpec.MODE_FROZEN:
            self._frozen_odom = None
        if domain == FaultSpec.DOMAIN_IMU and mode == FaultSpec.MODE_FROZEN:
            self._frozen_imu = None
        if domain == FaultSpec.DOMAIN_BATTERY and mode == FaultSpec.MODE_GRADUAL_DRAIN:
            self._drain_start_soc = None
            self._drain_start_sim_sec = None

        self._active_faults[fault.fault_id] = fault
        self._audit('INJECT', {
            'fault_id': fault.fault_id,
            'domain': fault.domain,
            'mode': fault.mode,
            'target_topic': fault.target_topic,
            'severity': fault.severity,
            'duration_sec': fault.duration_sec,
            'description': fault.description,
        })
        self.get_logger().warn(
            f'INJECTED [{fault.fault_id}] {fault.domain}:{fault.mode} '
            f'topic={fault.target_topic} sev={fault.severity:.2f} dur={fault.duration_sec:.1f}s'
        )
        self._publish_active_faults()
        return True, fault.fault_id, f'Fault {fault.fault_id} active on {fault.target_topic}'

    def _srv_inject(self, req: InjectFault.Request, res: InjectFault.Response):
        ok, fid, msg = self._validate_and_add(req.fault)
        res.success = ok
        res.assigned_fault_id = fid
        res.message = msg
        return res

    def _srv_clear(self, req: ClearFault.Request, res: ClearFault.Response):
        key = req.fault_id.strip()
        if not key or key.upper() == 'ALL':
            cleared = list(self._active_faults.keys())
            self._active_faults.clear()
            self._scenario_name = 'none'
        elif key in self._active_faults:
            cleared = [key]
            del self._active_faults[key]
        else:
            # Allow clearing all faults belonging to a domain name
            cleared = [fid for fid, f in self._active_faults.items() if f.domain == key.lower()]
            for fid in cleared:
                del self._active_faults[fid]

        if not self._active_faults:
            self._frozen_odom = None
            self._frozen_imu = None
            self._drain_start_soc = None
            self._drain_start_sim_sec = None
            for q in self._delay_queues.values():
                q.clear()

        if cleared:
            self._audit('CLEAR', {'cleared_ids': cleared})
            self.get_logger().info(f'CLEARED faults: {cleared}')
        self._publish_active_faults()
        res.success = len(cleared) > 0 or key.upper() == 'ALL'
        res.cleared_count = len(cleared)
        res.message = f'Cleared {len(cleared)} fault(s)'
        return res

    def _srv_scenario(self, req: RunFaultScenario.Request, res: RunFaultScenario.Response):
        seed = int(req.seed) if req.seed != 0 else random.randint(1, 999999)
        self._seed = seed
        self._rng = random.Random(seed)

        name = req.scenario_name.strip().lower()
        dur = float(max(0.0, req.duration_sec))
        injected: List[FaultSpec] = []

        if name in PRESET_SCENARIOS:
            self._scenario_name = name
            for domain, mode, topic, sev, desc in PRESET_SCENARIOS[name]:
                spec = FaultSpec()
                spec.domain = domain
                spec.mode = mode
                spec.target_topic = topic
                spec.severity = sev
                spec.duration_sec = dur
                spec.description = desc
                ok, fid, _ = self._validate_and_add(spec)
                if ok:
                    injected.append(self._active_faults[fid])
        elif name == 'random':
            self._scenario_name = f'random_seed_{seed}'
            count = max(1, min(4, int(req.num_faults) if req.num_faults > 0 else 1))
            pool = [
                (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DROPOUT, '/sensors/scan'),
                (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_NOISE, '/sensors/scan'),
                (FaultSpec.DOMAIN_LIDAR, FaultSpec.MODE_DELAY, '/sensors/scan'),
                (FaultSpec.DOMAIN_ENCODER, FaultSpec.MODE_NOISE, '/sensors/odom'),
                (FaultSpec.DOMAIN_ENCODER, FaultSpec.MODE_FROZEN, '/sensors/odom'),
                (FaultSpec.DOMAIN_WHEEL_SLIP, FaultSpec.MODE_SLIP, '/sensors/odom'),
                (FaultSpec.DOMAIN_IMU, FaultSpec.MODE_SPIKE, '/sensors/imu'),
                (FaultSpec.DOMAIN_IMU, FaultSpec.MODE_STALE, '/sensors/imu'),
                (FaultSpec.DOMAIN_IMU, FaultSpec.MODE_FROZEN, '/sensors/imu'),
                (FaultSpec.DOMAIN_BATTERY, FaultSpec.MODE_VOLTAGE_DROP, '/sensors/battery_state'),
                (
                    FaultSpec.DOMAIN_BATTERY,
                    FaultSpec.MODE_CRITICAL_BATTERY,
                    '/sensors/battery_state',
                ),
                (FaultSpec.DOMAIN_COMM, FaultSpec.MODE_STALE, '/sensors/scan'),
            ]
            chosen = self._rng.sample(pool, k=min(count, len(pool)))
            for domain, mode, topic in chosen:
                spec = FaultSpec()
                spec.domain = domain
                spec.mode = mode
                spec.target_topic = topic
                spec.severity = round(self._rng.uniform(0.6, 1.0), 2)
                spec.duration_sec = dur
                spec.description = f'Random scenario (seed={seed}) {domain}:{mode}'
                ok, fid, _ = self._validate_and_add(spec)
                if ok:
                    injected.append(self._active_faults[fid])
        else:
            res.success = False
            res.used_seed = seed
            res.message = (
                f'Unknown scenario "{name}". Valid presets: '
                f'{sorted(PRESET_SCENARIOS.keys())} or "random".'
            )
            return res

        self._audit('SCENARIO', {
            'scenario_name': self._scenario_name,
            'seed': seed,
            'fault_ids': [f.fault_id for f in injected],
        })
        res.success = True
        res.used_seed = seed
        res.injected_faults = injected
        res.message = f'Activated scenario "{self._scenario_name}" with {len(injected)} fault(s)'
        return res

    # ------------------------------------------------------------------
    # Maintenance: expiry & delay queue dispatch
    # ------------------------------------------------------------------
    def _maintenance_tick(self) -> None:
        now_s = self._now_sec()
        if now_s <= 0.0:
            return

        # 1. Expire timed faults
        expired = []
        for fid, f in self._active_faults.items():
            if f.duration_sec > 0.0:
                elapsed = now_s - _time_to_sec(f.start_time)
                if elapsed >= f.duration_sec:
                    expired.append(fid)
        for fid in expired:
            del self._active_faults[fid]
            self._audit('EXPIRE', {'fault_id': fid})
            self.get_logger().info(f'EXPIRED fault [{fid}]')
        if expired:
            if not self._active_faults:
                self._scenario_name = 'none'
            self._publish_active_faults()

        # 2. Flush due delayed messages
        pubs = {
            '/sensors/scan': self._pub_scan,
            '/sensors/odom': self._pub_odom,
            '/sensors/imu': self._pub_imu,
            '/sensors/battery_state': self._pub_bat,
        }
        for topic, queue in self._delay_queues.items():
            while queue and queue[0][0] <= now_s:
                _, delayed_msg = queue.popleft()
                pubs[topic].publish(delayed_msg)

    def _publish_active_faults(self) -> None:
        msg = ActiveFaults()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.injection_active = len(self._active_faults) > 0
        msg.active_count = len(self._active_faults)
        msg.random_seed = self._seed
        msg.scenario_name = self._scenario_name
        msg.faults = list(self._active_faults.values())
        self._pub_active.publish(msg)

    # ------------------------------------------------------------------
    # Common communication-layer transform
    # ------------------------------------------------------------------
    def _apply_comm_and_publish(self, topic: str, msg, faults: List[FaultSpec], pub) -> None:
        delay_sec = 0.0
        for f in faults:
            if f.mode == FaultSpec.MODE_DROPOUT:
                return
            if f.mode in (FaultSpec.MODE_INTERMITTENT, FaultSpec.MODE_PACKET_LOSS):
                drop_prob = 0.35 + 0.55 * f.severity
                if self._rng.random() < drop_prob:
                    return
            if f.mode == FaultSpec.MODE_STALE:
                stale_offset = 1.5 + 3.0 * f.severity
                orig = _time_to_sec(msg.header.stamp)
                msg.header.stamp = _sec_to_time(orig - stale_offset)
            if f.mode == FaultSpec.MODE_DELAY:
                delay_sec = max(delay_sec, 0.8 + 2.5 * f.severity)

        if delay_sec > 0.0:
            self._delay_queues[topic].append((self._now_sec() + delay_sec, msg))
            return
        pub.publish(msg)

    # ------------------------------------------------------------------
    # Sensor callbacks (/raw/* -> /sensors/*)
    # ------------------------------------------------------------------
    def _on_scan(self, raw: LaserScan) -> None:
        faults = self._faults_for('/sensors/scan', (FaultSpec.DOMAIN_LIDAR, FaultSpec.DOMAIN_COMM))
        if not faults:
            self._pub_scan.publish(raw)
            return

        msg = copy.deepcopy(raw)
        for f in faults:
            if f.domain == FaultSpec.DOMAIN_LIDAR and f.mode == FaultSpec.MODE_NOISE:
                std = 0.08 + 0.70 * f.severity
                corrupt_prob = 0.25 * f.severity if f.severity >= 0.5 else 0.0
                new_ranges = []
                for r in msg.ranges:
                    if corrupt_prob > 0.0 and self._rng.random() < corrupt_prob:
                        new_ranges.append(float('nan'))
                    elif math.isfinite(r):
                        noisy = r + self._rng.gauss(0.0, std)
                        new_ranges.append(max(msg.range_min, min(msg.range_max, noisy)))
                    else:
                        new_ranges.append(r)
                msg.ranges = new_ranges

        self._apply_comm_and_publish('/sensors/scan', msg, faults, self._pub_scan)

    def _on_odom(self, raw: Odometry) -> None:
        faults = self._faults_for(
            '/sensors/odom',
            (FaultSpec.DOMAIN_ENCODER, FaultSpec.DOMAIN_WHEEL_SLIP, FaultSpec.DOMAIN_COMM),
        )
        if not faults:
            self._pub_odom.publish(raw)
            return

        msg = copy.deepcopy(raw)
        for f in faults:
            if f.domain == FaultSpec.DOMAIN_ENCODER:
                if f.mode == FaultSpec.MODE_FROZEN:
                    if self._frozen_odom is None:
                        self._frozen_odom = copy.deepcopy(raw)
                    stamp = msg.header.stamp
                    msg = copy.deepcopy(self._frozen_odom)
                    msg.header.stamp = stamp
                elif f.mode == FaultSpec.MODE_NOISE:
                    std_v = 0.15 + 0.65 * f.severity
                    std_w = 0.25 + 1.00 * f.severity
                    msg.twist.twist.linear.x += self._rng.gauss(0.0, std_v)
                    msg.twist.twist.angular.z += self._rng.gauss(0.0, std_w)
                    msg.twist.covariance[0] = 0.25 + 1.5 * f.severity
                    msg.twist.covariance[35] = 0.35 + 2.0 * f.severity
                elif f.mode == FaultSpec.MODE_SPIKE:
                    if self._rng.random() < 0.35:
                        sign = 1.0 if self._rng.random() < 0.5 else -1.0
                        msg.twist.twist.linear.x += sign * (2.2 + 2.5 * f.severity)
                        msg.twist.twist.angular.z += sign * (3.0 + 3.0 * f.severity)
                elif f.mode == FaultSpec.MODE_INCONSISTENT:
                    msg.twist.twist.linear.x *= 1.0 + 0.7 * f.severity
                    msg.twist.twist.angular.z += 0.95 * f.severity
            elif f.domain == FaultSpec.DOMAIN_WHEEL_SLIP and f.mode == FaultSpec.MODE_SLIP:
                # Sensor-data slip: wheel encoders report excess velocity & yaw bias vs IMU
                msg.twist.twist.linear.x = (
                    msg.twist.twist.linear.x * (1.0 + 0.9 * f.severity) + 0.25 * f.severity
                )
                msg.twist.twist.angular.z += 0.85 * f.severity
                msg.twist.covariance[0] = 0.30 + 1.2 * f.severity
                msg.twist.covariance[35] = 0.45 + 1.8 * f.severity

        self._apply_comm_and_publish('/sensors/odom', msg, faults, self._pub_odom)

    def _on_imu(self, raw: Imu) -> None:
        faults = self._faults_for('/sensors/imu', (FaultSpec.DOMAIN_IMU, FaultSpec.DOMAIN_COMM))
        if not faults:
            self._pub_imu.publish(raw)
            return

        msg = copy.deepcopy(raw)
        for f in faults:
            if f.domain == FaultSpec.DOMAIN_IMU:
                if f.mode == FaultSpec.MODE_FROZEN:
                    if self._frozen_imu is None:
                        self._frozen_imu = copy.deepcopy(raw)
                    stamp = msg.header.stamp
                    msg = copy.deepcopy(self._frozen_imu)
                    msg.header.stamp = stamp
                elif f.mode == FaultSpec.MODE_NOISE:
                    std_w = 0.30 + 1.80 * f.severity
                    std_a = 1.50 + 6.00 * f.severity
                    msg.angular_velocity.x += self._rng.gauss(0.0, std_w)
                    msg.angular_velocity.y += self._rng.gauss(0.0, std_w)
                    msg.angular_velocity.z += self._rng.gauss(0.0, std_w)
                    msg.linear_acceleration.x += self._rng.gauss(0.0, std_a)
                    msg.linear_acceleration.y += self._rng.gauss(0.0, std_a)
                    msg.linear_acceleration.z += self._rng.gauss(0.0, std_a)
                    msg.angular_velocity_covariance[8] = 0.5 + 3.0 * f.severity
                elif f.mode == FaultSpec.MODE_SPIKE:
                    if self._rng.random() < 0.45:
                        sign = 1.0 if self._rng.random() < 0.5 else -1.0
                        msg.angular_velocity.z += sign * (4.0 + 7.0 * f.severity)

        self._apply_comm_and_publish('/sensors/imu', msg, faults, self._pub_imu)

    def _on_battery(self, raw: BatteryState) -> None:
        faults = self._faults_for(
            '/sensors/battery_state', (FaultSpec.DOMAIN_BATTERY, FaultSpec.DOMAIN_COMM)
        )
        if not faults:
            self._pub_bat.publish(raw)
            return

        msg = copy.deepcopy(raw)
        full_v, empty_v = 25.2, 18.0
        for f in faults:
            if f.domain == FaultSpec.DOMAIN_BATTERY:
                if f.mode == FaultSpec.MODE_GRADUAL_DRAIN:
                    now_s = self._now_sec()
                    if self._drain_start_soc is None:
                        self._drain_start_soc = float(raw.percentage)
                        self._drain_start_sim_sec = now_s
                    elapsed = max(0.0, now_s - (self._drain_start_sim_sec or now_s))
                    drain_rate = 0.02 + 0.05 * f.severity  # SoC fraction / sec
                    soc = max(0.03, self._drain_start_soc - drain_rate * elapsed)
                    msg.percentage = float(soc)
                    msg.voltage = float(empty_v + (full_v - empty_v) * soc)
                elif f.mode == FaultSpec.MODE_VOLTAGE_DROP:
                    drop = 3.2 + 2.6 * f.severity
                    msg.voltage = float(max(17.5, msg.voltage - drop))
                    msg.percentage = float(
                        max(0.0, min(1.0, (msg.voltage - empty_v) / (full_v - empty_v)))
                    )
                elif f.mode == FaultSpec.MODE_CRITICAL_BATTERY:
                    msg.voltage = float(18.8 - 0.6 * f.severity)
                    msg.percentage = float(
                        max(0.02, (msg.voltage - empty_v) / (full_v - empty_v))
                    )
                    msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD

        self._apply_comm_and_publish('/sensors/battery_state', msg, faults, self._pub_bat)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FaultInjectorNode()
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
