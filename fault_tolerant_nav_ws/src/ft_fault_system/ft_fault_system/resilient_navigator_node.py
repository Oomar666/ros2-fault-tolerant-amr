"""Resilient Waypoint Patrol & Safe-Docking Navigator Node."""

import json
import math
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

from ft_fault_system.fault_logic import (
    DEGRADED_IMU_FALLBACK,
    EMERGENCY_DOCK,
    NOMINAL,
)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class ResilientNavigatorNode(Node):
    """Drives waypoint patrol in NOMINAL, 50% IMU-fallback in DEGRADED, and safe return in EMERGENCY_DOCK."""

    # Static obstacle centers (x, y, safe_radius) for IMU-assisted dead-reckoning fallback
    KNOWN_PILLARS: List[Tuple[float, float, float]] = [
        (3.0, 1.5, 0.85),
        (3.0, -1.5, 0.85),
        (5.8, 0.0, 0.92),
        (1.2, -2.8, 0.95),
        (5.8, 2.9, 0.95),
    ]

    def __init__(self):
        super().__init__('resilient_navigator_node')

        self.declare_parameter('nominal_max_speed', 0.50)
        self.declare_parameter('degraded_speed_scale', 0.50)
        self.declare_parameter('dock_return_speed', 0.40)

        self.nominal_max_speed = float(self.get_parameter('nominal_max_speed').value)
        self.degraded_max_speed = self.nominal_max_speed * float(
            self.get_parameter('degraded_speed_scale').value
        )
        self.dock_return_speed = float(self.get_parameter('dock_return_speed').value)

        # Patrol loop inside warehouse_corridor.world
        self.patrol_waypoints: List[Tuple[float, float]] = [
            (2.0, 0.0),
            (4.4, 1.6),
            (7.1, 1.4),
            (7.1, -1.4),
            (4.4, -1.6),
            (2.0, -0.5),
        ]
        self.dock_pose: Tuple[float, float] = (0.0, 0.0)
        self.wp_idx: int = 0

        # State estimates
        self.health_state: str = NOMINAL
        self.odom_x: float = 0.0
        self.odom_y: float = 0.0
        self.odom_yaw: float = 0.0
        self.imu_yaw: float = 0.0
        self.imu_ready: bool = False
        self.odom_ready: bool = False

        # Dead-reckoning fallback state (updated from commanded v + IMU yaw)
        self.dr_x: float = 0.0
        self.dr_y: float = 0.0
        self.dr_yaw: float = 0.0
        self._last_cmd_v: float = 0.0
        self._last_ctrl_time: float = 0.0

        # LiDAR sector minima
        self.front_min_range: float = 10.0
        self.left_min_range: float = 10.0
        self.right_min_range: float = 10.0
        self._last_scan_rx: float = 0.0

        self.docked: bool = False
        self.current_speed_limit: float = self.nominal_max_speed
        self._path_history: List[PoseStamped] = []

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/nav/path', 10)
        self.status_pub = self.create_publisher(String, '/nav/status', 10)

        # Subscribers
        self.create_subscription(String, '/health/state', self._health_cb, 10)
        self.create_subscription(Odometry, '/odom_filtered', self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

        self.create_timer(0.05, self._control_loop)
        self.create_timer(0.5, self._publish_path)
        self.get_logger().info('ResilientNavigatorNode started')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _health_cb(self, msg: String) -> None:
        prev = self.health_state
        self.health_state = msg.data
        if prev != self.health_state:
            self.get_logger().info(f'Navigator mode switched: {prev} -> {self.health_state}')
            if self.health_state != EMERGENCY_DOCK:
                self.docked = False

    def _odom_cb(self, msg: Odometry) -> None:
        self.odom_x = float(msg.pose.pose.position.x)
        self.odom_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.odom_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.odom_ready = True

        # Keep dead-reckoning anchor synchronized while in NOMINAL mode
        if self.health_state == NOMINAL:
            self.dr_x = self.odom_x
            self.dr_y = self.odom_y
            self.dr_yaw = self.imu_yaw if self.imu_ready else self.odom_yaw

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.imu_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.imu_ready = True

    def _scan_cb(self, msg: LaserScan) -> None:
        self._last_scan_rx = self._now_sec()
        n = len(msg.ranges)
        if n == 0:
            return

        front = []
        left = []
        right = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = normalize_angle(msg.angle_min + i * msg.angle_increment)
            if -0.55 <= angle <= 0.55:
                front.append(r)
            elif 0.55 < angle <= 1.55:
                left.append(r)
            elif -1.55 <= angle < -0.55:
                right.append(r)

        self.front_min_range = min(front) if front else 10.0
        self.left_min_range = min(left) if left else 10.0
        self.right_min_range = min(right) if right else 10.0

    def _repulsive_heading_offset(self, x: float, y: float, yaw: float) -> float:
        """Compute smooth obstacle-avoidance steering offset using known pillars + corridor bounds."""
        fx, fy = 0.0, 0.0
        for ox, oy, safe_r in self.KNOWN_PILLARS:
            dx = x - ox
            dy = y - oy
            dist = math.hypot(dx, dy)
            if 0.01 < dist < safe_r + 0.55:
                strength = ((safe_r + 0.55 - dist) / 0.55) ** 2
                fx += (dx / dist) * strength
                fy += (dy / dist) * strength

        # Corridor wall margins (X in [-2.3, 8.3], Y in [-3.3, 3.3])
        if x < -2.0:
            fx += (-2.0 - x) * 2.5
        elif x > 8.1:
            fx -= (x - 8.1) * 2.5
        if y < -3.1:
            fy += (-3.1 - y) * 2.5
        elif y > 3.1:
            fy -= (y - 3.1) * 2.5

        if abs(fx) < 1e-4 and abs(fy) < 1e-4:
            return 0.0

        rep_angle = math.atan2(fy, fx)
        return 0.85 * normalize_angle(rep_angle - yaw)

    def _control_loop(self) -> None:
        now = self._now_sec()
        if not self.odom_ready or now <= 0.0:
            return

        dt = (now - self._last_ctrl_time) if self._last_ctrl_time > 0.0 else 0.05
        dt = max(0.0, min(dt, 0.2))
        self._last_ctrl_time = now

        # Update IMU-assisted dead-reckoning pose in degraded mode
        if self.health_state == DEGRADED_IMU_FALLBACK:
            self.dr_yaw = self.imu_yaw if self.imu_ready else self.odom_yaw
            self.dr_x += self._last_cmd_v * math.cos(self.dr_yaw) * dt
            self.dr_y += self._last_cmd_v * math.sin(self.dr_yaw) * dt
            cur_x, cur_y, cur_yaw = self.dr_x, self.dr_y, self.dr_yaw
        else:
            cur_x, cur_y = self.odom_x, self.odom_y
            cur_yaw = self.imu_yaw if self.imu_ready else self.odom_yaw

        # Select target and speed limit based on health state
        if self.health_state == EMERGENCY_DOCK:
            self.current_speed_limit = self.dock_return_speed
            dist_to_dock = math.hypot(self.dock_pose[0] - cur_x, self.dock_pose[1] - cur_y)
            if dist_to_dock <= 0.35:
                self.docked = True
                self._publish_cmd(0.0, 0.0)
                self._publish_status(cur_x, cur_y, self.dock_pose, dist_to_dock)
                return
            self.docked = False
            # Route cleanly around center pillars when returning from deep corridor
            if cur_x > 3.8 and abs(cur_y) < 0.8:
                target = (3.8, 1.6 if cur_y >= 0.0 else -1.6)
            elif cur_x > 2.2:
                target = (1.6, 0.0)
            else:
                target = self.dock_pose
        else:
            self.docked = False
            self.current_speed_limit = (
                self.degraded_max_speed
                if self.health_state == DEGRADED_IMU_FALLBACK
                else self.nominal_max_speed
            )
            target = self.patrol_waypoints[self.wp_idx]
            if math.hypot(target[0] - cur_x, target[1] - cur_y) < 0.45:
                self.wp_idx = (self.wp_idx + 1) % len(self.patrol_waypoints)
                target = self.patrol_waypoints[self.wp_idx]

        dx = target[0] - cur_x
        dy = target[1] - cur_y
        dist = math.hypot(dx, dy)
        desired_yaw = math.atan2(dy, dx)
        heading_err = normalize_angle(desired_yaw - cur_yaw)

        # Combine geometric pillar avoidance with live LiDAR avoidance (when scan is fresh)
        dist_to_dock = math.hypot(self.dock_pose[0] - cur_x, self.dock_pose[1] - cur_y)
        avoid_w = (
            0.0
            if (self.health_state == EMERGENCY_DOCK and dist_to_dock < 1.4)
            else self._repulsive_heading_offset(cur_x, cur_y, cur_yaw)
        )
        scan_fresh = (now - self._last_scan_rx) < 0.5

        v_cmd = min(self.current_speed_limit, max(0.18, 0.85 * dist))
        w_cmd = 1.8 * heading_err + avoid_w

        # Turn in place for large heading reversals so robot never swings into pillars/walls
        if abs(heading_err) > 0.65:
            v_cmd = 0.0
            w_cmd = 1.8 * heading_err
        else:
            if scan_fresh and self.front_min_range < 0.80:
                turn_dir = 1.0 if self.left_min_range >= self.right_min_range else -1.0
                if self.front_min_range < 0.45:
                    v_cmd = 0.0
                    w_cmd = turn_dir * 0.95
                else:
                    v_cmd *= 0.40
                    w_cmd += turn_dir * 0.95

            if abs(heading_err) > 0.35:
                v_cmd *= 0.55

        v_cmd = max(0.0, min(v_cmd, self.current_speed_limit))
        max_w = 0.8 if self.health_state == DEGRADED_IMU_FALLBACK else 1.25
        w_cmd = max(-max_w, min(w_cmd, max_w))

        self._publish_cmd(v_cmd, w_cmd)
        self._publish_status(cur_x, cur_y, target, dist_to_dock)

        # Append pose to path history
        if len(self._path_history) == 0 or math.hypot(
            cur_x - self._path_history[-1].pose.position.x,
            cur_y - self._path_history[-1].pose.position.y,
        ) > 0.15:
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = cur_x
            ps.pose.position.y = cur_y
            ps.pose.orientation.w = 1.0
            self._path_history.append(ps)
            if len(self._path_history) > 400:
                self._path_history = self._path_history[-400:]

    def _publish_cmd(self, v: float, w: float) -> None:
        self._last_cmd_v = v
        twist = Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self.cmd_pub.publish(twist)

    def _publish_status(
        self, x: float, y: float, target: Tuple[float, float], dist_to_dock: float
    ) -> None:
        msg = String()
        msg.data = json.dumps({
            'health_state': self.health_state,
            'x': round(x, 3),
            'y': round(y, 3),
            'target': [round(target[0], 2), round(target[1], 2)],
            'wp_idx': self.wp_idx,
            'speed_limit': round(self.current_speed_limit, 3),
            'cmd_v': round(self._last_cmd_v, 3),
            'dist_to_dock': round(dist_to_dock, 3),
            'docked': self.docked,
        })
        self.status_pub.publish(msg)

    def _publish_path(self) -> None:
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(self._path_history)
        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = ResilientNavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
