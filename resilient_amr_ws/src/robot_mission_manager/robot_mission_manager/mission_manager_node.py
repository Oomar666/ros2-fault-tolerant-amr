#!/usr/bin/env python3
"""ROS 2 Lifecycle-Managed Autonomous Patrol & Charging-Dock Mission Manager.

Managed by safety_supervisor_node (C++) via standard ROS 2 Lifecycle services:
  /mission_manager_node/change_state
  /mission_manager_node/get_state

Communicates with Nav2 (/navigate_to_pose), Health Monitor (/health/status),
and Recovery Manager (/recovery/directive).
"""

import math
from typing import List, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from robot_interfaces.msg import HealthStatus, MissionStatus, RecoveryDirective


MISSION_STATE_NAMES = {
    MissionStatus.MISSION_IDLE: 'IDLE',
    MissionStatus.MISSION_PATROLLING: 'PATROLLING',
    MissionStatus.MISSION_DEGRADED_PATROL: 'DEGRADED_PATROL',
    MissionStatus.MISSION_RETURNING_TO_DOCK: 'RETURNING_TO_DOCK',
    MissionStatus.MISSION_DOCKED: 'DOCKED',
    MissionStatus.MISSION_PAUSED_SAFE_STOP: 'PAUSED_SAFE_STOP',
    MissionStatus.MISSION_ABORTED: 'ABORTED',
    MissionStatus.MISSION_RECOVERING: 'RECOVERING',
}


def _yaw_to_quat(yaw: float) -> Tuple[float, float]:
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class MissionManagerNode(LifecycleNode):
    """Lifecycle-managed mission executor with fault-aware docking & abort."""

    def __init__(self) -> None:
        super().__init__('mission_manager_node')

        self.declare_parameter('autostart', True)
        self.declare_parameter('fail_next_transition', False)
        self.declare_parameter('dock_x', -4.2)
        self.declare_parameter('dock_y', -3.2)
        self.declare_parameter('dock_yaw', 0.0)
        self.declare_parameter('battery_pct_per_meter', 1.8)
        self.declare_parameter('battery_reserve_floor_pct', 8.0)
        self.declare_parameter(
            'waypoints',
            [
                -1.0, -3.2, 0.0,
                 4.0, -3.2, 1.57,
                 4.4,  2.8, 3.14,
                -1.8,  3.0, -1.57,
                -4.4,  0.2, -1.57,
            ],
        )

        self._active = False
        self._waypoints: List[Tuple[float, float, float]] = []
        self._wp_index = 0
        self._completed_laps = 0
        self._dock_pose = (-4.2, -3.2, 0.0)
        self._robot_xy = (-3.2, -3.2)

        self._latest_health: Optional[HealthStatus] = None
        self._latest_directive: Optional[RecoveryDirective] = None
        self._mission_state = MissionStatus.MISSION_IDLE
        self._status_msg = 'Initialized (unconfigured)'

        self._nav_client: Optional[ActionClient] = None
        self._goal_handle = None
        self._goal_in_flight = False
        self._goal_is_dock = False
        self._pending_send = False

        self._pub_status = self.create_publisher(MissionStatus, '/mission/status', 10)
        self._timer = None

    # ------------------------------------------------------------------
    # ROS 2 Lifecycle Callbacks
    # ------------------------------------------------------------------
    def _should_inject_transition_failure(self, name: str) -> bool:
        if bool(self.get_parameter('fail_next_transition').value):
            self.get_logger().error(
                f'Injected lifecycle transition FAILURE during {name} (recovery-failure test)'
            )
            self.set_parameters([
                rclpy.parameter.Parameter('fail_next_transition', value=False)
            ])
            return True
        return False

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        if self._should_inject_transition_failure('on_configure'):
            return TransitionCallbackReturn.FAILURE

        raw_wps = list(self.get_parameter('waypoints').value)
        self._waypoints = [
            (float(raw_wps[i]), float(raw_wps[i + 1]), float(raw_wps[i + 2]))
            for i in range(0, len(raw_wps) - 2, 3)
        ]
        self._dock_pose = (
            float(self.get_parameter('dock_x').value),
            float(self.get_parameter('dock_y').value),
            float(self.get_parameter('dock_yaw').value),
        )
        self._pct_per_m = float(self.get_parameter('battery_pct_per_meter').value)
        self._reserve_pct = float(self.get_parameter('battery_reserve_floor_pct').value)

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(HealthStatus, '/health/status', self._on_health, 10)
        self.create_subscription(RecoveryDirective, '/recovery/directive', self._on_directive, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self._timer = self.create_timer(0.5, self._tick)

        self._mission_state = MissionStatus.MISSION_IDLE
        self._status_msg = f'Configured with {len(self._waypoints)} waypoints'
        self.get_logger().info(self._status_msg)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        if self._should_inject_transition_failure('on_activate'):
            return TransitionCallbackReturn.FAILURE
        self._active = True
        self._status_msg = 'Mission manager ACTIVE'
        self.get_logger().info('MissionManagerNode ACTIVATED')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        if self._should_inject_transition_failure('on_deactivate'):
            return TransitionCallbackReturn.FAILURE
        self._active = False
        self._cancel_active_goal()
        if (
            self._latest_directive is not None
            and self._latest_directive.recovery_mode == RecoveryDirective.MODE_MISSION_ABORT
        ):
            self._mission_state = MissionStatus.MISSION_ABORTED
            self._status_msg = 'Deactivated: mission aborted by safety policy'
        else:
            self._mission_state = MissionStatus.MISSION_PAUSED_SAFE_STOP
            self._status_msg = 'Deactivated: mission paused safely'
        self._publish_status()
        self.get_logger().warn(f'MissionManagerNode DEACTIVATED ({self._status_msg})')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._cancel_active_goal()
        self._mission_state = MissionStatus.MISSION_IDLE
        self._status_msg = 'Cleaned up'
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._cancel_active_goal()
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------
    # Subscriptions & Nav2 Action Coordination
    # ------------------------------------------------------------------
    def _on_health(self, msg: HealthStatus) -> None:
        self._latest_health = msg

    def _on_directive(self, msg: RecoveryDirective) -> None:
        self._latest_directive = msg
        # Immediately cancel Nav2 goal on unsafe directives even before lifecycle deactivation
        if not msg.allow_navigation or msg.estop_engage:
            self._cancel_active_goal()
            if msg.recovery_mode == RecoveryDirective.MODE_MISSION_ABORT:
                self._mission_state = MissionStatus.MISSION_ABORTED
                self._status_msg = f'ABORTED: {msg.active_policy}'
            else:
                self._mission_state = MissionStatus.MISSION_PAUSED_SAFE_STOP
                self._status_msg = f'SAFE STOP: {msg.active_policy}'
        elif msg.recovery_mode == RecoveryDirective.MODE_RETURN_TO_DOCK and not self._goal_is_dock:
            if self._goal_in_flight:
                self._cancel_active_goal()

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self._robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _cancel_active_goal(self) -> None:
        if self._goal_handle is not None and self._goal_in_flight:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'Goal cancel error: {exc}')
        self._goal_in_flight = False
        self._goal_handle = None
        self._pending_send = False

    def _send_nav_goal(self, pose_xyyaw: Tuple[float, float, float], is_dock: bool) -> None:
        if self._nav_client is None or not self._nav_client.server_is_ready():
            return
        if self._pending_send or self._goal_in_flight:
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose_xyyaw[0]
        goal.pose.pose.position.y = pose_xyyaw[1]
        qz, qw = _yaw_to_quat(pose_xyyaw[2])
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._pending_send = True
        self._goal_is_dock = is_dock
        fut = self._nav_client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut) -> None:
        self._pending_send = False
        try:
            gh = fut.result()
        except Exception as exc:
            self.get_logger().warn(f'NavigateToPose send failed: {exc}')
            return
        if not gh or not gh.accepted:
            self.get_logger().warn('NavigateToPose goal rejected by Nav2')
            return
        self._goal_handle = gh
        self._goal_in_flight = True
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut) -> None:
        self._goal_in_flight = False
        self._goal_handle = None
        try:
            result = fut.result()
            status = result.status
        except Exception:
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            if self._goal_is_dock:
                self._mission_state = MissionStatus.MISSION_DOCKED
                self._status_msg = 'Docked safely at charging station'
                self.get_logger().info(self._status_msg)
            else:
                self._wp_index = (self._wp_index + 1) % max(1, len(self._waypoints))
                if self._wp_index == 0:
                    self._completed_laps += 1
                self.get_logger().info(
                    f'Reached waypoint -> advancing to wp {self._wp_index} '
                    f'(laps={self._completed_laps})'
                )

    # ------------------------------------------------------------------
    # Periodic Mission FSM Tick
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        if not self._active:
            self._publish_status()
            return

        d = self._latest_directive
        if d is None:
            # Wait briefly for recovery_manager directive before dispatching goals
            self._status_msg = 'Waiting for /recovery/directive'
            self._publish_status()
            return

        mode = d.recovery_mode
        if not d.allow_navigation or d.estop_engage:
            self._cancel_active_goal()
            if mode == RecoveryDirective.MODE_MISSION_ABORT:
                self._mission_state = MissionStatus.MISSION_ABORTED
                self._status_msg = f'ABORTED: {d.active_policy}'
            else:
                self._mission_state = MissionStatus.MISSION_PAUSED_SAFE_STOP
                self._status_msg = f'SAFE STOP: {d.active_policy}'
        elif mode == RecoveryDirective.MODE_VERIFYING_RECOVERY:
            self._mission_state = MissionStatus.MISSION_RECOVERING
            self._status_msg = f'Verifying recovery: {d.active_policy}'
        elif mode == RecoveryDirective.MODE_RETURN_TO_DOCK and d.allow_docking:
            dist_dock = math.hypot(
                self._robot_xy[0] - self._dock_pose[0],
                self._robot_xy[1] - self._dock_pose[1],
            )
            if dist_dock <= 0.45:
                self._cancel_active_goal()
                self._mission_state = MissionStatus.MISSION_DOCKED
                self._status_msg = 'Docked safely at charging station'
            else:
                self._mission_state = MissionStatus.MISSION_RETURNING_TO_DOCK
                self._status_msg = f'Returning to dock ({dist_dock:.2f}m remaining)'
                if not self._goal_in_flight:
                    self._send_nav_goal(self._dock_pose, is_dock=True)
        elif mode in (
            RecoveryDirective.MODE_NOMINAL,
            RecoveryDirective.MODE_DEGRADED_SPEED,
            RecoveryDirective.MODE_FALLBACK_LOCALIZATION,
        ):
            if mode == RecoveryDirective.MODE_NOMINAL:
                self._mission_state = MissionStatus.MISSION_PATROLLING
                self._status_msg = f'Nominal patrol -> wp {self._wp_index}'
            else:
                self._mission_state = MissionStatus.MISSION_DEGRADED_PATROL
                self._status_msg = (
                    f'Degraded patrol ({d.mode_name}, v_max={d.max_linear_vel:.2f} m/s) '
                    f'-> wp {self._wp_index}'
                )
            if self._waypoints and not self._goal_in_flight and not self._pending_send:
                self._send_nav_goal(self._waypoints[self._wp_index], is_dock=False)

        self._publish_status()

    def _publish_status(self) -> None:
        dist_dock = math.hypot(
            self._robot_xy[0] - self._dock_pose[0],
            self._robot_xy[1] - self._dock_pose[1],
        )
        bat_pct = self._latest_health.battery_percentage if self._latest_health else 95.0
        rem_mission_m = dist_dock + max(0, len(self._waypoints) - self._wp_index) * 3.5

        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.state = self._mission_state
        msg.state_name = MISSION_STATE_NAMES.get(self._mission_state, 'UNKNOWN')
        msg.current_waypoint_index = int(self._wp_index)
        msg.total_waypoints = int(len(self._waypoints))
        msg.completed_laps = int(self._completed_laps)
        msg.distance_to_dock_m = float(dist_dock)
        msg.estimated_can_reach_dock = bool(
            bat_pct >= (dist_dock * self._pct_per_m + self._reserve_pct)
        )
        msg.estimated_can_complete_mission = bool(
            bat_pct >= (rem_mission_m * self._pct_per_m + self._reserve_pct)
        )
        msg.status_message = self._status_msg
        self._pub_status.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionManagerNode()
    if bool(node.get_parameter('autostart').value):
        node.trigger_configure()
        node.trigger_activate()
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
