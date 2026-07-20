#!/usr/bin/env python3
"""Phase 1 UAV goal executor for a single simulated PX4 vehicle."""

import math
import threading
import time

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from uav_usv_interfaces.msg import VehicleState

try:
    from uav_usv_interfaces.msg import FleetMember
except ImportError:  # FleetMember is owned by the integration branch.
    FleetMember = None


class UavGoalExecutor(Node):
    """Receive pursuit goals and stream smooth PX4 position setpoints."""

    def __init__(self):
        super().__init__('uav_goal_executor')
        self.declare_parameter('vehicle_id', 'uav_01')
        self.declare_parameter('mavlink_url', 'udp:127.0.0.1:14550')
        self.declare_parameter('takeoff_altitude_m', 8.0)
        self.declare_parameter('cruise_speed_mps', 2.0)
        self.declare_parameter('goal_timeout_s', 2.0)
        self.declare_parameter('setpoint_rate_hz', 20.0)
        self.declare_parameter('heartbeat_rate_hz', 2.0)
        self.declare_parameter('connect_timeout_s', 5.0)

        self.vehicle_id = self.get_parameter('vehicle_id').value
        self.mavlink_url = self.get_parameter('mavlink_url').value
        self.takeoff_altitude_m = float(
            self.get_parameter('takeoff_altitude_m').value
        )
        self.cruise_speed_mps = float(
            self.get_parameter('cruise_speed_mps').value
        )
        self.goal_timeout_s = float(self.get_parameter('goal_timeout_s').value)
        self.setpoint_period_s = 1.0 / max(
            1.0, float(self.get_parameter('setpoint_rate_hz').value)
        )

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.goal_sub = self.create_subscription(
            PoseStamped, '/uav_01/goal_pose', self._on_goal_pose, qos
        )

        self.state_pub = self.create_publisher(
            VehicleState, '/uav_01/state', qos
        )
        self.fleet_pub = self.create_publisher(
            self._heartbeat_msg_type(), '/fleet/heartbeats', qos
        )

        # Shared vehicle state updated by the MAVLink worker thread.
        self.lock = threading.Lock()
        self.mav = None
        self.target_system = 1
        self.target_component = 1
        self.heartbeat = None
        self.local_position = None
        self.goal_pose = None
        self.goal_received_time = None
        self.commanded_position = None
        self.status_text = 'connecting to PX4'
        self.stop_event = threading.Event()

        self.worker = threading.Thread(target=self._mavlink_loop, daemon=True)
        self.worker.start()
        self.create_timer(0.5, self._publish_state_and_heartbeat)
        self.get_logger().info(
            'UAV goal executor ready for %s on %s'
            % (self.vehicle_id, self.mavlink_url)
        )

    def destroy_node(self):
        self.stop_event.set()
        self.worker.join(timeout=2.0)
        super().destroy_node()

    def _heartbeat_msg_type(self):
        """Return the current fleet heartbeat message type."""
        if FleetMember is not None:
            return FleetMember
        self.get_logger().warn(
            'FleetMember.msg is not available; publishing VehicleState on '
            '/fleet/heartbeats until the shared interface is merged.'
        )
        return VehicleState

    def _on_goal_pose(self, msg):
        """Store the newest manager goal in map/ENU coordinates."""
        with self.lock:
            self.goal_pose = msg
            self.goal_received_time = time.monotonic()
        self.get_logger().info(
            'received goal: x=%.2f y=%.2f z=%.2f'
            % (
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
            )
        )

    def _mavlink_loop(self):
        """Connect to PX4, arm/take off, then stream smoothed setpoints."""
        try:
            self.mav = mavutil.mavlink_connection(
                self.mavlink_url,
                autoreconnect=True,
                source_system=252,
                source_component=0,
            )
            heartbeat = self.mav.wait_heartbeat(
                timeout=float(self.get_parameter('connect_timeout_s').value)
            )
            if heartbeat is None:
                raise RuntimeError('PX4 heartbeat timeout')

            self.target_system = self.mav.target_system
            self.target_component = self.mav.target_component
            with self.lock:
                self.status_text = 'PX4 connected; arming'
            self._arm_and_takeoff()

            while not self.stop_event.is_set() and rclpy.ok():
                loop_started = time.monotonic()
                self._receive_mavlink()
                setpoint = self._next_smoothed_setpoint(loop_started)
                if setpoint is not None:
                    self._send_position_setpoint(*setpoint)
                elapsed = time.monotonic() - loop_started
                time.sleep(max(0.0, self.setpoint_period_s - elapsed))
        except Exception as exc:
            with self.lock:
                self.status_text = 'PX4 unavailable: %s' % exc
            self.get_logger().error(str(exc))

    def _arm_and_takeoff(self):
        """Perform a conservative arm/takeoff sequence for phase 1 tests."""
        self._send_gcs_heartbeat()
        self.mav.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        self.mav.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            self.takeoff_altitude_m,
        )
        with self.lock:
            self.status_text = 'takeoff requested; waiting for goals'

    def _receive_mavlink(self):
        msg = self.mav.recv_match(blocking=False)
        while msg is not None:
            msg_type = msg.get_type()
            with self.lock:
                if msg_type == 'HEARTBEAT':
                    self.heartbeat = msg
                elif msg_type == 'LOCAL_POSITION_NED':
                    self.local_position = msg
            msg = self.mav.recv_match(blocking=False)

    def _next_smoothed_setpoint(self, now):
        """Move toward the newest goal without jumping between setpoints."""
        with self.lock:
            goal = self.goal_pose
            goal_time = self.goal_received_time
            local = self.local_position
            current = self.commanded_position

        if goal is None or goal_time is None:
            return None
        if now - goal_time > self.goal_timeout_s:
            with self.lock:
                self.status_text = 'goal timed out; holding safe state'
            return None

        target = (
            float(goal.pose.position.x),
            float(goal.pose.position.y),
            max(float(goal.pose.position.z), self.takeoff_altitude_m),
        )
        if current is None:
            if local is not None:
                # PX4 local NED z is down; the rest of this node uses ENU.
                current = (float(local.x), float(local.y), -float(local.z))
            else:
                current = target

        max_step = self.cruise_speed_mps * self.setpoint_period_s
        dx = target[0] - current[0]
        dy = target[1] - current[1]
        dz = target[2] - current[2]
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        if distance > max_step and distance > 1e-6:
            scale = max_step / distance
            next_setpoint = (
                current[0] + dx * scale,
                current[1] + dy * scale,
                current[2] + dz * scale,
            )
        else:
            next_setpoint = target

        with self.lock:
            self.commanded_position = next_setpoint
            self.status_text = 'tracking goal'
        return next_setpoint

    def _send_position_setpoint(self, x_enu, y_enu, z_enu):
        """Send ENU map setpoint as PX4 local NED position target."""
        self._send_gcs_heartbeat()
        mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        self.mav.mav.set_position_target_local_ned_send(
            int(time.monotonic() * 1000) & 0xFFFFFFFF,
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            mask,
            float(x_enu),
            float(y_enu),
            -float(z_enu),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )

    def _send_gcs_heartbeat(self):
        self.mav.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            0,
        )

    def _publish_state_and_heartbeat(self):
        """Publish local status plus phase-1 fleet heartbeat."""
        with self.lock:
            local = self.local_position
            heartbeat = self.heartbeat
            status_text = self.status_text

        state = VehicleState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = 'map'
        state.vehicle_id = self.vehicle_id
        state.vehicle_type = VehicleState.TYPE_UAV
        state.online = local is not None
        state.armed = bool(
            heartbeat is not None
            and heartbeat.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )
        state.mode = 'PX4'
        if local is not None:
            state.pose.position.x = float(local.x)
            state.pose.position.y = float(local.y)
            state.pose.position.z = -float(local.z)
        state.battery_percent = -1.0
        state.status_text = status_text
        self.state_pub.publish(state)
        self.fleet_pub.publish(self._to_fleet_heartbeat(state))

    def _to_fleet_heartbeat(self, state):
        """Map internal VehicleState to FleetMember when available."""
        if FleetMember is None:
            return state
        heartbeat = FleetMember()
        heartbeat.header = state.header
        heartbeat.vehicle_id = self.vehicle_id
        heartbeat.vehicle_type = FleetMember.TYPE_UAV
        heartbeat.online = True
        heartbeat.pose = state.pose
        heartbeat.twist = Twist()
        heartbeat.battery_percentage = state.battery_percent
        heartbeat.current_task = state.status_text
        return heartbeat


def main(args=None):
    rclpy.init(args=args)
    node = UavGoalExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
