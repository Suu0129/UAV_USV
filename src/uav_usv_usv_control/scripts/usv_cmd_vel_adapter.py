#!/usr/bin/env python3
"""Phase 1 USV velocity adapter, odometry, TF, and heartbeat node."""

import math

from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from uav_usv_interfaces.msg import VehicleState

try:
    from uav_usv_interfaces.msg import FleetMember
except ImportError:  # FleetMember is added by the integration/interface branch.
    FleetMember = None


def clamp(value, lower, upper):
    """Clamp a scalar without hiding the configured limits."""
    return max(lower, min(upper, value))


def yaw_to_quaternion(yaw):
    """Convert planar yaw into a geometry_msgs-compatible quaternion tuple."""
    half_yaw = 0.5 * yaw
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


class UsvCmdVelAdapter(Node):
    """Limit /usv_01/cmd_vel, publish Gazebo command, odom, TF, and heartbeat."""

    def __init__(self):
        super().__init__('usv_cmd_vel_adapter')
        self.declare_parameter('vehicle_id', 'usv_01')
        self.declare_parameter('input_cmd_topic', '/usv_01/cmd_vel')
        self.declare_parameter('gazebo_cmd_topic', '/model/simple_boat/cmd_vel')
        self.declare_parameter('odom_topic', '/usv_01/odom')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'usv_01/base_link')
        self.declare_parameter('max_linear_speed_mps', 2.0)
        self.declare_parameter('max_angular_speed_rps', 0.8)
        self.declare_parameter('linear_acceleration_mps2', 0.5)
        self.declare_parameter('angular_acceleration_rps2', 0.5)
        self.declare_parameter('cmd_timeout_s', 1.0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('heartbeat_rate_hz', 2.0)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_yaw', 0.0)

        self.vehicle_id = self.get_parameter('vehicle_id').value
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_linear = float(self.get_parameter('max_linear_speed_mps').value)
        self.max_angular = float(self.get_parameter('max_angular_speed_rps').value)
        self.linear_accel = float(
            self.get_parameter('linear_acceleration_mps2').value
        )
        self.angular_accel = float(
            self.get_parameter('angular_acceleration_rps2').value
        )
        self.cmd_timeout_s = float(self.get_parameter('cmd_timeout_s').value)

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.create_subscription(
            Twist,
            self.get_parameter('input_cmd_topic').value,
            self._on_cmd_vel,
            qos,
        )
        self.gz_cmd_pub = self.create_publisher(
            Twist, self.get_parameter('gazebo_cmd_topic').value, qos
        )
        self.odom_pub = self.create_publisher(
            Odometry, self.get_parameter('odom_topic').value, qos
        )
        self.heartbeat_pub = self.create_publisher(
            self._heartbeat_msg_type(), '/fleet/heartbeats', qos
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        # Desired velocity is the latest operator/Nav2 command after clipping.
        self.desired_linear = 0.0
        self.desired_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.last_cmd_time = None
        self.last_update_time = self.get_clock().now()

        # Dead-reckoned phase-1 pose used for /usv_01/odom and TF.
        self.x = float(self.get_parameter('initial_x').value)
        self.y = float(self.get_parameter('initial_y').value)
        self.yaw = float(self.get_parameter('initial_yaw').value)

        update_rate = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        heartbeat_rate = max(
            0.1, float(self.get_parameter('heartbeat_rate_hz').value)
        )
        self.create_timer(1.0 / update_rate, self._update)
        self.create_timer(1.0 / heartbeat_rate, self._publish_heartbeat)
        self.get_logger().info(
            'USV cmd_vel adapter publishing %s and %s'
            % (
                self.get_parameter('gazebo_cmd_topic').value,
                self.get_parameter('odom_topic').value,
            )
        )

    def _heartbeat_msg_type(self):
        """Use FleetMember when the shared interface is available."""
        if FleetMember is not None:
            return FleetMember
        self.get_logger().warn(
            'FleetMember.msg is not available; publishing VehicleState on '
            '/fleet/heartbeats until the shared interface is merged.'
        )
        return VehicleState

    def _on_cmd_vel(self, msg):
        """Accept a new velocity command and apply absolute speed limits."""
        self.desired_linear = clamp(
            float(msg.linear.x), -self.max_linear, self.max_linear
        )
        self.desired_angular = clamp(
            float(msg.angular.z), -self.max_angular, self.max_angular
        )
        self.last_cmd_time = self.get_clock().now()

    def _update(self):
        """Ramp velocity, stop on timeout, then publish command, odom, and TF."""
        now = self.get_clock().now()
        dt = max(0.0, (now - self.last_update_time).nanoseconds * 1e-9)
        self.last_update_time = now

        if self._command_timed_out(now):
            target_linear = 0.0
            target_angular = 0.0
        else:
            target_linear = self.desired_linear
            target_angular = self.desired_angular

        self.current_linear = self._ramp(
            self.current_linear, target_linear, self.linear_accel * dt
        )
        self.current_angular = self._ramp(
            self.current_angular, target_angular, self.angular_accel * dt
        )

        self._integrate_pose(dt)
        self._publish_gazebo_cmd()
        self._publish_odom_and_tf(now)

    def _command_timed_out(self, now):
        """Return true when no fresh command has arrived within cmd_timeout_s."""
        if self.last_cmd_time is None:
            return True
        age = (now - self.last_cmd_time).nanoseconds * 1e-9
        return age > self.cmd_timeout_s

    @staticmethod
    def _ramp(current, target, max_delta):
        """Apply a first-order acceleration limit to avoid instant jumps."""
        if max_delta <= 0.0:
            return target
        return current + clamp(target - current, -max_delta, max_delta)

    def _integrate_pose(self, dt):
        """Dead-reckon planar ENU pose from the limited body-frame velocity."""
        self.x += self.current_linear * math.cos(self.yaw) * dt
        self.y += self.current_linear * math.sin(self.yaw) * dt
        self.yaw = math.atan2(
            math.sin(self.yaw + self.current_angular * dt),
            math.cos(self.yaw + self.current_angular * dt),
        )

    def _publish_gazebo_cmd(self):
        cmd = Twist()
        cmd.linear.x = self.current_linear
        cmd.angular.z = self.current_angular
        self.gz_cmd_pub.publish(cmd)

    def _publish_odom_and_tf(self, stamp):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.current_linear
        odom.twist.twist.angular.z = self.current_angular
        self.odom_pub.publish(odom)

        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = stamp.to_msg()
        map_to_odom.header.frame_id = self.map_frame
        map_to_odom.child_frame_id = self.odom_frame
        map_to_odom.transform.rotation.w = 1.0

        odom_to_base = TransformStamped()
        odom_to_base.header.stamp = stamp.to_msg()
        odom_to_base.header.frame_id = self.odom_frame
        odom_to_base.child_frame_id = self.base_frame
        odom_to_base.transform.translation.x = self.x
        odom_to_base.transform.translation.y = self.y
        odom_to_base.transform.rotation.x = qx
        odom_to_base.transform.rotation.y = qy
        odom_to_base.transform.rotation.z = qz
        odom_to_base.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform([map_to_odom, odom_to_base])

    def _publish_heartbeat(self):
        """Publish usv_01 online heartbeat for the phase-1 fleet registry."""
        state = VehicleState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = self.map_frame
        state.vehicle_id = self.vehicle_id
        state.vehicle_type = VehicleState.TYPE_USV
        state.online = True
        state.armed = True
        state.mode = 'CMD_VEL'
        state.pose.position.x = self.x
        state.pose.position.y = self.y
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        state.pose.orientation.x = qx
        state.pose.orientation.y = qy
        state.pose.orientation.z = qz
        state.pose.orientation.w = qw
        state.twist.linear.x = self.current_linear
        state.twist.angular.z = self.current_angular
        state.battery_percent = -1.0
        state.status_text = 'usv cmd_vel adapter online'
        self.heartbeat_pub.publish(self._to_fleet_heartbeat(state))

    def _to_fleet_heartbeat(self, state):
        """Map the current state to FleetMember once that interface exists."""
        if FleetMember is None:
            return state
        heartbeat = FleetMember()
        heartbeat.header = state.header
        heartbeat.vehicle_id = self.vehicle_id
        heartbeat.vehicle_type = FleetMember.TYPE_USV
        heartbeat.online = True
        heartbeat.pose = state.pose
        heartbeat.twist = state.twist
        heartbeat.battery_percentage = state.battery_percent
        heartbeat.current_task = state.status_text
        return heartbeat


def main(args=None):
    rclpy.init(args=args)
    node = UsvCmdVelAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
