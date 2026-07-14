#!/usr/bin/env python3
"""Phase 1 mock UAV camera detector."""

import copy
import math
import random

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from uav_usv_interfaces.msg import TrackedObject
from uav_usv_interfaces.msg import TrackedObjectArray
from uav_usv_interfaces.msg import VehicleState

try:
    from uav_usv_interfaces.msg import FleetMember
except ImportError:  # FleetMember is supplied by the integration branch.
    FleetMember = None


class MockCameraDetector(Node):
    """Convert ground-truth targets into noisy UAV camera observations."""

    def __init__(self):
        super().__init__('mock_camera_detector')
        self.declare_parameter('vehicle_id', 'uav_01')
        self.declare_parameter('max_detection_range_m', 80.0)
        self.declare_parameter('noise_stddev_m', 1.0)
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('heartbeat_rate_hz', 2.0)
        self.declare_parameter('uav_x', 0.0)
        self.declare_parameter('uav_y', 0.0)
        self.declare_parameter('uav_z', 8.0)

        self.vehicle_id = self.get_parameter('vehicle_id').value
        self.max_detection_range_m = float(
            self.get_parameter('max_detection_range_m').value
        )
        self.noise_stddev_m = float(
            self.get_parameter('noise_stddev_m').value
        )
        self.uav_position = (
            float(self.get_parameter('uav_x').value),
            float(self.get_parameter('uav_y').value),
            float(self.get_parameter('uav_z').value),
        )

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.tracks_pub = self.create_publisher(
            TrackedObjectArray, '/uav_01/perception/tracks', qos
        )
        self.fleet_pub = self.create_publisher(
            self._heartbeat_msg_type(), '/fleet/heartbeats', qos
        )
        self.create_subscription(
            TrackedObjectArray,
            '/simulation/ground_truth/targets',
            self._on_ground_truth,
            qos,
        )

        self.latest_ground_truth = None
        self.create_timer(
            1.0 / max(1.0, float(self.get_parameter('publish_rate_hz').value)),
            self._publish_camera_tracks,
        )
        self.create_timer(
            1.0 / max(0.1, float(self.get_parameter('heartbeat_rate_hz').value)),
            self._publish_heartbeat,
        )
        self.get_logger().info(
            'mock camera detector publishing /uav_01/perception/tracks'
        )

    def _heartbeat_msg_type(self):
        """Return FleetMember when the shared interface exists."""
        if FleetMember is not None:
            return FleetMember
        self.get_logger().warn(
            'FleetMember.msg is not available; publishing VehicleState on '
            '/fleet/heartbeats until the shared interface is merged.'
        )
        return VehicleState

    def _on_ground_truth(self, msg):
        """Cache the newest target truth array for fixed-rate observations."""
        self.latest_ground_truth = msg

    def _publish_camera_tracks(self):
        if self.latest_ground_truth is None:
            return

        out = TrackedObjectArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'

        for truth in self.latest_ground_truth.objects:
            if not self._within_detection_range(truth):
                continue
            out.objects.append(self._make_noisy_observation(truth))

        self.tracks_pub.publish(out)

    def _within_detection_range(self, target):
        """Check simple spherical range from configured UAV position."""
        dx = target.pose.pose.position.x - self.uav_position[0]
        dy = target.pose.pose.position.y - self.uav_position[1]
        dz = target.pose.pose.position.z - self.uav_position[2]
        return math.sqrt(dx * dx + dy * dy + dz * dz) <= self.max_detection_range_m

    def _make_noisy_observation(self, truth):
        """Copy truth and add camera-like XY noise and confidence."""
        observed = TrackedObject()
        observed.uuid = copy.deepcopy(truth.uuid)
        observed.track_id = truth.track_id or 'target_01'
        observed.first_seen = copy.deepcopy(truth.first_seen)
        observed.last_update = self.get_clock().now().to_msg()
        observed.source_mask = TrackedObject.SOURCE_CAMERA
        observed.classification = TrackedObject.CLASS_VESSEL
        observed.pose = copy.deepcopy(truth.pose)
        observed.pose.pose.position.x += random.gauss(0.0, self.noise_stddev_m)
        observed.pose.pose.position.y += random.gauss(0.0, self.noise_stddev_m)
        observed.twist = copy.deepcopy(truth.twist)
        observed.dimensions = copy.deepcopy(truth.dimensions)
        if observed.dimensions.x <= 0.0:
            observed.dimensions.x = 6.0
        if observed.dimensions.y <= 0.0:
            observed.dimensions.y = 2.0
        observed.confidence = random.uniform(0.70, 0.90)
        observed.mmsi = truth.mmsi
        return observed

    def _publish_heartbeat(self):
        """Publish uav_01 online heartbeat for fleet registry tests."""
        state = VehicleState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.header.frame_id = 'map'
        state.vehicle_id = self.vehicle_id
        state.vehicle_type = VehicleState.TYPE_UAV
        state.online = True
        state.pose.position.x = self.uav_position[0]
        state.pose.position.y = self.uav_position[1]
        state.pose.position.z = self.uav_position[2]
        state.battery_percent = -1.0
        state.status_text = 'mock camera detector online'
        self.fleet_pub.publish(self._to_fleet_heartbeat(state))

    def _to_fleet_heartbeat(self, state):
        """Map existing VehicleState fields onto FleetMember if available."""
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
    node = MockCameraDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
