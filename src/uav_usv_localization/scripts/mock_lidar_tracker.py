#!/usr/bin/env python3
"""Phase 1 mock USV LiDAR tracker."""

import copy
import math
import random

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from uav_usv_interfaces.msg import TrackedObject
from uav_usv_interfaces.msg import TrackedObjectArray


class MockLidarTracker(Node):
    """Publish lidar-like target tracks from simulation ground truth."""

    def __init__(self):
        super().__init__('mock_lidar_tracker')
        self.declare_parameter('vehicle_id', 'usv_01')
        self.declare_parameter('max_detection_range_m', 30.0)
        self.declare_parameter('noise_stddev_m', 0.3)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)

        self.max_detection_range_m = float(
            self.get_parameter('max_detection_range_m').value
        )
        self.noise_stddev_m = float(
            self.get_parameter('noise_stddev_m').value
        )
        self.usv_x = float(self.get_parameter('initial_x').value)
        self.usv_y = float(self.get_parameter('initial_y').value)
        self.latest_ground_truth = None

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.tracks_pub = self.create_publisher(
            TrackedObjectArray, '/usv_01/perception/tracks', qos
        )
        self.create_subscription(
            TrackedObjectArray,
            '/simulation/ground_truth/targets',
            self._on_ground_truth,
            qos,
        )
        self.create_subscription(Odometry, '/usv_01/odom', self._on_odom, qos)

        rate = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_lidar_tracks)
        self.get_logger().info(
            'mock lidar tracker publishing /usv_01/perception/tracks'
        )

    def _on_ground_truth(self, msg):
        """Cache target truth and publish observations at a stable rate."""
        self.latest_ground_truth = msg

    def _on_odom(self, msg):
        """Use standard odometry, not Gazebo internals, for range gating."""
        self.usv_x = float(msg.pose.pose.position.x)
        self.usv_y = float(msg.pose.pose.position.y)

    def _publish_lidar_tracks(self):
        if self.latest_ground_truth is None:
            return

        out = TrackedObjectArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'

        for truth in self.latest_ground_truth.objects:
            if not self._within_detection_range(truth):
                continue
            out.objects.append(self._make_noisy_track(truth))

        self.tracks_pub.publish(out)

    def _within_detection_range(self, target):
        """Apply the phase-1 30 m USV lidar detection range."""
        dx = target.pose.pose.position.x - self.usv_x
        dy = target.pose.pose.position.y - self.usv_y
        return math.hypot(dx, dy) <= self.max_detection_range_m

    def _make_noisy_track(self, truth):
        """Copy truth fields and add lidar-like XY noise/confidence."""
        observed = TrackedObject()
        observed.uuid = copy.deepcopy(truth.uuid)
        observed.track_id = truth.track_id or 'target_01'
        observed.first_seen = copy.deepcopy(truth.first_seen)
        observed.last_update = self.get_clock().now().to_msg()
        observed.source_mask = TrackedObject.SOURCE_LIDAR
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
        observed.confidence = random.uniform(0.85, 0.98)
        observed.mmsi = truth.mmsi
        return observed


def main(args=None):
    rclpy.init(args=args)
    node = MockLidarTracker()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
