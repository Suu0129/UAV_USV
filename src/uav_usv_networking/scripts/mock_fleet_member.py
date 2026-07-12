#!/usr/bin/env python3
import math
import os
import random
import threading
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from uav_usv_interfaces.msg import FleetMember


class MockFleetMember(Node):
    """发布一个模拟编队成员的心跳消息。"""

    def __init__(self):
        super().__init__('mock_fleet_member')

        self.declare_parameter('vehicle_id', 'uav_02')
        self.declare_parameter('instance_id', '')
        self.declare_parameter('vehicle_type', 'uav')
        self.declare_parameter('heartbeat_rate_hz', 2.0)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_z', 0.0)
        self.declare_parameter('initial_yaw', 0.0)
        self.declare_parameter('battery_percentage', 100.0)
        self.declare_parameter('current_task', 'phase1_network_demo')
        self.declare_parameter('drop_rate', 0.0)
        self.declare_parameter('delay_ms', 0)

        self.vehicle_id = self.get_parameter('vehicle_id').value
        configured_instance_id = self.get_parameter('instance_id').value
        self.instance_id = (
            configured_instance_id.strip() or self._default_instance_id()
        )
        self.vehicle_type_name = (
            self.get_parameter('vehicle_type').value.lower()
        )
        heartbeat_rate_hz = float(
            self.get_parameter('heartbeat_rate_hz').value
        )

        self.initial_x = float(self.get_parameter('initial_x').value)
        self.initial_y = float(self.get_parameter('initial_y').value)
        self.initial_z = float(self.get_parameter('initial_z').value)
        self.initial_yaw = float(self.get_parameter('initial_yaw').value)
        self.battery_percentage = float(
            self.get_parameter('battery_percentage').value
        )
        self.current_task = self.get_parameter('current_task').value

        # 第一阶段的通信异常模拟参数：随机丢心跳和固定发布延迟。
        # 这里只模拟消息行为，不修改真实 Linux 网络或 DDS 配置。
        self.drop_rate = self._clamp(
            float(self.get_parameter('drop_rate').value), 0.0, 1.0
        )
        self.delay_s = max(
            0.0, float(self.get_parameter('delay_ms').value) / 1000.0
        )

        self.pending_timers = []
        self.pub = self.create_publisher(
            FleetMember, '/fleet/heartbeats', 10
        )

        period_s = 1.0 / max(heartbeat_rate_hz, 0.1)
        self.timer = self.create_timer(period_s, self._on_timer)
        self.get_logger().info(
            'mock member %s publishing %.2f Hz heartbeats (instance_id=%s)'
            % (self.vehicle_id, 1.0 / period_s, self.instance_id)
        )

    @staticmethod
    def _clamp(value, lower, upper):
        return max(lower, min(upper, value))

    @staticmethod
    def _default_instance_id():
        # 进程级实例 ID 用于严格区分同一载体和同 ID 的不同进程。
        return '%s-%s' % (os.getpid(), uuid.uuid4().hex[:8])

    @staticmethod
    def _yaw_to_quaternion(yaw):
        half_yaw = yaw * 0.5
        return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))

    def destroy_node(self):
        for timer in self.pending_timers:
            timer.cancel()
        super().destroy_node()

    def _vehicle_type_constant(self):
        if self.vehicle_type_name == 'uav':
            return FleetMember.TYPE_UAV
        if self.vehicle_type_name == 'usv':
            return FleetMember.TYPE_USV
        return FleetMember.TYPE_UNKNOWN

    def _make_heartbeat(self):
        msg = FleetMember()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        # 注册表用这些字段稳定识别同一台载体。
        msg.vehicle_id = self.vehicle_id
        msg.instance_id = self.instance_id
        msg.vehicle_type = self._vehicle_type_constant()
        msg.online = True

        msg.pose.position.x = self.initial_x
        msg.pose.position.y = self.initial_y
        msg.pose.position.z = self.initial_z
        qx, qy, qz, qw = self._yaw_to_quaternion(self.initial_yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        msg.twist.linear.x = 0.0
        msg.twist.linear.y = 0.0
        msg.twist.angular.z = 0.0
        msg.battery_percentage = self.battery_percentage
        msg.current_task = self.current_task
        return msg

    def _on_timer(self):
        if random.random() < self.drop_rate:
            self.get_logger().debug(
                'dropped heartbeat for %s by drop_rate' % self.vehicle_id
            )
            return

        msg = self._make_heartbeat()
        if self.delay_s <= 0.0:
            self.pub.publish(msg)
            return

        timer = threading.Timer(self.delay_s, self._publish_delayed, [msg])
        timer.daemon = True
        self.pending_timers.append(timer)
        timer.start()

    def _publish_delayed(self, msg):
        self.pub.publish(msg)
        current = threading.current_thread()
        self.pending_timers = [
            timer for timer in self.pending_timers if timer is not current
        ]


def main(args=None):
    rclpy.init(args=args)
    node = MockFleetMember()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()