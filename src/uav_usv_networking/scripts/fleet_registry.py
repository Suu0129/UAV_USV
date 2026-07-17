#!/usr/bin/env python3
import copy
from dataclasses import dataclass

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from uav_usv_interfaces.msg import FleetMember
from uav_usv_interfaces.msg import FleetMemberArray


@dataclass
class MemberRecord:
    """注册表内部保存的单个成员状态。"""

    heartbeat: FleetMember
    last_seen_s: float
    last_duplicate_warning_s: float = 0.0


class FleetRegistry(Node):
    """维护当前编队成员的在线/离线列表。"""

    def __init__(self):
        super().__init__('fleet_registry')

        # 时间参数控制成员从在线、离线到删除的状态流转。
        self.declare_parameter('heartbeat_timeout_s', 3.0)
        self.declare_parameter('stale_remove_s', 10.0)
        self.declare_parameter('publish_rate_hz', 2.0)
        self.declare_parameter('duplicate_warning_interval_s', 5.0)

        # 超过该时间没有收到心跳后，将已知载体标记为离线。
        self.heartbeat_timeout_s = float(
            self.get_parameter('heartbeat_timeout_s').value
        )
        # 超过该时间没有收到心跳后，删除旧记录以保持 /fleet/members 简洁。
        self.stale_remove_s = float(
            self.get_parameter('stale_remove_s').value
        )
        # 对重复实例告警做节流，避免日志被持续刷屏。
        self.duplicate_warning_interval_s = float(
            self.get_parameter('duplicate_warning_interval_s').value
        )

        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        publish_period_s = 1.0 / max(publish_rate_hz, 0.1)

        # members 以 vehicle_id 为键，保存该载体最近一次合法心跳。
        self.members = {}
        self.create_subscription(
            FleetMember, '/fleet/heartbeats', self._on_heartbeat, 50
        )
        self.pub = self.create_publisher(
            FleetMemberArray, '/fleet/members', 10
        )
        self.create_timer(publish_period_s, self._publish_members)
        self.get_logger().info(
            'fleet registry publishing /fleet/members at %.2f Hz'
            % (1.0 / publish_period_s)
        )

    def _now_seconds(self):
        """返回 ROS 时钟下的当前秒数，便于计算心跳超时。"""
        return self.get_clock().now().nanoseconds * 1e-9

    def _should_warn_duplicate(self, record, now_s, instance_id):
        """同 vehicle_id 但 instance_id 不同时，严格判定为重复实例。"""
        warning_ready = (
            now_s - record.last_duplicate_warning_s
            >= self.duplicate_warning_interval_s
        )
        return (
            bool(instance_id)
            and bool(record.heartbeat.instance_id)
            and record.heartbeat.instance_id != instance_id
            and warning_ready
        )

    def _on_heartbeat(self, msg):
        """处理单条心跳：校验身份、注册新成员或更新已有成员。"""
        vehicle_id = msg.vehicle_id.strip()
        if not vehicle_id:
            self.get_logger().warn('ignored heartbeat with empty vehicle_id')
            return

        instance_id = msg.instance_id.strip()
        if not instance_id:
            self.get_logger().warn(
                'ignored heartbeat for %s with empty instance_id'
                % vehicle_id
            )
            return

        now_s = self._now_seconds()
        msg = copy.deepcopy(msg)
        msg.vehicle_id = vehicle_id
        msg.instance_id = instance_id
        msg.online = True

        record = self.members.get(vehicle_id)
        if record is None:
            self.members[vehicle_id] = MemberRecord(msg, now_s)
            self.get_logger().info('registered fleet member %s' % vehicle_id)
            return

        # 严格重复判定：同一个 vehicle_id 对应到不同的 instance_id。
        if self._should_warn_duplicate(record, now_s, instance_id):
            self.get_logger().warn(
                'duplicate fleet member id: %s (instance_id %s vs %s)'
                % (
                    vehicle_id,
                    record.heartbeat.instance_id,
                    instance_id,
                )
            )
            record.last_duplicate_warning_s = now_s

        if record.heartbeat.vehicle_type != msg.vehicle_type:
            self.get_logger().warn(
                'fleet member %s changed vehicle_type from %d to %d'
                % (
                    vehicle_id,
                    record.heartbeat.vehicle_type,
                    msg.vehicle_type,
                )
            )

        record.heartbeat = msg
        record.last_seen_s = now_s

    def _publish_members(self):
        """周期发布成员列表，并在发布前更新在线/离线/过期删除状态。"""
        now_s = self._now_seconds()
        array = FleetMemberArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.header.frame_id = 'map'

        expired_ids = []
        for vehicle_id in sorted(self.members):
            record = self.members[vehicle_id]
            age_s = now_s - record.last_seen_s

            # 超过 stale_remove_s 的成员不再发布，避免列表长期保留死节点。
            if age_s > self.stale_remove_s:
                expired_ids.append(vehicle_id)
                continue

            member = copy.deepcopy(record.heartbeat)
            member.header.stamp = array.header.stamp
            # 超过 heartbeat_timeout_s 但未过期删除的成员会显示为离线。
            member.online = age_s <= self.heartbeat_timeout_s
            array.members.append(member)

        for vehicle_id in expired_ids:
            del self.members[vehicle_id]
            self.get_logger().info(
                'removed stale fleet member %s' % vehicle_id
            )

        self.pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = FleetRegistry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()