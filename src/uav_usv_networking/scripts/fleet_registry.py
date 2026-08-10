#!/usr/bin/env python3
import copy
from dataclasses import dataclass
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from uav_usv_interfaces.msg import FleetMember
from uav_usv_interfaces.msg import FleetMemberArray
from uav_usv_interfaces.srv import RegisterFleetMember
from uav_usv_interfaces.srv import UnregisterFleetMember


@dataclass
class MemberRecord:
    """注册表内部保存的单个成员状态。"""

    heartbeat: FleetMember
    last_seen_s: float
    active_instance_id: str
    last_duplicate_warning_s: float = 0.0


class FleetRegistry(Node):
    """维护当前编队成员的注册状态、在线状态和成员列表。"""

    def __init__(self):
        super().__init__("fleet_registry")

        # 时间参数控制成员从在线、离线到删除的状态流转。
        self.declare_parameter("heartbeat_timeout_s", 3.0)
        self.declare_parameter("stale_remove_s", 10.0)
        self.declare_parameter("publish_rate_hz", 2.0)
        self.declare_parameter("duplicate_warning_interval_s", 5.0)

        # 超过该时间没有收到心跳后，将已知载体标记为离线。
        self.heartbeat_timeout_s = float(
            self.get_parameter("heartbeat_timeout_s").value
        )
        # 超过该时间没有收到心跳后，删除旧记录以保持 /fleet/members 简洁。
        self.stale_remove_s = float(
            self.get_parameter("stale_remove_s").value
        )
        # 对重复实例告警做节流，避免日志被持续刷屏。
        self.duplicate_warning_interval_s = float(
            self.get_parameter("duplicate_warning_interval_s").value
        )

        publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        publish_period_s = 1.0 / max(publish_rate_hz, 0.1)

        # 所有成员表访问都走这把锁，保证注册服务中的检查与写入原子完成。
        self.registry_lock = threading.Lock()
        # members 以 vehicle_id 为键，保存已经注册成功的活动实例。
        self.members = {}

        self.create_service(
            RegisterFleetMember,
            "/fleet/register_member",
            self._handle_register_member,
        )
        self.create_service(
            UnregisterFleetMember,
            "/fleet/unregister_member",
            self._handle_unregister_member,
        )
        self.create_subscription(
            FleetMember, "/fleet/heartbeats", self._on_heartbeat, 50
        )
        self.pub = self.create_publisher(
            FleetMemberArray, "/fleet/members", 10
        )
        self.create_timer(publish_period_s, self._publish_members)
        self.get_logger().info(
            "fleet registry publishing /fleet/members at %.2f Hz"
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
            and bool(record.active_instance_id)
            and record.active_instance_id != instance_id
            and warning_ready
        )

    def _is_record_stale(self, record, now_s):
        """注册记录超过清理阈值后，允许新实例接管同一个 vehicle_id。"""
        return (now_s - record.last_seen_s) > self.stale_remove_s

    def _make_placeholder_heartbeat(self, vehicle_id, instance_id, vehicle_type):
        """注册成功后先放入占位记录，确保同 ID 并发注册时只能成功一个。"""
        msg = FleetMember()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.vehicle_id = vehicle_id
        msg.instance_id = instance_id
        msg.vehicle_type = vehicle_type
        msg.online = False
        return msg

    def _handle_register_member(self, request, response):
        """原子处理注册请求：锁内完成检查和写表，避免同 ID 并发抢占。"""
        vehicle_id = request.vehicle_id.strip()
        instance_id = request.instance_id.strip()
        vehicle_type = request.vehicle_type

        if not vehicle_id:
            response.accepted = False
            response.reason = "vehicle_id is empty"
            return response

        if not instance_id:
            response.accepted = False
            response.reason = "instance_id is empty"
            return response

        now_s = self._now_seconds()
        with self.registry_lock:
            record = self.members.get(vehicle_id)
            if record is None:
                self.members[vehicle_id] = MemberRecord(
                    heartbeat=self._make_placeholder_heartbeat(
                        vehicle_id, instance_id, vehicle_type
                    ),
                    last_seen_s=now_s,
                    active_instance_id=instance_id,
                )
                response.accepted = True
                response.reason = "registered"
                self.get_logger().info(
                    "registered fleet member %s (instance_id=%s)"
                    % (vehicle_id, instance_id)
                )
                return response

            if record.active_instance_id == instance_id:
                response.accepted = True
                response.reason = "already registered"
                return response

            if self._is_record_stale(record, now_s):
                self.get_logger().warn(
                    "reclaimed stale fleet member %s from instance_id=%s"
                    % (vehicle_id, record.active_instance_id)
                )
                self.members[vehicle_id] = MemberRecord(
                    heartbeat=self._make_placeholder_heartbeat(
                        vehicle_id, instance_id, vehicle_type
                    ),
                    last_seen_s=now_s,
                    active_instance_id=instance_id,
                )
                response.accepted = True
                response.reason = "registered after stale takeover"
                return response

            if self._should_warn_duplicate(record, now_s, instance_id):
                self.get_logger().warn(
                    "rejected duplicate fleet member id: %s "
                    "(active instance_id=%s, requested instance_id=%s)"
                    % (
                        vehicle_id,
                        record.active_instance_id,
                        instance_id,
                    )
                )
                record.last_duplicate_warning_s = now_s

            response.accepted = False
            response.reason = (
                "vehicle_id already owned by another live instance"
            )
            return response

    def _handle_unregister_member(self, request, response):
        """只允许当前持有者注销自己的 vehicle_id，避免误删别人的注册记录。"""
        vehicle_id = request.vehicle_id.strip()
        instance_id = request.instance_id.strip()

        with self.registry_lock:
            record = self.members.get(vehicle_id)
            if record is None:
                response.accepted = True
                response.reason = "already removed"
                return response

            if record.active_instance_id != instance_id:
                response.accepted = False
                response.reason = "instance_id mismatch"
                return response

            del self.members[vehicle_id]
            response.accepted = True
            response.reason = "unregistered"

        self.get_logger().info(
            "unregistered fleet member %s (instance_id=%s)"
            % (vehicle_id, instance_id)
        )
        return response

    def _on_heartbeat(self, msg):
        """只接收已注册实例的心跳，未注册或冒用实例会被直接丢弃。"""
        vehicle_id = msg.vehicle_id.strip()
        if not vehicle_id:
            self.get_logger().warn("ignored heartbeat with empty vehicle_id")
            return

        instance_id = msg.instance_id.strip()
        if not instance_id:
            self.get_logger().warn(
                "ignored heartbeat for %s with empty instance_id"
                % vehicle_id
            )
            return

        now_s = self._now_seconds()
        msg = copy.deepcopy(msg)
        msg.vehicle_id = vehicle_id
        msg.instance_id = instance_id
        msg.online = True

        with self.registry_lock:
            record = self.members.get(vehicle_id)
            if record is None:
                self.get_logger().warn(
                    "ignored heartbeat from unregistered member %s"
                    % vehicle_id
                )
                return

            # 只允许注册成功的活动实例继续发布心跳。
            if self._should_warn_duplicate(record, now_s, instance_id):
                self.get_logger().warn(
                    "ignored heartbeat from duplicate fleet member id: %s "
                    "(active instance_id=%s, heartbeat instance_id=%s)"
                    % (
                        vehicle_id,
                        record.active_instance_id,
                        instance_id,
                    )
                )
                record.last_duplicate_warning_s = now_s
                return

            if record.active_instance_id != instance_id:
                return

            if record.heartbeat.vehicle_type != msg.vehicle_type:
                self.get_logger().warn(
                    "fleet member %s changed vehicle_type from %d to %d"
                    % (
                        vehicle_id,
                        record.heartbeat.vehicle_type,
                        msg.vehicle_type,
                    )
                )

            record.active_instance_id = instance_id
            record.heartbeat = msg
            record.last_seen_s = now_s

    def _publish_members(self):
        """周期发布成员列表，并在锁内维护在线、离线和过期删除状态。"""
        now_s = self._now_seconds()
        array = FleetMemberArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.header.frame_id = "map"

        expired_ids = []
        snapshot = []
        with self.registry_lock:
            for vehicle_id in sorted(self.members):
                record = self.members[vehicle_id]
                age_s = now_s - record.last_seen_s

                # 超过 stale_remove_s 的成员会被回收，给后续同 ID 注册腾位。
                if age_s > self.stale_remove_s:
                    expired_ids.append(vehicle_id)
                    continue

                member = copy.deepcopy(record.heartbeat)
                member.header.stamp = array.header.stamp
                # 超过 heartbeat_timeout_s 但未过期删除的成员显示为离线。
                member.online = age_s <= self.heartbeat_timeout_s
                snapshot.append(member)

            for vehicle_id in expired_ids:
                del self.members[vehicle_id]

        array.members.extend(snapshot)

        for vehicle_id in expired_ids:
            self.get_logger().info(
                "removed stale fleet member %s" % vehicle_id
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


if __name__ == "__main__":
    main()