# uav_usv_networking

第一阶段多机艇组网基础包，用于模拟 UAV/USV 心跳并生成在线成员列表。

## 节点

- `mock_fleet_member`：向 `/fleet/heartbeats` 发布一个模拟成员心跳。
- `fleet_registry`：订阅 `/fleet/heartbeats`，维护成员状态并发布 `/fleet/members`。

## 启动

```bash
ros2 launch uav_usv_networking phase1_fleet_demo.launch.py \
  uav_count:=2 \
  usv_count:=2
```

## 验收检查

```bash
ros2 topic hz /fleet/heartbeats
ros2 topic echo /fleet/members
```

该包依赖公共接口包提供 `uav_usv_interfaces/msg/FleetMember` 和
`uav_usv_interfaces/msg/FleetMemberArray`。
