# uav_usv_networking 验收测试

本文档对应《第一阶段五人并行开发任务书》中成员 D 的验收要求。

## 1. 验收目标

需要验证以下内容：

1. 可以启动组网演示。
2. `/fleet/heartbeats` 持续发布心跳。
3. `/fleet/members` 中出现 `uav_01`、`uav_02`、`usv_01`、`usv_02`。
4. 停止一个模拟节点后，约 3 秒内被标记为离线。
5. 恢复该节点后，成员可以重新显示在线。
6. 可选地验证丢包和延迟参数生效。

## 2. 前置条件

在开始之前，必须先满足这两个条件：

1. `uav_usv_interfaces` 已提供以下消息：

```text
uav_usv_interfaces/msg/FleetMember
uav_usv_interfaces/msg/FleetMemberArray
```

2. 工作区可以成功编译：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
colcon build --packages-up-to uav_usv_networking --symlink-install
source install/setup.bash
```

如果接口消息还没有合入，下面的运行验收无法通过。

## 3. 快速验收

这一步对应任务书里的标准启动方式。

终端 1：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch uav_usv_networking phase1_fleet_demo.launch.py \
  uav_count:=2 \
  usv_count:=2
```

终端 2：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /fleet/heartbeats
```

期望结果：

- 心跳频率稳定，大约接近 `8 Hz`。
- 原因是默认有 4 个成员，每个成员默认 `2 Hz`。

终端 3：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /fleet/members
```

期望结果：

- 成员列表中包含 `uav_01`、`uav_02`、`usv_01`、`usv_02`。
- 每个成员的 `online` 应为 `true`。
- `header.frame_id` 应为 `map`。

## 4. 离线检测验收

为了更容易单独停止某一个成员，推荐在这个环节把注册表和成员节点分开启动。

终端 1：启动注册表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking fleet_registry --ros-args \
  -p heartbeat_timeout_s:=3.0 \
  -p stale_remove_s:=10.0
```

终端 2：启动 `uav_01`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=uav_01 \
  -p vehicle_type:=uav \
  -p heartbeat_rate_hz:=2.0 \
  -p initial_x:=0.0 \
  -p initial_y:=0.0
```

终端 3：启动 `uav_02`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=uav_02 \
  -p vehicle_type:=uav \
  -p heartbeat_rate_hz:=2.0 \
  -p initial_x:=0.0 \
  -p initial_y:=5.0
```

终端 4：启动 `usv_01`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=usv_01 \
  -p vehicle_type:=usv \
  -p heartbeat_rate_hz:=2.0 \
  -p initial_x:=10.0 \
  -p initial_y:=0.0
```

终端 5：启动 `usv_02`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=usv_02 \
  -p vehicle_type:=usv \
  -p heartbeat_rate_hz:=2.0 \
  -p initial_x:=10.0 \
  -p initial_y:=5.0
```

终端 6：观察成员列表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /fleet/members
```

### 4.1 离线测试

在 `uav_02` 所在终端按 `Ctrl+C` 停止节点。

期望结果：

- 大约 3 秒后，`/fleet/members` 中 `uav_02.online` 变为 `false`。
- 其他成员仍保持 `online: true`。

### 4.2 恢复测试

重新执行 `uav_02` 的启动命令。

期望结果：

- `uav_02` 重新出现在成员列表中。
- `uav_02.online` 恢复为 `true`。

### 4.3 过期删除测试

保持 `uav_02` 停止不重启。

期望结果：

- 大约 10 秒后，`uav_02` 从 `/fleet/members` 列表中消失。

## 5. 丢包与延迟验收

终端 1：启动注册表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking fleet_registry
```

终端 2：启动一个带异常参数的成员

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=uav_01 \
  -p vehicle_type:=uav \
  -p heartbeat_rate_hz:=2.0 \
  -p drop_rate:=0.5 \
  -p delay_ms:=300
```

终端 3：观察心跳

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /fleet/heartbeats
```

期望结果：

- 实际心跳频率低于理论 `2 Hz`。
- 如果 `drop_rate` 较高，成员可能短暂被标记离线后又恢复。
- `delay_ms` 增大后，心跳时间表现会更滞后。

## 6. 通过标准

满足以下条件即可认为成员 D 的任务通过验收：

1. `phase1_fleet_demo.launch.py` 能正常启动。
2. `/fleet/heartbeats` 有稳定数据。
3. `/fleet/members` 中能看到 4 个成员。
4. 停止单个成员后，约 3 秒显示离线。
5. 恢复成员后，能重新显示在线。
6. 长时间停止后，成员会被从列表中移除。

## 7. 常见问题

### 7.1 没有 `/fleet/heartbeats`

检查：

```bash
ros2 pkg executables uav_usv_networking
ros2 node list
ros2 topic list
```

### 7.2 没有 `/fleet/members`

检查：

```bash
ros2 topic info /fleet/heartbeats
ros2 topic echo /fleet/heartbeats
```

如果有心跳但没有成员列表，重点检查 `fleet_registry` 是否启动。

### 7.3 启动时报消息类型不存在

这通常表示公共接口还没有补上：

```text
FleetMember.msg
FleetMemberArray.msg
```

这不是成员 D 代码本身的逻辑错误，而是前置接口尚未完成。
