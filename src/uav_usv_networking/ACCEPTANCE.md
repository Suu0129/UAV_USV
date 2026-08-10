# uav_usv_networking 验收说明

本文档对应《第一阶段五人并行开发任务书》中成员 D 当前已经实现的 networking 功能验收。

当前实现不再是“节点启动后直接发心跳”，而是“先向注册中心申请注册，注册成功后才允许发布 `/fleet/heartbeats`”。

## 1. 验收范围

本次验收覆盖以下能力：

1. `fleet_registry` 正常启动，并提供注册服务与注销服务。
2. `mock_fleet_member` 只有在注册成功后才开始发布心跳。
3. `/fleet/members` 能稳定发布当前编队成员列表。
4. 成员停止心跳后，会先离线，再在超时后被移除。
5. 同一个 `vehicle_id` 不能被两个存活进程同时注册成功。
6. 重复 ID 进程会在注册阶段被拒绝，而不是先发心跳再事后告警。

## 2. 前置条件

执行验收前，需要先编译并加载工作区：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
colcon build --packages-select uav_usv_interfaces uav_usv_networking --symlink-install
source install/setup.bash
```

期望结果：

- `uav_usv_interfaces` 编译成功。
- `uav_usv_networking` 编译成功。
- 可以执行下面两个命令：

```bash
ros2 run uav_usv_networking fleet_registry
ros2 run uav_usv_networking mock_fleet_member
```

## 3. 接口验收

先确认注册中心已经暴露服务接口。

终端 1：启动注册中心

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking fleet_registry --ros-args \
  -p heartbeat_timeout_s:=3.0 \
  -p stale_remove_s:=10.0
```

终端 2：查看服务列表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service list | grep /fleet/
```

期望结果：

- 能看到 `/fleet/register_member`
- 能看到 `/fleet/unregister_member`

## 4. 基础启动验收

这一部分验证“唯一 ID 成员可以正常注册并开始发心跳”。

终端 1：启动演示

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch uav_usv_networking phase1_fleet_demo.launch.py \
  uav_count:=2 \
  usv_count:=2
```

终端 2：查看成员列表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /fleet/members
```

终端 3：查看心跳频率

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /fleet/heartbeats
```

期望结果：

- 注册中心日志中能看到 `uav_01`、`uav_02`、`usv_01`、`usv_02` 的注册成功日志。
- `/fleet/members` 中能看到 4 个成员。
- 每个成员的 `online` 为 `true`。
- `/fleet/heartbeats` 持续有数据。
- 4 个成员都按默认 `2 Hz` 发心跳时，汇总频率通常接近 `8 Hz`。

## 5. 在线、离线、过期删除验收

这一部分建议分开启动节点，方便单独停止某一个成员。

终端 1：启动注册中心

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
  -p vehicle_type:=uav
```

终端 3：启动 `usv_01`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=usv_01 \
  -p vehicle_type:=usv
```

终端 4：观察成员列表

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /fleet/members
```

### 5.1 离线判定

停止 `uav_01` 所在终端。

期望结果：

- 大约 3 秒后，`uav_01.online` 变为 `false`。
- `usv_01` 仍保持 `online: true`。

### 5.2 过期删除

保持 `uav_01` 不重启。

期望结果：

- 大约 10 秒后，`uav_01` 从 `/fleet/members` 中消失。
- 注册中心日志出现移除过期成员的日志。

### 5.3 重新注册

重新启动 `uav_01`：

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=uav_01 \
  -p vehicle_type:=uav
```

期望结果：

- `uav_01` 再次注册成功。
- `/fleet/members` 中重新出现 `uav_01`。
- `uav_01.online` 恢复为 `true`。

## 6. 重复 ID 拒绝验收

这是当前方案最关键的验收项。

目标是验证：

- 同一个 `vehicle_id` 同时只允许一个存活实例注册成功。
- 第二个重复实例会在注册阶段被拒绝。
- 被拒绝的实例不会开始发布心跳。

终端 1：启动注册中心

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking fleet_registry
```

终端 2：启动第一个 `usv_01`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=usv_01 \
  -p vehicle_type:=usv
```

终端 3：再次启动第二个 `usv_01`

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=usv_01 \
  -p vehicle_type:=usv
```

期望结果：

- 第一个 `usv_01` 日志显示注册成功，并开始发布心跳。
- 第二个 `usv_01` 日志显示注册被拒绝。
- 注册中心日志显示重复 ID 被拒绝，而不是被接受覆盖。
- `/fleet/members` 中始终只保留一个 `usv_01`。

建议重点观察的日志样式：

```text
registered fleet member usv_01 (...)
rejected duplicate fleet member id: usv_01 (...)
register rejected for usv_01: vehicle_id already owned by another live instance
```

## 7. 未注册心跳拦截验收

这一项是逻辑验收，目的是确认注册中心不会接受未注册实例的心跳。

由于当前 `mock_fleet_member` 已经实现为“注册成功后才发心跳”，正常情况下不会出现未注册心跳。

因此这里的验收标准是：

- 重复 ID 的第二个成员在注册失败后，不会进入正常发心跳状态。
- 注册中心不会把重复实例覆盖成当前活动成员。

如果需要更严格地做白盒测试，可以后续单独写一个绕过注册服务的测试节点，直接向 `/fleet/heartbeats` 发消息，验证注册中心会打印：

```text
ignored heartbeat from unregistered member ...
```

## 8. 异常网络参数验收

当前 `mock_fleet_member` 还支持模拟丢包和固定延迟。

终端 1：启动注册中心

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_usv_networking fleet_registry
```

终端 2：启动带异常参数的成员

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

终端 3：观察心跳频率

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /fleet/heartbeats
```

期望结果：

- 心跳频率低于理论 `2 Hz`。
- 如果丢包比例较高，成员可能短暂离线再恢复。
- 固定延迟增大后，成员状态更新会更滞后。



## 9. 常见问题

### 9.1 看不到注册服务

检查：

```bash
ros2 node list
ros2 service list | grep /fleet/
```

如果没有 `/fleet/register_member`，说明 `fleet_registry` 没有正常启动。

### 9.2 成员没有开始发心跳

检查成员节点日志。

如果日志里出现：

```text
register service /fleet/register_member is unavailable
```

说明注册中心未启动或尚未就绪。

如果日志里出现：

```text
register rejected for ...
```

说明该 `vehicle_id` 已被其他存活实例占用。

### 9.3 `/fleet/members` 中成员不消失

检查 `stale_remove_s` 参数。

默认逻辑是：

- 先在 `heartbeat_timeout_s` 后标为离线
- 再在 `stale_remove_s` 后彻底移除