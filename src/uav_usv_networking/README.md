# uav_usv_networking

`uav_usv_networking` 是第一阶段 UAV/USV 编队组网基础模块，负责模拟编队成员注册、心跳发布、成员状态汇总，以及重复 `vehicle_id` 的注册拦截。

当前实现的核心目标不是“谁都可以直接发心跳”，而是：

- 成员节点先向注册中心申请注册
- 注册成功后才允许发布 `/fleet/heartbeats`
- 注册中心统一维护 `/fleet/members`
- 同一个 `vehicle_id` 同时只允许一个存活实例注册成功

这套机制主要用于第一阶段联调、验收和后续任务模块对接。

## 1. 模块组成

本模块包含 3 个主要部分：

- `fleet_registry`
  负责编队成员注册、注销、心跳校验、在线离线判定和成员列表发布。
- `mock_fleet_member`
  用于模拟一个 UAV 或 USV 成员。节点启动后先注册，注册成功才开始发心跳。
- `phase1_fleet_demo.launch.py`
  用于一键拉起第一阶段组网演示，包括 1 个注册中心和若干模拟成员。

## 2. 设计目标

本模块重点解决以下问题：

1. 统一管理编队成员在线状态。
2. 为后续任务模块提供稳定的成员发现入口。
3. 避免两个进程冒用同一个 `vehicle_id` 同时工作。
4. 在单注册中心架构下，用原子注册保证“同 ID 只成功一个”。
5. 支持基础通信异常模拟，例如丢包和固定延迟。

## 3. 节点、话题、服务一览

### 3.1 节点

- `fleet_registry`
- `mock_fleet_member`

### 3.2 话题

- `/fleet/heartbeats`
  类型：`uav_usv_interfaces/msg/FleetMember`
  作用：已注册成员周期发布单体心跳。

- `/fleet/members`
  类型：`uav_usv_interfaces/msg/FleetMemberArray`
  作用：注册中心周期发布整个编队成员快照。

### 3.3 服务

- `/fleet/register_member`
  类型：`uav_usv_interfaces/srv/RegisterFleetMember`
  作用：成员启动时申请注册发布权。

- `/fleet/unregister_member`
  类型：`uav_usv_interfaces/srv/UnregisterFleetMember`
  作用：成员退出前主动释放 `vehicle_id` 占位。

## 4. 消息与服务结构

### 4.1 `FleetMember`

`FleetMember` 是单个成员心跳的核心消息，关键字段包括：

- `vehicle_id`
  载体逻辑编号，例如 `uav_01`、`usv_01`
- `instance_id`
  进程级实例编号，用于区分“同一艘船正常发心跳”和“另一个进程冒用同 ID”
- `vehicle_type`
  载体类型，通常为 UAV 或 USV
- `online`
  在 `/fleet/members` 中表示该成员当前是否在线
- `pose`
  当前位姿
- `twist`
  当前速度信息
- `battery_percentage`
  电量
- `current_task`
  当前任务描述

### 4.2 `FleetMemberArray`

用于发布整个编队成员列表，内部包含：

- `header`
- `members[]`

### 4.3 `RegisterFleetMember.srv`

请求：

```text
vehicle_id
instance_id
vehicle_type
```

响应：

```text
accepted
reason
```

### 4.4 `UnregisterFleetMember.srv`

请求：

```text
vehicle_id
instance_id
```

响应：

```text
accepted
reason
```

## 5. 系统拓扑图

下面这张图描述了当前 networking 模块中的节点、话题和服务关系。

```mermaid
flowchart LR
    M1["mock_fleet_member(uav_01 / usv_01 / ...)"]
    M2["mock_fleet_member(uav_02 / usv_02 / ...)"]
    R["fleet_registry"]
    HB["Topic: /fleet/heartbeats\nFleetMember"]
    MB["Topic: /fleet/members\nFleetMemberArray"]
    REG["Service: /fleet/register_member"]
    UNREG["Service: /fleet/unregister_member"]

    M1 -->|"register request"| REG
    M2 -->|"register request"| REG
    REG -->|"handled by"| R

    M1 -->|"unregister request"| UNREG
    M2 -->|"unregister request"| UNREG
    UNREG -->|"handled by"| R

    M1 -->|"heartbeat publish"| HB
    M2 -->|"heartbeat publish"| HB
    HB -->|"subscribe"| R
    R -->|"publish snapshot"| MB
```

## 6. 消息流转图

下面这张图描述一条成员从启动到出现在 `/fleet/members` 中的完整消息流。

```mermaid
sequenceDiagram
    participant Member as mock_fleet_member
    participant Registry as fleet_registry
    participant HB as /fleet/heartbeats
    participant MB as /fleet/members

    Member->>Registry: /fleet/register_member(vehicle_id, instance_id, vehicle_type)
    Registry-->>Member: accepted=true / false

    alt 注册成功
        Member->>HB: publish FleetMember heartbeat
        Registry->>Registry: 校验 vehicle_id + instance_id
        Registry->>Registry: 更新 members 表
        Registry->>MB: publish FleetMemberArray
    else 注册失败
        Member->>Member: 打印 warning
        Member->>Member: 不创建心跳定时器
        Member->>Member: 退出有效发布状态
    end
```

## 7. 注册与防重流程图

下面这张图描述注册中心在收到注册请求后的判定逻辑。

```mermaid
flowchart TD
    A["收到 /fleet/register_member 请求"] --> B["检查 vehicle_id 是否为空"]
    B -->|"是"| B1["拒绝: vehicle_id is empty"]
    B -->|"否"| C["检查 instance_id 是否为空"]
    C -->|"是"| C1["拒绝: instance_id is empty"]
    C -->|"否"| D["加锁 with registry_lock"]
    D --> E["查 members[vehicle_id]"]

    E -->|"不存在"| F["写入新记录并接受注册"]
    E -->|"存在且 instance_id 相同"| G["视为同一实例重复申请, 直接接受"]
    E -->|"存在且 instance_id 不同"| H["判断旧记录是否过期"]

    H -->|"已过期"| I["回收旧记录, 新实例接管"]
    H -->|"未过期"| J["拒绝注册, 记录重复 ID warning"]

    F --> K["释放锁"]
    G --> K
    I --> K
    J --> K
```

## 8. 成员状态流转图

注册中心维护的成员状态可以抽象成下面的状态流转。

```mermaid
flowchart TD
    A["注册成功"] --> B["收到持续心跳\nonline=true"]
    B --> C["超过 heartbeat_timeout_s\nonline=false"]
    C --> D["超过 stale_remove_s\n从 members 表删除"]
    D --> E["相同 vehicle_id 可重新注册"]
    B --> F["主动注销"]
    F --> D
```

## 9. 关键实现机制

### 9.1 原子注册

`fleet_registry` 内部维护：

- `vehicle_id -> active_instance_id`
- `vehicle_id -> last_seen_s`
- `vehicle_id -> heartbeat`

为了避免两个同 ID 进程几乎同时启动时都注册成功，注册中心使用：

```python
self.registry_lock = threading.Lock()
```

并在注册服务回调里用：

```python
with self.registry_lock:
```

把以下动作放在同一个临界区内完成：

1. 检查 `vehicle_id` 是否已被占用
2. 判断旧记录是否过期
3. 写入新实例记录或返回拒绝结果

这就是当前方案里的原子 `check-and-set`。

### 9.2 为什么不用只看 `vehicle_id`

如果只看 `vehicle_id`，注册中心无法区分：

- 同一实例正常持续发心跳
- 另一个新进程冒用了相同 `vehicle_id`

因此当前实现使用：

- `vehicle_id` 标识逻辑载体
- `instance_id` 标识具体进程实例

只有这样，注册中心才能严格识别“同 ID 不同实例”的冲突。

### 9.3 为什么要在注册阶段拦截

旧方案是：

- 节点先发心跳
- 注册中心事后发现重复 ID 再告警

当前方案改成：

- 节点先注册
- 注册成功后才允许发心跳
- 注册失败则不创建心跳定时器

这样重复 ID 会在源头被拦住，更符合“同一个成员只能有一个进程发布消息”的目标。

## 10. 启动方式

### 10.1 一键演示启动

```bash
cd ~/UAV_USV
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch uav_usv_networking phase1_fleet_demo.launch.py \
  uav_count:=2 \
  usv_count:=2
```

### 10.2 分开启动注册中心

```bash
ros2 run uav_usv_networking fleet_registry --ros-args \
  -p heartbeat_timeout_s:=3.0 \
  -p stale_remove_s:=10.0
```

### 10.3 单独启动一个模拟成员

```bash
ros2 run uav_usv_networking mock_fleet_member --ros-args \
  -p vehicle_id:=uav_01 \
  -p vehicle_type:=uav
```

## 11. 常用参数

### 11.1 `fleet_registry` 参数

- `heartbeat_timeout_s`
  多久没收到心跳就标记离线，默认 `3.0`
- `stale_remove_s`
  多久没收到心跳就彻底移除，默认 `10.0`
- `publish_rate_hz`
  `/fleet/members` 发布频率，默认 `2.0`
- `duplicate_warning_interval_s`
  重复 ID 告警节流周期，默认 `5.0`

### 11.2 `mock_fleet_member` 参数

- `vehicle_id`
- `instance_id`
- `vehicle_type`
- `heartbeat_rate_hz`
- `initial_x`
- `initial_y`
- `initial_z`
- `initial_yaw`
- `battery_percentage`
- `current_task`
- `drop_rate`
- `delay_ms`

## 12. 典型验收观察点

建议结合下面命令进行联调：

```bash
ros2 service list | grep /fleet/
ros2 topic hz /fleet/heartbeats
ros2 topic echo /fleet/members
```

### 12.1 正常场景

期望看到：

- `/fleet/register_member`
- `/fleet/unregister_member`
- 成员注册成功日志
- `/fleet/members` 中成员 `online: true`

### 12.2 重复 ID 场景

如果连续启动两个相同 `vehicle_id` 的成员，期望看到：

```text
registered fleet member usv_01 (...)
rejected duplicate fleet member id: usv_01 (...)
register rejected for usv_01: vehicle_id already owned by another live instance
```

## 13. 与其他模块的关系

这个模块本身不负责任务规划、控制决策或真实通信链路配置，它主要提供：

- 编队成员发现
- 成员在线状态汇总
- 第一阶段组网演示基础能力
- 对后续任务模块可复用的成员状态输入

因此它通常作为其他模块的底层基础设施使用。

## 14. 相关文档

- [ACCEPTANCE.md](/home/luoyj/UAV_USV/src/uav_usv_networking/ACCEPTANCE.md)