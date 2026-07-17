from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_int(context, name):
    """读取 launch 参数并转换成整数。"""
    return int(LaunchConfiguration(name).perform(context))


def _as_float(context, name):
    """读取 launch 参数并转换成浮点数。"""
    return float(LaunchConfiguration(name).perform(context))


def _create_member_node(vehicle_id, vehicle_type, x, y, heartbeat_rate_hz,
                        drop_rate, delay_ms):
    """创建一个带命名空间的模拟成员节点。"""
    return Node(
        package='uav_usv_networking',
        executable='mock_fleet_member',
        namespace=vehicle_id,   
        name='mock_fleet_member',
        output='screen',
        parameters=[{
            'vehicle_id': vehicle_id,
            'vehicle_type': vehicle_type,
            'heartbeat_rate_hz': heartbeat_rate_hz,
            'initial_x': float(x),
            'initial_y': float(y),
            'drop_rate': drop_rate,
            'delay_ms': delay_ms,
        }],
    )


def _launch_setup(context, *args, **kwargs):
    """根据 uav_count 和 usv_count 动态生成所有演示节点。"""
    uav_count = _as_int(context, 'uav_count')
    usv_count = _as_int(context, 'usv_count')
    heartbeat_timeout_s = _as_float(context, 'heartbeat_timeout_s')
    stale_remove_s = _as_float(context, 'stale_remove_s')
    heartbeat_rate_hz = _as_float(context, 'heartbeat_rate_hz')
    drop_rate = _as_float(context, 'drop_rate')
    delay_ms = _as_int(context, 'delay_ms')
    """ 创建一个ROS2节点的启动配置对象,它定义了一个名为 fleet_registry 的节点，并将其放入一个列表中 """
    nodes = [
        Node(
            package='uav_usv_networking',
            executable='fleet_registry',
            name='fleet_registry',#节点在ROS系统中唯一的名字
            output='screen',
            parameters=[{
                'heartbeat_timeout_s': heartbeat_timeout_s,
                'stale_remove_s': stale_remove_s,
                'publish_rate_hz': 2.0,
            }],
        )
    ]

    # 按数量生成 uav_01、uav_02 ...，每个成员使用独立命名空间。
    for index in range(uav_count):
        vehicle_id = 'uav_%02d' % (index + 1)
        nodes.append(
            _create_member_node(
                vehicle_id,
                'uav',
                x=0.0,
                y=5.0 * index,
                heartbeat_rate_hz=heartbeat_rate_hz,
                drop_rate=drop_rate,
                delay_ms=delay_ms,
            )
        )

    # 按数量生成 usv_01、usv_02 ...，位置与 UAV 错开便于观察。
    for index in range(usv_count):
        vehicle_id = 'usv_%02d' % (index + 1)
        nodes.append(
            _create_member_node(
                vehicle_id,
                'usv',
                x=10.0,
                y=5.0 * index,
                heartbeat_rate_hz=heartbeat_rate_hz,
                drop_rate=drop_rate,
                delay_ms=delay_ms,
            )
        )

    return nodes


def generate_launch_description():
    """返回 ROS2系统可执行的LaunchDescription,存储在自己的内部数据结构。"""
    return LaunchDescription([
        DeclareLaunchArgument('uav_count', default_value='2'),
        DeclareLaunchArgument('usv_count', default_value='2'),
        DeclareLaunchArgument('heartbeat_timeout_s', default_value='3.0'),#3s没收到离线
        DeclareLaunchArgument('stale_remove_s', default_value='10.0'),#10s后移除离线节点
        DeclareLaunchArgument('heartbeat_rate_hz', default_value='2.0'),#心跳频率
        DeclareLaunchArgument('drop_rate', default_value='0.0'),#心跳的概率
        DeclareLaunchArgument('delay_ms', default_value='0'),#消息发布前的模拟延迟
        OpaqueFunction(function=_launch_setup),#_launch_setup返回值列表中的元素必须是 Action 对象
    ])