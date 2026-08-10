"""Spawn and control one 6x USV-M1500 in Gazebo Harmonic.

Set ``spawn:=false`` when the vessel already exists in the selected world.
The ROS namespace may be remapped independently from the namespace embedded in
the SDF thruster plugins through ``gz_namespace``.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _as_float(context, name):
    return float(LaunchConfiguration(name).perform(context))


def _normalise_namespace(value):
    namespace = value.strip('/')
    if not namespace:
        raise RuntimeError('USV namespace must not be empty')
    if '-' in namespace:
        raise RuntimeError(
            'ROS 2 topic namespaces cannot contain hyphens; use USV_M15001 '
            'instead of USV-M15001')
    return namespace


def _launch_setup(context):
    namespace = _normalise_namespace(
        LaunchConfiguration('namespace').perform(context))
    gz_namespace = LaunchConfiguration('gz_namespace').perform(context).strip('/')
    model_name = LaunchConfiguration('model_name').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in (
        '1', 'true', 'yes', 'on')

    model_file = PathJoinSubstitution([
        FindPackageShare('uav_usv_gazebo'),
        'models', 'usv_m1500_demo_sensor_boat', 'model.sdf',
    ])
    spawn = Node(
        package='ros_gz_sim', executable='create',
        name='spawn_usv_m1500', output='screen',
        condition=IfCondition(LaunchConfiguration('spawn')),
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-world', LaunchConfiguration('world'),
            '-file', model_file,
            '-name', model_name,
            '-allow_renaming', 'false',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    controller = Node(
        package='uav_usv_gazebo',
        executable='usv_m1500_diff_thruster_controller.py',
        name='usv_m1500_diff_thruster_controller',
        namespace=namespace,
        output='screen',
        parameters=[{
            'namespace': namespace,
            'max_thrust': _as_float(context, 'max_thrust'),
            'thrust_gain': _as_float(context, 'thrust_gain'),
            'track_width': _as_float(context, 'track_width'),
            'control_rate': _as_float(context, 'control_rate'),
            'command_timeout': _as_float(context, 'command_timeout'),
            'use_sim_time': use_sim_time,
        }],
    )

    ros_prefix = f'/{namespace}'
    gz_prefix = f'/{gz_namespace}'
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name=f'{namespace.lower()}_thruster_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            gz_prefix + '/left_thruster_cmd@std_msgs/msg/Float64]gz.msgs.Double',
            gz_prefix + '/right_thruster_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        ],
        remappings=[
            (gz_prefix + '/left_thruster_cmd',
             ros_prefix + '/left_thruster_cmd'),
            (gz_prefix + '/right_thruster_cmd',
             ros_prefix + '/right_thruster_cmd'),
        ],
    )
    return [spawn, controller, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='heterogeneous_332'),
        DeclareLaunchArgument('spawn', default_value='true'),
        DeclareLaunchArgument('model_name', default_value='USV-M1500'),
        DeclareLaunchArgument('namespace', default_value='usv_m1500'),
        DeclareLaunchArgument('gz_namespace', default_value='usv_m1500'),
        DeclareLaunchArgument('x', default_value='-100.0'),
        DeclareLaunchArgument('y', default_value='-245.0'),
        DeclareLaunchArgument('z', default_value='0.03'),
        DeclareLaunchArgument('yaw', default_value='0.35'),
        DeclareLaunchArgument('max_thrust', default_value='17280.0'),
        DeclareLaunchArgument('thrust_gain', default_value='12960.0'),
        DeclareLaunchArgument('track_width', default_value='4.56'),
        DeclareLaunchArgument('control_rate', default_value='50.0'),
        DeclareLaunchArgument('command_timeout', default_value='0.5'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
