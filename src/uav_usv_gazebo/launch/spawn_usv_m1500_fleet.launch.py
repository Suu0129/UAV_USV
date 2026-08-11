"""Start isolated differential-thrust control for the three M1500 vessels.

The heterogeneous_332 world already includes all three boats, so ``spawn`` is
false by default.  Set ``spawn:=true`` only for a running world without them.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


VESSELS = (
    ('1', 'blue', 'USV-M15001', 'USV_M15001'),
    ('2', 'red', 'USV-M15002', 'USV_M15002'),
    ('3', 'green', 'USV-M15003', 'USV_M15003'),
)


def _as_float(context, name):
    return float(LaunchConfiguration(name).perform(context))


def _normalise_namespace(value):
    namespace = value.strip('/')
    if not namespace or '-' in namespace:
        raise RuntimeError(
            'ROS namespace must be non-empty and cannot contain hyphens; '
            'use names such as USV_M15001')
    return namespace


def _model_file(colour):
    return PathJoinSubstitution([
        FindPackageShare('uav_usv_gazebo'),
        'models', f'usv_m1500_demo_{colour}', 'model.sdf',
    ])


def _launch_setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in (
        '1', 'true', 'yes', 'on')
    controller_parameters = {
        'max_thrust': _as_float(context, 'max_thrust'),
        'thrust_gain': _as_float(context, 'thrust_gain'),
        'track_width': _as_float(context, 'track_width'),
        'control_rate': _as_float(context, 'control_rate'),
        'command_timeout': _as_float(context, 'command_timeout'),
        'use_sim_time': use_sim_time,
    }

    actions = []
    bridge_arguments = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    bridge_remappings = []
    for index, colour, model_name, gz_namespace in VESSELS:
        ros_namespace = _normalise_namespace(
            LaunchConfiguration(f'usv{index}_namespace').perform(context))
        actions.append(Node(
            package='ros_gz_sim', executable='create',
            name=f'spawn_usv_m1500_{index}', output='screen',
            condition=IfCondition(LaunchConfiguration('spawn')),
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-world', LaunchConfiguration('world'),
                '-file', _model_file(colour),
                '-name', model_name,
                '-allow_renaming', 'false',
                '-x', LaunchConfiguration(f'usv{index}_x'),
                '-y', LaunchConfiguration(f'usv{index}_y'),
                '-z', LaunchConfiguration(f'usv{index}_z'),
                '-Y', LaunchConfiguration(f'usv{index}_yaw'),
            ],
        ))

        parameters = dict(controller_parameters)
        parameters['namespace'] = ros_namespace
        actions.append(Node(
            package='uav_usv_gazebo',
            executable='usv_m1500_diff_thruster_controller.py',
            name=f'usv_m1500_diff_thruster_controller_{index}',
            namespace=ros_namespace,
            output='screen',
            parameters=[parameters],
        ))

        ros_prefix = f'/{ros_namespace}'
        gz_prefix = f'/{gz_namespace}'
        for side in ('left', 'right'):
            suffix = f'/{side}_thruster_cmd'
            bridge_arguments.append(
                gz_prefix + suffix +
                '@std_msgs/msg/Float64]gz.msgs.Double')
            bridge_remappings.append((gz_prefix + suffix, ros_prefix + suffix))

    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='usv_m1500_fleet_thruster_bridge', output='screen',
        arguments=bridge_arguments,
        remappings=bridge_remappings,
    ))
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('world', default_value='heterogeneous_332'),
        DeclareLaunchArgument('spawn', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('max_thrust', default_value='17280.0'),
        DeclareLaunchArgument('thrust_gain', default_value='12960.0'),
        DeclareLaunchArgument('track_width', default_value='4.56'),
        DeclareLaunchArgument('control_rate', default_value='50.0'),
        DeclareLaunchArgument('command_timeout', default_value='0.5'),
        DeclareLaunchArgument('usv1_namespace', default_value='USV_M15001'),
        DeclareLaunchArgument('usv1_x', default_value='-100.0'),
        DeclareLaunchArgument('usv1_y', default_value='-245.0'),
        DeclareLaunchArgument('usv1_z', default_value='0.03'),
        DeclareLaunchArgument('usv1_yaw', default_value='0.35'),
        DeclareLaunchArgument('usv2_namespace', default_value='USV_M15002'),
        DeclareLaunchArgument('usv2_x', default_value='-65.0'),
        DeclareLaunchArgument('usv2_y', default_value='-260.0'),
        DeclareLaunchArgument('usv2_z', default_value='0.03'),
        DeclareLaunchArgument('usv2_yaw', default_value='1.10'),
        DeclareLaunchArgument('usv3_namespace', default_value='USV_M15003'),
        DeclareLaunchArgument('usv3_x', default_value='-30.0'),
        DeclareLaunchArgument('usv3_y', default_value='-275.0'),
        DeclareLaunchArgument('usv3_z', default_value='0.03'),
        DeclareLaunchArgument('usv3_yaw', default_value='2.55'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
