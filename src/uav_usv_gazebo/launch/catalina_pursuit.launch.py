"""启动 uav_usv_gazebo 包内的 Catalina 湖湾追捕场景。"""

import os
import shlex

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_name = "uav_usv_gazebo"
    package_share = get_package_share_directory(package_name)
    package_prefix = get_package_prefix(package_name)
    models_dir = os.path.join(package_share, "models")
    plugins_dir = os.path.join(package_prefix, "lib", package_name, "plugins")
    default_world = os.path.join(package_share, "worlds", "catalina_pursuit.sdf")

    def start_gazebo(context, *_args, **_kwargs):
        gz_args = shlex.split(LaunchConfiguration("gz_args").perform(context))
        world = LaunchConfiguration("world").perform(context)
        return [ExecuteProcess(cmd=["gz", "sim", *gz_args, world], output="screen")]

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("gz_args", default_value="-r"),
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[models_dir, os.pathsep, os.environ.get("GZ_SIM_RESOURCE_PATH", "")],
            ),
            SetEnvironmentVariable(
                name="GZ_SIM_SYSTEM_PLUGIN_PATH",
                value=[plugins_dir, os.pathsep, os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")],
            ),
            OpaqueFunction(function=start_gazebo),
        ]
    )
