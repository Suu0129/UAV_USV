# uav_usv_gazebo

本包负责 Gazebo 世界、地形、海面任务设施和环境模型。Catalina 湖湾追捕场景已从
`uav_usv_sim` 迁移到本包；本次迁移不修改其它 ROS 2 包。

## Catalina 湖湾追捕场景

场景文件为 `worlds/catalina_pursuit.sdf`，包含 Catalina 地形、唯一
`Unified_Sea_Surface`、Gerstner 波浪、三层无人机平台、岸边基站、岸边碰撞边界、
浮标、礁石、灯塔、无人艇避障物和任务点。模型与地形资源全部位于本包的
`models/` 目录，启动时不依赖 `uav_usv_sim` 的资源路径。

构建并启动：

```bash
cd /home/ssy/UAV_USV
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select uav_usv_gazebo
source install/setup.bash
ros2 launch uav_usv_gazebo catalina_pursuit.launch.py
```

也可以直接启动 SDF：

```bash
GZ_SIM_RESOURCE_PATH="$PWD/install/uav_usv_gazebo/share/uav_usv_gazebo/models" \
  gz sim -r "$PWD/install/uav_usv_gazebo/share/uav_usv_gazebo/worlds/catalina_pursuit.sdf"
```

使用其它世界时传入绝对路径：

```bash
ros2 launch uav_usv_gazebo catalina_pursuit.launch.py \
  world:=/absolute/path/to/world.sdf
```
