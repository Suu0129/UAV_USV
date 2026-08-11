# uav_usv_gazebo

Ownership: simulation environment team.

This package owns the runnable maritime world, environmental models, weather,
coastline wrapper, and Gazebo system plugins. Control and mission nodes remain
in `uav_usv_sim`.

## Contents

- `worlds/default.sdf`: complete ocean environment with coastline, weather,
  fog, wind field, obstacles, moving vessels, and offshore facilities.
- `worlds/vrx_sydney_regatta_custom.sdf`: isolated VRX-style Sydney Regatta
  environment owned by this package, with the custom platform, reefs, harbor,
  lighthouses, buoys, and animated full-ocean wave surface.
- `plugins/BoatWaveFollower.cc`: wave-following motion for boats and floating objects.
- `plugins/DroneDeckFollower.cc`: parked-UAV deck attachment system.
- `config/sydney_coast.model.*`: local wrapper for the Sydney Regatta coastline.
- `models/simple_boat`: sensor-equipped USV and UAV landing deck.
- `models/waves`: animated Gerstner-wave surface.
- `models/medium_buoy` and `models/green_channel_buoy`: swaying channel marks.
- `models/target_vessel`: automatically moving maritime traffic vessel.

- `models/shore_platform`: collidable shoreline UAV helipad with an access pier.
- `models/rock_outcrop`: collidable marine rock cluster for obstacle courses.
- `models/green_channel_buoy`: illuminated starboard channel mark.
- `models/aquaculture_cage`: floating net pen with submerged net walls.
- `models/floating_barrel`: weathered oil-drum obstacle.
- `models/life_raft`: abandoned inflatable emergency raft.
- `models/driftwood`: floating logs and broken planks.
- `models/marina_pier`: illuminated T-head timber pier.
- `models/offshore_wind_turbine`: rotating offshore wind turbine with warning lights.
- `models/harbor_breakwater`: illuminated U-shaped harbor and concrete quay.
- `models/harbor_tug`: moving rescue tug with particle wake.
- `models/fishing_boat`: moving fishing vessel with outriggers and particle wake.
- `models/person_overboard`: floating casualty for rescue-perception tests.

## Run

This workspace currently targets ROS 2 Jazzy and Gazebo Harmonic 8.

```bash
cd ~/UAV_USV
source /opt/ros/jazzy/setup.bash
colcon build --packages-select uav_usv_gazebo
source install/setup.bash
ros2 run uav_usv_gazebo run_gz_world.sh
```

## USV-M1500 wave buoyancy and differential thrust

`USVWaveBuoyancyPlugin` applies forces at eight points distributed over the
two M1500 hulls. Three analytic wave components provide local water height;
point-to-point height differences create heave, pitch and roll without writing
pose commands. The animated sea stays visual-only and `heterogeneous_332.sdf`
does not contain a hard ocean collision plane.

Build and start the world:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to uav_usv_bringup --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash

export PX4_DIR=/path/to/PX4-Autopilot
export GZ_SIM_RESOURCE_PATH="$(ros2 pkg prefix uav_usv_gazebo)/share/uav_usv_gazebo/models:$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(ros2 pkg prefix uav_usv_gazebo)/lib/uav_usv_gazebo/plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
ros2 run uav_usv_gazebo run_gz_world.sh heterogeneous_332.sdf
```

In another terminal, bridge the three boats and start their `cmd_vel`
controllers. The world already contains the boats, so spawning remains off:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch uav_usv_gazebo spawn_usv_m1500_fleet.launch.py spawn:=false

# Forward motion; publish continuously so the 0.5 s watchdog stays active.
ros2 topic pub -r 10 /USV_M15001/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

Tune `sea_level`, wave amplitude / wavelength / speed, equilibrium depth and
damping in `models/usv_m1500_sensor_boat/model.sdf`, then rerun
`scripts/create_usv_m1500_demo_variants.py`. `enable_debug` is false by
default; enabling it prints a throttled force and wetness diagnostic without
adding visual markers.

The engineering-scale model uses 35 kg, 0.10 m equilibrium immersion,
0.15 m maximum sampled depth, linear damping `20 50 300` and angular damping
`100 100 15`. Its three wave components are `(A, wavelength, angular speed)` =
`(0.05, 10, 0.36)`, `(0.025, 5, 0.45)` and `(0.0125, 2.5, 0.54)`; an 8 s ramp
avoids an impulsive load at startup. The 6x fleet generator scales mass,
geometry and damping consistently, producing 7560 kg and wave amplitudes
`0.30 / 0.15 / 0.075 m` in `heterogeneous_332`.

If a boat sinks, first verify `total_mass` equals the sum of link masses, then
reduce `equilibrium_depth` slightly. If it rises too high, reduce wave
amplitudes or `max_submerge_depth`. For oscillation, increase the Z component
of `linear_damping` and the roll / pitch components of `angular_damping`;
reduce them if surge or steering becomes too sluggish. Keep the hard ocean
collision disabled: shoreline and hull collisions still handle obstacle
contacts.

Run the isolated VRX-style world without changing the default world:

```bash
ros2 run uav_usv_gazebo run_gz_world.sh vrx_sydney_regatta_custom
```

## VRX 水面实验副本

`worlds/heterogeneous_332_vrx_water.sdf` 是当前主世界
`worlds/heterogeneous_332.sdf` 的独立副本。副本使用 VRX Gazebo 8 的
Pierson–Moskowitz 波场、`WaveVisual` Gerstner 波面材质，以及 Gazebo 原生
Buoyancy / Hydrodynamics 系统；原主世界没有被修改。
VRX 实现来自 [Open Source Robotics Foundation 的 VRX 项目](https://github.com/osrf/vrx)，
与本工作区的 Gazebo Sim 8 ABI 对齐。

准备好 PX4 后，可直接启动完整的 3 UAV / 3 USV 预览：

```bash
source install/setup.bash
export PX4_DIR=/home/dji/PX4-Autopilot  # 按本机路径调整
ros2 run uav_usv_gazebo run_vrx_water_preview.sh
```

可用环境变量调整预览：`UAV_USV_X500_SCALE`（默认 `12`）、
`UAV_USV_CAMERA_WIDTH`（默认 `320`）、`UAV_USV_CAMERA_HEIGHT`（默认 `180`）、
`UAV_USV_CAMERA_RATE`（默认 `20`）和 `GZ_SIM_ARGS`（默认 `-r`）。

副本保留原有船舶控制和波浪跟随器，同时增加水动力阻尼，便于先观察视觉
和运行稳定性；若要做严格的物理水面实验，下一步可关闭旧的
`BoatWaveFollower` 位姿覆盖并重新标定船体浮力参数。

PX4 asset synchronization is also owned by this package:

```bash
export PX4_DIR=/path/to/PX4-Autopilot
ros2 run uav_usv_gazebo sync_to_px4.sh
```

The first run may download the Sydney Regatta coastline into
`/var/tmp/UAV_USV_gz_fuel` and generate local assets under
`/var/tmp/UAV_USV_assets`.

## 第一阶段任务

本包负责海面世界、动态目标船和标准测试场景。
