# uav_usv_usv_control

Ownership: USV control team.

Future contents:

- `/cmd_vel` execution, speed and heading PID, command timeout, and emergency stop.
- Future left/right thruster allocation and vessel dynamics control.

The active Gazebo Twist and PID implementation remains in `uav_usv_sim`.

## Phase 1 member C node

`usv_cmd_vel_adapter` subscribes to `/usv_01/cmd_vel`, limits speed and acceleration, publishes the smoothed command to `/model/simple_boat/cmd_vel`, and publishes standard odometry/TF:

- `/usv_01/odom`
- `map -> odom`
- `odom -> usv_01/base_link`
- `/fleet/heartbeats`

Typical command:

```bash
ros2 run uav_usv_usv_control usv_cmd_vel_adapter \
  --ros-args \
  -p max_linear_speed_mps:=2.0 \
  -p max_angular_speed_rps:=0.8 \
  -p linear_acceleration_mps2:=0.5 \
  -p angular_acceleration_rps2:=0.5 \
  -p cmd_timeout_s:=1.0
```

Manual check:

```bash
ros2 topic pub --once /usv_01/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 1.0}, angular: {z: 0.2}}"
ros2 topic echo /usv_01/odom
ros2 run tf2_ros tf2_echo odom usv_01/base_link
```
