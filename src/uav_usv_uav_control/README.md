# uav_usv_uav_control

Ownership: UAV and PX4 team.

Future contents:

- PX4 connection and Offboard state machine.
- Takeoff, waypoint flight, return-to-vessel, and moving-deck landing.
- Migration path from pymavlink to `px4_msgs`/uXRCE-DDS.

The active cooperative mission remains in `uav_usv_sim`.

## Phase 1 member B nodes

This package provides the single-UAV phase 1 interfaces:

- `uav_goal_executor` subscribes to `/uav_01/goal_pose`, connects to PX4 through `mavlink_url`, requests arm/takeoff, and streams smooth local position setpoints toward the latest goal.
- `mock_camera_detector` subscribes to `/simulation/ground_truth/targets` and publishes noisy camera-style target tracks on `/uav_01/perception/tracks` at 5 Hz.
- Both nodes publish the UAV heartbeat on `/fleet/heartbeats`. When the integration branch adds `FleetMember.msg`, the nodes publish that type automatically; until then they fall back to the existing `VehicleState` message.

Typical commands:

```bash
ros2 run uav_usv_uav_control mock_camera_detector
ros2 run uav_usv_uav_control uav_goal_executor \
  --ros-args \
  -p vehicle_id:=uav_01 \
  -p mavlink_url:=udp:127.0.0.1:14550 \
  -p takeoff_altitude_m:=8.0 \
  -p cruise_speed_mps:=2.0 \
  -p goal_timeout_s:=2.0
```
