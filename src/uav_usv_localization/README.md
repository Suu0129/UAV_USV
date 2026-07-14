# uav_usv_localization

Ownership: localization and SLAM team.

Future contents:

- FAST-LIO/MID-360 integration.
- IMU and GNSS/RTK fusion.
- The sole production publishers for `map -> odom` and `odom -> base_link`.

Gazebo ground-truth TF remains available as a simulation fallback.

## Phase 1 member C node

`mock_lidar_tracker` subscribes to `/simulation/ground_truth/targets` and publishes lidar-style target observations on `/usv_01/perception/tracks`.

Phase-1 behavior:

- XY Gaussian noise: `noise_stddev_m` default `0.3`
- Detection range: `max_detection_range_m` default `30.0`
- Source mask: `SOURCE_LIDAR`
- Confidence: `0.85` to `0.98`
- Publish rate: `10 Hz`

Typical command:

```bash
ros2 run uav_usv_localization mock_lidar_tracker
ros2 topic echo /usv_01/perception/tracks
```
