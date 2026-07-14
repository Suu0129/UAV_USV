# uav_usv_description

Ownership: boat geometry and sensor mounting team.

Future contents:

- USV URDF/Xacro, visual meshes, collision meshes, mass and inertia.
- `base_link`, `mid360_link`, `imu_link`, camera and landing-pad frames.
- UAV/USV robot descriptions shared by Gazebo and RViz.

During migration, the active model remains in `uav_usv_sim/models/simple_boat`.

## Phase 1 member C

The phase-1 USV description is installed from:

```text
urdf/landing_boat.urdf.xacro
```

It defines the required fixed frames for `robot_state_publisher`:

- `usv_01/base_link`
- `usv_01/imu_link`
- `usv_01/mid360_link`
- `usv_01/front_camera_link`
- `usv_01/landing_pad_link`

Check the xacro with:

```bash
xacro src/uav_usv_description/urdf/landing_boat.urdf.xacro
```
