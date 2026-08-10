# Gazebo import notes

Regenerate both DAE files from the local legal download with:

```bash
cd <UAV_USV workspace>
blender --background --python \
  src/uav_usv_gazebo/scripts/convert_ocean_wave_wmaya_to_dae.py
```

The converter refuses to run if the requested model, its `license.txt`, its
glTF buffer, or any declared texture is missing. It never downloads from
Sketchfab and never generates procedural waves.

`model.sdf` uses `ocean_wave_wmaya_lowpoly.dae` by default. To compare the
5,000-triangle source topology, change only the mesh URI to
`ocean_wave_wmaya.dae`. Both are visual-only. The world has no ocean collision
plane; physical USV support is supplied by its multi-point buoyancy plugin.

The SDF expands only X/Y to keep the source rectangle beyond the default
camera's 3 km far clip. The converted DAE already limits the complete vertical
range to 0.40 m, and the SDF leaves Z scale at exactly 1.

The original asset is a two-second, 98-mesh frame cache. A normal Gazebo mesh
visual cannot reproduce that special cumulative scale animation reliably, so
the model intentionally displays one genuine representative source frame.

## Dynamic material

The model has exactly one visual. `AnimatedBayWater_vs_330.glsl` leaves its
geometry unchanged, while `AnimatedBayWater_fs_330.glsl` samples the same
tileable normal map twice with independent scrolling coordinates:

- primary UV velocity: `0.020 0.011` (previously `0.045 0.024`);
- secondary UV velocity: `-0.008 -0.014` (previously `-0.018 -0.032`);
- primary/secondary UV scales: `12 7` and `5 11`;
- secondary slope blend: `0.48`;
- normal strength: `0.52`.

Both layers now run at about 45% of their previous speed for calm bay motion.
The fragment shader also samples the source-derived Sketchfab albedo and mixes
it at 28% with brighter shallow/deep bay colours. Adjust the `<param>` values
in `model.sdf`; do not add another plane or visual.
