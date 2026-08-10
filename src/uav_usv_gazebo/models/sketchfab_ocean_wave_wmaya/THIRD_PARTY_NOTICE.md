# Third-party water-rendering resources

The dynamic-water shader is an adaptation of the UUV Simulator
`GerstnerWaves` shader already present in this repository. Its source carries
the Apache License 2.0 notices of the UUV Simulator authors and subsequent
contributors.

`wave_normals.dds` and `skybox_lowres.dds` are copied from the repository's
existing `models/waves` water-rendering resources. They are used only for
moving normal detail and reflection on the same single Sketchfab-derived
visual; they do not create geometry or collision.

The Sketchfab mesh and albedo/PBR textures remain separately attributed in
`ATTRIBUTION.md` and `LICENSE.txt` under CC BY 4.0.
