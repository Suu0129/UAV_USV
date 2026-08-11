# Ocean Wave - w/Maya attribution

This work is based on [Ocean Wave - w/Maya](https://sketchfab.com/3d-models/ocean-wave-wmaya-03f0559f6b7646ea9014e2e72f71b198) by [Twin Dragon Studios](https://sketchfab.com/RHALL), licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).

Gazebo conversion changes:

- selected the real `frame_49` mesh from the downloaded 98-frame cache;
- removed the other 97 complete water-surface frames to prevent overlap;
- rotated the source coordinate system to Z-up;
- centred the source mesh and compressed only its vertical range to 0.40 m;
- generated a 40% triangle low-poly variant from that source frame;
- retained all five downloaded textures and split the packed glTF
  metallic/roughness channels for Gazebo PBR;
- forced an opaque derivative of the source albedo because the original
  transmission/alpha combination is not rendered consistently by Ogre2.

No procedural water geometry was generated. Full source hashes and conversion
details are recorded in `SOURCE_PROVENANCE.json`; the downloaded license text
is retained verbatim in `LICENSE.txt`.
