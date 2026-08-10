// Copyright (c) 2026 UAV_USV simulation project.
// Dual scrolling-normal adaptation based on the Apache-2.0 UUV Simulator
// GerstnerWaves shader already distributed in this repository.

#version 330

in vec4 vertex;
in vec4 uv0;

uniform mat4 worldviewproj_matrix;
uniform vec3 camera_position_object_space;
uniform float t;
uniform vec2 bumpScale0;
uniform vec2 bumpScale1;
uniform vec2 bumpSpeed0;
uniform vec2 bumpSpeed1;

out block
{
  vec3 eyeVec;
  vec2 albedoCoord;
  vec2 bumpCoord0;
  vec2 bumpCoord1;
} outVs;

out gl_PerVertex
{
  vec4 gl_Position;
};

void main()
{
  // Geometry is intentionally unchanged.  Motion is visual-only and cannot
  // create a second surface or interfere with the collision-only ocean plane.
  gl_Position = worldviewproj_matrix * vertex;
  outVs.eyeVec = vertex.xyz - camera_position_object_space;
  outVs.albedoCoord = uv0.xy;
  outVs.bumpCoord0 = uv0.xy * bumpScale0 + t * bumpSpeed0;
  outVs.bumpCoord1 =
      uv0.xy * bumpScale1 + t * bumpSpeed1 + vec2(0.37, 0.19);
}
