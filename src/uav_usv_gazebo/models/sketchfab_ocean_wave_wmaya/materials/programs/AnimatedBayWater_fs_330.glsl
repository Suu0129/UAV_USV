// Copyright (c) 2026 UAV_USV simulation project.
// Dual scrolling-normal adaptation based on the Apache-2.0 UUV Simulator
// GerstnerWaves shader already distributed in this repository.

#version 330

uniform sampler2D albedoMap;
uniform sampler2D bumpMap;
uniform samplerCube cubeMap;

uniform vec4 deepColor;
uniform vec4 shallowColor;
uniform float albedoStrength;
uniform float bumpBlend;
uniform float normalStrength;
uniform float fresnelPower;
uniform float hdrMultiplier;
uniform float reflectionStrength;

in block
{
  vec3 eyeVec;
  vec2 albedoCoord;
  vec2 bumpCoord0;
  vec2 bumpCoord1;
} inPs;

out vec4 fragColor;

void main()
{
  // The same tileable water normal is sampled at two unrelated scales and
  // velocities.  Combining slopes (rather than RGB values) avoids a flat,
  // muddy normal and produces stable crossing ripples in one visual.
  vec3 n0 = texture(bumpMap, inPs.bumpCoord0).xyz * 2.0 - 1.0;
  vec3 n1 = texture(bumpMap, inPs.bumpCoord1).xyz * 2.0 - 1.0;
  vec2 slopes = (n0.xy + bumpBlend * n1.xy) * normalStrength;
  float up = max(0.22, n0.z * n1.z);
  vec3 N = normalize(vec3(slopes, up));

  vec3 E = normalize(inPs.eyeVec);
  vec3 R = reflect(E, N);
  R = vec3(R.x, R.y, -R.z);
  vec3 environment = texture(cubeMap, R, 0.0).rgb;
  float environmentEnergy = environment.r + environment.g + environment.b;
  environment *= environmentEnergy * hdrMultiplier;

  float facing = clamp(1.0 - dot(-E, N), 0.0, 1.0);
  vec3 bayColor = mix(shallowColor.rgb, deepColor.rgb, facing);

  // Keep real Sketchfab colour / foam detail, but tint it toward the brighter
  // bay palette so it cannot revert to the source's dark transmission look.
  vec3 sourceAlbedo = texture(albedoMap, inPs.albedoCoord).rgb;
  sourceAlbedo *= vec3(0.62, 0.88, 0.96);
  vec3 water = mix(bayColor, sourceAlbedo, albedoStrength);

  float fresnel = pow(facing, fresnelPower);
  float reflection = clamp(0.10 + reflectionStrength * fresnel, 0.0, 0.58);
  vec3 color = mix(water, environment, reflection);

  fragColor = vec4(color, 0.96);
}
