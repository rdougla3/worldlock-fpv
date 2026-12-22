#version 450

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_rgba;

// Raw camera background (either RGBA8 or NV12 bound via VkSamplerYcbcrConversion BT.709)
layout(set = 0, binding = 0) uniform sampler2D u_raw_video;
// Precomputed W x H RGBA32F Kannala-Brandt unit ray LUT in canonical cam RDF: (dx, dy, dz, valid)
layout(set = 0, binding = 1) uniform sampler2D u_ray_lut;
// 4-layer 2x2 tilted-frustum VK_KHR_multiview color & D32_SFLOAT depth attachments
layout(set = 0, binding = 2) uniform sampler2DArray u_multiview_rgba;
layout(set = 0, binding = 3) uniform sampler2DArray u_multiview_depth;

layout(set = 0, binding = 4) uniform CompositeParams {
  mat4 face_rot_from_rdf[4];  // Upper-left 3x3 = R_{face,k <- cam_rdf}
  float tan_half_fov;
  float z_near_m;
  float z_far_m;
  float ar_global_opacity;
  float feather_depth_jump_m;
} params;

float linearize_euclidean_depth(float d_ndc, float cos_gamma) {
  float denom = params.z_far_m - d_ndc * (params.z_far_m - params.z_near_m);
  if (denom <= 1e-6 || cos_gamma <= 1e-5) {
    return params.z_far_m;
  }
  float z_face = (params.z_near_m * params.z_far_m) / denom;
  return z_face / cos_gamma;
}

void main() {
  vec4 bg_rgba = texture(u_raw_video, in_uv);
  if (params.ar_global_opacity <= 0.001) {
    out_rgba = vec4(bg_rgba.rgb, 1.0);
    return;
  }

  vec4 ray_entry = texture(u_ray_lut, in_uv);
  if (ray_entry.w < 0.5) {
    out_rgba = vec4(bg_rgba.rgb, 1.0);
    return;
  }

  vec3 d_cam = normalize(ray_entry.xyz);
  uint layer = (d_cam.y >= 0.0 ? 2u : 0u) | (d_cam.x >= 0.0 ? 1u : 0u);
  vec3 d_face = (params.face_rot_from_rdf[layer] * vec4(d_cam, 0.0)).xyz;
  if (d_face.z <= 1e-5) {
    out_rgba = vec4(bg_rgba.rgb, 1.0);
    return;
  }

  vec2 ndc = (d_face.xy / d_face.z) / params.tan_half_fov;
  vec2 face_uv = 0.5 * (ndc + 1.0);
  vec4 ar_sample = texture(u_multiview_rgba, vec3(face_uv, float(layer)));
  if (ar_sample.a <= 0.001) {
    out_rgba = vec4(bg_rgba.rgb, 1.0);
    return;
  }

  // 2-4 px Euclidean ray-distance discontinuity feather across static obstacle silhouettes
  float d_center = texture(u_multiview_depth, vec3(face_uv, float(layer))).r;
  float r_center = linearize_euclidean_depth(d_center, d_face.z);
  vec2 texel_step = 2.0 / vec2(textureSize(u_multiview_depth, 0).xy);

  float r_px = linearize_euclidean_depth(
      texture(u_multiview_depth, vec3(face_uv + vec2(texel_step.x, 0.0), float(layer))).r, d_face.z);
  float r_nx = linearize_euclidean_depth(
      texture(u_multiview_depth, vec3(face_uv - vec2(texel_step.x, 0.0), float(layer))).r, d_face.z);
  float r_py = linearize_euclidean_depth(
      texture(u_multiview_depth, vec3(face_uv + vec2(0.0, texel_step.y), float(layer))).r, d_face.z);
  float r_ny = linearize_euclidean_depth(
      texture(u_multiview_depth, vec3(face_uv - vec2(0.0, texel_step.y), float(layer))).r, d_face.z);

  float min_neighbor_r = min(min(r_px, r_nx), min(r_py, r_ny));
  float silhouette_feather = 1.0;
  if (r_center - min_neighbor_r > params.feather_depth_jump_m) {
    silhouette_feather = 0.55;
  }

  float alpha = clamp(ar_sample.a * params.ar_global_opacity * silhouette_feather, 0.0, 1.0);
  vec3 mixed_rgb = mix(bg_rgba.rgb, ar_sample.rgb, alpha);
  out_rgba = vec4(mixed_rgb, 1.0);
}
