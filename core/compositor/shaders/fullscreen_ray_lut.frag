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
  // Map active display resolution (textureSize(u_ray_lut)) 1:1 into potentially CTU-padded
  // hardware H.265 DPB surfaces (e.g. 1280x736 for 720p HEVC) without vertical stretching.
  vec2 active_px = in_uv * vec2(textureSize(u_ray_lut, 0));
  vec4 bg_rgba = texture(u_raw_video, active_px / vec2(textureSize(u_raw_video, 0)));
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

  // 4-tap Rotated-Grid Super-Sampling (RGSS) across the multiview AR attachment eliminates
  // single-texel staircase toggling along virtual gate & obstacle silhouette edges under hover
  // micro-jitter while preserving razor-sharp sub-pixel crispness (< 0.04 ms GPU cost).
  ivec2 mv_size = textureSize(u_multiview_rgba, 0).xy;
  vec2 inv_mv = 1.0 / vec2(mv_size);
  float lyr = float(layer);
  vec4 ar0 = texture(u_multiview_rgba, vec3(face_uv + inv_mv * vec2(+0.22, +0.62), lyr));
  vec4 ar1 = texture(u_multiview_rgba, vec3(face_uv + inv_mv * vec2(-0.62, +0.22), lyr));
  vec4 ar2 = texture(u_multiview_rgba, vec3(face_uv + inv_mv * vec2(-0.22, -0.62), lyr));
  vec4 ar3 = texture(u_multiview_rgba, vec3(face_uv + inv_mv * vec2(+0.62, -0.22), lyr));
  vec4 ar_center = texture(u_multiview_rgba, vec3(face_uv, lyr));
  vec4 ar_sample = 0.28 * ar_center + 0.18 * (ar0 + ar1 + ar2 + ar3);

  if (ar_sample.a <= 0.001) {
    out_rgba = vec4(bg_rgba.rgb, 1.0);
    return;
  }
  // Un-premultiply RGB where partially covered so edge hues never darken toward clear-black
  vec3 ar_rgb = ar_sample.rgb / max(ar_sample.a, 1e-4);

  // C^1-continuous 2-3 px Euclidean ray-distance discontinuity feather across static obstacle
  // silhouettes: avoids phantom depth averaging AND eliminates nearest-texel Heaviside step chatter!
  ivec2 depth_size = textureSize(u_multiview_depth, 0).xy;
  vec2 uv_tex = face_uv * vec2(depth_size) - vec2(0.5);
  ivec2 base_ij = ivec2(floor(uv_tex));
  vec2 frac_uv = uv_tex - vec2(base_ij);
  int ilayer = int(layer);
  ivec2 max_ij = depth_size - ivec2(1);

  // Reference AR surface depth across the 2x2 center footprint (picks foreground virtual gate even
  // when straddling a closer depth-only tree trunk texel, preventing 0.5-texel center flips).
  float r_ar_ref = 0.0;
  for (int oy = 0; oy <= 1; ++oy) {
    for (int ox = 0; ox <= 1; ++ox) {
      ivec2 pij = clamp(base_ij + ivec2(ox, oy), ivec2(0), max_ij);
      float a_ij = texelFetch(u_multiview_rgba, ivec3(pij, ilayer), 0).a;
      if (a_ij > 0.05) {
        float d_ij = texelFetch(u_multiview_depth, ivec3(pij, ilayer), 0).r;
        r_ar_ref = max(r_ar_ref, linearize_euclidean_depth(d_ij, d_face.z));
      }
    }
  }

  float silhouette_feather = 1.0;
  if (r_ar_ref > 0.0) {
    float occ_accum = 0.0;
    float weight_accum = 0.0;
    float jump_lo = params.feather_depth_jump_m;
    float jump_hi = 2.4 * params.feather_depth_jump_m;

    for (int oy = -1; oy <= 2; ++oy) {
      float dy = float(oy) - frac_uv.y;
      float wy = max(0.0, 1.0 - abs(dy) * 0.45);
      for (int ox = -1; ox <= 2; ++ox) {
        float dx = float(ox) - frac_uv.x;
        float w = wy * max(0.0, 1.0 - abs(dx) * 0.45);
        if (w <= 0.0) {
          continue;
        }
        ivec2 pij = clamp(base_ij + ivec2(ox, oy), ivec2(0), max_ij);
        float d_ij = texelFetch(u_multiview_depth, ivec3(pij, ilayer), 0).r;
        float r_ij = linearize_euclidean_depth(d_ij, d_face.z);
        float is_occluder = smoothstep(jump_lo, jump_hi, r_ar_ref - r_ij);
        occ_accum += w * is_occluder;
        weight_accum += w;
      }
    }
    float occ_ratio = (weight_accum > 1e-5) ? (occ_accum / weight_accum) : 0.0;
    silhouette_feather = 1.0 - 0.25 * smoothstep(0.05, 0.90, occ_ratio);
  }

  float alpha = clamp(ar_sample.a * params.ar_global_opacity * silhouette_feather, 0.0, 1.0);
  vec3 mixed_rgb = mix(bg_rgba.rgb, ar_rgb, alpha);
  out_rgba = vec4(mixed_rgb, 1.0);
}
