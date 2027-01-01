#version 450

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_rgba;

// Raw camera background (either RGBA8 or NV12 bound via VkSamplerYcbcrConversion BT.709)
layout(set = 0, binding = 0) uniform sampler2D u_raw_video;
// Precomputed W x H RGBA32F Kannala-Brandt unit ray LUT (used for active display extent on padded DPB)
layout(set = 0, binding = 1) uniform sampler2D u_ray_lut;
// Post-LUT 1:1 fisheye FP16 HDR premultiplied AR layer (rgb = premult HDR emission, a = housing occlusion)
layout(set = 0, binding = 2) uniform sampler2D u_ar_fisheye_hdr;
// Multi-scale 4-mip Dual-Kawase optical bloom scatter buffer (half-res FP16 HDR)
layout(set = 0, binding = 3) uniform sampler2D u_bloom_hdr;

layout(set = 0, binding = 4) uniform CompositeParams {
  mat4 face_rot_from_rdf[4];
  float tan_half_fov;
  float z_near_m;
  float z_far_m;
  float ar_global_opacity;
  float feather_depth_jump_m;
  float bloom_intensity;
  float core_white_desat;
  float pad2;
} params;

// Physical CMOS highlight saturation curve:
//   - Strictly 100% identity for all standard LDR [0, 1] colors (peak <= 1.0), preserving bit-exact
//     color & occlusion tests for non-HDR elements.
//   - Smoothly rolls super-luminous HDR emitter cores (peak > 1.0) into incandescent white while
//     preserving exact dominant hue ratios (zero per-channel RGB skew into flat yellow/MS-Paint cyan).
vec3 tonemap_hdr_sensor(vec3 c, float desat_rate) {
  float peak = max(c.r, max(c.g, c.b));
  if (peak <= 1.0) {
    return clamp(c, vec3(0.0), vec3(1.0));
  }
  float excess = peak - 1.0;
  vec3 base_hue = c / peak;
  float white_mix = 1.0 - exp(-desat_rate * excess);
  return clamp(mix(base_hue, vec3(1.0), white_mix), vec3(0.0), vec3(1.0));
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

  vec4 ar_hdr = texture(u_ar_fisheye_hdr, in_uv);

  // Smooth 4-tap bilinear half-texel tent read of the accumulated Dual-Kawase bloom buffer
  vec2 inv_bloom = 0.5 / vec2(textureSize(u_bloom_hdr, 0));
  vec3 bloom_rgb = 0.25 * (
      texture(u_bloom_hdr, in_uv + vec2(-inv_bloom.x, -inv_bloom.y)).rgb +
      texture(u_bloom_hdr, in_uv + vec2(+inv_bloom.x, -inv_bloom.y)).rgb +
      texture(u_bloom_hdr, in_uv + vec2(-inv_bloom.x, +inv_bloom.y)).rgb +
      texture(u_bloom_hdr, in_uv + vec2(+inv_bloom.x, +inv_bloom.y)).rgb);
  bloom_rgb *= params.bloom_intensity * params.ar_global_opacity;

  // Preserve crisp dark anodized housing contrast against blown-out daylight sky while allowing
  // realistic subtle colored lens sheen on the metal and 100% full optical bloom into surrounding air!
  float ar_cov = clamp(ar_hdr.a, 0.0, 1.0);
  float ar_peak = max(ar_hdr.r, max(ar_hdr.g, ar_hdr.b));
  float is_dark_housing = ar_cov * (1.0 - smoothstep(0.08, 0.42, ar_peak));
  vec3 effective_bloom = bloom_rgb * (1.0 - 0.68 * is_dark_housing);

  // Linear sensor photon superposition:
  //   transmitted background past dark housings + direct AR emission/spill + optical lens bloom
  vec3 sensor_hdr = bg_rgba.rgb * (1.0 - ar_cov) + max(ar_hdr.rgb, vec3(0.0)) + effective_bloom;
  vec3 out_rgb = tonemap_hdr_sensor(sensor_hdr, params.core_white_desat);
  out_rgba = vec4(out_rgb, 1.0);
}
