#version 450

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_bloom;

layout(set = 0, binding = 0) uniform sampler2D u_src;

layout(push_constant) uniform BloomDownPush {
  vec2 inv_src_size;
  float threshold;
  float soft_knee;
  int is_first_mip;
} pc;

// C^1 quadratic HDR excess extraction: exact 0.0 for all standard LDR [0, 1] colors (peak <= threshold),
// smoothly extracting super-luminous HDR chromatic energy above `threshold` without firefly pops.
vec3 extract_hdr_bloom(vec3 c) {
  float br = max(c.r, max(c.g, c.b));
  float excess = max(0.0, br - pc.threshold);
  if (excess <= 0.0) {
    return vec3(0.0);
  }
  float weight = (excess * excess) / (br * (excess + pc.soft_knee) + 1e-5);
  return c * weight;
}

vec3 tap_src(vec2 uv) {
  vec3 c = texture(u_src, uv).rgb;
  return (pc.is_first_mip != 0) ? extract_hdr_bloom(c) : c;
}

void main() {
  // 13-tap Jimenez dual-box downsample filter: eliminates sub-pixel shimmer on thin fast-moving
  // FPV gate emitter bars while producing isotropic radial lens scatter (zero boxy corners).
  vec2 d = pc.inv_src_size;

  vec3 a = tap_src(in_uv + vec2(-2.0, -2.0) * d);
  vec3 b = tap_src(in_uv + vec2( 0.0, -2.0) * d);
  vec3 c = tap_src(in_uv + vec2(+2.0, -2.0) * d);

  vec3 d0 = tap_src(in_uv + vec2(-1.0, -1.0) * d);
  vec3 e0 = tap_src(in_uv + vec2(+1.0, -1.0) * d);

  vec3 f = tap_src(in_uv + vec2(-2.0,  0.0) * d);
  vec3 g = tap_src(in_uv);
  vec3 h = tap_src(in_uv + vec2(+2.0,  0.0) * d);

  vec3 i0 = tap_src(in_uv + vec2(-1.0, +1.0) * d);
  vec3 j0 = tap_src(in_uv + vec2(+1.0, +1.0) * d);

  vec3 k = tap_src(in_uv + vec2(-2.0, +2.0) * d);
  vec3 l = tap_src(in_uv + vec2( 0.0, +2.0) * d);
  vec3 m = tap_src(in_uv + vec2(+2.0, +2.0) * d);

  vec3 accum = g * 0.125;
  accum += (a + c + k + m) * 0.03125;
  accum += (b + f + h + l) * 0.0625;
  accum += (d0 + e0 + i0 + j0) * 0.125;

  out_bloom = vec4(accum, 1.0);
}
