#version 450

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_bloom;

layout(set = 0, binding = 0) uniform sampler2D u_src;

layout(push_constant) uniform BloomUpPush {
  vec2 radius_uv;
  float blend_weight;
  float pad0;
} pc;

void main() {
  // 9-tap 3x3 tent filter ([1, 2, 1; 2, 4, 2; 1, 2, 1] / 16) accumulated additively up the mip chain
  vec2 r = pc.radius_uv;

  vec3 s = vec3(0.0);
  s += texture(u_src, in_uv + vec2(-r.x, -r.y)).rgb * 1.0;
  s += texture(u_src, in_uv + vec2( 0.0, -r.y)).rgb * 2.0;
  s += texture(u_src, in_uv + vec2(+r.x, -r.y)).rgb * 1.0;

  s += texture(u_src, in_uv + vec2(-r.x,  0.0)).rgb * 2.0;
  s += texture(u_src, in_uv                   ).rgb * 4.0;
  s += texture(u_src, in_uv + vec2(+r.x,  0.0)).rgb * 2.0;

  s += texture(u_src, in_uv + vec2(-r.x, +r.y)).rgb * 1.0;
  s += texture(u_src, in_uv + vec2( 0.0, +r.y)).rgb * 2.0;
  s += texture(u_src, in_uv + vec2(+r.x, +r.y)).rgb * 1.0;

  out_bloom = vec4(s * (pc.blend_weight / 16.0), 0.0);
}
