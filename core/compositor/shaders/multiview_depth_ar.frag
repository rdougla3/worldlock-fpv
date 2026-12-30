#version 450

layout(location = 0) in vec4 v_color_rgba;
layout(location = 0) out vec4 out_rgba;

void main() {
  // Emit premultiplied RGBA so fading translucent trails/reticles (alpha < 1) composite without
  // overblowing RGB during MSAA/RGSS un-premultiply in fullscreen_ray_lut.frag (bit-exact at alpha=1).
  out_rgba = vec4(v_color_rgba.rgb * v_color_rgba.a, v_color_rgba.a);
}
