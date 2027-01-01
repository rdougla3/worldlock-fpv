#version 450

layout(location = 0) in vec4 v_color_rgba;
layout(location = 0) out vec4 out_rgba;

void main() {
  // Supports full FP16 HDR radiance (v_color_rgba.rgb > 1.0) plus two physical modes:
  //   a >= 0.0: Premultiplied housing or emitter (blocks background by `a`, emits `rgb * a`).
  //   a <  0.0: Pure additive optical light spill (zero background occlusion `out.a = 0`,
  //             smoothly emits `rgb * (-a)` onto terrain/surfaces).
  float a = v_color_rgba.a;
  if (a >= 0.0) {
    out_rgba = vec4(v_color_rgba.rgb * a, a);
  } else {
    out_rgba = vec4(v_color_rgba.rgb * (-a), 0.0);
  }
}
