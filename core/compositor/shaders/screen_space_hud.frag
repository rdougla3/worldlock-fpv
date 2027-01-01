#version 450

layout(location = 0) in vec4 v_color_rgba;
layout(location = 0) out vec4 out_rgba;

void main() {
  // Premultiplied RGB over opaque composited camera+AR frame while preserving alpha = 1.0
  out_rgba = vec4(v_color_rgba.rgb * v_color_rgba.a, v_color_rgba.a);
}
