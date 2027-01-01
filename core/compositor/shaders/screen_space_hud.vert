#version 450

layout(location = 0) in vec3 in_pos_uv;
layout(location = 1) in vec4 in_color_rgba;

layout(location = 0) out vec4 v_color_rgba;

void main() {
  v_color_rgba = in_color_rgba;
  gl_Position = vec4(in_pos_uv.xy * 2.0 - 1.0, 0.0, 1.0);
}
