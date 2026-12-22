#version 450

layout(location = 0) in vec4 v_color_rgba;
layout(location = 0) out vec4 out_rgba;

void main() {
  out_rgba = v_color_rgba;
}
