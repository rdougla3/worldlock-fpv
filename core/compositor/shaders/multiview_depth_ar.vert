#version 450
#extension GL_EXT_multiview : enable

layout(location = 0) in vec3 in_pos_enu;
layout(location = 1) in vec4 in_color_rgba;

layout(set = 0, binding = 0) uniform MultiviewUbo {
  mat4 view_proj[4];
} ubo;

layout(location = 0) out vec4 v_color_rgba;

void main() {
  v_color_rgba = in_color_rgba;
  gl_Position = ubo.view_proj[gl_ViewIndex] * vec4(in_pos_enu, 1.0);
}
