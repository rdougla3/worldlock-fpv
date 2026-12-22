#version 450

layout(location = 0) out vec2 out_uv;

void main() {
  // Zero-VBO fullscreen triangle covering [0, 1] x [0, 1]
  out_uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
  gl_Position = vec4(out_uv * 2.0 - 1.0, 0.0, 1.0);
}
