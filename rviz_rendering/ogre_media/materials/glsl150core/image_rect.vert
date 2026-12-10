#version 150 core

// Passes the texture coordinates of a screen rectangle to image_rect.frag.

in vec4 vertex;
in vec4 uv0;

uniform mat4 worldviewproj_matrix;

out vec2 UV;

void main()
{
  gl_Position = worldviewproj_matrix * vertex;
  UV = vec2(uv0);
}
