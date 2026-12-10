#version 150 core

// Draws an 8-bit image using RGB values from a 256x1 palette texture.
// This vertex shader just passes through the UV texture coordinates.

in vec4 vertex;
in vec4 uv0;

uniform mat4 worldviewproj_matrix;

out vec2 UV;

void main()
{
  gl_Position = worldviewproj_matrix * vertex;
  UV = vec2(uv0);
}
