#version 150 core

// Full-target quad for image_convert.frag.

in vec4 vertex;
in vec4 uv0;

uniform mat4 worldviewproj_matrix;

out vec4 tex_coord;

void main()
{
  gl_Position = worldviewproj_matrix * vertex;
  tex_coord = uv0;
}
