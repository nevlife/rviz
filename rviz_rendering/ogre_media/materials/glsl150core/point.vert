#version 150 core

// Generic vertex shader for point sprites
// sets position and point size.
// Works for perspective and orthographic projection.

in vec4 vertex;
in vec4 colour;

uniform mat4 worldviewproj_matrix;
uniform vec4 size;

out vec4 color;
out vec4 tex_coord;
flat out int point_sprite;

#ifdef WITH_DEPTH
  //include:
  void passDepth( vec4 pos );
#endif

void main()
{
  gl_Position = worldviewproj_matrix * vertex;
  color = colour;
  tex_coord = vec4(0.0, 0.0, 0.0, 1.0);
  point_sprite = 1;
  gl_PointSize = size.x;

#ifdef WITH_DEPTH
  passDepth( vertex );
#endif
}
