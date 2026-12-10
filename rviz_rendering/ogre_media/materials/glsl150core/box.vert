#version 150 core

// Computes the position of a box vertex from its texture coords.
// Used in case that geometry shaders are not supported.

in vec4 vertex;
in vec4 colour;
in vec4 uv0;

uniform mat4 worldviewproj_matrix;
uniform vec4 camera_pos;
uniform vec4 size;
uniform vec4 auto_size;

out vec4 color;
out vec4 tex_coord;
flat out int point_sprite;

#ifdef WITH_DEPTH
  //include:
  void passDepth( vec4 pos );
#endif

void main()
{
  // if auto_size == 1, then size_factor == size*vertex.z
  // if auto_size == 0, then size_factor == size
  vec4 size_factor = (1-auto_size.x+(auto_size.x*vertex.z))*size;

  vec4 s = uv0 * size_factor;
  vec4 pos = vertex - s;
  gl_Position = worldviewproj_matrix * pos;
  tex_coord = uv0;
  point_sprite = 0;
  color = colour;

#ifdef WITH_DEPTH
  passDepth( pos );
#endif
}
