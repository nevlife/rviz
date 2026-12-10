#version 150 core

// Computes the position of a billboard vertex so
// the resulting quad will face the camera.
// Texture coords are used to determine which corner
// of the billboard we compute.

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
  vec3 at = camera_pos.xyz - vertex.xyz;
  at = normalize(at);
  vec3 right = cross(vec3( 0.0, 1.0, 0.0 ), at);
  // Looking along the Y axis makes right zero; use the Z axis instead.
  if (dot(right, right) < 1e-12) {
    right = cross(vec3( 0.0, 0.0, 1.0 ), at);
  }
  vec3 up = cross(at, right);
  right = normalize(right);
  up = normalize(up);

  // if auto_size == 1, then size_factor == size*vertex.z
  // if auto_size == 0, then size_factor == size
  vec4 size_factor = (1-auto_size.x+(auto_size.x*vertex.z))*size;

  vec4 s = uv0 * (size_factor);
  vec3 r = s.xxx * right;
  vec3 u = s.yyy * up;

  vec4 pos = vertex + vec4( r + u, 0.0 );

  gl_Position = worldviewproj_matrix * pos;
  tex_coord = uv0 + vec4(0.5,0.5,0.0,0.0);
  point_sprite = 0;
  color = colour;

#ifdef WITH_DEPTH
  passDepth( pos );
#endif
}
