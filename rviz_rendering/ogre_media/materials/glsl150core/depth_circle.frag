#version 150 core

// Draws a circle with the packed depth value

in vec4 tex_coord;
flat in int point_sprite;

// includes
vec4 packDepth( );
void circleImpl( vec4 color, float ax, float ay );

void main()
{
  vec2 uv = point_sprite != 0 ? gl_PointCoord : tex_coord.xy;
  circleImpl( packDepth(), uv.x-0.5, uv.y-0.5 );
}
