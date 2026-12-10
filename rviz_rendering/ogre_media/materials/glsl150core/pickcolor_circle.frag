#version 150 core

// Draws a circle in the pick color

in vec4 tex_coord;
flat in int point_sprite;

//includes:
void circleImpl( vec4 color, float ax, float ay );

uniform vec4 pick_color;

void main()
{
  vec2 uv = point_sprite != 0 ? gl_PointCoord : tex_coord.xy;
  circleImpl( pick_color, uv.x-0.5, uv.y-0.5 );
}
