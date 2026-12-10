#version 150 core

// Draws a circle in the fragment color, multiplying a with the alpha param

uniform vec4 highlight;
uniform float alpha;

in vec4 color;
in vec4 tex_coord;
flat in int point_sprite;

void circleImpl( vec4 color, float ax, float ay );

void main()
{
  vec2 uv = point_sprite != 0 ? gl_PointCoord : tex_coord.xy;
  vec3 col = color.xyz + color.xyz * highlight.xyz;
  circleImpl( vec4(col, alpha * color.a), uv.x-0.5, uv.y-0.5 );
}
