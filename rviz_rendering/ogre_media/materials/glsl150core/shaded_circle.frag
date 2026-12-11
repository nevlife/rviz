#version 150 core

// rasterizes a circle that is darker at the borders than in the center

uniform vec4 highlight;
uniform float alpha;

in vec4 color;
in vec4 tex_coord;
flat in int point_sprite;
out vec4 frag_color;

void main()
{
  vec2 uv = point_sprite != 0 ? gl_PointCoord : tex_coord.xy;
  float ax = uv.x-0.5;
  float ay = uv.y-0.5;

  float rsquared = ax*ax+ay*ay;
  float a = (0.25 - rsquared) * 4.0;

  vec3 col = mix(vec3(0.8, 0.8, 0.8) * color.xyz, color.xyz, a);

  col = col + col * highlight.xyz;

  frag_color = vec4(col, alpha * ceil(a) * color.a);
  // The core profile has no alpha test; this is "alpha_rejection greater_equal 1".
  if (frag_color.a < 1.0 / 255.0) {
    discard;
  }
}
