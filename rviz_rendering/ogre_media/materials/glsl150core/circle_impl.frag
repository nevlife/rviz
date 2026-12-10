#version 150 core

// rasterizes a circle of radius 0.5

out vec4 frag_color;

void circleImpl( vec4 color, float ax, float ay )
{
  float rsquared = ax*ax+ay*ay;
  float a = (0.25 - rsquared) * 4.0;
  frag_color = vec4(color.rgb, color.a * ceil(a));
}
