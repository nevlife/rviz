#version 150 core

// rasterizes a smooth square with ax,ay in [-0.5..0.5]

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

  float blend = smoothstep(-0.48, -0.45, ay) * (1.0 - smoothstep(0.45, 0.48, ay)) *
                smoothstep(-0.48, -0.45, ax) * (1.0 - smoothstep(0.45, 0.48, ax));

  float inv_blend = 1.0 - blend;
  vec3 col = blend * color.xyz + (sign(0.5 - length(vec3(color.xyz))) * vec3(0.2, 0.2, 0.2) + color.xyz) * inv_blend;

  col = col + col * highlight.xyz;

  frag_color = vec4(col.r, col.g, col.b, alpha * color.a );
}
