#version 150 core

// rasterizes a smooth square on any face of a box
// and creates a fake lighting effect
// x,y,z texture coords must be in the interval (-0.5...0.5)

uniform vec4 highlight;
uniform float alpha;

in vec4 color;
in vec4 tex_coord;
out vec4 frag_color;

const float lightness[6] = float[] (
    0.9, 0.5, 0.6, 0.6, 1.0, 0.4 );

void main()
{
  float ax;
  float ay;
  float l;

  if ( tex_coord.z > 0.4999 )
  {
    ax = tex_coord.x;
    ay = tex_coord.y;
    l = lightness[0];
  }
  else if ( tex_coord.z < -0.4999 )
  {
    ax = tex_coord.x;
    ay = tex_coord.y;
    l = lightness[1];
  }
  else if ( tex_coord.x > 0.4999 )
  {
    ax = tex_coord.y;
    ay = tex_coord.z;
    l = lightness[2];
  }
  else if ( tex_coord.x < -0.4999 )
  {
    ax = tex_coord.y;
    ay = tex_coord.z;
    l = lightness[3];
  }
  else if ( tex_coord.y > 0.4999 )
  {
    ax = tex_coord.x;
    ay = tex_coord.z;
    l = lightness[4];
  }
  else
  {
    ax = tex_coord.x;
    ay = tex_coord.z;
    l = lightness[5];
  }

  float blend = smoothstep(-0.48, -0.45, ay) * (1.0 - smoothstep(0.45, 0.48, ay)) *
                smoothstep(-0.48, -0.45, ax) * (1.0 - smoothstep(0.45, 0.48, ax));

  //alternative version: make color at edge darker
  vec3 col = (0.5 + 0.5*blend) * color.xyz;

  col = col * l;

  col = col + col * highlight.xyz;

  frag_color = vec4(col.r, col.g, col.b, alpha * color.a );
}
