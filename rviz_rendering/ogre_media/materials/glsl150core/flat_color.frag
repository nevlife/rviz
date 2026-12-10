#version 150 core

// Passes the fragment color, multiplying a with the alpha param

uniform vec4 highlight;
uniform float alpha;

in vec4 color;
out vec4 frag_color;

void main()
{
  vec3 col = color.xyz + color.xyz * highlight.xyz;
  frag_color = vec4(col, color.a * alpha);
}
