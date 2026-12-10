#version 150 core

// Passes the vertex pick color

uniform vec4 pick_color;

out vec4 frag_color;

void main()
{
  frag_color = pick_color;
}
