#version 150 core

// Passes on the packed depth value

out vec4 frag_color;

vec4 packDepth( );

void main()
{
  frag_color = packDepth();
}
