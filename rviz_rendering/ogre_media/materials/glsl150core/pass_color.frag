#version 150 core

// Passes the fragment color unchanged

in vec4 color;
out vec4 frag_color;

void main()
{
  frag_color = color;
}
