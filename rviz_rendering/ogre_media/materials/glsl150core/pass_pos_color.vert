#version 150 core

// Passes position and color through unchanged; the geometry shaders
// expand each point into a billboard or a box.

in vec4 vertex;
in vec4 colour;

out vec4 vertex_color;

void main()
{
  gl_Position = vertex;
  vertex_color = colour;
}
