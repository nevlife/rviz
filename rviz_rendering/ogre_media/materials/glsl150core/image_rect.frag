#version 150 core

// Draws a rectangle texture (an IOSurface on macOS) whose coordinates are in pixels.

in vec2 UV;
uniform sampler2DRect image;
uniform vec2 size;

out vec4 frag_color;

void main()
{
  frag_color = vec4(texture(image, UV * size).rgb, 1.0);
}
