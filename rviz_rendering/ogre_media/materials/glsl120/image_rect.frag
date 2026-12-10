#version 120
#extension GL_ARB_texture_rectangle : require

// Draws a rectangle texture (an IOSurface on macOS) whose coordinates are in pixels.

varying vec2 UV;
uniform sampler2DRect image;
uniform vec2 size;

void main()
{
  gl_FragColor = vec4(texture2DRect(image, UV * size).rgb, 1.0);
}
