#version 120

// Passes the texture coordinates of a screen rectangle to image_rect.frag.

attribute vec4 uv0;
varying vec2 UV;

void main()
{
  gl_Position = ftransform();
  UV = vec2(uv0);
}
