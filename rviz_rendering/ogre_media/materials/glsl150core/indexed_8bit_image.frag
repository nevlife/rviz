#version 150 core

// Draws an 8-bit image using RGB values from a 256x1 palette texture.

in vec2 UV;
uniform sampler2D eight_bit_image;
uniform sampler1D palette;
uniform float alpha;

out vec4 frag_color;

void main()
{
  // 0.999: brightness 255 comes out as 1.0, which wraps around to 0.0 in the palette.
  vec4 color = texture( palette, 0.999 * texture( eight_bit_image, UV ).x );
  frag_color = vec4( color.rgb, color.a * alpha );
}
