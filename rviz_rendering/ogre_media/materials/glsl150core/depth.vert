#version 150 core

// Minimal depth passthrough shader

in vec4 vertex;

uniform mat4 worldviewproj_matrix;

void passDepth( vec4 pos );

void main() {
  gl_Position = worldviewproj_matrix * vertex;
  passDepth( vertex );
}
