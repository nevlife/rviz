// Copyright 2026 nevlife
// Licensed under the Apache License, Version 2.0

#ifndef RVIZ_RENDERING__SHADER_GENERATOR_HPP_
#define RVIZ_RENDERING__SHADER_GENERATOR_HPP_

namespace Ogre
{
class Viewport;
}

namespace rviz_rendering
{

/// Render systems without fixed function (GL3Plus, Metal) draw materials that have no shaders
/// through Ogre's RTShaderSystem. These are no-ops when it is not initialised.
void initializeShaderGenerator(const char * target_language);
bool shaderGeneratorActive();
void attachShaderGenerator(Ogre::Viewport * viewport);

}  // namespace rviz_rendering

#endif  // RVIZ_RENDERING__SHADER_GENERATOR_HPP_
