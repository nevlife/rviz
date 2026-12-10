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

/// GL3Plus has no fixed function and draws materials that have no shaders through Ogre's
/// RTShaderSystem. These are no-ops when it is not initialised.
/// attachShaderGenerator() sets the viewport scheme of whichever of the two is active.
void initializeShaderGenerator(const char * target_language);
/// Metal has no RTSS writer: passes without shaders get the programs in materials/metal instead.
void initializeMetalFixedFunction();
bool shaderGeneratorActive();
void attachShaderGenerator(Ogre::Viewport * viewport);

}  // namespace rviz_rendering

#endif  // RVIZ_RENDERING__SHADER_GENERATOR_HPP_
