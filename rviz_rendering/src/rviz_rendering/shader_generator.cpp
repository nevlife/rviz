// Copyright 2026 nevlife
// Licensed under the Apache License, Version 2.0

#include "shader_generator.hpp"

#include <OgreCamera.h>
#include <OgreMaterialManager.h>
#include <OgreTechnique.h>
#include <OgreViewport.h>
#include <OgreRTShaderSystem.h>

namespace rviz_rendering
{

namespace
{

/// Gives materials whose passes have no shaders a generated technique in the RTSS scheme.
/// Materials with their own programs return nothing and keep their default technique.
class TechniqueResolver : public Ogre::MaterialManager::Listener
{
public:
  Ogre::Technique * handleSchemeNotFound(
    unsigned short, const Ogre::String & scheme, Ogre::Material * material,
    unsigned short, const Ogre::Renderable *) override
  {
    using Ogre::RTShader::ShaderGenerator;
    if (scheme != ShaderGenerator::DEFAULT_SCHEME_NAME) {
      return nullptr;
    }
    // getBestTechnique() here would call this listener again for the same scheme.
    Ogre::Technique * source = nullptr;
    for (Ogre::Technique * technique : material->getSupportedTechniques()) {
      if (technique->getSchemeName() == Ogre::MaterialManager::DEFAULT_SCHEME_NAME) {
        source = technique;
        break;
      }
    }
    if (source == nullptr || programmable(source)) {
      return nullptr;
    }
    auto & generator = ShaderGenerator::getSingleton();
    if (!generator.createShaderBasedTechnique(
        *material, Ogre::MaterialManager::DEFAULT_SCHEME_NAME, scheme))
    {
      return nullptr;
    }
    generator.validateMaterial(scheme, material->getName(), material->getGroup());
    for (Ogre::Technique * technique : material->getTechniques()) {
      if (technique->getSchemeName() == scheme) {
        return technique;
      }
    }
    return nullptr;
  }

private:
  static bool programmable(const Ogre::Technique * technique)
  {
    for (const Ogre::Pass * pass : technique->getPasses()) {
      if (!pass->hasVertexProgram() || !pass->hasFragmentProgram()) {
        return false;
      }
    }
    return true;
  }
};

bool active = false;

}  // namespace

void initializeShaderGenerator(const char * target_language)
{
  if (active || !Ogre::RTShader::ShaderGenerator::initialize()) {
    return;
  }
  auto & generator = Ogre::RTShader::ShaderGenerator::getSingleton();
  generator.setTargetLanguage(target_language);
  static TechniqueResolver resolver;
  Ogre::MaterialManager::getSingleton().addListener(&resolver);
  active = true;
}

bool shaderGeneratorActive()
{
  return active;
}

void attachShaderGenerator(Ogre::Viewport * viewport)
{
  if (!active || viewport == nullptr) {
    return;
  }
  auto & generator = Ogre::RTShader::ShaderGenerator::getSingleton();
  if (viewport->getCamera() != nullptr) {
    generator.addSceneManager(viewport->getCamera()->getSceneManager());
  }
  viewport->setMaterialScheme(Ogre::RTShader::ShaderGenerator::DEFAULT_SCHEME_NAME);
}

}  // namespace rviz_rendering
