// Copyright 2026 nevlife
// Licensed under the Apache License, Version 2.0

#include "shader_generator.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include <OgreCamera.h>
#include <OgreMaterialManager.h>
#include <OgrePixelFormat.h>
#include <OgreRenderable.h>
#include <OgreRenderOperation.h>
#include <OgreTechnique.h>
#include <OgreTextureUnitState.h>
#include <OgreViewport.h>
#include <OgreRTShaderSystem.h>

namespace rviz_rendering
{

namespace
{

/// The first supported technique of the default scheme. getBestTechnique() would call the
/// listeners below again for the active scheme.
Ogre::Technique * defaultTechnique(Ogre::Material * material)
{
  for (Ogre::Technique * technique : material->getSupportedTechniques()) {
    if (technique->getSchemeName() == Ogre::MaterialManager::DEFAULT_SCHEME_NAME) {
      return technique;
    }
  }
  return nullptr;
}

bool programmable(const Ogre::Technique * technique)
{
  for (const Ogre::Pass * pass : technique->getPasses()) {
    if (!pass->hasVertexProgram() || !pass->hasFragmentProgram()) {
      return false;
    }
  }
  return true;
}

const Ogre::VertexDeclaration * vertexDeclaration(const Ogre::Renderable * renderable)
{
  if (renderable == nullptr) {
    return nullptr;
  }
  Ogre::RenderOperation op;
  const_cast<Ogre::Renderable *>(renderable)->getRenderOperation(op);
  return op.vertexData != nullptr ? op.vertexData->vertexDeclaration : nullptr;
}

/// Gives materials whose passes have no shaders a generated technique in the RTSS scheme.
/// Materials with their own programs return nothing and keep their default technique.
class TechniqueResolver : public Ogre::MaterialManager::Listener
{
public:
  Ogre::Technique * handleSchemeNotFound(
    unsigned short, const Ogre::String & scheme, Ogre::Material * material,
    unsigned short, const Ogre::Renderable * renderable) override
  {
    using Ogre::RTShader::ShaderGenerator;
    if (scheme != ShaderGenerator::DEFAULT_SCHEME_NAME) {
      return nullptr;
    }
    Ogre::Technique * source = defaultTechnique(material);
    if (source == nullptr || programmable(source)) {
      return nullptr;
    }
    // Fixed-function GL draws the vertex colour when lighting is off; RTSS reads it only
    // when the pass tracks it, so track it for renderables that have one.
    const Ogre::VertexDeclaration * declaration = vertexDeclaration(renderable);
    if (declaration != nullptr && declaration->findElementBySemantic(Ogre::VES_DIFFUSE)) {
      for (Ogre::Pass * pass : source->getPasses()) {
        if (!pass->getLightingEnabled() && pass->getVertexColourTracking() == Ogre::TVC_NONE) {
          pass->setVertexColourTracking(Ogre::TVC_DIFFUSE | Ogre::TVC_AMBIENT);
        }
      }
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
};

bool active = false;

const char kMetalScheme[] = "rviz_metal";
bool metal_active = false;

/// Features of a pass on Metal, one program variant each (materials/metal/fixed_function.program).
enum MetalFeature
{
  METAL_COLOUR = 1, METAL_TEXTURE = 2, METAL_LIGHTING = 4, METAL_NORMAL = 8, METAL_LUMINANCE = 16
};

/// Chooses the features from the pass and from the vertex data of the renderable, so that a
/// program never reads an attribute the vertex data lacks.
int metalFeatures(const Ogre::Pass * pass, const Ogre::VertexDeclaration & declaration)
{
  int features = 0;
  const bool lighting = pass->getLightingEnabled();
  // GL with lighting off draws the vertex colour; with lighting on only when the pass tracks it.
  if (declaration.findElementBySemantic(Ogre::VES_DIFFUSE) &&
    (!lighting || pass->getVertexColourTracking() != Ogre::TVC_NONE))
  {
    features |= METAL_COLOUR;
  }
  const Ogre::TextureUnitState * unit =
    pass->getNumTextureUnitStates() > 0 ? pass->getTextureUnitState(0) : nullptr;
  // Ogre's Metal render system binds every texture coordinate set to the same attribute.
  if (unit != nullptr && !unit->getTextureName().empty() &&
    declaration.findElementBySemantic(Ogre::VES_TEXTURE_COORDINATES, 0))
  {
    features |= METAL_TEXTURE;
    const Ogre::TexturePtr & texture = unit->_getTexturePtr();
    if (texture && Ogre::PixelUtil::isLuminance(texture->getFormat())) {
      features |= METAL_LUMINANCE;
    }
  }
  if (lighting) {
    features |= METAL_LIGHTING;
    if (declaration.findElementBySemantic(Ogre::VES_NORMAL)) {
      features |= METAL_NORMAL;
    }
  }
  return features;
}

std::string metalProgramName(const char * base, int features, int mask)
{
  static const std::pair<int, const char *> names[] = {
    {METAL_COLOUR, "colour"}, {METAL_TEXTURE, "texture"}, {METAL_LIGHTING, "lighting"},
    {METAL_NORMAL, "normal"}, {METAL_LUMINANCE, "luminance"}};
  std::string list;
  for (const auto & name : names) {
    if (features & mask & name.first) {
      list += (list.empty() ? "" : ",") + std::string(name.second);
    }
  }
  return list.empty() ? base : std::string(base) + "(" + list + ")";
}

void setMetalTracking(Ogre::Pass * pass)
{
  const auto & parameters = pass->getVertexProgramParameters();
  if (parameters->_findNamedConstantDefinition("tracking") == nullptr) {
    return;
  }
  const Ogre::TrackVertexColourType tracking = pass->getVertexColourTracking();
  parameters->setNamedConstant(
    "tracking", Ogre::Vector4(
      (tracking & Ogre::TVC_AMBIENT) ? 1.0f : 0.0f, (tracking & Ogre::TVC_DIFFUSE) ? 1.0f : 0.0f,
      (tracking & Ogre::TVC_EMISSIVE) ? 1.0f : 0.0f, 0.0f));
}

/// Copies the state that rviz changes on the default technique after the variant was made.
/// Setters only: Pass::operator= would change the hash of a pass that may already be queued.
void syncMetalPass(const Ogre::Pass * from, Ogre::Pass * to)
{
  if (to->getAmbient() != from->getAmbient()) {
    to->setAmbient(from->getAmbient());
  }
  if (to->getDiffuse() != from->getDiffuse()) {
    to->setDiffuse(from->getDiffuse());
  }
  if (to->getSpecular() != from->getSpecular()) {
    to->setSpecular(from->getSpecular());
  }
  if (to->getSelfIllumination() != from->getSelfIllumination()) {
    to->setSelfIllumination(from->getSelfIllumination());
  }
  if (to->getVertexColourTracking() != from->getVertexColourTracking()) {
    to->setVertexColourTracking(from->getVertexColourTracking());
    setMetalTracking(to);
  }
  if (to->getSourceBlendFactor() != from->getSourceBlendFactor() ||
    to->getDestBlendFactor() != from->getDestBlendFactor() ||
    to->getSourceBlendFactorAlpha() != from->getSourceBlendFactorAlpha() ||
    to->getDestBlendFactorAlpha() != from->getDestBlendFactorAlpha())
  {
    to->setSeparateSceneBlending(
      from->getSourceBlendFactor(), from->getDestBlendFactor(),
      from->getSourceBlendFactorAlpha(), from->getDestBlendFactorAlpha());
  }
  if (to->getSceneBlendingOperation() != from->getSceneBlendingOperation() ||
    to->getSceneBlendingOperationAlpha() != from->getSceneBlendingOperationAlpha())
  {
    to->setSeparateSceneBlendingOperation(
      from->getSceneBlendingOperation(), from->getSceneBlendingOperationAlpha());
  }
  to->setDepthCheckEnabled(from->getDepthCheckEnabled());
  to->setDepthWriteEnabled(from->getDepthWriteEnabled());
  to->setDepthFunction(from->getDepthFunction());
  to->setColourWriteEnabled(from->getColourWriteEnabled());
  to->setCullingMode(from->getCullingMode());
  to->setManualCullingMode(from->getManualCullingMode());
  to->setPolygonMode(from->getPolygonMode());
  to->setDepthBias(from->getDepthBiasConstant(), from->getDepthBiasSlopeScale());
  to->setPointSize(from->getPointSize());
  const size_t units = std::min(from->getNumTextureUnitStates(), to->getNumTextureUnitStates());
  for (size_t i = 0; i < units; ++i) {
    const Ogre::TexturePtr & texture = from->getTextureUnitState(i)->_getTexturePtr();
    if (texture && texture != to->getTextureUnitState(i)->_getTexturePtr()) {
      to->getTextureUnitState(i)->setTexture(texture);
    }
  }
}

/// Metal has no fixed function and no RTSS writer. Passes without programs get a technique that
/// uses the programs in materials/metal, one technique per combination of pass features, in a
/// scheme named after them that no viewport uses, so this listener sees every lookup and picks
/// the variant for the vertex data of each renderable.
class MetalTechniqueResolver : public Ogre::MaterialManager::Listener
{
public:
  Ogre::Technique * handleSchemeNotFound(
    unsigned short, const Ogre::String & scheme, Ogre::Material * material,
    unsigned short, const Ogre::Renderable * renderable) override
  {
    if (scheme != kMetalScheme) {
      return nullptr;
    }
    const Ogre::VertexDeclaration * declaration = vertexDeclaration(renderable);
    Ogre::Technique * source = defaultTechnique(material);
    if (declaration == nullptr || source == nullptr || programmable(source)) {
      return nullptr;
    }
    std::string variant = std::string(kMetalScheme) + "/";
    for (const Ogre::Pass * pass : source->getPasses()) {
      variant += static_cast<char>('a' + metalFeatures(pass, *declaration));
    }
    for (Ogre::Technique * technique : material->getTechniques()) {
      if (technique->getSchemeName() == variant) {
        if (!technique->isSupported()) {
          return nullptr;
        }
        for (size_t i = 0; i < source->getNumPasses(); ++i) {
          syncMetalPass(source->getPass(i), technique->getPass(i));
        }
        return technique;
      }
    }
    return createVariant(material, source, variant);
  }

private:
  static Ogre::Technique * createVariant(
    Ogre::Material * material, const Ogre::Technique * source, const std::string & variant)
  {
    Ogre::Technique * technique = material->createTechnique();
    *technique = *source;
    technique->setSchemeName(variant);
    const size_t prefix = sizeof(kMetalScheme);
    for (size_t i = 0; i < technique->getNumPasses(); ++i) {
      Ogre::Pass * pass = technique->getPass(i);
      const int features = variant[prefix + i] - 'a';
      pass->setVertexProgram(
        metalProgramName(
          "rviz/metal/fixed_function.vert", features,
          METAL_COLOUR | METAL_TEXTURE | METAL_LIGHTING | METAL_NORMAL));
      pass->setFragmentProgram(
        metalProgramName(
          "rviz/metal/fixed_function.frag", features, METAL_TEXTURE | METAL_LUMINANCE));
      setMetalTracking(pass);
    }
    material->compile();
    if (!technique->isSupported()) {
      return nullptr;
    }
    if (material->isLoaded()) {
      technique->_load();
    }
    return technique;
  }
};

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

void initializeMetalFixedFunction()
{
  if (metal_active) {
    return;
  }
  static MetalTechniqueResolver resolver;
  Ogre::MaterialManager::getSingleton().addListener(&resolver);
  metal_active = true;
}

bool shaderGeneratorActive()
{
  return active;
}

void attachShaderGenerator(Ogre::Viewport * viewport)
{
  if (viewport == nullptr) {
    return;
  }
  if (metal_active) {
    viewport->setMaterialScheme(kMetalScheme);
    return;
  }
  if (!active) {
    return;
  }
  auto & generator = Ogre::RTShader::ShaderGenerator::getSingleton();
  if (viewport->getCamera() != nullptr) {
    generator.addSceneManager(viewport->getCamera()->getSceneManager());
  }
  viewport->setMaterialScheme(Ogre::RTShader::ShaderGenerator::DEFAULT_SCHEME_NAME);
}

}  // namespace rviz_rendering
