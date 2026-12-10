// Copyright (c) 2026, nevlife. SPDX-License-Identifier: BSD-3-Clause

#define GL_SILENCE_DEPRECATION

#include "vt_direct_image.hpp"

#import <CoreVideo/CoreVideo.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#include <OpenGL/OpenGL.h>
#include <OpenGL/CGLIOSurface.h>
#include <OpenGL/gl3.h>

#include <array>
#include <cstdlib>
#include <mutex>
#include <string>

#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreRoot.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <RenderSystems/Metal/OgreMetalRenderSystem.h>  // NOLINT(build/include_order)
#include <RenderSystems/Metal/OgreMetalTexture.h>  // NOLINT(build/include_order)

#include "rviz_rendering/material_manager.hpp"
#include "vt_image_transport/vt_jpeg_decoder.hpp"

namespace rviz_default_plugins
{
namespace displays
{

namespace
{

enum class Backend {NONE, GL, GL3PLUS, METAL};

Backend detectBackend()
{
  const Ogre::RenderSystem * rs = Ogre::Root::getSingleton().getRenderSystem();
  const std::string name = rs != nullptr ? rs->getName() : "";
  if (name.find("Metal") != std::string::npos) {
    return Backend::METAL;
  }
  if (name.find("OpenGL 3+") != std::string::npos) {
    return Backend::GL3PLUS;
  }
  if (name.find("OpenGL") != std::string::npos) {
    return Backend::GL;
  }
  return Backend::NONE;
}

// A decoded frame. The CVMetalTexture wraps the pixel buffer's IOSurface (Metal only).
struct Frame
{
  CVPixelBufferRef buffer = nullptr;
  CVMetalTextureRef metal = nullptr;

  void release()
  {
    if (metal != nullptr) {
      CFRelease(metal);
      metal = nullptr;
    }
    if (buffer != nullptr) {
      CVPixelBufferRelease(buffer);
      buffer = nullptr;
    }
  }
};

// The newest frame is shown; the older ones stay alive while frames in flight
// (Ogre's Metal render system keeps up to three) may still read them.
constexpr size_t kKeptFrames = 4;

}  // namespace

struct VtDirectImage::Impl
{
  Backend backend = Backend::NONE;
  std::string error;
  vt_image_transport::VtJpegDecoder decoder;

  std::mutex mutex;
  CVPixelBufferRef pending = nullptr;
  builtin_interfaces::msg::Time pending_stamp;

  std::array<Frame, kKeptFrames> frames;
  uint64_t frame_id = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  Ogre::MaterialPtr material;

  // OpenGL: one rectangle texture, attached to the newest IOSurface in the drawing context.
  GLuint gl_texture = 0;
  CGLContextObj gl_context = nullptr;
  CGLContextObj attached_context = nullptr;
  uint64_t attached_frame = 0;
  bool bound = false;
  GLint saved_active = GL_TEXTURE0;
  GLint saved_rect = 0;
  GLint saved_sampler = 0;

  // Metal: an Ogre texture that samples the CVMetalTexture of the newest frame.
  Ogre::TexturePtr metal_texture;
  CVMetalTextureCacheRef metal_cache = nullptr;

  void createGlMaterial(const std::string & name);
  void createMetalMaterial(const std::string & name);
  bool showMetal(Frame & frame);
};

void VtDirectImage::Impl::createGlMaterial(const std::string & name)
{
  material = Ogre::MaterialManager::getSingleton().create(name, "rviz_rendering");
  Ogre::Pass * pass = material->getTechnique(0)->getPass(0);
  pass->setLightingEnabled(false);
  pass->setDepthCheckEnabled(false);
  pass->setDepthWriteEnabled(false);
  pass->setCullingMode(Ogre::CULL_NONE);
  pass->setSceneBlending(Ogre::SBT_REPLACE);
  pass->setVertexProgram("rviz/glsl120/image_rect.vert");
  pass->setFragmentProgram("rviz/glsl120/image_rect.frag");
  pass->getFragmentProgramParameters()->setNamedConstant("image", 0);
  material->load();
  if (material->getBestTechnique() == nullptr) {
    error = "the rectangle texture programs (rviz/glsl120/image_rect) are not supported";
    backend = Backend::NONE;
  }
}

void VtDirectImage::Impl::createMetalMaterial(const std::string & name)
{
  id<MTLDevice> device = nil;
  auto * rs = static_cast<Ogre::MetalRenderSystem *>(Ogre::Root::getSingleton().getRenderSystem());
  if (rs->getActiveDevice() != nullptr) {
    device = rs->getActiveDevice()->mDevice;
  }
  if (device == nil ||
    CVMetalTextureCacheCreate(kCFAllocatorDefault, nullptr, device, nullptr, &metal_cache) !=
    kCVReturnSuccess)
  {
    error = "no Metal texture cache for Ogre's device";
    backend = Backend::NONE;
    return;
  }
  // Ogre never reads its own 1x1 storage: sampling goes to the frame's MTLTexture.
  metal_texture = Ogre::TextureManager::getSingleton().createManual(
    name + "Texture", "rviz_rendering", Ogre::TEX_TYPE_2D, 1, 1, 0, Ogre::PF_A8R8G8B8,
    Ogre::TU_STATIC_WRITE_ONLY);
  material = rviz_rendering::MaterialManager::createMaterialWithNoLighting(name);
  material->setSceneBlending(Ogre::SBT_REPLACE);
  material->setDepthWriteEnabled(false);
  material->setDepthCheckEnabled(false);
  material->setCullingMode(Ogre::CULL_NONE);
  Ogre::TextureUnitState * tu = material->getTechnique(0)->getPass(0)->createTextureUnitState();
  tu->setTexture(metal_texture);
  tu->setTextureFiltering(Ogre::TFO_NONE);
  tu->setTextureAddressingMode(Ogre::TextureUnitState::TAM_CLAMP);
}

bool VtDirectImage::Impl::showMetal(Frame & frame)
{
  const size_t w = CVPixelBufferGetWidth(frame.buffer);
  const size_t h = CVPixelBufferGetHeight(frame.buffer);
  const CVReturn result = CVMetalTextureCacheCreateTextureFromImage(
    kCFAllocatorDefault, metal_cache, frame.buffer, nullptr, MTLPixelFormatBGRA8Unorm, w, h, 0,
    &frame.metal);
  id<MTLTexture> texture = frame.metal != nullptr ? CVMetalTextureGetTexture(frame.metal) : nil;
  if (result != kCVReturnSuccess || texture == nil) {
    error = "CVMetalTextureCacheCreateTextureFromImage failed: " + std::to_string(result);
    return false;
  }
  static_cast<Ogre::MetalTexture *>(metal_texture.get())->_setExternalTexture(texture);
  CVMetalTextureCacheFlush(metal_cache, 0);
  return true;
}

bool VtDirectImage::requested(const std::string & topic)
{
  const char * transport = std::getenv("RVIZ_COMPRESSED_TRANSPORT");
  return transport != nullptr && std::string(transport) == "vtdirect" &&
         topic.substr(topic.find_last_of('/') + 1) == "compressed";
}

VtDirectImage::VtDirectImage()
: impl_(std::make_unique<Impl>())
{
  static int count = 0;
  const std::string name = "VtDirectImage" + std::to_string(count++);
  impl_->backend = detectBackend();
  switch (impl_->backend) {
    case Backend::GL:
    case Backend::GL3PLUS:
      impl_->createGlMaterial(name);
      break;
    case Backend::METAL:
      impl_->createMetalMaterial(name);
      break;
    case Backend::NONE:
      impl_->error = "no zero-copy path for this render system";
      break;
  }
}

VtDirectImage::~VtDirectImage()
{
  if (impl_->gl_texture != 0) {
    CGLContextObj previous = CGLGetCurrentContext();
    CGLSetCurrentContext(impl_->gl_context);
    glDeleteTextures(1, &impl_->gl_texture);
    CGLSetCurrentContext(previous);
  }
  if (impl_->gl_context != nullptr) {
    CGLReleaseContext(impl_->gl_context);
  }
  if (impl_->metal_texture) {
    static_cast<Ogre::MetalTexture *>(impl_->metal_texture.get())->_setExternalTexture(nil);
    Ogre::TextureManager::getSingleton().remove(impl_->metal_texture);
  }
  if (impl_->material) {
    Ogre::MaterialManager::getSingleton().remove(impl_->material);
  }
  for (auto & frame : impl_->frames) {
    frame.release();
  }
  if (impl_->pending != nullptr) {
    CVPixelBufferRelease(impl_->pending);
  }
  if (impl_->metal_cache != nullptr) {
    CFRelease(impl_->metal_cache);
  }
}

bool VtDirectImage::supported() const
{
  return impl_->backend != Backend::NONE;
}

bool VtDirectImage::addFrame(
  const uint8_t * data, size_t size, const builtin_interfaces::msg::Time & stamp)
{
  CVPixelBufferRef buffer = impl_->decoder.decode(data, size);
  if (buffer == nullptr) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->error = impl_->decoder.error();
    return false;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->pending != nullptr) {
    CVPixelBufferRelease(impl_->pending);
  }
  impl_->pending = buffer;
  impl_->pending_stamp = stamp;
  return true;
}

bool VtDirectImage::update(builtin_interfaces::msg::Time * stamp)
{
  Frame frame;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    frame.buffer = impl_->pending;
    impl_->pending = nullptr;
    *stamp = impl_->pending_stamp;
  }
  if (frame.buffer == nullptr || impl_->backend == Backend::NONE) {
    frame.release();
    return false;
  }
  if (impl_->backend == Backend::METAL && !impl_->showMetal(frame)) {
    frame.release();
    return false;
  }
  impl_->frames.back().release();
  for (size_t i = impl_->frames.size() - 1; i > 0; --i) {
    impl_->frames[i] = impl_->frames[i - 1];
  }
  impl_->frames[0] = frame;
  ++impl_->frame_id;

  const auto width = static_cast<uint32_t>(CVPixelBufferGetWidth(frame.buffer));
  const auto height = static_cast<uint32_t>(CVPixelBufferGetHeight(frame.buffer));
  if (impl_->backend != Backend::METAL && (width != impl_->width || height != impl_->height)) {
    impl_->material->getTechnique(0)->getPass(0)->getFragmentProgramParameters()->
    setNamedConstant("size", Ogre::Vector2(width, height));
  }
  impl_->width = width;
  impl_->height = height;
  return true;
}

void VtDirectImage::clear()
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->pending != nullptr) {
    CVPixelBufferRelease(impl_->pending);
    impl_->pending = nullptr;
  }
  // The shown frames stay alive until replaced: the GPU may still read them.
  impl_->width = 0;
  impl_->height = 0;
}

uint32_t VtDirectImage::width() const
{
  return impl_->width;
}

uint32_t VtDirectImage::height() const
{
  return impl_->height;
}

const Ogre::MaterialPtr & VtDirectImage::material() const
{
  return impl_->material;
}

void VtDirectImage::preRender()
{
  Impl & d = *impl_;
  CGLContextObj context = CGLGetCurrentContext();
  if ((d.backend != Backend::GL && d.backend != Backend::GL3PLUS) ||
    d.frames[0].buffer == nullptr || d.width == 0 || context == nullptr)
  {
    return;
  }
  // Ogre's state cache does not see these bindings: postRender() puts them back.
  glGetIntegerv(GL_ACTIVE_TEXTURE, &d.saved_active);
  glActiveTexture(GL_TEXTURE0);
  glGetIntegerv(GL_TEXTURE_BINDING_RECTANGLE, &d.saved_rect);
  if (d.backend == Backend::GL3PLUS) {
    // A sampler object of an earlier pass would override the texture's own filtering.
    glGetIntegerv(GL_SAMPLER_BINDING, &d.saved_sampler);
    glBindSampler(0, 0);
  }
  if (d.gl_texture == 0) {
    glGenTextures(1, &d.gl_texture);
    d.gl_context = CGLRetainContext(context);
    glBindTexture(GL_TEXTURE_RECTANGLE, d.gl_texture);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  }
  glBindTexture(GL_TEXTURE_RECTANGLE, d.gl_texture);
  if (d.attached_frame != d.frame_id || d.attached_context != context) {
    const CGLError result = CGLTexImageIOSurface2D(
      context, GL_TEXTURE_RECTANGLE, GL_RGBA, static_cast<GLsizei>(d.width),
      static_cast<GLsizei>(d.height), GL_BGRA, GL_UNSIGNED_INT_8_8_8_8_REV,
      CVPixelBufferGetIOSurface(d.frames[0].buffer), 0);
    if (result != kCGLNoError) {
      d.error = std::string("CGLTexImageIOSurface2D failed: ") + CGLErrorString(result);
    }
    d.attached_frame = d.frame_id;
    d.attached_context = context;
  }
  glActiveTexture(static_cast<GLenum>(d.saved_active));
  d.bound = true;
}

void VtDirectImage::postRender()
{
  Impl & d = *impl_;
  if (!d.bound) {
    return;
  }
  d.bound = false;
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_RECTANGLE, static_cast<GLuint>(d.saved_rect));
  if (d.backend == Backend::GL3PLUS) {
    glBindSampler(0, static_cast<GLuint>(d.saved_sampler));
  }
  glActiveTexture(static_cast<GLenum>(d.saved_active));
}

const std::string & VtDirectImage::error() const
{
  return impl_->error;
}

}  // namespace displays
}  // namespace rviz_default_plugins
