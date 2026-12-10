// Copyright (c) 2026, nevlife. SPDX-License-Identifier: BSD-3-Clause

#ifndef RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__VT_DIRECT_IMAGE_HPP_
#define RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__VT_DIRECT_IMAGE_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <OgreMaterial.h>

#include "builtin_interfaces/msg/time.hpp"

namespace rviz_default_plugins
{
namespace displays
{

/// Shows JPEG frames decoded by VideoToolbox without copying their pixels on the CPU.
/**
 * The decoder writes each frame into an IOSurface. OpenGL (legacy and GL3Plus) attaches the
 * IOSurface to a rectangle texture of the context that draws the panel; Metal wraps it in an
 * MTLTexture that an Ogre texture samples in place of its own.
 * Selected with RVIZ_COMPRESSED_TRANSPORT=vtdirect for ".../compressed" topics.
 */
class VtDirectImage
{
public:
  /// True if RVIZ_COMPRESSED_TRANSPORT selects this path for the topic.
  static bool requested(const std::string & topic);

  VtDirectImage();
  ~VtDirectImage();
  VtDirectImage(const VtDirectImage &) = delete;
  VtDirectImage & operator=(const VtDirectImage &) = delete;

  /// False if the render system has no zero-copy path; error() says why.
  bool supported() const;

  /// Decodes a frame and keeps it for the next update(), replacing one not yet shown.
  /// Returns false with error() set if the frame could not be decoded.
  bool addFrame(const uint8_t * data, size_t size, const builtin_interfaces::msg::Time & stamp);

  /// Shows the newest decoded frame. Returns true and its stamp if the texture changed.
  bool update(builtin_interfaces::msg::Time * stamp);

  /// Drops all frames; the panel draws nothing until the next frame.
  void clear();

  uint32_t width() const;
  uint32_t height() const;

  /// The material for the screen rectangle while this path is used.
  const Ogre::MaterialPtr & material() const;

  /// Called right before and after the screen rectangle is drawn, in the drawing context.
  void preRender();
  void postRender();

  const std::string & error() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace displays
}  // namespace rviz_default_plugins

#endif  // RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__VT_DIRECT_IMAGE_HPP_
