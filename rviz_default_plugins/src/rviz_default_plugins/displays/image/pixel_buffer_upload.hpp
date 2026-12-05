/*
 * Copyright (c) 2026, nevlife.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */


#ifndef RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__PIXEL_BUFFER_UPLOAD_HPP_
#define RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__PIXEL_BUFFER_UPLOAD_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include <OgrePixelFormat.h>
#include <OgreTexture.h>

namespace rviz_default_plugins
{
namespace displays
{

/// Uploads image bytes to a texture through a GL pixel buffer object, so glTexSubImage2D reads
/// from GPU-visible memory and returns without waiting for the copy. Two buffers are used in
/// turn. Only for the legacy GL render system (Ogre "GL").
class PixelBufferUpload
{
public:
  /// Whether RVIZ_IMAGE_ASYNC_UPLOAD=1 was set when this was first called.
  static bool enabled();

  ~PixelBufferUpload();

  /// Copies a width x height image of the given format into the texture. False when the format
  /// has no plain GL equivalent or the texture is not a GL texture; nothing was done then.
  bool upload(
    const Ogre::TexturePtr & texture, uint32_t width, uint32_t height,
    Ogre::PixelFormat format, const uint8_t * pixels);

private:
  std::array<unsigned int, 2> buffers_{};
  int next_ = 0;
};

}  // namespace displays
}  // namespace rviz_default_plugins

#endif  // RVIZ_DEFAULT_PLUGINS__DISPLAYS__IMAGE__PIXEL_BUFFER_UPLOAD_HPP_
