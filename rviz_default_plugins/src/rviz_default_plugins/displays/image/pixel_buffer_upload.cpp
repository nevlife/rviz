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


#define GL_GLEXT_PROTOTYPES
#include "pixel_buffer_upload.hpp"

#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>

#include <cstdlib>
#include <cstring>
#include <string>

namespace rviz_default_plugins
{
namespace displays
{

bool PixelBufferUpload::enabled()
{
  static const bool on = [] {
      const char * value = std::getenv("RVIZ_IMAGE_ASYNC_UPLOAD");
      return value != nullptr && std::string(value) == "1";
    }();
  return on;
}

PixelBufferUpload::~PixelBufferUpload()
{
  // The GL context may already be gone when rviz shuts down; the driver frees the buffers with
  // it, so only buffers of a live context are deleted.
  if (buffers_[0] != 0 && glXGetCurrentContext() != nullptr) {
    glDeleteBuffers(static_cast<GLsizei>(buffers_.size()), buffers_.data());
  }
}

static bool glFormat(Ogre::PixelFormat format, GLenum & gl_format, size_t & bytes_per_pixel)
{
  // Byte order in memory, as Ogre's GL render system maps them on a little-endian host.
  switch (format) {
    case Ogre::PF_BYTE_RGB:
      gl_format = GL_RGB;
      bytes_per_pixel = 3;
      return true;
    case Ogre::PF_BYTE_BGR:
      gl_format = GL_BGR;
      bytes_per_pixel = 3;
      return true;
    case Ogre::PF_BYTE_RGBA:
      gl_format = GL_RGBA;
      bytes_per_pixel = 4;
      return true;
    case Ogre::PF_BYTE_BGRA:
      gl_format = GL_BGRA;
      bytes_per_pixel = 4;
      return true;
    case Ogre::PF_L8:
      gl_format = GL_LUMINANCE;
      bytes_per_pixel = 1;
      return true;
    default:
      return false;
  }
}

bool PixelBufferUpload::upload(
  const Ogre::TexturePtr & texture, uint32_t width, uint32_t height,
  Ogre::PixelFormat format, const uint8_t * pixels)
{
  GLenum gl_format = 0;
  size_t bytes_per_pixel = 0;
  if (!glFormat(format, gl_format, bytes_per_pixel)) {
    return false;
  }
  GLuint texture_id = 0;
  texture->getCustomAttribute("GLID", &texture_id);
  if (texture_id == 0) {
    return false;
  }
  const size_t size = static_cast<size_t>(width) * height * bytes_per_pixel;
  if (buffers_[0] == 0) {
    glGenBuffers(static_cast<GLsizei>(buffers_.size()), buffers_.data());
  }
  // Ogre caches the GL bindings, so the ones changed here are put back.
  GLint previous_texture = 0;
  GLint previous_unpack_buffer = 0;
  GLint previous_alignment = 0;
  glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
  glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previous_unpack_buffer);
  glGetIntegerv(GL_UNPACK_ALIGNMENT, &previous_alignment);

  glBindBuffer(GL_PIXEL_UNPACK_BUFFER, buffers_[next_]);
  next_ = (next_ + 1) % static_cast<int>(buffers_.size());
  // Orphaning gives fresh storage, so the copy never waits for a draw that still reads the old.
  glBufferData(GL_PIXEL_UNPACK_BUFFER, static_cast<GLsizeiptr>(size), nullptr, GL_STREAM_DRAW);
  void * mapped = glMapBufferRange(
    GL_PIXEL_UNPACK_BUFFER, 0, static_cast<GLsizeiptr>(size),
    GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT | GL_MAP_UNSYNCHRONIZED_BIT);
  if (mapped) {
    std::memcpy(mapped, pixels, size);
    glUnmapBuffer(GL_PIXEL_UNPACK_BUFFER);
    glBindTexture(GL_TEXTURE_2D, texture_id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexSubImage2D(
      GL_TEXTURE_2D, 0, 0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height),
      gl_format, GL_UNSIGNED_BYTE, nullptr);
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, previous_alignment);
  glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previous_texture));
  glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(previous_unpack_buffer));
  return mapped != nullptr;
}

}  // namespace displays
}  // namespace rviz_default_plugins
