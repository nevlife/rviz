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


#ifndef RVIZ_DEFAULT_PLUGINS__DISPLAYS__POINTCLOUD__AUTO_POINT_STRIDE_HPP_
#define RVIZ_DEFAULT_PLUGINS__DISPLAYS__POINTCLOUD__AUTO_POINT_STRIDE_HPP_

#include <cstdint>
#include <cstdlib>
#include <string>

namespace rviz_default_plugins
{

/// RVIZ_AUTO_POINT_STRIDE=1: raises the point stride of GPU clouds while frames take long and
/// lowers it again once they are fast. Off by default; then stride() stays 1.
class AutoPointStride
{
public:
  static bool enabled()
  {
    static const bool on = [] {
        const char * value = std::getenv("RVIZ_AUTO_POINT_STRIDE");
        return value != nullptr && std::string(value) == "1";
      }();
    return on;
  }

  /// One frame, frame_ms after the previous one. A smoothed time over slow_ms doubles the
  /// stride (up to max_stride); fast_frames frames in a row under fast_ms halve it.
  void frame(double frame_ms)
  {
    average_ms_ = average_ms_ == 0.0 ? frame_ms : 0.9 * average_ms_ + 0.1 * frame_ms;
    if (average_ms_ > slow_ms && stride_ < max_stride) {
      stride_ *= 2;
      average_ms_ = 0.0;  // judge the new stride on its own frames
      fast_ = 0;
      return;
    }
    fast_ = average_ms_ < fast_ms ? fast_ + 1 : 0;
    if (fast_ >= fast_frames && stride_ > 1) {
      stride_ /= 2;
      fast_ = 0;
    }
  }

  uint32_t stride() const {return stride_;}

  static constexpr double slow_ms = 45.0;
  static constexpr double fast_ms = 36.0;
  static constexpr int fast_frames = 90;
  static constexpr uint32_t max_stride = 16;

private:
  double average_ms_ = 0.0;
  int fast_ = 0;
  uint32_t stride_ = 1;
};

}  // namespace rviz_default_plugins

#endif  // RVIZ_DEFAULT_PLUGINS__DISPLAYS__POINTCLOUD__AUTO_POINT_STRIDE_HPP_
