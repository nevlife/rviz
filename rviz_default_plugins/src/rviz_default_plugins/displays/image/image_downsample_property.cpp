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


#include "image_downsample_property.hpp"

#include <cmath>

namespace rviz_default_plugins
{
namespace displays
{

using Downsample = ROSImageTextureIface::Downsample;

ImageDownsampleProperty::ImageDownsampleProperty(rviz_common::properties::Property * parent)
{
  mode_ = new rviz_common::properties::EnumProperty(
    "Downsample", "Off",
    "Shrink 8-bit mono, RGB and RGBA images by an integer factor before conversion and upload, "
    "keeping them at least as large as the panel. Nearest takes every k-th pixel, Box averages "
    "each k x k block. The full message is still received.",
    parent);
  mode_->addOption("Off", static_cast<int>(Downsample::OFF));
  mode_->addOption("Nearest", static_cast<int>(Downsample::NEAREST));
  mode_->addOption("Box", static_cast<int>(Downsample::BOX));
  max_width_ = new rviz_common::properties::IntProperty(
    "Max Texture Width", 0,
    "With Downsample on: the width to keep at least instead of the panel's. 0 follows the panel.",
    mode_);
  max_width_->setMin(0);
}

void ImageDownsampleProperty::apply(ROSImageTextureIface & texture, const QWidget & panel) const
{
  const auto mode = static_cast<Downsample>(mode_->getOptionInt());
  if (mode == Downsample::OFF) {
    texture.setDownsample(Downsample::OFF, 0, 0);
    return;
  }
  if (max_width_->getInt() > 0) {
    texture.setDownsample(mode, static_cast<uint32_t>(max_width_->getInt()), 0);
    return;
  }
  const double scale = panel.devicePixelRatioF();
  texture.setDownsample(
    mode, static_cast<uint32_t>(std::ceil(panel.width() * scale)),
    static_cast<uint32_t>(std::ceil(panel.height() * scale)));
}

}  // namespace displays
}  // namespace rviz_default_plugins
