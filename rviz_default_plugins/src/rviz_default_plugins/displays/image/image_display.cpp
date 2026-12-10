/*
 * Copyright (c) 2012, Willow Garage, Inc.
 * Copyright (c) 2017, Bosch Software Innovations GmbH.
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
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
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

#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include <OgreCamera.h>
#include <OgreManualObject.h>
#include <OgreMaterialManager.h>
#include <OgreRectangle2D.h>
#include <OgreRenderSystem.h>
#include <OgreRenderWindow.h>
#include <OgreRoot.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <OgreViewport.h>

#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/validate_floats.hpp"
#include "rviz_common/uniform_string_stream.hpp"
#include "rviz_rendering/material_manager.hpp"
#include "rviz_rendering/render_window.hpp"

#include "rviz_default_plugins/displays/image/ros_image_texture.hpp"
#include "rviz_default_plugins/displays/image/image_display.hpp"
#include "hidden_panel.hpp"
#include "rviz_default_plugins/displays/latency_log.hpp"
#include "image_downsample_property.hpp"
#include "rviz_default_plugins/displays/image/ros_image_texture_iface.hpp"
#ifdef RVIZ_DEFAULT_PLUGINS_VT_DIRECT
# include "vt_direct_image.hpp"
#endif

namespace rviz_default_plugins
{
namespace displays
{

#ifdef RVIZ_DEFAULT_PLUGINS_VT_DIRECT
namespace
{
// Lets VtDirectImage bind its texture in the context that draws the panel.
class VtDirectRectangle : public Ogre::Rectangle2D
{
public:
  explicit VtDirectRectangle(const std::unique_ptr<VtDirectImage> & vt_direct)
  : Ogre::Rectangle2D(true), vt_direct_(vt_direct) {}

  bool preRender(Ogre::SceneManager * sm, Ogre::RenderSystem * rsys) override
  {
    if (vt_direct_) {
      vt_direct_->preRender();
    }
    return Ogre::Rectangle2D::preRender(sm, rsys);
  }

  void postRender(Ogre::SceneManager * sm, Ogre::RenderSystem * rsys) override
  {
    Ogre::Rectangle2D::postRender(sm, rsys);
    if (vt_direct_) {
      vt_direct_->postRender();
    }
  }

private:
  const std::unique_ptr<VtDirectImage> & vt_direct_;
};
}  // namespace
#endif

ImageDisplay::ImageDisplay()
: ImageDisplay(std::make_unique<ROSImageTexture>()) {}

ImageDisplay::ImageDisplay(std::unique_ptr<ROSImageTextureIface> texture)
: texture_(std::move(texture))
{
  normalize_property_ = new rviz_common::properties::BoolProperty(
    "Normalize Range",
    true,
    "If set to true, will try to estimate the range of possible values from the received images.",
    this,
    SLOT(updateNormalizeOptions()));

  min_property_ = new rviz_common::properties::FloatProperty(
    "Min Value",
    0.0,
    "Value which will be displayed as black.",
    this,
    SLOT(updateNormalizeOptions()));

  max_property_ = new rviz_common::properties::FloatProperty(
    "Max Value",
    1.0,
    "Value which will be displayed as white.",
    this,
    SLOT(updateNormalizeOptions()));

  median_buffer_size_property_ = new rviz_common::properties::IntProperty(
    "Median window",
    5,
    "Window size for median filter used for computing min/max.",
    this,
    SLOT(updateNormalizeOptions()));

  linear_input_property_ = new rviz_common::properties::BoolProperty(
    "Linear input", false,
    "Treat pixel values as linear light and apply sRGB encoding before display. "
    "Use this for sources that output linear-response images, "
    "which would otherwise appear too dark on a standard display. "
    "This option only affects Bayer-encoded images.",
    this, SLOT(updateLinearInput()));
  linear_input_property_->setHidden(true);

  downsample_property_ = std::make_unique<ImageDownsampleProperty>(this);

  got_float_image_ = false;
  got_bayer_image_ = false;
}

void ImageDisplay::onInitialize()
{
  ITDClass::onInitialize();

  updateNormalizeOptions();
  updateLinearInput();
  setupScreenRectangle();

  setupRenderPanel();

  render_panel_->getRenderWindow()->setupSceneAfterInit(
    [this](Ogre::SceneNode * scene_node) {
      scene_node->attachObject(screen_rect_.get());
    });
}

ImageDisplay::~ImageDisplay() = default;

void ImageDisplay::onEnable()
{
  subscribe();
}

void ImageDisplay::onDisable()
{
  unsubscribe();
  clear();
}

void ImageDisplay::subscribe()
{
#ifdef RVIZ_DEFAULT_PLUGINS_VT_DIRECT
  if (isEnabled() && !topic_property_->isEmpty() &&
    VtDirectImage::requested(topic_property_->getTopicStd()))
  {
    subscribeVtDirect();
    return;
  }
#endif
  ITDClass::subscribe();
}

void ImageDisplay::unsubscribe()
{
  vt_subscription_.reset();
  ITDClass::unsubscribe();
}

void ImageDisplay::subscribeVtDirect()
{
#ifdef RVIZ_DEFAULT_PLUGINS_VT_DIRECT
  using sensor_msgs::msg::CompressedImage;
  if (!vt_direct_) {
    vt_direct_ = std::make_unique<VtDirectImage>();
  }
  if (!vt_direct_->supported()) {
    setStatus(
      rviz_common::properties::StatusProperty::Error, "Topic",
      QString::fromStdString("vtdirect: " + vt_direct_->error()));
    return;
  }
  try {
    rclcpp::Node::SharedPtr node = rviz_ros_node_.lock()->get_raw_node();
    vt_subscription_ = node->create_subscription<CompressedImage>(
      topic_property_->getTopicStd(), qos_profile,
      [this](CompressedImage::ConstSharedPtr msg) {
        if (!msg || !isEnabled()) {
          return;
        }
        ++messages_received_;
        QString topic_str = QString::number(messages_received_) + " messages received";
        if (auto node_interface = rviz_ros_node_.lock()) {
          const double duration =
          (node_interface->get_raw_node()->now() - subscription_start_time_).seconds();
          topic_str += " at " + QString::number(messages_received_ / duration, 'f', 1) + " hz.";
        }
        setStatus(rviz_common::properties::StatusProperty::Ok, "Topic", topic_str);
        if (vt_direct_->addFrame(msg->data.data(), msg->data.size(), msg->header.stamp)) {
          return;
        }
        // A frame VideoToolbox refuses (not a baseline JPEG) is dropped.
        const auto now = std::chrono::steady_clock::now();
        if (now - vt_warning_time_ > std::chrono::seconds(5)) {
          vt_warning_time_ = now;
          const std::string text = "vtdirect: frame not shown (" + vt_direct_->error() + ")";
          RVIZ_COMMON_LOG_WARNING(text);
          setStatus(
            rviz_common::properties::StatusProperty::Warn, "Image",
            QString::fromStdString(text));
        }
      });
    subscription_start_time_ = node->now();
    setStatus(rviz_common::properties::StatusProperty::Ok, "Topic", "OK");
  } catch (rclcpp::exceptions::InvalidTopicNameError & e) {
    setStatus(
      rviz_common::properties::StatusProperty::Error, "Topic",
      QString("Error subscribing: ") + e.what());
  }
#endif
}

void ImageDisplay::updateLinearInput()
{
  texture_->setLinearInput(linear_input_property_->getBool());
}

void ImageDisplay::updateNormalizeOptions()
{
  if (got_float_image_) {
    bool normalize = normalize_property_->getBool();

    normalize_property_->setHidden(false);
    min_property_->setHidden(normalize);
    max_property_->setHidden(normalize);
    median_buffer_size_property_->setHidden(!normalize);

    texture_->setNormalizeFloatImage(
      normalize, min_property_->getFloat(), max_property_->getFloat());
    texture_->setMedianFrames(median_buffer_size_property_->getInt());
  } else {
    normalize_property_->setHidden(true);
    min_property_->setHidden(true);
    max_property_->setHidden(true);
    median_buffer_size_property_->setHidden(true);
  }
}

void ImageDisplay::clear()
{
  texture_->clear();
  if (vt_direct_) {
    vt_direct_->clear();
  }
}

void ImageDisplay::update(float wall_dt, float ros_dt)
{
  (void) wall_dt;
  (void) ros_dt;
  if (skipHiddenPanel(*render_panel_)) {
    return;
  }
  try {
    downsample_property_->apply(*texture_, *render_panel_);
    float img_width = 0.0f;
    float img_height = 0.0f;
    if (vt_subscription_) {
      builtin_interfaces::msg::Time stamp;
      if (vt_direct_->update(&stamp)) {
        logLatency("image", stamp);
      }
      img_width = vt_direct_->width();
      img_height = vt_direct_->height();
    } else {
      if (texture_->update()) {
        if (auto image = texture_->getImage()) {
          logLatency("image", image->header.stamp);
        }
      }
      img_width = texture_->getWidth();
      img_height = texture_->getHeight();
    }
    const bool vt_material = vt_subscription_ && img_width > 0;
    if (vt_material != vt_material_) {
      vt_material_ = vt_material;
      screen_rect_->setMaterial(vt_material ? vt_direct_->material() : material_);
    }

    // make sure the aspect ratio of the image is preserved
    float win_width = render_panel_->width();
    float win_height = render_panel_->height();

    if (img_width != 0 && img_height != 0 && win_width != 0 && win_height != 0) {
      float img_aspect = img_width / img_height;
      float win_aspect = win_width / win_height;

      if (img_aspect > win_aspect) {
        screen_rect_->setCorners(
          -1.0f, 1.0f * win_aspect / img_aspect, 1.0f, -1.0f * win_aspect / img_aspect, false);
      } else {
        screen_rect_->setCorners(
          -1.0f * img_aspect / win_aspect, 1.0f, 1.0f * img_aspect / win_aspect, -1.0f, false);
      }
    }
  } catch (UnsupportedImageEncoding & e) {
    setStatus(rviz_common::properties::StatusProperty::Error, "Image", e.what());
  }
}

void ImageDisplay::reset()
{
  ITDClass::reset();
  clear();
}

/* This is called by incomingMessage(). */
void ImageDisplay::processMessage(sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  bool got_float_image = msg->encoding == sensor_msgs::image_encodings::TYPE_32FC1 ||
    msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
    msg->encoding == sensor_msgs::image_encodings::TYPE_16SC1 ||
    msg->encoding == sensor_msgs::image_encodings::MONO16 ||
    (sensor_msgs::image_encodings::isBayer(msg->encoding) &&
    sensor_msgs::image_encodings::bitDepth(msg->encoding) == 16);

  if (got_float_image != got_float_image_) {
    got_float_image_ = got_float_image;
    updateNormalizeOptions();
  }
  const bool got_bayer_image = sensor_msgs::image_encodings::isBayer(msg->encoding);
  if (got_bayer_image != got_bayer_image_) {
    got_bayer_image_ = got_bayer_image;
    linear_input_property_->setHidden(!got_bayer_image);
  }
  texture_->addMessage(msg);
}

void ImageDisplay::setupScreenRectangle()
{
  static int count = 0;
  rviz_common::UniformStringStream ss;
  ss << "ImageDisplayObject" << count++;

#ifdef RVIZ_DEFAULT_PLUGINS_VT_DIRECT
  screen_rect_ = std::make_unique<VtDirectRectangle>(vt_direct_);
#else
  screen_rect_ = std::make_unique<Ogre::Rectangle2D>(true);
#endif
  screen_rect_->setRenderQueueGroup(Ogre::RENDER_QUEUE_OVERLAY - 1);
  screen_rect_->setCorners(-1.0f, 1.0f, 1.0f, -1.0f);

  ss << "Material";
  material_ = rviz_rendering::MaterialManager::createMaterialWithNoLighting(ss.str());
  material_->setSceneBlending(Ogre::SBT_REPLACE);
  material_->setDepthWriteEnabled(false);
  material_->setDepthCheckEnabled(false);

  Ogre::TextureUnitState * tu =
    material_->getTechnique(0)->getPass(0)->createTextureUnitState();
  tu->setTextureName(texture_->getName());
  tu->setTextureFiltering(Ogre::TFO_NONE);
  tu->setTextureAddressingMode(Ogre::TextureUnitState::TAM_CLAMP);

  material_->setCullingMode(Ogre::CULL_NONE);
  Ogre::AxisAlignedBox aabInf;
  aabInf.setInfinite();
  screen_rect_->setBoundingBox(aabInf);
  screen_rect_->setMaterial(material_);
}

void ImageDisplay::setupRenderPanel()
{
  render_panel_ = std::make_unique<rviz_common::RenderPanel>();
  render_panel_->resize(640, 480);
  render_panel_->initialize(context_);
  setAssociatedWidget(render_panel_.get());

  static int count = 0;
  render_panel_->getRenderWindow()->setObjectName(
    "ImageDisplayRenderWindow" + QString::number(count++));
}

}  // namespace displays
}  // namespace rviz_default_plugins

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(rviz_default_plugins::displays::ImageDisplay, rviz_common::Display)
