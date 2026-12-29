// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <mutex>

#include <QImage>
#include <QLabel>

#include "rviz_common/properties/bool_property.hpp"
#include "rviz_common/properties/enum_property.hpp"
#include "rviz_common/properties/property.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/ros_topic_display.hpp"
#include "windwiz_camera_msgs/msg/rgbd.hpp"
#include "windwiz_rgbd_plugin/rgbd_image.hpp"

namespace windwiz_rgbd_plugin
{

class ImageView : public QLabel
{
  Q_OBJECT

public:
  explicit ImageView(QWidget * parent = nullptr);
  void setImage(const QImage & image);
  void setPlaceholder(const QString & text);

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  QImage image_;
  QString placeholder_;
};

// RViz2 display for windwiz_camera_msgs/msg/RGBD.
class RGBDDisplay : public rviz_common::RosTopicDisplay<windwiz_camera_msgs::msg::RGBD>
{
  Q_OBJECT

public:
  RGBDDisplay();
  ~RGBDDisplay() override;

  void onInitialize() override;
  void reset() override;
  void update(std::chrono::nanoseconds wall_dt, std::chrono::nanoseconds ros_dt) override;

protected:
  void processMessage(windwiz_camera_msgs::msg::RGBD::ConstSharedPtr msg) override;
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateOptions();

private:
  ComposeOptions options() const;
  void render();
  rviz_common::properties::Property * display_property_group_;
  rviz_common::properties::BoolProperty * show_rgb_property_;
  rviz_common::properties::BoolProperty * show_depth_property_;
  rviz_common::properties::BoolProperty * show_overlay_property_;
  rviz_common::properties::BoolProperty * rotate_property_;
  rviz_common::properties::Property * depth_property_group_;
  rviz_common::properties::FloatProperty * min_depth_property_;
  rviz_common::properties::FloatProperty * max_depth_property_;
  rviz_common::properties::BoolProperty * use_jet_property_;
  rviz_common::properties::FloatProperty * overlay_alpha_property_;

  ImageView * view_ = nullptr;

  std::mutex mutex_;
  windwiz_camera_msgs::msg::RGBD::ConstSharedPtr pending_;
  windwiz_camera_msgs::msg::RGBD::ConstSharedPtr latest_;
  std::chrono::steady_clock::time_point last_received_;
  bool received_any_ = false;
  bool stale_ = false;
  bool redraw_ = false;
};

}  // namespace windwiz_rgbd_plugin
