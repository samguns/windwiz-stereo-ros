// SPDX-License-Identifier: Apache-2.0

#include "windwiz_rgbd_plugin/rgbd_display.hpp"

#include <QPainter>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/properties/status_property.hpp"
namespace windwiz_rgbd_plugin
{

namespace
{
constexpr std::chrono::seconds kStaleTimeout{2};
}  // namespace

ImageView::ImageView(QWidget * parent)
: QLabel(parent)
{
  setMinimumSize(160, 120);
  setAlignment(Qt::AlignCenter);
  placeholder_ = "Waiting for RGB-D messages";
}

void ImageView::setImage(const QImage & image)
{
  image_ = image;
  placeholder_.clear();
  update();
}

void ImageView::setPlaceholder(const QString & text)
{
  image_ = QImage();
  placeholder_ = text;
  update();
}

void ImageView::paintEvent(QPaintEvent * event)
{
  Q_UNUSED(event);
  QPainter painter(this);
  painter.fillRect(rect(), QColor(20, 20, 20));
  if (!image_.isNull()) {
    const QImage scaled = image_.scaled(size(), Qt::KeepAspectRatio, Qt::SmoothTransformation);
    const QPoint top_left((width() - scaled.width()) / 2, (height() - scaled.height()) / 2);
    painter.drawImage(top_left, scaled);
  } else if (!placeholder_.isEmpty()) {
    painter.setPen(QColor(200, 200, 200));
    painter.drawText(rect(), Qt::AlignCenter | Qt::TextWordWrap, placeholder_);
  }
}

RGBDDisplay::RGBDDisplay()
{
  display_property_group_ = new rviz_common::properties::Property(
    "Display Options", QVariant(), "Options for displaying RGB and depth images", this);

  show_rgb_property_ = new rviz_common::properties::BoolProperty(
    "Show RGB", true, "Show the RGB image", display_property_group_,
    SLOT(updateOptions()));

  show_depth_property_ = new rviz_common::properties::BoolProperty(
    "Show Depth", true, "Show the depth image", display_property_group_,
    SLOT(updateOptions()));

  show_overlay_property_ = new rviz_common::properties::BoolProperty(
    "Show Depth Overlay", false, "Show depth image as overlay on RGB",
    display_property_group_, SLOT(updateOptions()));

  rotate_property_ = new rviz_common::properties::BoolProperty(
    "Rotate 180°", false, "Rotate both RGB and depth images 180 degrees",
    display_property_group_, SLOT(updateOptions()));

  depth_property_group_ = new rviz_common::properties::Property(
    "Depth Visualization", QVariant(), "Settings for depth image visualization", this);

  min_depth_property_ = new rviz_common::properties::FloatProperty(
    "Min Range (m)", 0.1f, "Minimum depth value for colormap (meters)",
    depth_property_group_, SLOT(updateOptions()));
  min_depth_property_->setMin(0.0);

  max_depth_property_ = new rviz_common::properties::FloatProperty(
    "Max Range (m)", 5.0f, "Maximum depth value for colormap (meters)",
    depth_property_group_, SLOT(updateOptions()));
  max_depth_property_->setMin(0.0);

  use_jet_property_ = new rviz_common::properties::BoolProperty(
    "Use Jet Colormap", true, "Apply jet colormap to depth image",
    depth_property_group_, SLOT(updateOptions()));

  overlay_alpha_property_ = new rviz_common::properties::FloatProperty(
    "Overlay Alpha", 0.5f, "Alpha transparency for depth overlay (0.0 - 1.0)",
    depth_property_group_, SLOT(updateOptions()));
  overlay_alpha_property_->setMin(0.0);
  overlay_alpha_property_->setMax(1.0);
}

RGBDDisplay::~RGBDDisplay()
{
  if (view_ && view_->parent() == nullptr) {
    delete view_;
  }
  view_ = nullptr;
}

void RGBDDisplay::onInitialize()
{
  RTDClass::onInitialize();
  if (topic_property_->getTopicStd().empty()) {
    topic_property_->setString("/camera/camera/rgbd");
  }
  topic_property_->setMessageType("windwiz_camera_msgs/msg/RGBD");
  topic_property_->setDescription("WindWiz RGBD topic to subscribe to");

  view_ = new ImageView();
  view_->setMinimumSize(320, 180);
  setAssociatedWidget(view_);
}

void RGBDDisplay::reset()
{
  RTDClass::reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.reset();
    received_any_ = false;
  }
  latest_.reset();
  stale_ = false;
  if (view_) view_->setPlaceholder("Waiting for RGB-D messages");
}

void RGBDDisplay::onEnable()
{
  RTDClass::onEnable();
}

void RGBDDisplay::onDisable()
{
  RTDClass::onDisable();
  if (view_) view_->setPlaceholder("Waiting for RGB-D messages");
}

void RGBDDisplay::processMessage(windwiz_camera_msgs::msg::RGBD::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = msg;
  last_received_ = std::chrono::steady_clock::now();
  received_any_ = true;
}

void RGBDDisplay::updateOptions()
{
  redraw_ = true;
}

ComposeOptions RGBDDisplay::options() const
{
  ComposeOptions result;
  const bool show_rgb = show_rgb_property_->getBool();
  const bool show_depth = show_depth_property_->getBool();
  const bool show_overlay = show_overlay_property_->getBool() && show_depth && show_rgb;
  if (show_overlay) {
    result.mode = Mode::Overlay;
  } else if (show_rgb && show_depth) {
    result.mode = Mode::SideBySide;
  } else if (show_depth) {
    result.mode = Mode::Depth;
  } else {
    result.mode = Mode::Rgb;
  }
  result.min_depth_m = min_depth_property_->getFloat();
  result.max_depth_m = max_depth_property_->getFloat();
  result.colormap = use_jet_property_->getBool() ? Colormap::Jet : Colormap::Grayscale;
  result.overlay_alpha = overlay_alpha_property_->getFloat();
  result.rotate_180 = rotate_property_->getBool();
  return result;
}

void RGBDDisplay::update(std::chrono::nanoseconds wall_dt, std::chrono::nanoseconds ros_dt)
{
  Q_UNUSED(wall_dt);
  Q_UNUSED(ros_dt);

  windwiz_camera_msgs::msg::RGBD::ConstSharedPtr incoming;
  bool received_any = false;
  std::chrono::steady_clock::time_point last_received;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    incoming = pending_;
    pending_.reset();
    received_any = received_any_;
    last_received = last_received_;
  }

  if (incoming) {
    latest_ = incoming;
    stale_ = false;
    redraw_ = true;
  }

  if (received_any && !stale_ && isEnabled() &&
    std::chrono::steady_clock::now() - last_received > kStaleTimeout)
  {
    stale_ = true;
    latest_.reset();
    setStatus(
      rviz_common::properties::StatusProperty::Warn, "Data",
      "RGB-D data unavailable: no message received for 2 seconds");
    if (view_) view_->setPlaceholder("RGB-D data unavailable");
    redraw_ = false;
  }

  if (!received_any && isEnabled()) {
    setStatus(
      rviz_common::properties::StatusProperty::Warn, "Data",
      "RGB-D data unavailable: waiting for messages. Start the driver with enable_rgbd:=true.");
  }

  if (redraw_ && latest_) {
    redraw_ = false;
    render();
  }
}

void RGBDDisplay::render()
{
  if (!latest_ || !view_) return;

  RgbImage composed;
  std::string error;
  const bool ok = compose(latest_->rgb, latest_->depth, options(), composed, error);

  const QString info = QString("%1x%2 RGB, %3x%4 depth, stamp %5.%6, frame %7")
    .arg(latest_->rgb.width).arg(latest_->rgb.height)
    .arg(latest_->depth.width).arg(latest_->depth.height)
    .arg(latest_->header.stamp.sec)
    .arg(latest_->header.stamp.nanosec, 9, 10, QChar('0'))
    .arg(QString::fromStdString(latest_->header.frame_id));

  if (!ok) {
    setStatus(
      rviz_common::properties::StatusProperty::Error, "Image",
      QString::fromStdString(error) + ". " + info);
    view_->setPlaceholder(QString::fromStdString(error));
    return;
  }

  QImage image(
    composed.pixels.data(), composed.width, composed.height, composed.width * 3,
    QImage::Format_RGB888);
  view_->setImage(image.copy());

  if (error.empty()) {
    setStatus(rviz_common::properties::StatusProperty::Ok, "Image", info);
  } else {
    setStatus(
      rviz_common::properties::StatusProperty::Warn, "Image",
      QString::fromStdString(error) + ". " + info);
  }
  setStatus(rviz_common::properties::StatusProperty::Ok, "Data", "Receiving RGB-D messages");
}

}  // namespace windwiz_rgbd_plugin

PLUGINLIB_EXPORT_CLASS(windwiz_rgbd_plugin::RGBDDisplay, rviz_common::Display)
