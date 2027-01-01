// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <algorithm>
#include <chrono>

#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

template <typename BaseNode>
image_transport::Publisher CameraNodeImpl<BaseNode>::make_image_publisher(const std::string& topic,
                                                                          const rclcpp::QoS& qos,
                                                                          bool depth) {
  // image_transport names this parameter after the topic relative to the node.
  std::string parameter = topic;
  if (!parameter.empty() && parameter.front() == '/') parameter.erase(0, 1);
  std::replace(parameter.begin(), parameter.end(), '/', '.');
  parameter += ".enable_pub_plugins";
  if (!this->has_parameter(parameter)) {
    // A minimal ROS installation may only ship raw transport. Keep explicit
    // parameter overrides intact and only advertise installed defaults.
    static const auto available = image_transport::getDeclaredTransports();
    const std::string extra = depth ? "image_transport/compressedDepth" : "image_transport/compressed";
    std::vector<std::string> plugins{"image_transport/raw"};
    for (const auto& transport : available) {
      if (transport == extra || transport == extra + "_pub" ||
          transport == extra.substr(extra.find('/') + 1)) {
        plugins.push_back(extra);
        break;
      }
    }
    this->template declare_parameter<std::vector<std::string>>(parameter, plugins);
  }
  if (depth) {
    // compressed_depth_image_transport replaces 16-bit depth values above depth_max metres
    // with 0. Its default of 10 m discards valid WindWiz depth, so the default here covers
    // every value a 16UC1 image in millimetres can hold (65.535 m).
    std::string depth_max = parameter.substr(0, parameter.size() - std::string(".enable_pub_plugins").size());
    depth_max += ".compressedDepth.depth_max";
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Maximum depth value (meter) kept by compressedDepth";
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = 1.0;
    descriptor.floating_point_range[0].to_value = 100.0;
    if (!this->has_parameter(depth_max)) {
      this->template declare_parameter<double>(depth_max, 100.0, descriptor);
    }
    // In a namespace the plugin also declares the deprecated name with a leading dot and
    // encodes with that value, so it needs the same default.
    const std::string deprecated_depth_max = "." + depth_max;
    if (std::string(this->get_namespace()).size() > 1 && !this->has_parameter(deprecated_depth_max)) {
      this->template declare_parameter<double>(
          deprecated_depth_max, this->get_parameter(depth_max).as_double(), descriptor);
    }
  }
  image_transport::RequiredInterfaces interfaces(
      this->get_node_base_interface(), this->get_node_parameters_interface(),
      this->get_node_logging_interface(), this->get_node_timers_interface(),
      this->get_node_topics_interface());
  return image_transport::create_publisher(interfaces, topic, qos);
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::image_subscribers(const image_transport::Publisher& pub) const {
  return pub.getNumSubscribers() > 0;
}

template <typename BaseNode>
std::int64_t CameraNodeImpl<BaseNode>::corrected_stamp(std::int64_t stamp_ns, int camera) const {
  if (camera < 0 || camera > 2 || !calibrated_) return stamp_ns;
  return apply_timeshift(stamp_ns, apply_timeshift_.load(), calibration_.has_timeshift_cam_imu[camera],
                         calibration_.timeshift_cam_imu[camera]);
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_timestamp_offsets() {
  if (!offsets_pub_ || !calibrated_) return;
  windwiz_camera_msgs::msg::TimestampOffsets msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = frames_.imu_optical();
  msg.left_timeshift_available = calibration_.has_timeshift_cam_imu[0];
  msg.right_timeshift_available = calibration_.has_timeshift_cam_imu[1];
  msg.color_timeshift_available = calibration_.has_timeshift_cam_imu[2];
  msg.left_timeshift_cam_imu = msg.left_timeshift_available ? calibration_.timeshift_cam_imu[0] : 0.0;
  msg.right_timeshift_cam_imu = msg.right_timeshift_available ? calibration_.timeshift_cam_imu[1] : 0.0;
  msg.color_timeshift_cam_imu = msg.color_timeshift_available ? calibration_.timeshift_cam_imu[2] : 0.0;
  msg.source = calibration_.source;
  offsets_pub_->publish(msg);

  const char* names[3] = {"left stereo camera (cam0)", "right stereo camera (cam1)", "RGB camera (cam2)"};
  for (int i = 0; i < 3; ++i) {
    if (i == 2 && (!enable_color_ || device_info_.rgb_node.empty())) continue;
    if (!calibration_.has_timeshift_cam_imu[i]) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                           "Timestamp offset timeshift_cam_imu is unavailable for the %s", names[i]);
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::create_publishers() {
  const std::string node_prefix = std::string(this->get_name()) + "/";
  auto topic = [&node_prefix](const std::string& name) { return node_prefix + name; };
  // Reliable delivery keeps large messages intact for best-effort and reliable subscribers.
  // Image and non-IMU metadata history is 24. Combined, gyro, accel, and IMU metadata keep 256.
  const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(24)).reliable();
  const auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(256)).reliable();
  const auto latched = rclcpp::QoS(1).transient_local().reliable();

  left_raw_pub_ = make_image_publisher(topic("left/image_raw"), sensor_qos, false);
  left_rect_pub_ = make_image_publisher(topic("left/image_rect_raw"), sensor_qos, false);
  left_info_pub_ = make_publisher<sensor_msgs::msg::CameraInfo>(topic("left/camera_info"), sensor_qos);
  left_raw_info_pub_ =
      make_publisher<sensor_msgs::msg::CameraInfo>(topic("left/image_raw/camera_info"), sensor_qos);
  right_raw_pub_ = make_image_publisher(topic("right/image_raw"), sensor_qos, false);
  right_rect_pub_ = make_image_publisher(topic("right/image_rect_raw"), sensor_qos, false);
  right_info_pub_ = make_publisher<sensor_msgs::msg::CameraInfo>(topic("right/camera_info"), sensor_qos);
  right_raw_info_pub_ =
      make_publisher<sensor_msgs::msg::CameraInfo>(topic("right/image_raw/camera_info"), sensor_qos);

  color_pub_ = make_image_publisher(topic("color/image_raw"), sensor_qos, false);
  color_info_pub_ = make_publisher<sensor_msgs::msg::CameraInfo>(topic("color/camera_info"), sensor_qos);

  depth_pub_ = make_image_publisher(topic("depth/image_rect_raw"), sensor_qos, true);
  depth_info_pub_ = make_publisher<sensor_msgs::msg::CameraInfo>(topic("depth/camera_info"), sensor_qos);
  disparity_pub_ = make_publisher<stereo_msgs::msg::DisparityImage>(topic("depth/disparity"), sensor_qos);
  aligned_pub_ =
      make_image_publisher(topic("aligned_depth_to_color/image_raw"), sensor_qos, true);
  aligned_info_pub_ =
      make_publisher<sensor_msgs::msg::CameraInfo>(topic("aligned_depth_to_color/camera_info"), sensor_qos);
  points_pub_ = make_publisher<sensor_msgs::msg::PointCloud2>(topic("depth/color/points"), sensor_qos);
  rgbd_pub_ = make_publisher<windwiz_camera_msgs::msg::RGBD>(topic("rgbd"), sensor_qos);
  if (unite_imu_method_ != 0) {
    imu_pub_ = make_publisher<sensor_msgs::msg::Imu>(topic("imu"), imu_qos);
  }
  gyro_pub_ = make_publisher<sensor_msgs::msg::Imu>(topic("gyro/sample"), imu_qos);
  accel_pub_ = make_publisher<sensor_msgs::msg::Imu>(topic("accel/sample"), imu_qos);
  gyro_info_pub_ =
      make_publisher<windwiz_camera_msgs::msg::IMUInfo>(topic("gyro/imu_info"), latched);
  accel_info_pub_ =
      make_publisher<windwiz_camera_msgs::msg::IMUInfo>(topic("accel/imu_info"), latched);
  offsets_pub_ =
      make_publisher<windwiz_camera_msgs::msg::TimestampOffsets>(topic("timestamp_offsets"), latched);

  ext_depth_color_pub_ =
      make_publisher<windwiz_camera_msgs::msg::Extrinsics>(topic("extrinsics/depth_to_color"), latched);
  ext_depth_right_pub_ =
      make_publisher<windwiz_camera_msgs::msg::Extrinsics>(topic("extrinsics/depth_to_right"), latched);

  for (const auto* stream : {"left", "right", "color", "depth", "imu"}) {
    const bool imu_metadata = std::string(stream) == "imu";
    metadata_pubs_[stream] = make_publisher<windwiz_camera_msgs::msg::Metadata>(
        topic(std::string(stream) + "/metadata"), imu_metadata ? imu_qos : sensor_qos);
  }

  diagnostics_pub_ = make_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  using Broadcaster = tf2_ros::StaticTransformBroadcaster;
  static_tf_ = std::make_shared<Broadcaster>(Broadcaster::RequiredInterfaces(
      this->get_node_parameters_interface(), this->get_node_topics_interface()));

  const auto qualified = rclcpp::QoS(rclcpp::KeepLast(2)).reliable();
  const auto preview_qos = rclcpp::SensorDataQoS().keep_last(2);
  for (int i = 0; i < 2; ++i) {
    const std::string side = i ? "right" : "left";
    compat_stereo_image_[i] =
        make_publisher<sensor_msgs::msg::Image>("/visual/stereo/" + side + "/image_rect", qualified);
    compat_stereo_info_[i] =
        make_publisher<sensor_msgs::msg::CameraInfo>("/visual/stereo/" + side + "/camera_info", qualified);
    compat_preview_image_[i] =
        make_publisher<sensor_msgs::msg::Image>("/visual/preview/" + side + "/image_rect", preview_qos);
    compat_preview_info_[i] = make_publisher<sensor_msgs::msg::CameraInfo>(
        "/visual/preview/" + side + "/camera_info", preview_qos);
    compat_obstacle_image_[i] = make_publisher<sensor_msgs::msg::Image>(
        "/visual/obstacles_input/" + side + "/image_rect", qualified);
    compat_obstacle_info_[i] = make_publisher<sensor_msgs::msg::CameraInfo>(
        "/visual/obstacles_input/" + side + "/camera_info", qualified);
  }
  compat_rgb_pub_ =
      make_publisher<sensor_msgs::msg::Image>("/visual/rgb/image_raw", rclcpp::SensorDataQoS().keep_last(2));
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_calibration_outputs() {
  if (!calibrated_ || calibration_.eyes.size() < 2) return;
  publish_timestamp_offsets();
  if (enable_imu_) {
    for (int i = 0; i < 2; ++i) {
      windwiz_camera_msgs::msg::IMUInfo info;
      info.header.stamp = this->now();
      info.header.frame_id = i == 0 ? "imu_gyro" : "imu_accel";
      // The WindWiz calibration has no IMU intrinsic calibration. Identity scale and zero bias
      // are placeholders; diagnostics report the intrinsic calibration as unavailable.
      for (int k = 0; k < 12; ++k) info.data[k] = (k % 4 == k / 4) ? 1.0 : 0.0;
      if (i == 0) {
        gyro_info_pub_->publish(info);
      } else {
        accel_info_pub_->publish(info);
      }
    }
  }
  const int w = calibration_.width > 0 ? calibration_.width : stereo_width_;
  const int h = calibration_.height > 0 ? calibration_.height : stereo_height_;
  try {
    stereo_rect_info_[0] = rectified_camera_info(calibration_.eyes[0], w, h, frames_.left_optical());
    stereo_rect_info_[1] = rectified_camera_info(calibration_.eyes[1], w, h, frames_.right_optical());
    stereo_raw_info_[0] = unrectified_camera_info(calibration_.eyes[0], w, h, frames_.left_optical());
    stereo_raw_info_[1] = unrectified_camera_info(calibration_.eyes[1], w, h, frames_.right_optical());
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Stereo calibration is invalid: %s", e.what());
    return;
  }

  if (rgb_calibration_valid(calibration_)) {
    try {
      color_info_ = rgb_camera_info(calibration_.rgb, rgb_width_, rgb_height_, frames_.color_optical());
      color_info_valid_ = true;
    } catch (const std::exception& e) {
      color_info_valid_ = false;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "RGB calibration is invalid: %s", e.what());
    }
  } else {
    color_info_valid_ = false;
  }

  // Left to right stereo camera, in optical coordinates.
  wwc::rigid_transform left_to_right;
  if (calibration_.eyes[1].P.size() == 12 && calibration_.eyes[1].P[0] != 0.0) {
    left_to_right.t[0] = calibration_.eyes[1].P[3] / calibration_.eyes[1].P[0];
  }
  ext_depth_right_pub_->publish(to_extrinsics(left_to_right));
  if (rgb_calibration_valid(calibration_)) {
    ext_depth_color_pub_->publish(to_extrinsics(rgb_from_rectified_left(calibration_)));
  }

  if (publish_tf_ && static_tf_) {
    const auto stamp = this->now().nanoseconds();
    static_tf_->sendTransform(static_transforms(calibration_, frames_, enable_color_, enable_imu_,
                                                parse_imu_extrinsics(imu_extrinsics_), stamp,
                                                imu_extrinsics_calibrated_));
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::stereo_loop() {
  while (connected_) {
    CopiedFrame frame;
    {
      std::unique_lock<std::mutex> lock(stereo_queue_mutex_);
      stereo_cv_.wait_for(lock, std::chrono::milliseconds(100),
                          [this] { return !connected_ || !stereo_queue_.empty(); });
      if (!connected_) break;
      if (stereo_queue_.empty()) continue;
      frame = std::move(stereo_queue_.front());
      stereo_queue_.pop_front();
    }
    try {
      publish_stereo(frame);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Stereo frame skipped: %s", e.what());
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_stereo(const CopiedFrame& frame) {
  const auto arrival = clock_now_ns(monotonic_clock);
  stereo_stats_.observe(frame.sequence, arrival);
  const auto stamp = stamp_from_capture(frame.timestamp_ns);
  if (!stereo_stamp_guard_.accept(stamp)) {
    ++stereo_stats_.rejected_timestamps;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Stereo timestamp did not advance; frame %lu dropped",
                         static_cast<unsigned long>(frame.sequence));
    return;
  }

  auto split = split_stacked(frame.data.data(), frame.data.size(), frame.width, frame.height);
  const int w = split.width;
  const int h = split.height;

  const auto left_stamp = corrected_stamp(stamp, 0);
  const auto right_stamp = corrected_stamp(stamp, 1);

  if (enable_left_) {
    if (image_subscribers(left_raw_pub_)) {
      left_raw_pub_.publish(make_image(split.left.data(), split.left.size(), w, h, w, "mono8", left_stamp,
                                       frames_.left_optical()));
    }
    auto info = stereo_raw_info_[0];
    info.header.stamp = to_time(left_stamp);
    left_raw_info_pub_->publish(info);
  }
  if (enable_right_) {
    if (image_subscribers(right_raw_pub_)) {
      right_raw_pub_.publish(make_image(split.right.data(), split.right.size(), w, h, w, "mono8", right_stamp,
                                        frames_.right_optical()));
    }
    auto info = stereo_raw_info_[1];
    info.header.stamp = to_time(right_stamp);
    right_raw_info_pub_->publish(info);
  }

  SplitStereo rect;
  {
    // Rectification has its own lock so it does not wait for depth computation and alignment.
    std::lock_guard<std::mutex> lock(rectifier_mutex_);
    if (!rectifier_) return;
    rect = rectifier_->rectify(split);
  }

  if (enable_left_) {
    if (image_subscribers(left_rect_pub_)) {
      left_rect_pub_.publish(make_image(rect.left.data(), rect.left.size(), rect.width, rect.height,
                                        rect.width, "mono8", left_stamp, frames_.left_optical()));
    }
    auto info = stereo_rect_info_[0];
    info.header.stamp = to_time(left_stamp);
    left_info_pub_->publish(info);
  }
  if (enable_right_) {
    if (image_subscribers(right_rect_pub_)) {
      right_rect_pub_.publish(make_image(rect.right.data(), rect.right.size(), rect.width, rect.height,
                                         rect.width, "mono8", right_stamp, frames_.right_optical()));
    }
    auto info = stereo_rect_info_[1];
    info.header.stamp = to_time(right_stamp);
    right_info_pub_->publish(info);
  }
  publish_metadata("left", frame.sequence, left_stamp);
  publish_metadata("right", frame.sequence, right_stamp);

  if (publish_vslam_compat_) publish_compatibility(rect, left_stamp);

  if (depth_outputs_wanted()) {
    {
      std::lock_guard<std::mutex> lock(depth_queue_mutex_);
      depth_pending_ = frame;  // keep only the newest frame for depth processing
    }
    depth_cv_.notify_one();
  }
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::depth_outputs_wanted() const {
  const bool want_depth = enable_depth_ && (image_subscribers(depth_pub_) || subscribers(depth_info_pub_));
  const bool want_disparity = enable_depth_ && subscribers(disparity_pub_);
  const bool want_aligned = align_depth_ && (image_subscribers(aligned_pub_) || subscribers(aligned_info_pub_));
  const bool want_points = pointcloud_ && subscribers(points_pub_);
  const bool want_rgbd = enable_rgbd_ && subscribers(rgbd_pub_);
  return want_depth || want_disparity || want_aligned || want_points || want_rgbd;
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_metadata(const std::string& stream, std::uint64_t sequence,
                                  std::int64_t stamp_ns, const std::uint64_t* hw) {
  if (!publish_metadata_) return;
  auto it = metadata_pubs_.find(stream);
  if (it == metadata_pubs_.end() || !subscribers(it->second)) return;
  windwiz_camera_msgs::msg::Metadata msg;
  msg.header.stamp = to_time(stamp_ns);
  msg.header.frame_id = stream;
  msg.json_data = metadata_json(sequence, stamp_ns, stream, hw);
  int camera = -1;
  if (stream == "left" || stream == "depth") camera = 0;
  if (stream == "right") camera = 1;
  if (stream == "color") camera = 2;
  if (camera >= 0) {
    const bool available = calibrated_ && calibration_.has_timeshift_cam_imu[camera];
    msg.json_data = metadata_json_with_timeshift(
        msg.json_data, available, available ? calibration_.timeshift_cam_imu[camera] : 0.0);
  }
  it->second->publish(msg);
}

}  // namespace windwiz_camera
