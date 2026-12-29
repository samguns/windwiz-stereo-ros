// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <chrono>

#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::configure_depth() {
  if (!calibrated_) return;
  wwc::depth_preset preset = wwc::depth_preset::default_preset;
  if (depth_preset_ == "high_accuracy") preset = wwc::depth_preset::high_accuracy;
  if (depth_preset_ == "high_density") preset = wwc::depth_preset::high_density;
  if (depth_preset_ == "fast") preset = wwc::depth_preset::fast;
  auto cfg = wwc::make_depth_preset(preset);
  const auto preset_file = this->get_parameter("depth_module.preset_file").as_string();
  if (!preset_file.empty()) {
    if (!wwc::load_depth_config_file(preset_file, cfg)) {
      RCLCPP_WARN(this->get_logger(), "Could not load depth preset file %s; using preset %s",
                  preset_file.c_str(), depth_preset_.c_str());
    }
  }
  cfg.sgbm.downscale = depth_downscale_;
  cfg.wls.enabled = filter_wls_;
  cfg.postprocess.threshold.enabled = filter_threshold_;
  cfg.postprocess.spatial.enabled = filter_spatial_;
  cfg.postprocess.temporal.enabled = filter_temporal_;
  cfg.postprocess.hole_filling.enabled = filter_hole_filling_;

  std::lock_guard<std::mutex> lock(depth_mutex_);
  try {
    if (!depth_processor_) {
      depth_processor_ = std::make_unique<wwc::depth_processor>(calibration_, cfg);
    } else {
      depth_processor_->set_config(cfg);
    }
    depth_config_ = cfg;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Depth processor configuration failed: %s", e.what());
  }
  {
    std::lock_guard<std::mutex> lock(rectifier_mutex_);
    if (!rectifier_) rectifier_ = std::make_unique<StereoRectifier>(calibration_);
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::depth_loop() {
  while (connected_) {
    CopiedFrame frame;
    {
      std::unique_lock<std::mutex> lock(depth_queue_mutex_);
      depth_cv_.wait_for(lock, std::chrono::milliseconds(100),
                         [this] { return !connected_ || depth_pending_.has_value(); });
      if (!connected_) break;
      if (!depth_pending_) continue;
      frame = std::move(*depth_pending_);
      depth_pending_.reset();
    }
    if (!depth_outputs_wanted()) continue;
    try {
      const auto stamp = corrected_stamp(stamp_from_capture(frame.timestamp_ns), 0);
      wwc::depth_frame depth;
      {
        std::lock_guard<std::mutex> lock(depth_mutex_);
        if (!depth_processor_) continue;
        depth = depth_processor_->process(frame.data.data(), frame.width, frame.height, frame.sequence,
                                          frame.timestamp_ns);
      }
      publish_depth_products(depth, stamp);

      const bool want_aligned =
          align_depth_ && (image_subscribers(aligned_pub_) || subscribers(aligned_info_pub_));
      const bool want_points = pointcloud_ && subscribers(points_pub_);
      const bool want_rgbd = enable_rgbd_ && subscribers(rgbd_pub_);
      if (!depth.depth_m.empty() && want_points) {
        std::lock_guard<std::mutex> lock(cloud_queue_mutex_);
        cloud_pending_ = DerivedDepth{depth, stamp};
        cloud_cv_.notify_one();
      }
      if ((want_aligned || want_rgbd) && !depth.depth_m.empty()) {
        // Alignment and RGB pairing run on their own thread so that the depth image
        // keeps publishing at the rate depth is computed.
        std::lock_guard<std::mutex> lock(derived_queue_mutex_);
        derived_pending_ = DerivedDepth{std::move(depth), stamp};
        derived_cv_.notify_one();
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Depth frame skipped: %s", e.what());
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::derived_loop() {
  while (connected_) {
    DerivedDepth item;
    {
      std::unique_lock<std::mutex> lock(derived_queue_mutex_);
      derived_cv_.wait_for(lock, std::chrono::milliseconds(100),
                           [this] { return !connected_ || derived_pending_.has_value(); });
      if (!connected_) break;
      if (!derived_pending_) continue;
      item = std::move(*derived_pending_);
      derived_pending_.reset();
    }
    try {
      publish_derived_products(item.depth, item.stamp_ns);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Derived depth frame skipped: %s", e.what());
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::cloud_loop() {
  while (connected_) {
    DerivedDepth item;
    {
      std::unique_lock<std::mutex> lock(cloud_queue_mutex_);
      cloud_cv_.wait_for(lock, std::chrono::milliseconds(100),
                         [this] { return !connected_ || cloud_pending_.has_value(); });
      if (!connected_) break;
      if (!cloud_pending_) continue;
      item = std::move(*cloud_pending_);
      cloud_pending_.reset();
    }
    try {
      publish_point_cloud(item.depth, item.stamp_ns);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Point cloud frame skipped: %s", e.what());
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_depth_products(const wwc::depth_frame& depth, std::int64_t stamp_ns) {
  const bool want_depth = enable_depth_ && (image_subscribers(depth_pub_) || subscribers(depth_info_pub_));
  const bool want_disparity = enable_depth_ && subscribers(disparity_pub_);
  if (!depth_outputs_wanted()) return;
  if (depth.depth_m.empty()) return;

  depth_stats_.observe(depth.sequence, clock_now_ns(monotonic_clock));

  if (want_depth) {
    depth_pub_.publish(make_depth_image(depth.depth_m.data(), depth.width, depth.height, stamp_ns,
                                         frames_.depth_optical()));
    auto info = stereo_rect_info_[0];
    info.header.frame_id = frames_.depth_optical();
    info.header.stamp = to_time(stamp_ns);
    depth_info_pub_->publish(info);
    publish_metadata("depth", depth.sequence, stamp_ns);
  }

  if (want_disparity && !depth.disparity.empty()) {
    double focal = 0, baseline = 0;
    {
      std::lock_guard<std::mutex> lock(depth_mutex_);
      if (depth_processor_) {
        focal = depth_processor_->focal_length_px();
        baseline = depth_processor_->baseline_m();
      }
    }
    disparity_pub_->publish(make_disparity_image(
        depth.disparity.data(), depth.width, depth.height, focal, baseline,
        depth_config_.sgbm.min_disparity,
        depth_config_.sgbm.min_disparity + depth_config_.sgbm.num_disparities, stamp_ns,
        frames_.depth_optical()));
  }
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::find_paired_rgb(std::int64_t stamp_ns, sensor_msgs::msg::Image& rgb) {
  // The depth stamp includes the left stereo camera's time shift. RGB history is
  // stored with capture timestamps, so remove that shift before comparing.
  const auto depth_capture = stamp_ns - corrected_stamp(0, 0);
  std::unique_lock<std::mutex> lock(latest_rgb_mutex_);
  // The RGB frame captured with this depth frame can still be on its way through the
  // RGB queue. Wait until the RGB history reaches the depth timestamp so that the
  // matching frame is available for pairing.
  if (enable_color_ && rgb_) {
    const auto tolerance_ns = static_cast<std::int64_t>(sync_tolerance_ms_ * 1e6);
    rgb_history_cv_.wait_for(lock, std::chrono::milliseconds(500), [&] {
      return !connected_ || (!rgb_history_.empty() &&
                           rgb_history_.back().first >= depth_capture - tolerance_ns);
    });
  }
  bool paired = false;
  double best_ms = sync_tolerance_ms_;
  for (const auto& item : rgb_history_) {
    const double diff_ms = std::abs(static_cast<double>(item.first - depth_capture)) / 1e6;
    if (diff_ms <= best_ms) {
      best_ms = diff_ms;
      rgb = item.second;
      paired = true;
    }
  }
  return paired;
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_derived_products(const wwc::depth_frame& depth,
                                                        std::int64_t stamp_ns) {
  const bool want_aligned = align_depth_ && (image_subscribers(aligned_pub_) || subscribers(aligned_info_pub_));
  const bool want_rgbd = enable_rgbd_ && subscribers(rgbd_pub_);
  if (!want_aligned && !want_rgbd) return;
  if (depth.depth_m.empty()) return;

  sensor_msgs::msg::Image rgb;
  const bool rgb_paired = find_paired_rgb(stamp_ns, rgb);

  std::optional<wwc::aligned_depth> aligned;
  const bool can_align = rgb_calibration_valid(calibration_) && color_info_valid_;
  if (can_align) {
    if (!rgb_paired && want_rgbd) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "No RGB frame within %.0f ms of the depth frame; RGB-D message skipped",
                           sync_tolerance_ms_);
    }
    // Aligned depth depends on the calibration and the target image size, so it is
    // published even when no RGB frame falls within the synchronization tolerance.
    // Alignment reads only the fixed rectified camera geometry, so it can run while
    // the depth thread computes the next frame.
    wwc::camera_intrinsics target;
    target.width = static_cast<int>(color_info_.width);
    target.height = static_cast<int>(color_info_.height);
    for (int i = 0; i < 9; ++i) target.K[i] = color_info_.k[i];
    target.D = color_info_.d;
    if (depth_processor_ && target.width > 0 && target.height > 0) {
      aligned = depth_processor_->align_depth_to_camera(depth, target,
                                                        rgb_from_rectified_left(calibration_));
    }
  } else {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                         "Aligned depth requires RGB camera (cam2) calibration");
  }

  if (aligned && want_aligned) {
    aligned_pub_.publish(make_depth_image(aligned->depth_m.data(), aligned->width, aligned->height,
                                           stamp_ns, frames_.color_optical()));
    auto info = color_info_;
    info.header.stamp = to_time(stamp_ns);
    aligned_info_pub_->publish(info);
  }

  if (aligned && want_rgbd && rgb_paired) {
    windwiz_camera_msgs::msg::RGBD msg;
    msg.header.stamp = to_time(stamp_ns);
    msg.header.frame_id = frames_.color_optical();
    msg.rgb = rgb;
    msg.depth = make_depth_image(aligned->depth_m.data(), aligned->width, aligned->height, stamp_ns,
                                 frames_.color_optical());
    msg.rgb_camera_info = color_info_;
    msg.rgb_camera_info.header.stamp = rgb.header.stamp;
    msg.depth_camera_info = color_info_;
    msg.depth_camera_info.header.stamp = to_time(stamp_ns);
    rgbd_pub_->publish(msg);
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_point_cloud(const wwc::depth_frame& depth, std::int64_t stamp_ns) {
  const bool want_points = pointcloud_ && subscribers(points_pub_);
  if (!want_points || depth.depth_m.empty()) return;
  const bool can_align = rgb_calibration_valid(calibration_) && color_info_valid_;

  sensor_msgs::msg::Image rgb;
  bool rgb_paired = false;
  if (pointcloud_filter_ == "color" && can_align) {
    rgb_paired = find_paired_rgb(stamp_ns, rgb);
  }

  CloudColor color;
  std::vector<std::uint8_t> aligned_rgb;
  const auto& P = calibration_.eyes[0].P;
  if (pointcloud_filter_ == "left" &&
      depth.rectified_stacked.size() >= static_cast<std::size_t>(depth.width) * depth.height) {
    color.gray = depth.rectified_stacked.data();
  } else if (pointcloud_filter_ == "color" && rgb_paired && can_align) {
    wwc::camera_intrinsics target;
    target.width = static_cast<int>(rgb.width);
    target.height = static_cast<int>(rgb.height);
    for (int i = 0; i < 9; ++i) target.K[i] = color_info_.k[i];
    target.D = color_info_.d;
    if (depth_processor_) {
      auto image = depth_processor_->align_image_to_depth(depth, rgb.data.data(), 3, target,
                                                          rgb_from_rectified_left(calibration_));
      aligned_rgb = std::move(image.data);
      if (image.channels == 3 && aligned_rgb.size() >= static_cast<std::size_t>(depth.width) * depth.height * 3) {
        color.rgb = aligned_rgb.data();
      }
    }
  }
  if (P.size() == 12) {
    points_pub_->publish(make_point_cloud(depth.depth_m.data(), depth.width, depth.height, P[0], P[5],
                                          P[2], P[6], color, stamp_ns, frames_.depth_optical()));
  }
}

}  // namespace windwiz_camera
