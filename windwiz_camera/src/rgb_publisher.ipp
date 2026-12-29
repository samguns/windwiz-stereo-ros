// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::rgb_loop() {
  while (connected_) {
    CopiedFrame frame;
    {
      std::unique_lock<std::mutex> lock(rgb_queue_mutex_);
      rgb_cv_.wait_for(lock, std::chrono::milliseconds(100),
                       [this] { return !connected_ || !rgb_queue_.empty(); });
      if (!connected_) break;
      if (rgb_queue_.empty()) continue;
      frame = std::move(rgb_queue_.front());
      rgb_queue_.pop_front();
    }
    try {
      publish_rgb(frame);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "RGB frame skipped: %s", e.what());
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_rgb(const CopiedFrame& frame) {
  rgb_stats_.observe(frame.sequence, clock_now_ns(monotonic_clock));
  const auto capture_stamp = stamp_from_capture(frame.timestamp_ns);
  if (!rgb_stamp_guard_.accept(capture_stamp)) {
    ++rgb_stats_.rejected_timestamps;
    return;
  }
  const auto stamp = corrected_stamp(capture_stamp, 2);

  if (auto_wb_pending_) apply_auto_white_balance(frame);

  const int step = frame.stride > 0 ? frame.stride : frame.width * 3;
  auto image = make_image(frame.data.data(), frame.data.size(), frame.width, frame.height, step, "rgb8",
                          stamp, frames_.color_optical());
  apply_white_balance_adjustment(image);

  if (color_info_valid_ && (color_info_.width != static_cast<std::uint32_t>(frame.width) ||
                            color_info_.height != static_cast<std::uint32_t>(frame.height))) {
    if (rgb_calibration_valid(calibration_)) {
      color_info_ = rgb_camera_info(calibration_.rgb, frame.width, frame.height, frames_.color_optical());
    }
  }

  if (image_subscribers(color_pub_)) color_pub_.publish(image);

  sensor_msgs::msg::CameraInfo info;
  if (color_info_valid_) {
    info = color_info_;
  } else {
    // Missing RGB calibration is reported; no calibrated intrinsics are invented.
    info.header.frame_id = frames_.color_optical();
    info.width = static_cast<std::uint32_t>(frame.width);
    info.height = static_cast<std::uint32_t>(frame.height);
    info.distortion_model = "plumb_bob";
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                         "RGB camera (cam2) calibration is unavailable; color/camera_info has no "
                         "calibrated intrinsics");
  }
  info.header.stamp = to_time(stamp);
  color_info_pub_->publish(info);
  publish_metadata("color", frame.sequence, stamp);

  {
    std::lock_guard<std::mutex> lock(latest_rgb_mutex_);
    if (!rgb_history_.empty() && capture_stamp < rgb_history_.back().first) rgb_history_.clear();
    rgb_history_.emplace_back(capture_stamp, image);
    // Keep enough RGB frames to cover a slow depth frame. With only 8 frames, a depth
    // result delayed by more than about 0.25 s loses the RGB frame captured with it.
    constexpr std::int64_t kHistoryNs = 3'000'000'000LL;
    while (rgb_history_.size() > 8 &&
           (rgb_history_.size() > 180 || capture_stamp - rgb_history_.front().first > kHistoryNs)) {
      rgb_history_.pop_front();
    }
  }
  rgb_history_cv_.notify_all();

  if (publish_vslam_compat_) publish_compatibility_rgb(image);
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::apply_auto_white_balance(const CopiedFrame& frame) {
  // Same one-time gray-world adjustment that windwiz-cam-viewer applies to its first RGB frame.
  if (frame.width <= 0 || frame.height <= 0 || frame.data.empty()) return;
  const int step = frame.stride > 0 ? frame.stride : frame.width * 3;
  if (frame.data.size() < static_cast<std::size_t>(step) * frame.height) return;

  double sr = 0.0, sg = 0.0, sb = 0.0;
  std::size_t count = 0;
  for (int y = 0; y < frame.height; ++y) {
    const auto* row = frame.data.data() + static_cast<std::size_t>(y) * step;
    for (int x = 0; x < frame.width; ++x) {
      const auto r = row[x * 3 + 0];
      const auto g = row[x * 3 + 1];
      const auto b = row[x * 3 + 2];
      if (r >= 250 && g >= 250 && b >= 250) continue;
      sr += r;
      sg += g;
      sb += b;
      ++count;
    }
  }
  if (count == 0 || sr < 1.0 || sg < 1.0 || sb < 1.0) return;
  auto_wb_pending_ = false;

  auto clamp_gain = [](double v) { return std::max(0.5, std::min(3.0, v)); };
  const double dr = clamp_gain(sg / sr);
  const double db = clamp_gain(sg / sb);
  if (std::fabs(dr - 1.0) <= 0.08 && std::fabs(db - 1.0) <= 0.08) return;

  const double next_r = clamp_gain(wb_r_ * dr);
  const double next_b = clamp_gain(wb_b_ * db);
  // The RGB stream cannot be reconfigured while it is running, so the adjustment is
  // applied to each published image as an extra gain on top of the configured gains.
  auto_gain_r_ = wb_r_ > 0.0 ? next_r / wb_r_ : 1.0;
  auto_gain_b_ = wb_b_ > 0.0 ? next_b / wb_b_ : 1.0;
  RCLCPP_INFO(this->get_logger(), "RGB camera (cam2) automatic white balance: R %.3f, G %.3f, B %.3f",
              next_r, wb_g_, next_b);
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::apply_white_balance_adjustment(sensor_msgs::msg::Image& image) const {
  if (image.encoding != "rgb8") return;
  if (std::fabs(auto_gain_r_ - 1.0) < 1e-6 && std::fabs(auto_gain_b_ - 1.0) < 1e-6) return;
  std::uint8_t lut_r[256], lut_b[256];
  for (int i = 0; i < 256; ++i) {
    lut_r[i] = static_cast<std::uint8_t>(std::min(255.0, std::round(i * auto_gain_r_)));
    lut_b[i] = static_cast<std::uint8_t>(std::min(255.0, std::round(i * auto_gain_b_)));
  }
  const std::size_t step = image.step;
  for (std::uint32_t y = 0; y < image.height; ++y) {
    auto* row = image.data.data() + static_cast<std::size_t>(y) * step;
    if (static_cast<std::size_t>(y) * step + static_cast<std::size_t>(image.width) * 3 > image.data.size()) break;
    for (std::uint32_t x = 0; x < image.width; ++x) {
      row[x * 3 + 0] = lut_r[row[x * 3 + 0]];
      row[x * 3 + 2] = lut_b[row[x * 3 + 2]];
    }
  }
}

}  // namespace windwiz_camera
