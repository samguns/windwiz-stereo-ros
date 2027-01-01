// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <sstream>

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_diagnostics() {
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = this->now();

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "windwiz_camera: " + this->get_parameter("camera_name").as_string();
  std::unique_lock<std::mutex> device_lock(device_mutex_);
  status.hardware_id = device_info_.product_serial.empty() ? device_info_.serial
                                                           : device_info_.product_serial;

  std::string state;
  std::string detail;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state = state_;
    detail = state_detail_;
  }
  if (state == "Streaming") {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  } else if (state == "Discovering") {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  }
  status.message = detail.empty() ? state : state + ": " + detail;

  auto add = [&status](const std::string& key, const std::string& value) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    status.values.push_back(kv);
  };
  auto rate = [&](const std::string& name, StreamStats& stats) {
    const auto count = stats.window_count.exchange(0);
    const double hz = diagnostics_period_ > 0 ? static_cast<double>(count) / diagnostics_period_ : 0.0;
    stats.rate_hz = hz;
    std::ostringstream s;
    s.setf(std::ios::fixed);
    s.precision(2);
    s << hz;
    add(name + "_rate_hz", s.str());
    add(name + "_sequence_gaps", std::to_string(stats.gaps.load()));
    add(name + "_frames", std::to_string(stats.count.load()));
    if (stats.rejected_timestamps.load() > 0) {
      add(name + "_rejected_timestamps", std::to_string(stats.rejected_timestamps.load()));
    }
  };

  add("connection_state", state);
  add("device_model", device_info_.device_model);
  add("serial_number", status.hardware_id);
  add("firmware_version", device_info_.firmware_version);
  {
    std::ostringstream s;
    if (device_info_.usb_speed_mbps > 0) s << device_info_.usb_speed_mbps;
    else s << "unknown";
    add("usb_speed_mbps", s.str());
  }
  add("left", "left stereo camera (cam0)");
  add("right", "right stereo camera (cam1)");
  add("color", device_info_.rgb_node.empty() ? "unavailable" : "RGB camera (cam2)");
  rate("stereo_capture", stereo_capture_stats_);
  rate("color_capture", rgb_capture_stats_);
  rate("stereo", stereo_stats_);
  rate("color", rgb_stats_);
  rate("imu", imu_stats_);
  rate("depth", depth_stats_);
  wwc::rigid_transform imu_pose;
  const bool imu_from_rom = !imu_extrinsics_calibrated_ && imu_pose_in_depth(calibration_, imu_pose);
  add("imu_transform", imu_extrinsics_calibrated_ ? "configured" : (imu_from_rom ? "camera ROM" : "uncalibrated"));
  add("calibration_source", calibration_.source == "rom" ? "camera ROM" : calibration_.source);
  add("rgb_calibration", rgb_calibration_valid(calibration_) ? "available" : "unavailable");

  const char* offset_keys[3] = {"timeshift_cam_imu_left_cam0_s", "timeshift_cam_imu_right_cam1_s",
                                "timeshift_cam_imu_color_cam2_s"};
  for (int i = 0; i < 3; ++i) {
    if (calibrated_ && calibration_.has_timeshift_cam_imu[i]) {
      std::ostringstream s;
      s.precision(17);
      s << calibration_.timeshift_cam_imu[i];
      add(offset_keys[i], s.str());
    } else {
      add(offset_keys[i], "unavailable");
    }
  }
  add("timeshift_cam_imu_definition", "t_imu - t_cam, seconds");
  add("timeshift_correction", apply_timeshift_.load() ? "enabled" : "disabled");
  add("unite_imu_method", std::to_string(unite_imu_method_));
  add("imu_intrinsic_calibration", "unavailable; gyro/imu_info and accel/imu_info contain identity scale and zero bias");
  if (initial_reset_) add("initial_reset", "requested; hardware reset unavailable");
  if (!device_type_.empty()) add("device_type", device_type_);

  if (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK && state == "Streaming" &&
      stereo_stats_.rate_hz.load() < 0.5 * stereo_fps_ &&
      (enable_left_ || enable_right_)) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "Streaming, but stereo rate is low; check for USB bus interference";
  }

  array.status.push_back(status);
  device_lock.unlock();
  try {
    diagnostics_pub_->publish(array);
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Diagnostics publish skipped: %s", e.what());
  }
}

}  // namespace windwiz_camera
