// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "stereo_msgs/msg/disparity_image.hpp"

namespace windwiz_camera {

builtin_interfaces::msg::Time to_time(std::int64_t stamp_ns);

struct SplitStereo {
  std::vector<std::uint8_t> left;
  std::vector<std::uint8_t> right;
  int width = 0;
  int height = 0;
};

// Splits a stacked mono8 frame of size width x (2 * height), left image on top.
SplitStereo split_stacked(const std::uint8_t* data, std::size_t bytes, int width, int stacked_height);

sensor_msgs::msg::Image make_image(const std::uint8_t* data, std::size_t bytes, int width, int height,
                                   int step, const std::string& encoding, std::int64_t stamp_ns,
                                   const std::string& frame_id);

// Converts metric depth to unsigned 16-bit millimeters. Invalid, non-finite, negative,
// and out-of-range values become 0.
std::vector<std::uint16_t> depth_meters_to_mm(const float* depth_m, std::size_t count);

sensor_msgs::msg::Image make_depth_image(const float* depth_m, int width, int height,
                                         std::int64_t stamp_ns, const std::string& frame_id);

stereo_msgs::msg::DisparityImage make_disparity_image(const float* disparity, int width, int height,
                                                      double focal_length_px, double baseline_m,
                                                      double min_disparity, double max_disparity,
                                                      std::int64_t stamp_ns,
                                                      const std::string& frame_id);

struct CloudColor {
  const std::uint8_t* rgb = nullptr;  // width * height * 3, or null
  const std::uint8_t* gray = nullptr; // width * height, or null
};

// Organized point cloud in the rectified depth frame. Invalid depth becomes NaN.
sensor_msgs::msg::PointCloud2 make_point_cloud(const float* depth_m, int width, int height,
                                               double fx, double fy, double cx, double cy,
                                               const CloudColor& color, std::int64_t stamp_ns,
                                               const std::string& frame_id);

std::vector<std::uint8_t> resize_gray_half(const std::uint8_t* data, int width, int height,
                                           int& out_width, int& out_height);

std::vector<std::uint8_t> resize_rgb(const std::uint8_t* data, int width, int height, int channels,
                                     int out_width, int out_height, bool swap_rb);

std::string metadata_json(std::uint64_t sequence, std::int64_t stamp_ns, const std::string& stream,
                          const std::uint64_t* hw_timestamp_ns = nullptr);

// Adds the camera-to-IMU timestamp offset of the stream's camera to metadata JSON.
// An unavailable offset is written as null with timeshift_cam_imu_available false.
std::string metadata_json_with_timeshift(const std::string& json, bool available, double timeshift_s);

}  // namespace windwiz_camera
