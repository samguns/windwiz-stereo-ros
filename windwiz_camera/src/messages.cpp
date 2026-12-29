// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#include <charconv>
#include <stdexcept>

#include "sensor_msgs/msg/point_field.hpp"

namespace windwiz_camera {

builtin_interfaces::msg::Time to_time(std::int64_t stamp_ns) {
  builtin_interfaces::msg::Time t;
  if (stamp_ns < 0) stamp_ns = 0;
  t.sec = static_cast<std::int32_t>(stamp_ns / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000LL);
  return t;
}

SplitStereo split_stacked(const std::uint8_t* data, std::size_t bytes, int width, int stacked_height) {
  SplitStereo out;
  if (!data || width <= 0 || stacked_height <= 0 || stacked_height % 2 != 0) {
    throw std::invalid_argument("invalid stacked stereo frame");
  }
  const int height = stacked_height / 2;
  const std::size_t eye_bytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (bytes < eye_bytes * 2) {
    throw std::invalid_argument("stacked stereo frame is incomplete");
  }
  out.width = width;
  out.height = height;
  out.left.assign(data, data + eye_bytes);
  out.right.assign(data + eye_bytes, data + eye_bytes * 2);
  return out;
}

sensor_msgs::msg::Image make_image(const std::uint8_t* data, std::size_t bytes, int width, int height,
                                   int step, const std::string& encoding, std::int64_t stamp_ns,
                                   const std::string& frame_id) {
  sensor_msgs::msg::Image image;
  image.header.stamp = to_time(stamp_ns);
  image.header.frame_id = frame_id;
  image.width = static_cast<std::uint32_t>(width);
  image.height = static_cast<std::uint32_t>(height);
  image.encoding = encoding;
  image.is_bigendian = 0;
  image.step = static_cast<std::uint32_t>(step);
  const std::size_t need = static_cast<std::size_t>(step) * static_cast<std::size_t>(height);
  image.data.assign(data, data + std::min(bytes, need));
  image.data.resize(need, 0);
  return image;
}

std::vector<std::uint16_t> depth_meters_to_mm(const float* depth_m, std::size_t count) {
  std::vector<std::uint16_t> out(count, 0);
  for (std::size_t i = 0; i < count; ++i) {
    const float z = depth_m[i];
    if (!std::isfinite(z) || z <= 0.0f) continue;
    const double mm = std::lround(static_cast<double>(z) * 1000.0);
    if (mm <= 0.0 || mm > 65535.0) continue;
    out[i] = static_cast<std::uint16_t>(mm);
  }
  return out;
}

sensor_msgs::msg::Image make_depth_image(const float* depth_m, int width, int height,
                                         std::int64_t stamp_ns, const std::string& frame_id) {
  auto mm = depth_meters_to_mm(depth_m, static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
  return make_image(reinterpret_cast<const std::uint8_t*>(mm.data()), mm.size() * sizeof(std::uint16_t),
                    width, height, width * 2, "16UC1", stamp_ns, frame_id);
}

stereo_msgs::msg::DisparityImage make_disparity_image(const float* disparity, int width, int height,
                                                      double focal_length_px, double baseline_m,
                                                      double min_disparity, double max_disparity,
                                                      std::int64_t stamp_ns,
                                                      const std::string& frame_id) {
  stereo_msgs::msg::DisparityImage msg;
  msg.header.stamp = to_time(stamp_ns);
  msg.header.frame_id = frame_id;
  const auto* bytes = reinterpret_cast<const std::uint8_t*>(disparity);
  msg.image = make_image(bytes, static_cast<std::size_t>(width) * height * sizeof(float), width, height,
                         width * static_cast<int>(sizeof(float)), "32FC1", stamp_ns, frame_id);
  msg.f = static_cast<float>(focal_length_px);
  msg.t = static_cast<float>(baseline_m);
  msg.min_disparity = static_cast<float>(min_disparity);
  msg.max_disparity = static_cast<float>(max_disparity);
  msg.delta_d = 1.0f / 16.0f;
  msg.valid_window.x_offset = 0;
  msg.valid_window.y_offset = 0;
  msg.valid_window.width = static_cast<std::uint32_t>(width);
  msg.valid_window.height = static_cast<std::uint32_t>(height);
  return msg;
}

sensor_msgs::msg::PointCloud2 make_point_cloud(const float* depth_m, int width, int height,
                                               double fx, double fy, double cx, double cy,
                                               const CloudColor& color, std::int64_t stamp_ns,
                                               const std::string& frame_id) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = to_time(stamp_ns);
  cloud.header.frame_id = frame_id;
  cloud.width = static_cast<std::uint32_t>(width);
  cloud.height = static_cast<std::uint32_t>(height);
  cloud.is_bigendian = false;
  cloud.is_dense = false;

  const bool colored = color.rgb != nullptr || color.gray != nullptr;
  auto field = [](const std::string& name, std::uint32_t offset) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    return f;
  };
  cloud.fields.push_back(field("x", 0));
  cloud.fields.push_back(field("y", 4));
  cloud.fields.push_back(field("z", 8));
  if (colored) cloud.fields.push_back(field("rgb", 12));
  cloud.point_step = colored ? 16 : 12;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.data.assign(static_cast<std::size_t>(cloud.row_step) * cloud.height, 0);

  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {
      const std::size_t idx = static_cast<std::size_t>(v) * width + u;
      std::uint8_t* p = cloud.data.data() + idx * cloud.point_step;
      const float z = depth_m[idx];
      float x = nan, y = nan, zz = nan;
      if (std::isfinite(z) && z > 0.0f) {
        zz = z;
        x = static_cast<float>((u - cx) * z / fx);
        y = static_cast<float>((v - cy) * z / fy);
      }
      std::memcpy(p + 0, &x, 4);
      std::memcpy(p + 4, &y, 4);
      std::memcpy(p + 8, &zz, 4);
      if (colored) {
        std::uint8_t r = 0, g = 0, b = 0;
        if (color.rgb) {
          r = color.rgb[idx * 3 + 0];
          g = color.rgb[idx * 3 + 1];
          b = color.rgb[idx * 3 + 2];
        } else {
          r = g = b = color.gray[idx];
        }
        const std::uint32_t packed = (static_cast<std::uint32_t>(r) << 16) |
                                     (static_cast<std::uint32_t>(g) << 8) |
                                     static_cast<std::uint32_t>(b);
        float rgb_float;
        std::memcpy(&rgb_float, &packed, sizeof(float));
        std::memcpy(p + 12, &rgb_float, 4);
      }
    }
  }
  return cloud;
}

std::vector<std::uint8_t> resize_gray_half(const std::uint8_t* data, int width, int height,
                                           int& out_width, int& out_height) {
  out_width = std::max(1, width / 2);
  out_height = std::max(1, height / 2);
  std::vector<std::uint8_t> out(static_cast<std::size_t>(out_width) * out_height);
  for (int y = 0; y < out_height; ++y) {
    for (int x = 0; x < out_width; ++x) {
      int sum = 0;
      int n = 0;
      for (int dy = 0; dy < 2; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
          const int sy = std::min(height - 1, y * 2 + dy);
          const int sx = std::min(width - 1, x * 2 + dx);
          sum += data[sy * width + sx];
          ++n;
        }
      }
      out[static_cast<std::size_t>(y) * out_width + x] = static_cast<std::uint8_t>(sum / n);
    }
  }
  return out;
}

std::vector<std::uint8_t> resize_rgb(const std::uint8_t* data, int width, int height, int channels,
                                     int out_width, int out_height, bool swap_rb) {
  std::vector<std::uint8_t> out(static_cast<std::size_t>(out_width) * out_height * 3);
  if (width <= 0 || height <= 0 || out_width <= 0 || out_height <= 0) return out;
  for (int y = 0; y < out_height; ++y) {
    const int y0 = y * height / out_height;
    const int y1 = std::max(y0 + 1, (y + 1) * height / out_height);
    for (int x = 0; x < out_width; ++x) {
      const int x0 = x * width / out_width;
      const int x1 = std::max(x0 + 1, (x + 1) * width / out_width);
      int sum[3] = {0, 0, 0};
      int n = 0;
      for (int sy = y0; sy < std::min(y1, height); ++sy) {
        for (int sx = x0; sx < std::min(x1, width); ++sx) {
          const std::uint8_t* px = data + (static_cast<std::size_t>(sy) * width + sx) * channels;
          if (channels == 1) {
            sum[0] += px[0];
            sum[1] += px[0];
            sum[2] += px[0];
          } else if (swap_rb) {
            sum[0] += px[2];
            sum[1] += px[1];
            sum[2] += px[0];
          } else {
            sum[0] += px[0];
            sum[1] += px[1];
            sum[2] += px[2];
          }
          ++n;
        }
      }
      std::uint8_t* dst = out.data() + (static_cast<std::size_t>(y) * out_width + x) * 3;
      for (int c = 0; c < 3; ++c) dst[c] = static_cast<std::uint8_t>(n ? sum[c] / n : 0);
    }
  }
  return out;
}

std::string metadata_json(std::uint64_t sequence, std::int64_t stamp_ns, const std::string& stream,
                          const std::uint64_t* hw_timestamp_ns) {
  std::ostringstream out;
  out << "{\"frame_number\":" << sequence << ",\"timestamp\":" << stamp_ns << ",\"stream\":\""
      << stream << "\"";
  if (hw_timestamp_ns) out << ",\"hw_timestamp\":" << *hw_timestamp_ns;
  out << "}";
  return out.str();
}

std::string metadata_json_with_timeshift(const std::string& json, bool available, double timeshift_s) {
  std::string out = json;
  if (!out.empty() && out.back() == '}') out.pop_back();
  std::ostringstream extra;
  extra << ",\"timeshift_cam_imu\":";
  if (available && std::isfinite(timeshift_s)) {
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), timeshift_s);
    extra << std::string(buffer, result.ptr);
  } else {
    extra << "null";
  }
  extra << ",\"timeshift_cam_imu_available\":" << (available && std::isfinite(timeshift_s) ? "true" : "false")
        << ",\"timeshift_cam_imu_definition\":\"t_imu - t_cam, seconds\"}";
  return out + extra.str();
}

}  // namespace windwiz_camera
