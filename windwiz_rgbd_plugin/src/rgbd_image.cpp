// SPDX-License-Identifier: Apache-2.0

#include "windwiz_rgbd_plugin/rgbd_image.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace windwiz_rgbd_plugin
{

namespace
{

bool dimensions_valid(const sensor_msgs::msg::Image & image, std::size_t bytes_per_pixel)
{
  if (image.width == 0 || image.height == 0) return false;
  if (image.step < image.width * bytes_per_pixel) return false;
  return image.data.size() >= static_cast<std::size_t>(image.step) * image.height;
}

std::uint8_t clamp_byte(double value)
{
  return static_cast<std::uint8_t>(std::lround(std::clamp(value, 0.0, 255.0)));
}

}  // namespace

bool decode_color(const sensor_msgs::msg::Image & image, RgbImage & out, std::string & error)
{
  out = RgbImage{};
  if (image.width == 0 || image.height == 0 || image.data.empty()) {
    error = "RGB image is missing";
    return false;
  }

  int channels = 0;
  enum class Order { Rgb, Bgr, Gray } order = Order::Rgb;
  const std::string & encoding = image.encoding;
  if (encoding == "rgb8") {
    channels = 3;
    order = Order::Rgb;
  } else if (encoding == "bgr8") {
    channels = 3;
    order = Order::Bgr;
  } else if (encoding == "rgba8") {
    channels = 4;
    order = Order::Rgb;
  } else if (encoding == "bgra8") {
    channels = 4;
    order = Order::Bgr;
  } else if (encoding == "mono8" || encoding == "8UC1") {
    channels = 1;
    order = Order::Gray;
  } else {
    error = "Unsupported RGB image encoding: " + encoding;
    return false;
  }

  if (!dimensions_valid(image, static_cast<std::size_t>(channels))) {
    error = "RGB image data is smaller than its dimensions";
    return false;
  }

  out.width = static_cast<int>(image.width);
  out.height = static_cast<int>(image.height);
  out.pixels.resize(static_cast<std::size_t>(out.width) * out.height * 3);
  for (int y = 0; y < out.height; ++y) {
    const std::uint8_t * row = image.data.data() + static_cast<std::size_t>(y) * image.step;
    for (int x = 0; x < out.width; ++x) {
      const std::uint8_t * pixel = row + static_cast<std::size_t>(x) * channels;
      std::uint8_t * target = out.pixels.data() + (static_cast<std::size_t>(y) * out.width + x) * 3;
      if (order == Order::Gray) {
        target[0] = target[1] = target[2] = pixel[0];
      } else if (order == Order::Bgr) {
        target[0] = pixel[2];
        target[1] = pixel[1];
        target[2] = pixel[0];
      } else {
        target[0] = pixel[0];
        target[1] = pixel[1];
        target[2] = pixel[2];
      }
    }
  }
  return true;
}

bool decode_depth(
  const sensor_msgs::msg::Image & image, int & width, int & height, std::vector<float> & depth_m,
  std::string & error)
{
  width = 0;
  height = 0;
  depth_m.clear();
  if (image.width == 0 || image.height == 0 || image.data.empty()) {
    error = "Depth image is missing";
    return false;
  }

  const bool millimetres = image.encoding == "16UC1" || image.encoding == "mono16";
  const bool metres = image.encoding == "32FC1";
  if (!millimetres && !metres) {
    error = "Unsupported depth image encoding: " + image.encoding;
    return false;
  }
  if (!dimensions_valid(image, millimetres ? 2 : 4)) {
    error = "Depth image data is smaller than its dimensions";
    return false;
  }

  width = static_cast<int>(image.width);
  height = static_cast<int>(image.height);
  depth_m.resize(static_cast<std::size_t>(width) * height);
  for (int y = 0; y < height; ++y) {
    const std::uint8_t * row = image.data.data() + static_cast<std::size_t>(y) * image.step;
    for (int x = 0; x < width; ++x) {
      float value = 0.0f;
      if (millimetres) {
        std::uint16_t raw = 0;
        std::memcpy(&raw, row + static_cast<std::size_t>(x) * 2, sizeof(raw));
        if (image.is_bigendian) raw = static_cast<std::uint16_t>((raw >> 8) | (raw << 8));
        value = static_cast<float>(raw) / 1000.0f;
      } else {
        std::uint32_t bits = 0;
        std::memcpy(&bits, row + static_cast<std::size_t>(x) * 4, sizeof(bits));
        if (image.is_bigendian) {
          bits = ((bits & 0x000000FFu) << 24) | ((bits & 0x0000FF00u) << 8) |
            ((bits & 0x00FF0000u) >> 8) | ((bits & 0xFF000000u) >> 24);
        }
        std::memcpy(&value, &bits, sizeof(value));
      }
      if (!std::isfinite(value) || value <= 0.0f) value = 0.0f;
      depth_m[static_cast<std::size_t>(y) * width + x] = value;
    }
  }
  return true;
}

std::array<std::uint8_t, 3> colormap_value(Colormap colormap, double t)
{
  t = std::clamp(t, 0.0, 1.0);
  switch (colormap) {
    case Colormap::Grayscale: {
      const auto v = clamp_byte(t * 255.0);
      return {v, v, v};
    }
    case Colormap::InverseGrayscale: {
      const auto v = clamp_byte((1.0 - t) * 255.0);
      return {v, v, v};
    }
    case Colormap::Jet: {
      const double r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
      const double g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
      const double b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
      return {clamp_byte(r * 255.0), clamp_byte(g * 255.0), clamp_byte(b * 255.0)};
    }
    case Colormap::Turbo:
    default: {
      // Polynomial approximation of the Turbo colormap.
      const double r = 34.61 + t * (1172.33 + t * (-10793.56 + t * (33300.12 + t * (-38394.49 + t * 14825.05))));
      const double g = 23.31 + t * (557.33 + t * (1225.33 + t * (-3574.96 + t * (1073.77 + t * 707.56))));
      const double b = 27.2 + t * (3211.1 + t * (-15327.97 + t * (27814.0 + t * (-22569.18 + t * 6838.66))));
      return {clamp_byte(r), clamp_byte(g), clamp_byte(b)};
    }
  }
}

namespace
{

RgbImage colorize_depth(
  int width, int height, const std::vector<float> & depth_m, const ComposeOptions & options)
{
  RgbImage out;
  out.width = width;
  out.height = height;
  out.pixels.assign(static_cast<std::size_t>(width) * height * 3, 0);
  const double span = options.max_depth_m - options.min_depth_m;
  for (std::size_t i = 0; i < depth_m.size(); ++i) {
    if (depth_m[i] <= 0.0f) continue;
    const double t = span > 0.0 ? (depth_m[i] - options.min_depth_m) / span : 0.0;
    // Match the RealSense RGB-D display: near depth uses the low end of the colormap.
    const auto color = colormap_value(options.colormap, t);
    out.pixels[i * 3] = color[0];
    out.pixels[i * 3 + 1] = color[1];
    out.pixels[i * 3 + 2] = color[2];
  }
  return out;
}

void rotate_180(RgbImage & image)
{
  const std::size_t count = static_cast<std::size_t>(image.width) * image.height;
  for (std::size_t i = 0; i < count / 2; ++i) {
    const std::size_t j = count - 1 - i;
    for (int c = 0; c < 3; ++c) std::swap(image.pixels[i * 3 + c], image.pixels[j * 3 + c]);
  }
}

}  // namespace

bool compose(
  const sensor_msgs::msg::Image & rgb, const sensor_msgs::msg::Image & depth,
  const ComposeOptions & options, RgbImage & out, std::string & error)
{
  out = RgbImage{};
  error.clear();
  if (!(options.max_depth_m > options.min_depth_m) || options.min_depth_m < 0.0) {
    error = "Maximum Depth must be greater than Minimum Depth, and Minimum Depth must not be negative";
    return false;
  }

  RgbImage color;
  std::string color_error;
  const bool have_color = decode_color(rgb, color, color_error);

  int depth_width = 0;
  int depth_height = 0;
  std::vector<float> depth_m;
  std::string depth_error;
  const bool have_depth = decode_depth(depth, depth_width, depth_height, depth_m, depth_error);

  switch (options.mode) {
    case Mode::Rgb:
      if (!have_color) {
        error = color_error;
        return false;
      }
      out = color;
      break;

    case Mode::Depth:
      if (!have_depth) {
        error = depth_error;
        return false;
      }
      out = colorize_depth(depth_width, depth_height, depth_m, options);
      break;

    case Mode::SideBySide: {
      if (!have_color && !have_depth) {
        error = color_error + "; " + depth_error;
        return false;
      }
      RgbImage colored;
      if (have_depth) colored = colorize_depth(depth_width, depth_height, depth_m, options);
      if (!have_color) error = color_error;
      if (!have_depth) error = depth_error;

      const int left_width = have_color ? color.width : 0;
      const int right_width = have_depth ? colored.width : 0;
      out.width = left_width + right_width;
      out.height = std::max(have_color ? color.height : 0, have_depth ? colored.height : 0);
      out.pixels.assign(static_cast<std::size_t>(out.width) * out.height * 3, 0);
      for (int y = 0; y < out.height; ++y) {
        if (have_color && y < color.height) {
          std::memcpy(
            out.pixels.data() + static_cast<std::size_t>(y) * out.width * 3,
            color.pixels.data() + static_cast<std::size_t>(y) * color.width * 3,
            static_cast<std::size_t>(color.width) * 3);
        }
        if (have_depth && y < colored.height) {
          std::memcpy(
            out.pixels.data() + (static_cast<std::size_t>(y) * out.width + left_width) * 3,
            colored.pixels.data() + static_cast<std::size_t>(y) * colored.width * 3,
            static_cast<std::size_t>(colored.width) * 3);
        }
      }
      break;
    }

    case Mode::Overlay: {
      if (!have_color) {
        error = color_error;
        if (have_depth) {
          // Show depth alone when RGB is missing.
          out = colorize_depth(depth_width, depth_height, depth_m, options);
          if (options.rotate_180) rotate_180(out);
          return true;
        }
        return false;
      }
      out = color;
      if (!have_depth) {
        error = depth_error + "; showing RGB only";
        break;
      }
      if (depth_width != color.width || depth_height != color.height) {
        error = "RGB and depth images have different sizes (" + std::to_string(color.width) + "x" +
          std::to_string(color.height) + " and " + std::to_string(depth_width) + "x" +
          std::to_string(depth_height) + "); showing RGB only";
        break;
      }
      const RgbImage colored = colorize_depth(depth_width, depth_height, depth_m, options);
      const double alpha = std::clamp(options.overlay_alpha, 0.0, 1.0);
      for (std::size_t i = 0; i < depth_m.size(); ++i) {
        if (depth_m[i] <= 0.0f) continue;
        for (int c = 0; c < 3; ++c) {
          out.pixels[i * 3 + c] = clamp_byte(
            (1.0 - alpha) * color.pixels[i * 3 + c] + alpha * colored.pixels[i * 3 + c]);
        }
      }
      break;
    }
  }

  if (options.rotate_180) rotate_180(out);
  return !out.empty();
}

}  // namespace windwiz_rgbd_plugin
