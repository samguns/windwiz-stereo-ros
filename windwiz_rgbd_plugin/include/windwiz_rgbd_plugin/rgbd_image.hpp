// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "sensor_msgs/msg/image.hpp"

namespace windwiz_rgbd_plugin
{

enum class Mode
{
  Rgb,
  Depth,
  SideBySide,
  Overlay,
};

enum class Colormap
{
  Jet,
  Turbo,
  Grayscale,
  InverseGrayscale,
};

struct ComposeOptions
{
  Mode mode = Mode::SideBySide;
  double min_depth_m = 0.1;
  double max_depth_m = 5.0;
  Colormap colormap = Colormap::Jet;
  double overlay_alpha = 0.5;
  bool rotate_180 = false;
};

struct RgbImage
{
  int width = 0;
  int height = 0;
  std::vector<std::uint8_t> pixels;  // RGB, 3 bytes per pixel, row-major
  bool empty() const { return width <= 0 || height <= 0 || pixels.empty(); }
};

// Converts a supported color image to RGB. Returns false and sets error for unsupported
// encodings, empty data, or inconsistent dimensions.
bool decode_color(const sensor_msgs::msg::Image & image, RgbImage & out, std::string & error);

// Converts 16UC1 depth in millimetres or 32FC1 depth in metres to metres.
// Invalid values are stored as 0.
bool decode_depth(
  const sensor_msgs::msg::Image & image, int & width, int & height, std::vector<float> & depth_m,
  std::string & error);

std::array<std::uint8_t, 3> colormap_value(Colormap colormap, double t);

// Composes the output image for the selected mode. Missing inputs are reported in error
// where the mode needs them. Returns false when no output can be produced.
bool compose(
  const sensor_msgs::msg::Image & rgb, const sensor_msgs::msg::Image & depth,
  const ComposeOptions & options, RgbImage & out, std::string & error);

}  // namespace windwiz_rgbd_plugin
