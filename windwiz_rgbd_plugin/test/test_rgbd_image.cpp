// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <vector>

#include "windwiz_rgbd_plugin/rgbd_image.hpp"

namespace
{

using windwiz_rgbd_plugin::Colormap;
using windwiz_rgbd_plugin::ComposeOptions;
using windwiz_rgbd_plugin::Mode;
using windwiz_rgbd_plugin::RgbImage;

sensor_msgs::msg::Image color_image(int width, int height, std::uint8_t r, std::uint8_t g, std::uint8_t b)
{
  sensor_msgs::msg::Image image;
  image.width = width;
  image.height = height;
  image.encoding = "rgb8";
  image.step = width * 3;
  image.data.resize(static_cast<std::size_t>(width) * height * 3);
  for (std::size_t i = 0; i < image.data.size(); i += 3) {
    image.data[i] = r;
    image.data[i + 1] = g;
    image.data[i + 2] = b;
  }
  return image;
}

sensor_msgs::msg::Image depth_image(int width, int height, const std::vector<std::uint16_t> & mm)
{
  sensor_msgs::msg::Image image;
  image.width = width;
  image.height = height;
  image.encoding = "16UC1";
  image.step = width * 2;
  image.data.resize(mm.size() * 2);
  std::memcpy(image.data.data(), mm.data(), image.data.size());
  return image;
}

std::array<int, 3> pixel(const RgbImage & image, int x, int y)
{
  const std::size_t i = (static_cast<std::size_t>(y) * image.width + x) * 3;
  return {image.pixels[i], image.pixels[i + 1], image.pixels[i + 2]};
}

}  // namespace

TEST(RgbdImage, RgbModeShowsRgbImage)
{
  auto rgb = color_image(4, 2, 10, 20, 30);
  auto depth = depth_image(4, 2, std::vector<std::uint16_t>(8, 1000));
  ComposeOptions options;
  options.mode = Mode::Rgb;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error)) << error;
  EXPECT_EQ(out.width, 4);
  EXPECT_EQ(out.height, 2);
  EXPECT_EQ(pixel(out, 1, 1), (std::array<int, 3>{10, 20, 30}));
}

TEST(RgbdImage, ConvertsBgrAndMono)
{
  auto bgr = color_image(1, 1, 30, 20, 10);
  bgr.encoding = "bgr8";
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::decode_color(bgr, out, error));
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{10, 20, 30}));

  sensor_msgs::msg::Image mono;
  mono.width = 1;
  mono.height = 1;
  mono.encoding = "mono8";
  mono.step = 1;
  mono.data = {77};
  ASSERT_TRUE(windwiz_rgbd_plugin::decode_color(mono, out, error));
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{77, 77, 77}));
}

TEST(RgbdImage, DepthModeColorsByRangeAndHidesInvalidDepth)
{
  auto rgb = color_image(3, 1, 0, 0, 0);
  auto depth = depth_image(3, 1, {0, 200, 10000});
  ComposeOptions options;
  options.mode = Mode::Depth;
  options.colormap = Colormap::Grayscale;
  options.min_depth_m = 0.2;
  options.max_depth_m = 10.0;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error)) << error;
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{0, 0, 0}));
  // As in the RealSense RGB-D display, near depth maps to the low end of grayscale.
  EXPECT_EQ(pixel(out, 1, 0), (std::array<int, 3>{0, 0, 0}));
  EXPECT_EQ(pixel(out, 2, 0), (std::array<int, 3>{255, 255, 255}));

  options.colormap = Colormap::InverseGrayscale;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_EQ(pixel(out, 1, 0), (std::array<int, 3>{255, 255, 255}));
  EXPECT_EQ(pixel(out, 2, 0), (std::array<int, 3>{0, 0, 0}));
}

TEST(RgbdImage, DepthRangeChangesColoring)
{
  auto rgb = color_image(1, 1, 0, 0, 0);
  auto depth = depth_image(1, 1, {5000});
  ComposeOptions options;
  options.mode = Mode::Depth;
  options.colormap = Colormap::Grayscale;
  options.min_depth_m = 0.0;
  options.max_depth_m = 10.0;
  RgbImage wide;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, wide, error));
  options.max_depth_m = 5.0;
  RgbImage narrow;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, narrow, error));
  EXPECT_NE(pixel(wide, 0, 0), pixel(narrow, 0, 0));
  EXPECT_EQ(pixel(narrow, 0, 0), (std::array<int, 3>{255, 255, 255}));
}

TEST(RgbdImage, ColormapsDiffer)
{
  const auto turbo = windwiz_rgbd_plugin::colormap_value(Colormap::Turbo, 0.5);
  const auto jet = windwiz_rgbd_plugin::colormap_value(Colormap::Jet, 0.5);
  const auto gray = windwiz_rgbd_plugin::colormap_value(Colormap::Grayscale, 0.5);
  EXPECT_NE(turbo, gray);
  EXPECT_NE(jet, gray);
  EXPECT_FALSE(gray[0] == gray[1] && turbo[0] == turbo[1] && turbo[1] == turbo[2]);
}

TEST(RgbdImage, FloatDepthInMetres)
{
  sensor_msgs::msg::Image depth;
  depth.width = 2;
  depth.height = 1;
  depth.encoding = "32FC1";
  depth.step = 8;
  const float values[2] = {1.5f, std::numeric_limits<float>::quiet_NaN()};
  depth.data.resize(8);
  std::memcpy(depth.data.data(), values, 8);
  int width = 0;
  int height = 0;
  std::vector<float> metres;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::decode_depth(depth, width, height, metres, error));
  EXPECT_FLOAT_EQ(metres[0], 1.5f);
  EXPECT_FLOAT_EQ(metres[1], 0.0f);
}

TEST(RgbdImage, SideBySidePlacesRgbLeftAndDepthRight)
{
  auto rgb = color_image(4, 2, 10, 20, 30);
  auto depth = depth_image(4, 2, std::vector<std::uint16_t>(8, 1000));
  ComposeOptions options;
  options.mode = Mode::SideBySide;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error)) << error;
  EXPECT_EQ(out.width, 8);
  EXPECT_EQ(out.height, 2);
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{10, 20, 30}));
  RgbImage colored;
  options.mode = Mode::Depth;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, colored, error));
  EXPECT_EQ(pixel(out, 4, 0), pixel(colored, 0, 0));
}

TEST(RgbdImage, SideBySideAcceptsDifferentSizes)
{
  auto rgb = color_image(4, 2, 10, 20, 30);
  auto depth = depth_image(2, 3, std::vector<std::uint16_t>(6, 1000));
  ComposeOptions options;
  options.mode = Mode::SideBySide;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_EQ(out.width, 6);
  EXPECT_EQ(out.height, 3);
}

TEST(RgbdImage, OverlayBlendsWithAlphaAndKeepsRgbWhereDepthIsInvalid)
{
  auto rgb = color_image(2, 1, 100, 100, 100);
  auto depth = depth_image(2, 1, {1000, 0});
  ComposeOptions options;
  options.mode = Mode::Overlay;
  options.colormap = Colormap::Grayscale;
  options.min_depth_m = 0.2;
  options.max_depth_m = 10.0;
  options.overlay_alpha = 1.0;
  RgbImage opaque;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, opaque, error)) << error;
  EXPECT_NE(pixel(opaque, 0, 0), (std::array<int, 3>{100, 100, 100}));
  EXPECT_EQ(pixel(opaque, 1, 0), (std::array<int, 3>{100, 100, 100}));

  options.overlay_alpha = 0.0;
  RgbImage transparent;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, transparent, error));
  EXPECT_EQ(pixel(transparent, 0, 0), (std::array<int, 3>{100, 100, 100}));

  options.overlay_alpha = 0.5;
  RgbImage half;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, half, error));
  const auto expected = (100 + pixel(opaque, 0, 0)[0]) / 2;
  EXPECT_NEAR(pixel(half, 0, 0)[0], expected, 1);
}

TEST(RgbdImage, OverlayWithDifferentSizesReportsMismatch)
{
  auto rgb = color_image(4, 2, 10, 20, 30);
  auto depth = depth_image(2, 2, std::vector<std::uint16_t>(4, 1000));
  ComposeOptions options;
  options.mode = Mode::Overlay;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_NE(error.find("different sizes"), std::string::npos);
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{10, 20, 30}));
}

TEST(RgbdImage, RotationTurnsImageBy180Degrees)
{
  auto rgb = color_image(2, 2, 0, 0, 0);
  rgb.data = {1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4};
  auto depth = depth_image(2, 2, std::vector<std::uint16_t>(4, 1000));
  ComposeOptions options;
  options.mode = Mode::Rgb;
  options.rotate_180 = true;
  RgbImage out;
  std::string error;
  ASSERT_TRUE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_EQ(pixel(out, 0, 0)[0], 4);
  EXPECT_EQ(pixel(out, 1, 0)[0], 3);
  EXPECT_EQ(pixel(out, 0, 1)[0], 2);
  EXPECT_EQ(pixel(out, 1, 1)[0], 1);
}

TEST(RgbdImage, MissingImagesDoNotFail)
{
  sensor_msgs::msg::Image empty;
  auto rgb = color_image(2, 2, 10, 20, 30);
  auto depth = depth_image(2, 2, std::vector<std::uint16_t>(4, 1000));
  RgbImage out;
  std::string error;

  ComposeOptions options;
  options.mode = Mode::Overlay;
  EXPECT_TRUE(windwiz_rgbd_plugin::compose(rgb, empty, options, out, error));
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(pixel(out, 0, 0), (std::array<int, 3>{10, 20, 30}));

  EXPECT_TRUE(windwiz_rgbd_plugin::compose(empty, depth, options, out, error));
  EXPECT_FALSE(error.empty());

  for (Mode mode : {Mode::Rgb, Mode::Depth, Mode::SideBySide, Mode::Overlay}) {
    options.mode = mode;
    EXPECT_FALSE(windwiz_rgbd_plugin::compose(empty, empty, options, out, error));
    EXPECT_FALSE(error.empty());
  }

  options.mode = Mode::SideBySide;
  EXPECT_TRUE(windwiz_rgbd_plugin::compose(empty, depth, options, out, error));
  EXPECT_EQ(out.width, 2);
}

TEST(RgbdImage, UnsupportedEncodingIsReported)
{
  auto rgb = color_image(2, 2, 10, 20, 30);
  rgb.encoding = "yuv422";
  auto depth = depth_image(2, 2, std::vector<std::uint16_t>(4, 1000));
  ComposeOptions options;
  options.mode = Mode::Rgb;
  RgbImage out;
  std::string error;
  EXPECT_FALSE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_NE(error.find("Unsupported"), std::string::npos);
}

TEST(RgbdImage, InvalidDepthRangeIsReported)
{
  auto rgb = color_image(2, 2, 10, 20, 30);
  auto depth = depth_image(2, 2, std::vector<std::uint16_t>(4, 1000));
  ComposeOptions options;
  options.min_depth_m = 5.0;
  options.max_depth_m = 1.0;
  RgbImage out;
  std::string error;
  EXPECT_FALSE(windwiz_rgbd_plugin::compose(rgb, depth, options, out, error));
  EXPECT_NE(error.find("Maximum Depth"), std::string::npos);
}

TEST(RgbdImage, TruncatedDataIsReported)
{
  auto rgb = color_image(4, 4, 10, 20, 30);
  rgb.data.resize(5);
  RgbImage out;
  std::string error;
  EXPECT_FALSE(windwiz_rgbd_plugin::decode_color(rgb, out, error));
}
