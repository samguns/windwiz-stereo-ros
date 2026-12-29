// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "windwiz_camera/messages.hpp"

using namespace windwiz_camera;

TEST(Messages, SplitsStackedStereoWithLeftOnTop) {
  const int w = 4, h = 2;
  std::vector<std::uint8_t> stacked(w * h * 2);
  for (int i = 0; i < w * h; ++i) stacked[i] = 10;
  for (int i = w * h; i < w * h * 2; ++i) stacked[i] = 20;
  auto split = split_stacked(stacked.data(), stacked.size(), w, h * 2);
  EXPECT_EQ(split.width, w);
  EXPECT_EQ(split.height, h);
  ASSERT_EQ(split.left.size(), static_cast<std::size_t>(w * h));
  EXPECT_EQ(split.left[0], 10);
  EXPECT_EQ(split.right[0], 20);
}

TEST(Messages, RejectsIncompleteStackedFrame) {
  std::vector<std::uint8_t> stacked(5, 0);
  EXPECT_THROW(split_stacked(stacked.data(), stacked.size(), 4, 4), std::invalid_argument);
}

TEST(Messages, LeftAndRightImagesShareTimestamp) {
  std::vector<std::uint8_t> pixels(16, 7);
  const std::int64_t stamp = 1'700'000'000'123'456'789LL;
  auto left = make_image(pixels.data(), pixels.size(), 4, 4, 4, "mono8", stamp, "camera_left_optical_frame");
  auto right = make_image(pixels.data(), pixels.size(), 4, 4, 4, "mono8", stamp, "camera_right_optical_frame");
  EXPECT_EQ(left.header.stamp.sec, right.header.stamp.sec);
  EXPECT_EQ(left.header.stamp.nanosec, right.header.stamp.nanosec);
  EXPECT_EQ(left.header.stamp.sec, 1'700'000'000);
  EXPECT_EQ(left.header.stamp.nanosec, 123'456'789u);
  EXPECT_EQ(left.encoding, "mono8");
}

TEST(Messages, DepthMetersConvertToMillimeters) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::vector<float> depth = {0.0f, 1.0f, 1.2345f, -0.5f, nan, 70.0f, 0.0004f};
  auto mm = depth_meters_to_mm(depth.data(), depth.size());
  EXPECT_EQ(mm[0], 0);
  EXPECT_EQ(mm[1], 1000);
  EXPECT_EQ(mm[2], 1235);
  EXPECT_EQ(mm[3], 0);
  EXPECT_EQ(mm[4], 0);
  EXPECT_EQ(mm[5], 0);
  EXPECT_EQ(mm[6], 0);

  auto image = make_depth_image(depth.data(), 7, 1, 0, "camera_depth_optical_frame");
  EXPECT_EQ(image.encoding, "16UC1");
  EXPECT_EQ(image.step, 14u);
  std::uint16_t value = 0;
  std::memcpy(&value, image.data.data() + 2, 2);
  EXPECT_EQ(value, 1000);
}

TEST(Messages, DisparityImageCarriesStereoGeometry) {
  std::vector<float> disparity(6, 3.5f);
  auto msg = make_disparity_image(disparity.data(), 3, 2, 232.46, 0.08028, 0, 64, 5, "depth");
  EXPECT_EQ(msg.image.encoding, "32FC1");
  EXPECT_FLOAT_EQ(msg.f, 232.46f);
  EXPECT_FLOAT_EQ(msg.t, 0.08028f);
  EXPECT_FLOAT_EQ(msg.max_disparity, 64.0f);
  float d = 0;
  std::memcpy(&d, msg.image.data.data(), 4);
  EXPECT_FLOAT_EQ(d, 3.5f);
}

TEST(Messages, PointCloudHasCoordinatesAndColor) {
  std::vector<float> depth = {1.0f, 2.0f, 0.0f, 1.0f};
  std::vector<std::uint8_t> gray = {11, 22, 33, 44};
  CloudColor color;
  color.gray = gray.data();
  auto cloud = make_point_cloud(depth.data(), 2, 2, 100, 100, 0.5, 0.5, color, 0,
                                "camera_depth_optical_frame");
  EXPECT_EQ(cloud.width, 2u);
  EXPECT_EQ(cloud.height, 2u);
  ASSERT_EQ(cloud.fields.size(), 4u);
  EXPECT_EQ(cloud.fields[0].name, "x");
  EXPECT_EQ(cloud.fields[1].name, "y");
  EXPECT_EQ(cloud.fields[2].name, "z");
  EXPECT_EQ(cloud.fields[3].name, "rgb");
  EXPECT_EQ(cloud.point_step, 16u);

  float z = 0;
  std::memcpy(&z, cloud.data.data() + 8, 4);
  EXPECT_FLOAT_EQ(z, 1.0f);
  float invalid = 0;
  std::memcpy(&invalid, cloud.data.data() + 2 * cloud.point_step + 8, 4);
  EXPECT_TRUE(std::isnan(invalid));

  std::uint32_t packed = 0;
  std::memcpy(&packed, cloud.data.data() + 12, 4);
  EXPECT_EQ(packed & 0xFF, 11u);
}

TEST(Messages, UncoloredPointCloudHasOnlyCoordinates) {
  std::vector<float> depth = {1.0f};
  auto cloud = make_point_cloud(depth.data(), 1, 1, 100, 100, 0, 0, CloudColor{}, 0, "f");
  ASSERT_EQ(cloud.fields.size(), 3u);
  EXPECT_EQ(cloud.point_step, 12u);
}

TEST(Messages, PreviewResizeHalvesImage) {
  std::vector<std::uint8_t> image(640 * 400, 100);
  int w = 0, h = 0;
  auto small = resize_gray_half(image.data(), 640, 400, w, h);
  EXPECT_EQ(w, 320);
  EXPECT_EQ(h, 200);
  EXPECT_EQ(small.size(), 64000u);
  EXPECT_EQ(small[0], 100);
}

TEST(Messages, CompatibilityRgbConvertsToBgrAndResizes) {
  std::vector<std::uint8_t> rgb = {255, 0, 0, 255, 0, 0, 255, 0, 0, 255, 0, 0};
  auto bgr = resize_rgb(rgb.data(), 2, 2, 3, 1, 1, true);
  ASSERT_EQ(bgr.size(), 3u);
  EXPECT_EQ(bgr[0], 0);
  EXPECT_EQ(bgr[2], 255);
}

TEST(Messages, MetadataContainsSequenceAndStream) {
  auto json = metadata_json(42, 1234, "left");
  EXPECT_NE(json.find("\"frame_number\":42"), std::string::npos);
  EXPECT_NE(json.find("\"stream\":\"left\""), std::string::npos);
}

TEST(Messages, MetadataIncludesAvailableTimeshift) {
  auto json = metadata_json_with_timeshift(metadata_json(7, 99, "left"), true, -0.004520097747445);
  EXPECT_NE(json.find("\"timeshift_cam_imu\":-0.004520097747445"), std::string::npos) << json;
  EXPECT_NE(json.find("\"timeshift_cam_imu_available\":true"), std::string::npos);
  EXPECT_NE(json.find("\"frame_number\":7"), std::string::npos);
  EXPECT_EQ(json.back(), '}');
}

TEST(Messages, MetadataMarksUnavailableTimeshift) {
  auto json = metadata_json_with_timeshift(metadata_json(7, 99, "color"), false, 0.0);
  EXPECT_NE(json.find("\"timeshift_cam_imu\":null"), std::string::npos) << json;
  EXPECT_NE(json.find("\"timeshift_cam_imu_available\":false"), std::string::npos);
}
