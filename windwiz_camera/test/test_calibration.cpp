// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "windwiz_camera/calibration.hpp"

using namespace windwiz_camera;

namespace {

wwc::calibration_view sample_calibration() {
  wwc::calibration_view cal;
  cal.width = 640;
  cal.height = 400;
  cal.device_serial = "3500000261990088";
  wwc::eye_calibration left;
  left.distortion_model = "equidistant";
  left.K = {230.0, 0, 320.0, 0, 231.0, 200.0, 0, 0, 1};
  left.D = {0.01, -0.02, 0.003, -0.001};
  left.R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  left.P = {232.46067810058594, 0, 320, 0, 0, 232.46067810058594, 200, 0, 0, 0, 1, 0};
  wwc::eye_calibration right = left;
  right.P[3] = -18.661554005752805;
  cal.eyes = {left, right};
  cal.has_rgb = true;
  cal.rgb.width = 1920;
  cal.rgb.height = 1080;
  cal.rgb.distortion_model = "radtan";
  cal.rgb.K = {1000, 0, 960, 0, 1000, 540, 0, 0, 1};
  cal.rgb.D = {0.1, 0.2, 0.0, 0.0};
  cal.rgb.T_rgb_cam0 = {1, 0, 0, -0.0402177, 0, 1, 0, 0.001, 0, 0, 1, 0.002, 0, 0, 0, 1};
  return cal;
}

}  // namespace

TEST(Calibration, UnrectifiedCameraInfoKeepsProfileModel) {
  auto cal = sample_calibration();
  auto info = unrectified_camera_info(cal.eyes[0], 640, 400, "camera_left_optical_frame");
  EXPECT_EQ(info.distortion_model, "equidistant");
  EXPECT_EQ(info.d.size(), 4u);
  EXPECT_DOUBLE_EQ(info.d[1], -0.02);
  EXPECT_DOUBLE_EQ(info.k[0], 230.0);
  EXPECT_DOUBLE_EQ(info.p[0], cal.eyes[0].P[0]);
  EXPECT_EQ(info.width, 640u);
  EXPECT_EQ(info.height, 400u);
  EXPECT_EQ(info.header.frame_id, "camera_left_optical_frame");
}

TEST(Calibration, RectifiedCameraInfoUsesProjectionAndZeroDistortion) {
  auto cal = sample_calibration();
  auto info = rectified_camera_info(cal.eyes[1], 640, 400, "camera_right_optical_frame");
  EXPECT_EQ(info.distortion_model, "plumb_bob");
  for (double d : info.d) EXPECT_DOUBLE_EQ(d, 0.0);
  for (int i = 0; i < 9; ++i) {
    EXPECT_DOUBLE_EQ(info.r[i], i % 4 == 0 ? 1.0 : 0.0);
    EXPECT_DOUBLE_EQ(info.k[i], cal.eyes[1].P[(i / 3) * 4 + (i % 3)]);
  }
  EXPECT_DOUBLE_EQ(info.p[3], -18.661554005752805);
}

TEST(Calibration, BaselineComesFromRightProjection) {
  auto cal = sample_calibration();
  EXPECT_NEAR(stereo_baseline_m(cal), 0.08028, 1e-5);
}

TEST(Calibration, RgbIntrinsicsScaleToStreamedResolution) {
  auto cal = sample_calibration();
  auto half = rgb_camera_info(cal.rgb, 960, 540, "camera_color_optical_frame");
  EXPECT_DOUBLE_EQ(half.k[0], 500.0);
  EXPECT_DOUBLE_EQ(half.k[2], 480.0);
  EXPECT_DOUBLE_EQ(half.k[4], 500.0);
  EXPECT_DOUBLE_EQ(half.k[5], 270.0);
  EXPECT_DOUBLE_EQ(half.p[0], 500.0);
  EXPECT_EQ(half.width, 960u);

  auto full = rgb_camera_info(cal.rgb, 1920, 1080, "camera_color_optical_frame");
  EXPECT_DOUBLE_EQ(full.k[0], 1000.0);
  EXPECT_DOUBLE_EQ(full.k[5], 540.0);
  EXPECT_EQ(full.d.size(), 4u);
}

TEST(Calibration, MissingRgbCalibrationIsDetected) {
  auto cal = sample_calibration();
  EXPECT_TRUE(rgb_calibration_valid(cal));
  cal.has_rgb = false;
  EXPECT_FALSE(rgb_calibration_valid(cal));
}

TEST(Calibration, DepthToColorUsesRectifiedLeftGeometry) {
  auto cal = sample_calibration();
  const double c = std::cos(0.1), s = std::sin(0.1);
  cal.eyes[0].R = {c, -s, 0, s, c, 0, 0, 0, 1};
  auto t = rgb_from_rectified_left(cal);
  // T_rgb_cam0 rotation is identity, so result rotation is R0^T.
  EXPECT_NEAR(t.R[0], c, 1e-12);
  EXPECT_NEAR(t.R[1], s, 1e-12);
  EXPECT_NEAR(t.R[3], -s, 1e-12);
  EXPECT_NEAR(t.t[0], -0.0402177, 1e-12);

  auto ext = to_extrinsics(t);
  // Column-major storage.
  EXPECT_NEAR(ext.rotation[1], t.R[3], 1e-12);
  EXPECT_NEAR(ext.translation[0], -0.0402177, 1e-12);
}

TEST(Calibration, StaticTransformsIncludeBaselineAndOpticalFrames) {
  auto cal = sample_calibration();
  FrameNames frames{"camera_"};
  auto transforms = static_transforms(cal, frames, true, true, {}, 0);
  bool right = false, rgb = false, optical = false;
  for (const auto& tf : transforms) {
    if (tf.child_frame_id == "camera_right_frame") {
      right = true;
      EXPECT_EQ(tf.header.frame_id, "camera_link");
      EXPECT_NEAR(tf.transform.translation.y, -stereo_baseline_m(cal), 1e-9);
    }
    if (tf.child_frame_id == "camera_color_optical_frame") {
      rgb = true;
      EXPECT_NEAR(tf.transform.translation.x, 0.0402177, 1e-9);
    }
    if (tf.child_frame_id == "camera_left_optical_frame") {
      optical = true;
      EXPECT_NEAR(std::abs(tf.transform.rotation.w), 0.5, 1e-9);
    }
  }
  EXPECT_TRUE(right);
  EXPECT_TRUE(rgb);
  EXPECT_TRUE(optical);
}

TEST(Calibration, TransformInverseRoundTrip) {
  wwc::rigid_transform t;
  const double c = std::cos(0.3), s = std::sin(0.3);
  t.R = {c, 0, s, 0, 1, 0, -s, 0, c};
  t.t = {0.1, -0.2, 0.3};
  auto inv = invert_transform(t);
  auto back = invert_transform(inv);
  for (int i = 0; i < 9; ++i) EXPECT_NEAR(back.R[i], t.R[i], 1e-12);
  for (int i = 0; i < 3; ++i) EXPECT_NEAR(back.t[i], t.t[i], 1e-12);
}
