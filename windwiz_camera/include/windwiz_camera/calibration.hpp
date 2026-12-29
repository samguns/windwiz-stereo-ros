// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "windwiz_cam/depth.hpp"
#include "windwiz_cam/windwiz_cam.hpp"
#include "windwiz_camera_msgs/msg/extrinsics.hpp"

namespace windwiz_camera {

struct FrameNames {
  std::string prefix;
  std::string link() const { return prefix + "link"; }
  std::string left() const { return prefix + "left_frame"; }
  std::string left_optical() const { return prefix + "left_optical_frame"; }
  std::string right() const { return prefix + "right_frame"; }
  std::string right_optical() const { return prefix + "right_optical_frame"; }
  std::string color() const { return prefix + "color_frame"; }
  std::string color_optical() const { return prefix + "color_optical_frame"; }
  std::string depth() const { return prefix + "depth_frame"; }
  std::string depth_optical() const { return prefix + "depth_optical_frame"; }
  std::string imu_optical() const { return prefix + "imu_optical_frame"; }
};

std::string ros_distortion_model(const std::string& profile_model);

// Unrectified camera information: K, D, rectification R, projection P, and profile distortion model.
sensor_msgs::msg::CameraInfo unrectified_camera_info(const wwc::eye_calibration& eye, int width,
                                                     int height, const std::string& frame_id);

// Rectified camera information: intrinsics from P, identity rectification, zero distortion.
sensor_msgs::msg::CameraInfo rectified_camera_info(const wwc::eye_calibration& eye, int width,
                                                   int height, const std::string& frame_id);

bool rgb_calibration_valid(const wwc::calibration_view& cal);

// RGB camera information scaled from the calibration resolution to the streamed resolution.
sensor_msgs::msg::CameraInfo rgb_camera_info(const wwc::rgb_calibration& rgb, int width, int height,
                                             const std::string& frame_id);

double stereo_baseline_m(const wwc::calibration_view& cal);

// Transform from rectified left stereo camera to RGB camera: T_rgb_cam0 * [R0^T, 0; 0, 1].
wwc::rigid_transform rgb_from_rectified_left(const wwc::calibration_view& cal);

// Transform from unrectified left stereo camera to RGB camera.
wwc::rigid_transform rgb_from_unrectified_left(const wwc::calibration_view& cal);

wwc::rigid_transform invert_transform(const wwc::rigid_transform& t);

windwiz_camera_msgs::msg::Extrinsics to_extrinsics(const wwc::rigid_transform& t);

geometry_msgs::msg::TransformStamped make_transform(const std::string& parent, const std::string& child,
                                                    const wwc::rigid_transform& child_from_parent_inverse,
                                                    std::int64_t stamp_ns);

// Rotation from an optical frame (X right, Y down, Z forward) to its body frame
// (X forward, Y left, Z up), expressed as the orientation of the optical frame in the body frame.
std::array<double, 4> optical_in_body_quaternion();

std::vector<geometry_msgs::msg::TransformStamped> static_transforms(
    const wwc::calibration_view& cal, const FrameNames& frames, bool include_rgb, bool include_imu,
    const std::array<double, 6>& imu_xyz_rpy, std::int64_t stamp_ns, bool imu_from_parameter = true);

// Pose of the IMU frame in the rectified left stereo camera (depth optical) frame,
// derived from T_cam0_imu, read from the camera ROM or from a profile file.
// Returns false when that transform is absent.
bool imu_pose_in_depth(const wwc::calibration_view& cal, wwc::rigid_transform& depth_from_imu);

std::array<double, 6> parse_imu_extrinsics(const std::vector<double>& values);

}  // namespace windwiz_camera
