// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {
namespace {

std::array<double, 4> quaternion_from_rotation(const std::array<double, 9>& r) {
  // Row-major rotation matrix to quaternion x, y, z, w.
  const double trace = r[0] + r[4] + r[8];
  std::array<double, 4> q{};
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q[3] = 0.25 * s;
    q[0] = (r[7] - r[5]) / s;
    q[1] = (r[2] - r[6]) / s;
    q[2] = (r[3] - r[1]) / s;
  } else if (r[0] > r[4] && r[0] > r[8]) {
    const double s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
    q[3] = (r[7] - r[5]) / s;
    q[0] = 0.25 * s;
    q[1] = (r[1] + r[3]) / s;
    q[2] = (r[2] + r[6]) / s;
  } else if (r[4] > r[8]) {
    const double s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
    q[3] = (r[2] - r[6]) / s;
    q[0] = (r[1] + r[3]) / s;
    q[1] = 0.25 * s;
    q[2] = (r[5] + r[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
    q[3] = (r[3] - r[1]) / s;
    q[0] = (r[2] + r[6]) / s;
    q[1] = (r[5] + r[7]) / s;
    q[2] = 0.25 * s;
  }
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (auto& v : q) v /= n;
  return q;
}

std::array<double, 9> rotation_from_rpy(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  return {
      cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
      sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
      -sp,     cp * sr,                cp * cr,
  };
}

// Optical axes relative to the body axes: body = R * optical.
constexpr std::array<double, 9> kBodyFromOptical = {
    0, 0, 1,
    -1, 0, 0,
    0, -1, 0,
};

geometry_msgs::msg::TransformStamped transform_msg(const std::string& parent, const std::string& child,
                                                   const std::array<double, 9>& rotation,
                                                   const std::array<double, 3>& translation,
                                                   std::int64_t stamp_ns) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = to_time(stamp_ns);
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  tf.transform.translation.x = translation[0];
  tf.transform.translation.y = translation[1];
  tf.transform.translation.z = translation[2];
  const auto q = quaternion_from_rotation(rotation);
  tf.transform.rotation.x = q[0];
  tf.transform.rotation.y = q[1];
  tf.transform.rotation.z = q[2];
  tf.transform.rotation.w = q[3];
  return tf;
}

std::array<double, 9> transpose(const std::array<double, 9>& a) {
  return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}

constexpr std::array<double, 9> kIdentity = {1, 0, 0, 0, 1, 0, 0, 0, 1};

}  // namespace

std::string ros_distortion_model(const std::string& profile_model) {
  if (profile_model == "equidistant" || profile_model == "fisheye") return "equidistant";
  if (profile_model == "rational_polynomial") return "rational_polynomial";
  return "plumb_bob";
}

sensor_msgs::msg::CameraInfo unrectified_camera_info(const wwc::eye_calibration& eye, int width,
                                                     int height, const std::string& frame_id) {
  if (eye.K.size() != 9 || eye.R.size() != 9 || eye.P.size() != 12 || eye.D.empty()) {
    throw std::invalid_argument("stereo eye calibration is incomplete");
  }
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = frame_id;
  info.width = static_cast<std::uint32_t>(width);
  info.height = static_cast<std::uint32_t>(height);
  info.distortion_model = ros_distortion_model(eye.distortion_model);
  info.d = eye.D;
  std::copy(eye.K.begin(), eye.K.end(), info.k.begin());
  std::copy(eye.R.begin(), eye.R.end(), info.r.begin());
  std::copy(eye.P.begin(), eye.P.end(), info.p.begin());
  return info;
}

sensor_msgs::msg::CameraInfo rectified_camera_info(const wwc::eye_calibration& eye, int width,
                                                   int height, const std::string& frame_id) {
  if (eye.P.size() != 12) {
    throw std::invalid_argument("stereo projection matrix is incomplete");
  }
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = frame_id;
  info.width = static_cast<std::uint32_t>(width);
  info.height = static_cast<std::uint32_t>(height);
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  for (int i = 0; i < 9; ++i) {
    info.r[i] = (i % 4 == 0) ? 1.0 : 0.0;
    info.k[i] = eye.P[(i / 3) * 4 + (i % 3)];
  }
  std::copy(eye.P.begin(), eye.P.end(), info.p.begin());
  return info;
}

bool rgb_calibration_valid(const wwc::calibration_view& cal) {
  return cal.has_rgb && cal.rgb.K.size() == 9 && cal.rgb.D.size() >= 4 &&
         cal.rgb.T_rgb_cam0.size() == 16 && cal.rgb.width > 0 && cal.rgb.height > 0;
}

sensor_msgs::msg::CameraInfo rgb_camera_info(const wwc::rgb_calibration& rgb, int width, int height,
                                             const std::string& frame_id) {
  if (rgb.K.size() != 9 || rgb.width <= 0 || rgb.height <= 0) {
    throw std::invalid_argument("RGB calibration is incomplete");
  }
  const double sx = static_cast<double>(width) / rgb.width;
  const double sy = static_cast<double>(height) / rgb.height;
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = frame_id;
  info.width = static_cast<std::uint32_t>(width);
  info.height = static_cast<std::uint32_t>(height);
  info.distortion_model = ros_distortion_model(rgb.distortion_model);
  info.d = rgb.D;
  std::copy(rgb.K.begin(), rgb.K.end(), info.k.begin());
  info.k[0] *= sx;
  info.k[2] *= sx;
  info.k[4] *= sy;
  info.k[5] *= sy;
  for (int i = 0; i < 9; ++i) info.r[i] = (i % 4 == 0) ? 1.0 : 0.0;
  info.p = {info.k[0], info.k[1], info.k[2], 0.0,
            info.k[3], info.k[4], info.k[5], 0.0,
            info.k[6], info.k[7], info.k[8], 0.0};
  return info;
}

double stereo_baseline_m(const wwc::calibration_view& cal) {
  if (cal.eyes.size() < 2 || cal.eyes[1].P.size() != 12 || cal.eyes[1].P[0] == 0.0) return 0.0;
  return std::abs(cal.eyes[1].P[3] / cal.eyes[1].P[0]);
}

wwc::rigid_transform rgb_from_unrectified_left(const wwc::calibration_view& cal) {
  wwc::rigid_transform t;
  if (!rgb_calibration_valid(cal)) return t;
  const auto& T = cal.rgb.T_rgb_cam0;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) t.R[i * 3 + j] = T[i * 4 + j];
    t.t[i] = T[i * 4 + 3];
  }
  return t;
}

wwc::rigid_transform rgb_from_rectified_left(const wwc::calibration_view& cal) {
  wwc::rigid_transform t;
  if (!rgb_calibration_valid(cal) || cal.eyes.empty() || cal.eyes[0].R.size() != 9) return t;
  const auto& T = cal.rgb.T_rgb_cam0;
  const auto& R0 = cal.eyes[0].R;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) sum += T[i * 4 + k] * R0[j * 3 + k];
      t.R[i * 3 + j] = sum;
    }
    t.t[i] = T[i * 4 + 3];
  }
  return t;
}

wwc::rigid_transform invert_transform(const wwc::rigid_transform& t) {
  wwc::rigid_transform inv;
  inv.R = transpose(t.R);
  for (int i = 0; i < 3; ++i) {
    inv.t[i] = -(inv.R[i * 3 + 0] * t.t[0] + inv.R[i * 3 + 1] * t.t[1] + inv.R[i * 3 + 2] * t.t[2]);
  }
  return inv;
}

windwiz_camera_msgs::msg::Extrinsics to_extrinsics(const wwc::rigid_transform& t) {
  windwiz_camera_msgs::msg::Extrinsics msg;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      msg.rotation[col * 3 + row] = t.R[row * 3 + col];
    }
    msg.translation[row] = t.t[row];
  }
  return msg;
}

geometry_msgs::msg::TransformStamped make_transform(const std::string& parent, const std::string& child,
                                                    const wwc::rigid_transform& parent_from_child,
                                                    std::int64_t stamp_ns) {
  return transform_msg(parent, child, parent_from_child.R, parent_from_child.t, stamp_ns);
}

std::array<double, 4> optical_in_body_quaternion() { return quaternion_from_rotation(kBodyFromOptical); }

std::array<double, 6> parse_imu_extrinsics(const std::vector<double>& values) {
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < std::min<std::size_t>(6, values.size()); ++i) out[i] = values[i];
  return out;
}

bool imu_pose_in_depth(const wwc::calibration_view& cal, wwc::rigid_transform& depth_from_imu) {
  if (!cal.has_imu_extrinsic || cal.T_cam0_imu.size() != 16 || cal.eyes.empty() ||
      cal.eyes[0].R.size() != 9) {
    return false;
  }
  // T_cam0_imu maps IMU points into the unrectified left camera.
  // The rectified left camera, which is the depth frame, is p_rect = R0 * p_unrect.
  const auto& T = cal.T_cam0_imu;
  const auto& R0 = cal.eyes[0].R;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) sum += R0[i * 3 + k] * T[k * 4 + j];
      depth_from_imu.R[i * 3 + j] = sum;
    }
    double t = 0.0;
    for (int k = 0; k < 3; ++k) t += R0[i * 3 + k] * T[k * 4 + 3];
    depth_from_imu.t[i] = t;
  }
  return true;
}

std::vector<geometry_msgs::msg::TransformStamped> static_transforms(
    const wwc::calibration_view& cal, const FrameNames& frames, bool include_rgb, bool include_imu,
    const std::array<double, 6>& imu_xyz_rpy, std::int64_t stamp_ns, bool imu_from_parameter) {
  std::vector<geometry_msgs::msg::TransformStamped> out;
  const std::array<double, 3> zero{0, 0, 0};

  // camera_link is at the left stereo camera and uses body axes.
  out.push_back(transform_msg(frames.link(), frames.left(), kIdentity, zero, stamp_ns));
  out.push_back(transform_msg(frames.left(), frames.left_optical(), kBodyFromOptical, zero, stamp_ns));

  // Right stereo camera is offset along the optical X axis by the baseline.
  const double baseline = stereo_baseline_m(cal);
  out.push_back(transform_msg(frames.link(), frames.right(), kIdentity, {0, -baseline, 0}, stamp_ns));
  out.push_back(transform_msg(frames.right(), frames.right_optical(), kBodyFromOptical, zero, stamp_ns));

  // Depth is expressed in the rectified left stereo camera frame.
  out.push_back(transform_msg(frames.link(), frames.depth(), kIdentity, zero, stamp_ns));
  if (!cal.eyes.empty() && cal.eyes[0].R.size() == 9) {
    std::array<double, 9> r0{};
    std::copy(cal.eyes[0].R.begin(), cal.eyes[0].R.end(), r0.begin());
    // Rectified optical axes relative to unrectified optical axes: p_rect = R0 * p_unrect.
    // Orientation of rectified frame in unrectified frame is R0^T.
    out.push_back(transform_msg(frames.left_optical(), frames.depth_optical(), transpose(r0), zero, stamp_ns));
  } else {
    out.push_back(transform_msg(frames.depth(), frames.depth_optical(), kBodyFromOptical, zero, stamp_ns));
  }

  if (include_rgb && rgb_calibration_valid(cal)) {
    // Pose of RGB optical frame in the left unrectified optical frame.
    const auto left_from_rgb = invert_transform(rgb_from_unrectified_left(cal));
    out.push_back(transform_msg(frames.left_optical(), frames.color_optical(), left_from_rgb.R,
                                left_from_rgb.t, stamp_ns));
    const auto optical_from_body = transpose(kBodyFromOptical);
    out.push_back(transform_msg(frames.color_optical(), frames.color(), optical_from_body, zero, stamp_ns));
  }

  if (include_imu) {
    wwc::rigid_transform depth_from_imu;
    if (!imu_from_parameter && imu_pose_in_depth(cal, depth_from_imu)) {
      out.push_back(transform_msg(frames.depth_optical(), frames.imu_optical(), depth_from_imu.R,
                                  depth_from_imu.t, stamp_ns));
    } else {
      const auto rot = rotation_from_rpy(imu_xyz_rpy[3], imu_xyz_rpy[4], imu_xyz_rpy[5]);
      out.push_back(transform_msg(frames.depth_optical(), frames.imu_optical(), rot,
                                  {imu_xyz_rpy[0], imu_xyz_rpy[1], imu_xyz_rpy[2]}, stamp_ns));
    }
  }
  return out;
}

}  // namespace windwiz_camera
