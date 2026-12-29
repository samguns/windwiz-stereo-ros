// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/rectifier.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <stdexcept>

namespace windwiz_camera {

StereoRectifier::StereoRectifier(const wwc::calibration_view& calibration) {
  if (calibration.eyes.size() < 2) {
    throw std::invalid_argument("rectification requires both stereo eyes");
  }
  const cv::Size size(calibration.width, calibration.height);
  for (int i = 0; i < 2; ++i) {
    const auto& eye = calibration.eyes[i];
    if (eye.K.size() != 9 || eye.R.size() != 9 || eye.P.size() != 12) {
      throw std::invalid_argument("stereo eye calibration is incomplete");
    }
    cv::Mat K(3, 3, CV_64F, const_cast<double*>(eye.K.data()));
    cv::Mat R(3, 3, CV_64F, const_cast<double*>(eye.R.data()));
    cv::Mat P(3, 4, CV_64F, const_cast<double*>(eye.P.data()));
    cv::Mat D = eye.D.empty() ? cv::Mat::zeros(1, 5, CV_64F)
                              : cv::Mat(1, static_cast<int>(eye.D.size()), CV_64F,
                                        const_cast<double*>(eye.D.data()));
    const bool fisheye = eye.distortion_model == "equidistant" || eye.distortion_model == "fisheye";
    if (fisheye && eye.D.size() == 4) {
      cv::fisheye::initUndistortRectifyMap(K, D, R, P, size, CV_16SC2, map1_[i], map2_[i]);
    } else {
      cv::initUndistortRectifyMap(K, D, R, P, size, CV_16SC2, map1_[i], map2_[i]);
    }
  }
}

SplitStereo StereoRectifier::rectify(const SplitStereo& raw) const {
  SplitStereo out;
  out.width = raw.width;
  out.height = raw.height;
  out.left.resize(raw.left.size());
  out.right.resize(raw.right.size());
  cv::Mat src_l(raw.height, raw.width, CV_8UC1, const_cast<std::uint8_t*>(raw.left.data()));
  cv::Mat src_r(raw.height, raw.width, CV_8UC1, const_cast<std::uint8_t*>(raw.right.data()));
  cv::Mat dst_l(raw.height, raw.width, CV_8UC1, out.left.data());
  cv::Mat dst_r(raw.height, raw.width, CV_8UC1, out.right.data());
  cv::remap(src_l, dst_l, map1_[0], map2_[0], cv::INTER_LINEAR);
  cv::remap(src_r, dst_r, map1_[1], map2_[1], cv::INTER_LINEAR);
  return out;
}

}  // namespace windwiz_camera
