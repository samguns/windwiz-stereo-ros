// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <opencv2/core.hpp>

#include "windwiz_cam/windwiz_cam.hpp"
#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

// Rectifies the stacked stereo frame without computing disparity, using the same
// maps as wwc::depth_processor.
class StereoRectifier {
 public:
  explicit StereoRectifier(const wwc::calibration_view& calibration);
  SplitStereo rectify(const SplitStereo& raw) const;

 private:
  cv::Mat map1_[2];
  cv::Mat map2_[2];
};

}  // namespace windwiz_camera
