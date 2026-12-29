// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_compatibility(const SplitStereo& rect, std::int64_t stamp_ns) {
  if (rect.left.empty() || rect.right.empty()) return;
  const std::vector<std::uint8_t>* eyes[2] = {&rect.left, &rect.right};
  const char* frames[2] = {"visual_left_rect_optical", "visual_right_rect_optical"};

  const auto index = compat_index_++;
  const bool preview_due = (index % 6) == 0;
  const bool obstacle_due = (compat_admitted_ % 3) == 0;
  ++compat_admitted_;

  for (int i = 0; i < 2; ++i) {
    // stamp_ns carries the left camera timestamp. Apply the right camera offset to right images.
    const auto side_stamp = i == 0 ? stamp_ns : stamp_ns - (corrected_stamp(0, 0)) + corrected_stamp(0, 1);
    auto image = make_image(eyes[i]->data(), eyes[i]->size(), rect.width, rect.height, rect.width,
                            "mono8", side_stamp, frames[i]);
    auto info = stereo_rect_info_[i];
    info.header.stamp = to_time(side_stamp);
    info.header.frame_id = frames[i];

    if (subscribers(compat_stereo_image_[i]) || subscribers(compat_stereo_info_[i])) {
      compat_stereo_image_[i]->publish(image);
      compat_stereo_info_[i]->publish(info);
    }

    if (obstacle_due &&
        (subscribers(compat_obstacle_image_[i]) || subscribers(compat_obstacle_info_[i]))) {
      compat_obstacle_image_[i]->publish(image);
      compat_obstacle_info_[i]->publish(info);
    }

    if (preview_due &&
        (subscribers(compat_preview_image_[i]) || subscribers(compat_preview_info_[i]))) {
      int pw = 0, ph = 0;
      auto small = resize_gray_half(eyes[i]->data(), rect.width, rect.height, pw, ph);
      compat_preview_image_[i]->publish(
          make_image(small.data(), small.size(), pw, ph, pw, "mono8", side_stamp, frames[i]));
      auto preview_info = info;
      const double sx = static_cast<double>(pw) / rect.width;
      const double sy = static_cast<double>(ph) / rect.height;
      preview_info.width = static_cast<std::uint32_t>(pw);
      preview_info.height = static_cast<std::uint32_t>(ph);
      preview_info.k[0] *= sx;
      preview_info.k[2] *= sx;
      preview_info.k[4] *= sy;
      preview_info.k[5] *= sy;
      preview_info.p[0] *= sx;
      preview_info.p[2] *= sx;
      preview_info.p[3] *= sx;
      preview_info.p[5] *= sy;
      preview_info.p[6] *= sy;
      preview_info.p[7] *= sy;
      compat_preview_info_[i]->publish(preview_info);
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_compatibility_rgb(const sensor_msgs::msg::Image& rgb) {
  if (!subscribers(compat_rgb_pub_)) return;
  const int width = compat_rgb_width_ > 0 ? compat_rgb_width_ : static_cast<int>(rgb.width);
  const int height = compat_rgb_height_ > 0 ? compat_rgb_height_ : static_cast<int>(rgb.height);
  // The existing bridge publishes compatibility RGB as bgr8.
  auto bgr = resize_rgb(rgb.data.data(), static_cast<int>(rgb.width), static_cast<int>(rgb.height), 3,
                        width, height, rgb.encoding == "rgb8");
  const auto stamp = static_cast<std::int64_t>(rgb.header.stamp.sec) * 1000000000LL +
                     rgb.header.stamp.nanosec;
  compat_rgb_pub_->publish(make_image(bgr.data(), bgr.size(), width, height, width * 3, "bgr8", stamp,
                                      "fays_rgb_optical_frame"));
}

}  // namespace windwiz_camera
