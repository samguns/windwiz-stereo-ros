// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <chrono>

#include "geometry_msgs/msg/vector3.hpp"
#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::imu_loop() {
  auto last_pending = std::chrono::steady_clock::now();
  while (connected_) {
    std::vector<wwc::imu_sample> batch;
    {
      std::unique_lock<std::mutex> lock(imu_queue_mutex_);
      imu_cv_.wait_for(lock, std::chrono::milliseconds(20),
                       [this] { return !connected_ || !imu_queue_.empty(); });
      if (!connected_) break;
      if (!imu_queue_.empty()) {
        batch = std::move(imu_queue_.front());
        imu_queue_.pop_front();
      } else if (!imu_pending_.empty() &&
                 std::chrono::steady_clock::now() - last_pending > std::chrono::milliseconds(20)) {
        batch = std::move(imu_pending_);
        imu_pending_.clear();
      }
      last_pending = std::chrono::steady_clock::now();
    }
    if (batch.empty()) continue;
    std::uint64_t newest = 0;
    for (const auto& s : batch) newest = std::max(newest, s.hw_timestamp_ns);
    for (const auto& s : batch) {
      try {
        publish_imu(s, newest);
      } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "IMU sample skipped: %s", e.what());
      }
    }
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::publish_imu(const wwc::imu_sample& sample, std::uint64_t newest_hw) {
  const auto monotonic_stamp = imu_aligner_.align(sample.timestamp_ns, sample.hw_timestamp_ns, newest_hw);
  const auto stamp = monotonic_stamp + clock_offset_ns_;
  const auto sequence = imu_sequence_++;
  imu_stats_.observe(sequence, clock_now_ns(monotonic_clock));

  sensor_msgs::msg::Imu msg;
  msg.header.stamp = to_time(stamp);
  msg.header.frame_id = frames_.imu_optical();
  msg.orientation_covariance[0] = -1.0;  // orientation unavailable
  msg.linear_acceleration.x = sample.accel_mps2[0];
  msg.linear_acceleration.y = sample.accel_mps2[1];
  msg.linear_acceleration.z = sample.accel_mps2[2];
  msg.angular_velocity.x = sample.gyro_rads[0];
  msg.angular_velocity.y = sample.gyro_rads[1];
  msg.angular_velocity.z = sample.gyro_rads[2];
  if (imu_pub_ && unite_imu_method_ != 0) imu_pub_->publish(msg);

  auto gyro = msg;
  gyro.linear_acceleration = geometry_msgs::msg::Vector3();
  gyro.linear_acceleration_covariance[0] = -1.0;  // acceleration unavailable on the gyroscope topic
  gyro_pub_->publish(gyro);

  auto accel = msg;
  accel.angular_velocity = geometry_msgs::msg::Vector3();
  accel.angular_velocity_covariance[0] = -1.0;  // angular velocity unavailable on the accelerometer topic
  accel_pub_->publish(accel);

  publish_metadata("imu", sequence, stamp, &sample.hw_timestamp_ns);

  wwc::rigid_transform imu_pose;
  if (!imu_extrinsics_calibrated_ && !imu_pose_in_depth(calibration_, imu_pose)) {
    RCLCPP_WARN_ONCE(this->get_logger(),
                     "IMU transform is uncalibrated; the calibration has no IMU pose. Set "
                     "imu_extrinsics to [x, y, z, roll, pitch, yaw] to configure it.");
  }
}

}  // namespace windwiz_camera
