// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <chrono>
#include <map>

#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"

namespace windwiz_camera {

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::start_playback() {
  playback_thread_ = std::thread([this] { playback_loop(); });
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::playback_loop() {
  try {
    rosbag2_cpp::Reader reader;
    reader.open(rosbag_filename_);

    std::map<std::string, rclcpp::GenericPublisher::SharedPtr> publishers;
    for (const auto& topic : reader.get_all_topics_and_types()) {
      publishers[topic.name] = this->create_generic_publisher(topic.name, topic.type, rclcpp::QoS(10));
      RCLCPP_INFO(this->get_logger(), "Playback topic %s [%s]", topic.name.c_str(), topic.type.c_str());
    }

    // Allow subscribers to discover the playback publishers before messages are sent.
    for (int i = 0; i < 20 && !stopping_; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::optional<rcutils_time_point_value_t> first_bag_time;
    std::chrono::steady_clock::time_point start;
    while (!stopping_ && reader.has_next() && rclcpp::ok()) {
      auto message = reader.read_next();
      if (!first_bag_time) {
        first_bag_time = message->recv_timestamp;
        start = std::chrono::steady_clock::now();
      }
      const auto target = start + std::chrono::nanoseconds(message->recv_timestamp - *first_bag_time);
      std::this_thread::sleep_until(target);
      auto it = publishers.find(message->topic_name);
      if (it == publishers.end()) continue;
      rclcpp::SerializedMessage serialized(*message->serialized_data);
      it->second->publish(serialized);
    }
    RCLCPP_INFO(this->get_logger(), "Playback of %s finished", rosbag_filename_.c_str());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Playback failed: %s", e.what());
  }
}

}  // namespace windwiz_camera
