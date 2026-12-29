// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <type_traits>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "image_transport/image_transport.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/managed_entity.hpp"
#include "windwiz_camera_msgs/msg/imu_info.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/empty.hpp"
#include "stereo_msgs/msg/disparity_image.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "windwiz_cam/depth.hpp"
#include "windwiz_cam/windwiz_cam.hpp"
#include "windwiz_camera/calibration.hpp"
#include "windwiz_camera/messages.hpp"
#include "windwiz_camera/rectifier.hpp"
#include "windwiz_camera/timestamps.hpp"
#include "windwiz_camera_msgs/msg/extrinsics.hpp"
#include "windwiz_camera_msgs/msg/metadata.hpp"
#include "windwiz_camera_msgs/msg/rgbd.hpp"
#include "windwiz_camera_msgs/msg/timestamp_offsets.hpp"
#include "windwiz_camera_msgs/srv/device_info.hpp"

namespace windwiz_camera {

struct CopiedFrame {
  int width = 0;
  int height = 0;
  int stride = 0;
  std::uint64_t sequence = 0;
  std::uint64_t timestamp_ns = 0;
  std::vector<std::uint8_t> data;
};

struct StreamStats {
  std::atomic<std::uint64_t> count{0};
  std::atomic<std::uint64_t> gaps{0};
  std::atomic<std::uint64_t> last_sequence{0};
  std::atomic<bool> have_sequence{false};
  std::atomic<std::int64_t> last_arrival_ns{0};
  std::atomic<std::uint64_t> window_count{0};
  std::atomic<double> rate_hz{0.0};
  std::atomic<std::uint64_t> rejected_timestamps{0};

  void observe(std::uint64_t sequence, std::int64_t arrival_ns);
};

// The driver implementation is shared by the normal node and the lifecycle node.
template <typename BaseNode>
class CameraNodeImpl : public BaseNode {
 public:
  explicit CameraNodeImpl(const rclcpp::NodeOptions& options);
  ~CameraNodeImpl() override;

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state);
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state);
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state);
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state);
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state);

  static constexpr bool kLifecycle = std::is_same_v<BaseNode, rclcpp_lifecycle::LifecycleNode>;

 private:
  void initialize();
  void shutdown_runtime();
  void activate_lifecycle_publishers();
  void deactivate_lifecycle_publishers();
  template <typename MsgT>
  typename rclcpp::Publisher<MsgT>::SharedPtr make_publisher(
      const std::string& topic, const rclcpp::QoS& qos) {
    auto pub = this->template create_publisher<MsgT>(topic, qos);
    if constexpr (kLifecycle) {
      if (auto managed = std::dynamic_pointer_cast<rclcpp_lifecycle::ManagedEntityInterface>(pub)) {
        lifecycle_publishers_.push_back(managed);
      }
    }
    return pub;
  }

  image_transport::Publisher make_image_publisher(const std::string& topic, const rclcpp::QoS& qos,
                                                  bool depth);
  bool image_subscribers(const image_transport::Publisher& pub) const;
  std::int64_t corrected_stamp(std::int64_t stamp_ns, int camera) const;
  void publish_timestamp_offsets();
  bool lock_camera(const wwc::device_info& info);
  void unlock_camera();

  // Parameters
  void declare_parameters();
  rcl_interfaces::msg::SetParametersResult on_parameters(
      const std::vector<rclcpp::Parameter>& parameters);

  // Device lifecycle
  void lifecycle_loop();
  bool connect_device();
  void start_streams();
  void stop_streams();
  void disconnect_device();
  bool device_present() const;
  void set_state(const std::string& state, const std::string& detail = "");

  // Capture callbacks copy frames into bounded queues.
  void on_stereo(const wwc::video_frame& frame);
  void on_rgb(const wwc::video_frame& frame);
  void on_imu(const wwc::imu_sample& sample);

  // Workers
  void stereo_loop();
  void depth_loop();
  void derived_loop();
  void cloud_loop();
  bool depth_outputs_wanted() const;
  void rgb_loop();
  void imu_loop();

  // Publishers
  void create_publishers();
  void publish_stereo(const CopiedFrame& frame);
  void publish_rgb(const CopiedFrame& frame);
  void publish_imu(const wwc::imu_sample& sample, std::uint64_t newest_hw);
  void publish_depth_products(const wwc::depth_frame& depth, std::int64_t stamp_ns);
  void publish_derived_products(const wwc::depth_frame& depth, std::int64_t stamp_ns);
  void publish_point_cloud(const wwc::depth_frame& depth, std::int64_t stamp_ns);
  bool find_paired_rgb(std::int64_t stamp_ns, sensor_msgs::msg::Image& rgb);
  void publish_compatibility(const SplitStereo& rect, std::int64_t stamp_ns);
  void publish_compatibility_rgb(const sensor_msgs::msg::Image& rgb);
  void publish_metadata(const std::string& stream, std::uint64_t sequence, std::int64_t stamp_ns,
                        const std::uint64_t* hw = nullptr);
  void publish_calibration_outputs();
  void publish_diagnostics();

  void apply_stereo_controls(bool auto_exposure, int exposure, int gain, bool apply_exposure,
                             bool apply_gain);
  void apply_rgb_controls(bool auto_exposure, int exposure, int gain, bool apply_exposure,
                          bool apply_gain);
  bool parse_profile(const std::string& text, int& width, int& height, int& fps) const;
  void configure_depth();
  void start_playback();
  void playback_loop();

  std::int64_t stamp_from_capture(std::uint64_t timestamp_ns) const;
  bool subscribers(const rclcpp::PublisherBase::SharedPtr& pub) const;

  // Configuration
  std::string serial_no_;
  std::string usb_port_id_;
  std::string device_type_;
  bool initial_reset_ = false;
  std::atomic<bool> apply_timeshift_{false};
  int unite_imu_method_ = 1;
#ifdef _WIN32
  void* assignment_lock_ = nullptr;
#else
  int assignment_lock_fd_ = -1;
#endif
  std::string assignment_lock_path_;
  std::atomic<bool> lifecycle_active_{true};
  bool initialized_ = false;
  bool parameters_declared_ = false;
  std::string bound_serial_;
  std::string bound_port_;
  std::string profile_path_;
  std::string tf_prefix_;
  bool publish_tf_ = true;
  FrameNames frames_;

  std::atomic<bool> enable_left_{true};
  std::atomic<bool> enable_right_{true};
  std::atomic<bool> enable_color_{true};
  std::atomic<bool> enable_depth_{true};
  std::atomic<bool> enable_imu_{true};
  std::atomic<bool> align_depth_{false};
  std::atomic<bool> pointcloud_{false};
  std::string pointcloud_filter_ = "color";
  std::atomic<bool> enable_rgbd_{false};
  std::atomic<bool> publish_vslam_compat_{false};
  std::atomic<bool> publish_metadata_{true};
  double diagnostics_period_ = 0.0;
  std::string rosbag_filename_;
  double sync_tolerance_ms_ = 40.0;
  std::vector<double> imu_extrinsics_;
  bool imu_extrinsics_calibrated_ = false;

  int stereo_width_ = 640;
  int stereo_height_ = 400;
  int stereo_fps_ = 50;
  int rgb_width_ = 960;
  int rgb_height_ = 540;
  int rgb_fps_ = 25;
  int compat_rgb_width_ = 320;
  int compat_rgb_height_ = 240;

  std::string depth_preset_ = "default";
  int depth_downscale_ = 2;
  wwc::depth_config depth_config_;
  bool filter_threshold_ = false;
  bool filter_spatial_ = false;
  bool filter_temporal_ = false;
  bool filter_hole_filling_ = false;
  bool filter_wls_ = false;

  int stereo_exposure_ = -1;
  int stereo_gain_ = -1;
  bool stereo_auto_exposure_ = true;
  int rgb_exposure_ = -1;
  int rgb_gain_ = -1;
  bool rgb_auto_exposure_ = true;
  double wb_r_ = 1.54;
  double wb_g_ = 1.0;
  double wb_b_ = 1.68;
  bool auto_wb_ = true;
  bool auto_wb_pending_ = true;
  double auto_gain_r_ = 1.0;
  double auto_gain_b_ = 1.0;
  void apply_auto_white_balance(const CopiedFrame& frame);
  void apply_white_balance_adjustment(sensor_msgs::msg::Image& image) const;

  // Device
  std::unique_ptr<wwc::context> context_;
  std::optional<wwc::device> device_;
  wwc::device_info device_info_;
  std::optional<wwc::stereo_sensor> stereo_;
  std::optional<wwc::rgb_sensor> rgb_;
  std::optional<wwc::imu_sensor> imu_;
  wwc::calibration_view calibration_;
  std::atomic<bool> calibrated_{false};
  std::unique_ptr<wwc::depth_processor> depth_processor_;
  std::unique_ptr<StereoRectifier> rectifier_;
  std::mutex depth_queue_mutex_;
  std::condition_variable depth_cv_;
  std::optional<CopiedFrame> depth_pending_;
  std::thread depth_thread_;
  struct DerivedDepth {
    wwc::depth_frame depth;
    std::int64_t stamp_ns = 0;
  };
  std::mutex derived_queue_mutex_;
  std::condition_variable derived_cv_;
  std::optional<DerivedDepth> derived_pending_;
  std::thread derived_thread_;
  std::mutex cloud_queue_mutex_;
  std::condition_variable cloud_cv_;
  std::optional<DerivedDepth> cloud_pending_;
  std::thread cloud_thread_;
  std::mutex depth_mutex_;
  std::mutex rectifier_mutex_;
  // Serialize the connection worker with synchronous lifecycle deactivation.
  std::mutex transition_mutex_;
  mutable std::mutex device_mutex_;

  std::string state_ = "Disconnected";
  std::string state_detail_;
  std::string logged_state_;
  std::string logged_detail_;
  mutable std::mutex state_mutex_;
  std::atomic<bool> connected_{false};
  std::atomic<bool> restart_requested_{false};
  std::atomic<bool> stopping_{false};

  std::int64_t clock_offset_ns_ = 0;

  // Queues
  std::mutex stereo_queue_mutex_;
  std::condition_variable stereo_cv_;
  std::deque<CopiedFrame> stereo_queue_;
  std::mutex rgb_queue_mutex_;
  std::condition_variable rgb_cv_;
  std::deque<CopiedFrame> rgb_queue_;
  std::mutex imu_queue_mutex_;
  std::condition_variable imu_cv_;
  std::deque<std::vector<wwc::imu_sample>> imu_queue_;
  std::vector<wwc::imu_sample> imu_pending_;

  std::thread lifecycle_thread_;
  std::thread stereo_thread_;
  std::thread rgb_thread_;
  std::thread imu_thread_;
  std::thread playback_thread_;

  // Latest RGB for alignment and coloring
  std::mutex latest_rgb_mutex_;
  std::condition_variable rgb_history_cv_;
  std::deque<std::pair<std::int64_t, sensor_msgs::msg::Image>> rgb_history_;

  MonotonicGuard stereo_stamp_guard_;
  MonotonicGuard rgb_stamp_guard_;
  ImuClockAligner imu_aligner_;
  std::uint64_t imu_sequence_ = 0;

  StreamStats stereo_stats_;
  StreamStats stereo_capture_stats_;
  StreamStats rgb_capture_stats_;
  StreamStats rgb_stats_;
  StreamStats imu_stats_;
  StreamStats depth_stats_;
  std::uint64_t compat_index_ = 0;
  std::uint64_t compat_admitted_ = 0;

  // Publishers
  image_transport::Publisher left_raw_pub_, left_rect_pub_;
  image_transport::Publisher right_raw_pub_, right_rect_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_, left_raw_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_pub_, right_raw_info_pub_;
  image_transport::Publisher color_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub_;
  image_transport::Publisher depth_pub_, aligned_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_, aligned_info_pub_;
  rclcpp::Publisher<stereo_msgs::msg::DisparityImage>::SharedPtr disparity_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr gyro_pub_, accel_pub_;
  rclcpp::Publisher<windwiz_camera_msgs::msg::IMUInfo>::SharedPtr gyro_info_pub_, accel_info_pub_;
  rclcpp::Publisher<windwiz_camera_msgs::msg::TimestampOffsets>::SharedPtr offsets_pub_;
  std::vector<std::shared_ptr<rclcpp_lifecycle::ManagedEntityInterface>> lifecycle_publishers_;
  rclcpp::Publisher<windwiz_camera_msgs::msg::Extrinsics>::SharedPtr ext_depth_color_pub_;
  rclcpp::Publisher<windwiz_camera_msgs::msg::Extrinsics>::SharedPtr ext_depth_right_pub_;
  rclcpp::Publisher<windwiz_camera_msgs::msg::RGBD>::SharedPtr rgbd_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::map<std::string, rclcpp::Publisher<windwiz_camera_msgs::msg::Metadata>::SharedPtr> metadata_pubs_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr compat_stereo_image_[2];
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr compat_stereo_info_[2];
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr compat_preview_image_[2];
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr compat_preview_info_[2];
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr compat_obstacle_image_[2];
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr compat_obstacle_info_[2];
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr compat_rgb_pub_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Service<windwiz_camera_msgs::srv::DeviceInfo>::SharedPtr device_info_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr hw_reset_srv_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr calibration_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;

  sensor_msgs::msg::CameraInfo stereo_rect_info_[2];
  sensor_msgs::msg::CameraInfo stereo_raw_info_[2];
  sensor_msgs::msg::CameraInfo color_info_;
  bool color_info_valid_ = false;
};

using CameraNode = CameraNodeImpl<rclcpp::Node>;
using LifecycleCameraNode = CameraNodeImpl<rclcpp_lifecycle::LifecycleNode>;

}  // namespace windwiz_camera
