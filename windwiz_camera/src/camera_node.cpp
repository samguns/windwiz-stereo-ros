// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/camera_node.hpp"

#include <algorithm>
#include <regex>
#ifdef _WIN32
#include <windows.h>
#undef ERROR  // diagnostic_msgs::msg::DiagnosticStatus::ERROR
#else
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif
#include <chrono>
#include <sstream>

#include "rclcpp_components/register_node_macro.hpp"
#include "windwiz_camera/messages.hpp"

namespace windwiz_camera {
namespace {

constexpr std::size_t kQueueLimit = 4;

bool in_range(int value, int low, int high) { return value >= low && value <= high; }

}  // namespace

void StreamStats::observe(std::uint64_t sequence, std::int64_t arrival_ns) {
  if (have_sequence.load() && sequence > last_sequence.load() + 1) {
    gaps += sequence - last_sequence.load() - 1;
  }
  last_sequence = sequence;
  have_sequence = true;
  ++count;
  ++window_count;
  last_arrival_ns = arrival_ns;
}

template <typename BaseNode>
CameraNodeImpl<BaseNode>::CameraNodeImpl(const rclcpp::NodeOptions& options) : BaseNode("camera", options) {
  if constexpr (kLifecycle) {
    // Lifecycle operation starts unconfigured: the camera stays closed until activation.
    lifecycle_active_ = false;
    if constexpr (std::is_same_v<BaseNode, rclcpp_lifecycle::LifecycleNode>) {
      this->register_on_configure([this](const rclcpp_lifecycle::State& s) { return on_configure(s); });
      this->register_on_activate([this](const rclcpp_lifecycle::State& s) { return on_activate(s); });
      this->register_on_deactivate([this](const rclcpp_lifecycle::State& s) { return on_deactivate(s); });
      this->register_on_cleanup([this](const rclcpp_lifecycle::State& s) { return on_cleanup(s); });
      this->register_on_shutdown([this](const rclcpp_lifecycle::State& s) { return on_shutdown(s); });
    }
    return;
  }
  initialize();
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::initialize() {
  if (initialized_) return;
  initialized_ = true;
  stopping_ = false;
  // Parameters belong to the node and survive lifecycle cleanup.
  if (!parameters_declared_) {
    declare_parameters();
    parameters_declared_ = true;
  }
  clock_offset_ns_ = monotonic_to_system_offset_ns();

  if (!rosbag_filename_.empty()) {
    RCLCPP_INFO(this->get_logger(), "Playback mode: replaying %s", rosbag_filename_.c_str());
    start_playback();
    return;
  }

  create_publishers();

  device_info_srv_ = this->template create_service<windwiz_camera_msgs::srv::DeviceInfo>(
      std::string(this->get_name()) + "/device_info",
      [this](const std::shared_ptr<windwiz_camera_msgs::srv::DeviceInfo::Request>,
             std::shared_ptr<windwiz_camera_msgs::srv::DeviceInfo::Response> response) {
        std::lock_guard<std::mutex> lock(device_mutex_);
        response->device_name = device_info_.device_model;
        response->serial_number =
            device_info_.product_serial.empty() ? device_info_.serial : device_info_.product_serial;
        response->firmware_version = device_info_.firmware_version;
        response->physical_port = device_info_.port;
        std::ostringstream speed;
        if (device_info_.usb_speed_mbps >= 5000) {
          speed << "3.2";
        } else if (device_info_.usb_speed_mbps > 0) {
          speed << device_info_.usb_speed_mbps << " Mbps";
        } else {
          speed << "unknown";
        }
        response->usb_type_descriptor = speed.str();
        response->camera_count = device_info_.camera_count;
        response->imu_count = device_info_.imu_count;
      });

  hw_reset_srv_ = this->template create_service<std_srvs::srv::Empty>(
      std::string(this->get_name()) + "/hw_reset", [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
                         std::shared_ptr<std_srvs::srv::Empty::Response>) {
        RCLCPP_WARN(this->get_logger(),
                    "hw_reset requested: libwindwiz-cam has no hardware reset command, so the "
                    "driver restarts the enabled streams");
        restart_requested_ = true;
      });

  if (!parameter_callback_) {
    parameter_callback_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) { return on_parameters(parameters); });
  }

  if (diagnostics_period_ > 0.0) {
    diagnostics_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(diagnostics_period_), [this] { publish_diagnostics(); });
  }
  calibration_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this] {
    std::lock_guard<std::mutex> lock(device_mutex_);
    if (connected_) publish_calibration_outputs();
  });

  lifecycle_thread_ = std::thread([this] { lifecycle_loop(); });
}

template <typename BaseNode>
CameraNodeImpl<BaseNode>::~CameraNodeImpl() {
  shutdown_runtime();
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::shutdown_runtime() {
  stopping_ = true;
  if (lifecycle_thread_.joinable()) lifecycle_thread_.join();
  if (playback_thread_.joinable()) playback_thread_.join();
  stop_streams();
  disconnect_device();
  diagnostics_timer_.reset();
  calibration_timer_.reset();
  device_info_srv_.reset();
  hw_reset_srv_.reset();
  lifecycle_publishers_.clear();
  restart_requested_ = false;
  initialized_ = false;
}

template <typename BaseNode>
typename CameraNodeImpl<BaseNode>::CallbackReturn CameraNodeImpl<BaseNode>::on_configure(
    const rclcpp_lifecycle::State&) {
  initialize();
  return CallbackReturn::SUCCESS;
}

template <typename BaseNode>
typename CameraNodeImpl<BaseNode>::CallbackReturn CameraNodeImpl<BaseNode>::on_activate(
    const rclcpp_lifecycle::State&) {
  activate_lifecycle_publishers();
  lifecycle_active_ = true;
  return CallbackReturn::SUCCESS;
}

template <typename BaseNode>
typename CameraNodeImpl<BaseNode>::CallbackReturn CameraNodeImpl<BaseNode>::on_deactivate(
    const rclcpp_lifecycle::State&) {
  lifecycle_active_ = false;
  std::lock_guard<std::mutex> transition(transition_mutex_);
  stop_streams();
  disconnect_device();
  deactivate_lifecycle_publishers();
  set_state("Inactive", "lifecycle node deactivated; camera released");
  return CallbackReturn::SUCCESS;
}

template <typename BaseNode>
typename CameraNodeImpl<BaseNode>::CallbackReturn CameraNodeImpl<BaseNode>::on_cleanup(
    const rclcpp_lifecycle::State&) {
  lifecycle_active_ = false;
  shutdown_runtime();
  return CallbackReturn::SUCCESS;
}

template <typename BaseNode>
typename CameraNodeImpl<BaseNode>::CallbackReturn CameraNodeImpl<BaseNode>::on_shutdown(
    const rclcpp_lifecycle::State&) {
  lifecycle_active_ = false;
  shutdown_runtime();
  return CallbackReturn::SUCCESS;
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::activate_lifecycle_publishers() {
  for (auto& pub : lifecycle_publishers_) {
    if (pub) pub->on_activate();
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::deactivate_lifecycle_publishers() {
  for (auto& pub : lifecycle_publishers_) {
    if (pub) pub->on_deactivate();
  }
}


template <typename BaseNode>
void CameraNodeImpl<BaseNode>::declare_parameters() {
  serial_no_ = this->template declare_parameter<std::string>("serial_no", "");
  // RealSense accepts a leading underscore so ROS 2 keeps a numeric serial as a string.
  if (serial_no_.size() > 1 && serial_no_.front() == '_' &&
      serial_no_.find_first_not_of("0123456789", 1) == std::string::npos) {
    serial_no_.erase(0, 1);
  }
  usb_port_id_ = this->template declare_parameter<std::string>("usb_port_id", "");
  device_type_ = this->template declare_parameter<std::string>("device_type", "");
  initial_reset_ = this->template declare_parameter<bool>("initial_reset", false);
  if (initial_reset_) {
    RCLCPP_WARN(this->get_logger(),
                "initial_reset requested: hardware reset is unavailable because libwindwiz-cam has no "
                "hardware reset command. Startup continues without resetting the camera.");
  }
  apply_timeshift_ = this->template declare_parameter<bool>("apply_timeshift_cam_imu", false);
  unite_imu_method_ = static_cast<int>(this->template declare_parameter<int>("unite_imu_method", 1));
  if (unite_imu_method_ < 0 || unite_imu_method_ > 2) {
    RCLCPP_ERROR(this->get_logger(),
                 "unite_imu_method %d is unsupported; supported values are 0 (no combined imu topic), "
                 "1 (copy), and 2 (linear interpolation). Using 1.",
                 unite_imu_method_);
    unite_imu_method_ = 1;
  }
  profile_path_ = this->template declare_parameter<std::string>("profile", "");
  this->template declare_parameter<std::string>("camera_namespace", "camera");
  this->template declare_parameter<std::string>("camera_name", "camera");
  tf_prefix_ = this->template declare_parameter<std::string>("tf_prefix", "");
  publish_tf_ = this->template declare_parameter<bool>("publish_tf", true);
  frames_.prefix = tf_prefix_ + this->get_parameter("camera_name").as_string() + "_";

  enable_left_ = this->template declare_parameter<bool>("enable_left", true);
  enable_right_ = this->template declare_parameter<bool>("enable_right", true);
  enable_color_ = this->template declare_parameter<bool>("enable_color", true);
  enable_depth_ = this->template declare_parameter<bool>("enable_depth", true);
  enable_imu_ = this->template declare_parameter<bool>("enable_imu", true);
  align_depth_ = this->template declare_parameter<bool>("align_depth.enable", false);
  pointcloud_ = this->template declare_parameter<bool>("pointcloud.enable", false);
  pointcloud_filter_ = this->template declare_parameter<std::string>("pointcloud.stream_filter", "color");
  enable_rgbd_ = this->template declare_parameter<bool>("enable_rgbd", false);
  publish_vslam_compat_ = this->template declare_parameter<bool>("publish_vslam_compat", false);
  publish_metadata_ = this->template declare_parameter<bool>("publish_metadata", true);
  diagnostics_period_ = this->template declare_parameter<double>("diagnostics_period", 1.0);
  rosbag_filename_ = this->template declare_parameter<std::string>("rosbag_filename", "");
  sync_tolerance_ms_ = this->template declare_parameter<double>("sync_tolerance_ms", 40.0);
  imu_extrinsics_ = this->template declare_parameter<std::vector<double>>("imu_extrinsics", std::vector<double>{});
  imu_extrinsics_calibrated_ = imu_extrinsics_.size() == 6;

  auto stereo_profile = this->template declare_parameter<std::string>("depth_module.left_profile", "640x400x50");
  this->template declare_parameter<std::string>("depth_module.right_profile", stereo_profile);
  this->template declare_parameter<std::string>("depth_module.depth_profile", stereo_profile);
  auto rgb_profile = this->template declare_parameter<std::string>("rgb_camera.color_profile", "960x540x25");
  parse_profile(stereo_profile, stereo_width_, stereo_height_, stereo_fps_);
  parse_profile(rgb_profile, rgb_width_, rgb_height_, rgb_fps_);
  compat_rgb_width_ = this->template declare_parameter<int>("compat_rgb_width", 320);
  compat_rgb_height_ = this->template declare_parameter<int>("compat_rgb_height", 240);

  depth_preset_ = this->template declare_parameter<std::string>("depth_module.preset", "default");
  depth_downscale_ = this->template declare_parameter<int>("depth_module.downscale", 2);
  filter_wls_ = this->template declare_parameter<bool>("depth_module.wls_filter.enable", false);
  filter_threshold_ = this->template declare_parameter<bool>("depth_module.threshold_filter.enable", false);
  filter_spatial_ = this->template declare_parameter<bool>("depth_module.spatial_filter.enable", false);
  filter_temporal_ = this->template declare_parameter<bool>("depth_module.temporal_filter.enable", false);
  filter_hole_filling_ = this->template declare_parameter<bool>("depth_module.hole_filling_filter.enable", false);
  this->template declare_parameter<std::string>("depth_module.preset_file", "");

  stereo_auto_exposure_ = this->template declare_parameter<bool>("depth_module.enable_auto_exposure", true);
  stereo_exposure_ = this->template declare_parameter<int>("depth_module.exposure", -1);
  stereo_gain_ = this->template declare_parameter<int>("depth_module.gain", -1);
  rgb_auto_exposure_ = this->template declare_parameter<bool>("rgb_camera.enable_auto_exposure", true);
  rgb_exposure_ = this->template declare_parameter<int>("rgb_camera.exposure", -1);
  rgb_gain_ = this->template declare_parameter<int>("rgb_camera.gain", -1);
  wb_r_ = this->template declare_parameter<double>("rgb_camera.white_balance_r", 1.54);
  wb_g_ = this->template declare_parameter<double>("rgb_camera.white_balance_g", 1.0);
  wb_b_ = this->template declare_parameter<double>("rgb_camera.white_balance_b", 1.68);
  auto_wb_ = this->template declare_parameter<bool>("rgb_camera.enable_auto_white_balance", true);
  auto_wb_pending_ = auto_wb_;
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::parse_profile(const std::string& text, int& width, int& height, int& fps) const {
  int w = 0, h = 0, f = 0;
  char x1 = 0, x2 = 0;
  std::istringstream in(text);
  if (!(in >> w >> x1 >> h >> x2 >> f) || (x1 != 'x' && x1 != 'X') || (x2 != 'x' && x2 != 'X') ||
      w <= 0 || h <= 0 || f <= 0) {
    return false;
  }
  width = w;
  height = h;
  fps = f;
  return true;
}

template <typename BaseNode>
rcl_interfaces::msg::SetParametersResult CameraNodeImpl<BaseNode>::on_parameters(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  bool stereo_exposure_changed = false;
  bool stereo_gain_changed = false;
  bool stereo_auto_changed = false;
  bool rgb_exposure_changed = false;
  bool rgb_gain_changed = false;
  bool rgb_auto_changed = false;
  bool restart = false;
  bool depth_changed = false;

  int next_stereo_exposure = stereo_exposure_;
  int next_stereo_gain = stereo_gain_;
  bool next_stereo_auto = stereo_auto_exposure_;
  int next_rgb_exposure = rgb_exposure_;
  int next_rgb_gain = rgb_gain_;
  bool next_rgb_auto = rgb_auto_exposure_;

  for (const auto& p : parameters) {
    const auto& name = p.get_name();
    auto reject = [&](const std::string& why) {
      result.successful = false;
      result.reason = name + ": " + why;
    };
    if (name == "depth_module.exposure") {
      const int v = static_cast<int>(p.as_int());
      if (v != -1 && !in_range(v, 1, 507)) {
        reject("stereo exposure must be between 1 and 507");
        return result;
      }
      next_stereo_exposure = v;
      stereo_exposure_changed = v != -1;
      if (v != -1) next_stereo_auto = false;
    } else if (name == "depth_module.gain") {
      const int v = static_cast<int>(p.as_int());
      if (v != -1 && !in_range(v, 1, 15)) {
        reject("stereo gain must be between 1 and 15");
        return result;
      }
      next_stereo_gain = v;
      stereo_gain_changed = v != -1;
      if (v != -1) next_stereo_auto = false;
    } else if (name == "rgb_camera.exposure") {
      const int v = static_cast<int>(p.as_int());
      if (v != -1 && !in_range(v, 8, 2146)) {
        reject("RGB exposure must be between 8 and 2146");
        return result;
      }
      next_rgb_exposure = v;
      rgb_exposure_changed = v != -1;
      if (v != -1) next_rgb_auto = false;
    } else if (name == "rgb_camera.gain") {
      const int v = static_cast<int>(p.as_int());
      if (v != -1 && !in_range(v, 1, 72)) {
        reject("RGB gain must be between 1 and 72");
        return result;
      }
      next_rgb_gain = v;
      rgb_gain_changed = v != -1;
      if (v != -1) next_rgb_auto = false;
    } else if (name == "depth_module.enable_auto_exposure") {
      next_stereo_auto = p.as_bool();
      stereo_auto_changed = true;
    } else if (name == "rgb_camera.enable_auto_exposure") {
      next_rgb_auto = p.as_bool();
      rgb_auto_changed = true;
    } else if (name == "enable_left") {
      enable_left_ = p.as_bool();
    } else if (name == "enable_right") {
      enable_right_ = p.as_bool();
    } else if (name == "enable_color" || name == "enable_depth" || name == "enable_imu") {
      if (name == "enable_color") enable_color_ = p.as_bool();
      if (name == "enable_depth") enable_depth_ = p.as_bool();
      if (name == "enable_imu") enable_imu_ = p.as_bool();
      restart = true;
    } else if (name == "align_depth.enable") {
      align_depth_ = p.as_bool();
    } else if (name == "pointcloud.enable") {
      pointcloud_ = p.as_bool();
    } else if (name == "pointcloud.stream_filter") {
      const auto v = p.as_string();
      if (v != "left" && v != "color" && v != "none") {
        reject("point cloud texture must be left, color, or none");
        return result;
      }
      pointcloud_filter_ = v;
    } else if (name == "enable_rgbd") {
      enable_rgbd_ = p.as_bool();
    } else if (name == "publish_vslam_compat") {
      publish_vslam_compat_ = p.as_bool();
    } else if (name == "publish_metadata") {
      publish_metadata_ = p.as_bool();
    } else if (name == "depth_module.left_profile" || name == "depth_module.right_profile" ||
               name == "depth_module.depth_profile") {
      int w, h, f;
      if (!parse_profile(p.as_string(), w, h, f)) {
        reject("profile must have the form WIDTHxHEIGHTxFPS");
        return result;
      }
      if (w != 640 || h != 400) {
        reject("the WindWiz stereo stream supports 640x400 per eye");
        return result;
      }
      stereo_width_ = w;
      stereo_height_ = h;
      stereo_fps_ = f;
      restart = true;
    } else if (name == "rgb_camera.color_profile") {
      int w, h, f;
      if (!parse_profile(p.as_string(), w, h, f)) {
        reject("profile must have the form WIDTHxHEIGHTxFPS");
        return result;
      }
      if (!((w == 960 && h == 540) || (w == 1920 && h == 1080))) {
        reject("the RGB camera supports 960x540 or 1920x1080");
        return result;
      }
      rgb_width_ = w;
      rgb_height_ = h;
      rgb_fps_ = f;
      color_info_valid_ = false;
      restart = true;
    } else if (name == "depth_module.preset") {
      const auto v = p.as_string();
      if (v != "default" && v != "high_accuracy" && v != "high_density" && v != "fast") {
        reject("preset must be default, high_accuracy, high_density, or fast");
        return result;
      }
      depth_preset_ = v;
      depth_changed = true;
    } else if (name == "depth_module.downscale") {
      const int v = static_cast<int>(p.as_int());
      if (v != 1 && v != 2) {
        reject("downscale must be 1 or 2");
        return result;
      }
      depth_downscale_ = v;
      depth_changed = true;
    } else if (name == "depth_module.wls_filter.enable") {
      filter_wls_ = p.as_bool();
      depth_changed = true;
    } else if (name == "depth_module.threshold_filter.enable") {
      filter_threshold_ = p.as_bool();
      depth_changed = true;
    } else if (name == "depth_module.spatial_filter.enable") {
      filter_spatial_ = p.as_bool();
      depth_changed = true;
    } else if (name == "depth_module.temporal_filter.enable") {
      filter_temporal_ = p.as_bool();
      depth_changed = true;
    } else if (name == "depth_module.hole_filling_filter.enable") {
      filter_hole_filling_ = p.as_bool();
      depth_changed = true;
    }
  }

  try {
    if (stereo_exposure_changed || stereo_gain_changed || stereo_auto_changed) {
      apply_stereo_controls(next_stereo_auto, next_stereo_exposure, next_stereo_gain,
                            stereo_exposure_changed || (stereo_auto_changed && !next_stereo_auto),
                            stereo_gain_changed);
    }
    if (rgb_exposure_changed || rgb_gain_changed || rgb_auto_changed) {
      apply_rgb_controls(next_rgb_auto, next_rgb_exposure, next_rgb_gain,
                         rgb_exposure_changed || (rgb_auto_changed && !next_rgb_auto),
                         rgb_gain_changed);
    }
  } catch (const std::exception& e) {
    result.successful = false;
    result.reason = std::string("camera rejected the control: ") + e.what();
    return result;
  }

  stereo_exposure_ = next_stereo_exposure;
  stereo_gain_ = next_stereo_gain;
  stereo_auto_exposure_ = next_stereo_auto;
  rgb_exposure_ = next_rgb_exposure;
  rgb_gain_ = next_rgb_gain;
  rgb_auto_exposure_ = next_rgb_auto;

  if (depth_changed) {
    std::lock_guard<std::mutex> lock(device_mutex_);
    if (connected_) configure_depth();
  }
  if (restart) restart_requested_ = true;
  return result;
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::apply_stereo_controls(bool auto_exposure, int exposure, int gain, bool apply_exposure,
                                       bool apply_gain) {
  std::lock_guard<std::mutex> lock(device_mutex_);
  if (!stereo_) return;
  if (auto_exposure) {
    try {
      stereo_->set_auto_exposure(true);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("automatic exposure is not supported by the stereo cameras: ") + e.what());
    }
    return;
  }
  stereo_->set_auto_exposure(false);
  if (apply_exposure && exposure > 0) stereo_->set_exposure(exposure);
  if (apply_gain && gain > 0) stereo_->set_gain(gain);
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::apply_rgb_controls(bool auto_exposure, int exposure, int gain, bool apply_exposure,
                                    bool apply_gain) {
  std::lock_guard<std::mutex> lock(device_mutex_);
  if (!rgb_) return;
  if (auto_exposure) {
    try {
      rgb_->set_auto_exposure(true);
    } catch (const std::exception& e) {
      throw std::runtime_error(std::string("automatic exposure is not supported by the RGB camera: ") + e.what());
    }
    return;
  }
  rgb_->set_auto_exposure(false);
  if (apply_exposure && exposure > 0) rgb_->set_exposure(exposure);
  if (apply_gain && gain > 0) rgb_->set_gain(gain);
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::set_state(const std::string& state, const std::string& detail) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (state != "Discovering" && (logged_state_ != state || logged_detail_ != detail)) {
    logged_state_ = state;
    logged_detail_ = detail;
    if (state == "Error" || state == "Disconnected") {
      RCLCPP_WARN(this->get_logger(), "Driver state: %s%s%s", state.c_str(), detail.empty() ? "" : ": ",
                  detail.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Driver state: %s%s%s", state.c_str(), detail.empty() ? "" : ": ",
                  detail.c_str());
    }
  }
  state_ = state;
  state_detail_ = detail;
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::device_present() const {
  try {
    wwc::context ctx;
    for (const auto& info : ctx.query_devices()) {
      std::lock_guard<std::mutex> lock(device_mutex_);
      if ((!info.stereo_node.empty() && info.stereo_node == device_info_.stereo_node) ||
          (!device_info_.product_serial.empty() && info.product_serial == device_info_.product_serial)) {
        return true;
      }
    }
  } catch (const std::exception&) {
  }
  return false;
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::connect_device() {
  set_state("Discovering");
  try {
    if (!context_) context_ = std::make_unique<wwc::context>();
    std::optional<std::regex> type_pattern;
    if (!device_type_.empty()) {
      try {
        type_pattern.emplace(device_type_);
      } catch (const std::regex_error& e) {
        set_state("Error", "device_type is not a valid regular expression: " + std::string(e.what()));
        return false;
      }
    }
    auto devices = context_->query_devices();
    // Match RealSense: with no serial_no, attach to the first device in the list.
    // After a camera has been connected, reconnect only to that camera.
    const std::string wanted_serial = !serial_no_.empty() ? serial_no_ : bound_serial_;
    std::vector<wwc::device_info> matches;
    for (const auto& info : devices) {
      const bool serial_match =
          wanted_serial.empty() || info.product_serial == wanted_serial || info.serial == wanted_serial;
      const std::string wanted_port = !usb_port_id_.empty() ? usb_port_id_ : bound_port_;
      const bool port_match = wanted_port.empty() || info.usb_port_id == wanted_port;
      const bool type_match = !type_pattern ||
          std::regex_search(info.device_model, *type_pattern) ||
          std::regex_search("WindWiz Stereo Camera", *type_pattern);
      if (serial_match && port_match && type_match) matches.push_back(info);
    }
    if (matches.empty()) {
      std::string detail = "no compatible WindWiz camera found";
      if (!wanted_serial.empty()) detail = "no WindWiz camera matches serial " + wanted_serial;
      if (!usb_port_id_.empty()) detail += ", USB port " + usb_port_id_;
      if (!device_type_.empty()) detail += ", device_type " + device_type_;
      set_state("Disconnected", detail);
      return false;
    }
    if (!wanted_serial.empty()) {
      std::vector<wwc::device_info> factory_matches;
      for (const auto& info : matches) {
        if (info.product_serial == wanted_serial) factory_matches.push_back(info);
      }
      if (!factory_matches.empty()) {
        matches = std::move(factory_matches);
      } else if (matches.size() > 1) {
        set_state("Error", "more than one WindWiz camera has USB serial " + wanted_serial +
                               "; set serial_no to a factory serial or set usb_port_id");
        return false;
      }
    }

    if (!lock_camera(matches.front())) {
      set_state("Error", "the selected WindWiz camera is assigned to another WindWiz driver node; "
                         "assign a distinct serial_no or usb_port_id to each node");
      return false;
    }
    auto dev = context_->open(matches.front());
    if (!profile_path_.empty()) dev.load_profile(profile_path_);
    if (!dev.has_calibration()) {
      set_state("Error",
                "calibration could not be read from the camera ROM; set the profile parameter to use a profile file");
      return false;
    }
    if (dev.calibration().eyes.size() < 2) {
      set_state("Error", "calibration does not contain both stereo eyes");
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(device_mutex_);
      device_info_ = dev.info();
      calibration_ = dev.calibration();
      calibrated_ = true;
      device_ = std::move(dev);
    }
    configure_depth();
    publish_calibration_outputs();
    RCLCPP_INFO(this->get_logger(), "Connected to %s, serial %s, firmware %s",
                device_info_.device_model.c_str(), device_info_.product_serial.c_str(),
                device_info_.firmware_version.c_str());
    RCLCPP_INFO(this->get_logger(), "Calibration source: %s",
                calibration_.source == "rom" ? "camera ROM"
                                             : (profile_path_.empty() ? "unknown" : profile_path_.c_str()));
    if (enable_color_ && !device_info_.rgb_node.empty() && !rgb_calibration_valid(calibration_)) {
      RCLCPP_WARN(this->get_logger(),
                  "The calibration has no RGB camera (cam2) calibration; RGB images are published "
                  "without calibrated camera information");
    }
    return true;
  } catch (const wwc::exception& e) {
    std::string detail = e.what();
    if (e.code() == wwc::error::busy) {
      detail = "camera video node is busy; another process such as windwiz-cam-viewer or "
               "stereo_owner may own it (" + detail + ")";
    } else if (e.code() == wwc::error::usb_too_slow) {
      detail = "USB connection is slower than USB 3 (" + detail + ")";
    } else if (e.code() == wwc::error::profile_mismatch) {
      detail = "calibration profile does not match the connected camera (" + detail + ")";
    }
    set_state("Error", detail);
    return false;
  } catch (const std::exception& e) {
    set_state("Error", e.what());
    return false;
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::start_streams() {
  std::lock_guard<std::mutex> lock(device_mutex_);
  if (!device_) return;
  try {
    if (enable_left_ || enable_right_ || enable_depth_ || publish_vslam_compat_) {
      stereo_ = device_->stereo();
      wwc::stream_config cfg;
      cfg.eye_width = stereo_width_;
      cfg.eye_height = stereo_height_;
      cfg.fps = stereo_fps_;
      stereo_->configure(cfg);
      stereo_->start([this](const wwc::video_frame& frame) { on_stereo(frame); });
      if (!stereo_auto_exposure_) {
        stereo_->set_auto_exposure(false);
        if (stereo_exposure_ > 0) stereo_->set_exposure(stereo_exposure_);
        if (stereo_gain_ > 0) stereo_->set_gain(stereo_gain_);
      }
    }
    if (enable_color_ && !device_info_.rgb_node.empty()) {
      rgb_ = device_->rgb();
      wwc::rgb_config cfg;
      cfg.width = rgb_width_;
      cfg.height = rgb_height_;
      cfg.fps = rgb_fps_;
      cfg.format = wwc::pixel_format::rgb24;
      // Same starting white balance as windwiz-cam-viewer. The library default of 1.0
      // leaves the RGB camera (cam2) image with a strong green cast.
      cfg.wb_r = static_cast<float>(wb_r_);
      cfg.wb_g = static_cast<float>(wb_g_);
      cfg.wb_b = static_cast<float>(wb_b_);
      rgb_->configure(cfg);
      rgb_->start([this](const wwc::video_frame& frame) { on_rgb(frame); });
      if (!rgb_auto_exposure_) {
        rgb_->set_auto_exposure(false);
        if (rgb_exposure_ > 0) rgb_->set_exposure(rgb_exposure_);
        if (rgb_gain_ > 0) rgb_->set_gain(rgb_gain_);
      }
    } else if (enable_color_) {
      RCLCPP_WARN(this->get_logger(), "The connected camera has no RGB camera (cam2) stream");
    }
    if (enable_imu_ && !device_info_.imu_node.empty()) {
      imu_ = device_->imu();
      imu_->configure(wwc::imu_config{});
      imu_->start([this](const wwc::imu_sample& sample) { on_imu(sample); });
    }
    // Frame workers belong to one calibration and one set of sensor queues.
    connected_ = true;
    try {
      stereo_thread_ = std::thread([this] { stereo_loop(); });
      depth_thread_ = std::thread([this] { depth_loop(); });
      derived_thread_ = std::thread([this] { derived_loop(); });
      cloud_thread_ = std::thread([this] { cloud_loop(); });
      rgb_thread_ = std::thread([this] { rgb_loop(); });
      imu_thread_ = std::thread([this] { imu_loop(); });
    } catch (...) {
      connected_ = false;
      throw;
    }
    // Bind reconnects only after startup succeeds. A bad profile or a busy
    // camera must not pin automatic selection to a failed attempt.
    if (bound_serial_.empty()) {
      bound_serial_ = device_info_.product_serial;
      if (bound_serial_.empty() && usb_port_id_.empty()) bound_port_ = device_info_.usb_port_id;
    }
    set_state("Streaming");
  } catch (const wwc::exception& e) {
    std::string detail = e.what();
    if (e.code() == wwc::error::busy) {
      detail = "camera video node is busy; another process such as windwiz-cam-viewer or "
               "stereo_owner may own it (" + detail + ")";
    }
    set_state("Error", detail);
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::stop_streams() {
  connected_ = false;
  stereo_cv_.notify_all();
  rgb_cv_.notify_all();
  imu_cv_.notify_all();
  depth_cv_.notify_all();
  derived_cv_.notify_all();
  cloud_cv_.notify_all();
  rgb_history_cv_.notify_all();
  if (stereo_thread_.joinable()) stereo_thread_.join();
  if (depth_thread_.joinable()) depth_thread_.join();
  if (derived_thread_.joinable()) derived_thread_.join();
  if (cloud_thread_.joinable()) cloud_thread_.join();
  if (rgb_thread_.joinable()) rgb_thread_.join();
  if (imu_thread_.joinable()) imu_thread_.join();
  std::lock_guard<std::mutex> lock(device_mutex_);
  auto stop = [this](auto& sensor, const char* name) {
    if (!sensor) return;
    try {
      sensor->stop();
    } catch (const std::exception& e) {
      RCLCPP_WARN(this->get_logger(), "Stopping %s failed: %s", name, e.what());
    }
    sensor.reset();
  };
  stop(stereo_, "stereo");
  stop(rgb_, "RGB");
  stop(imu_, "IMU");
  // All producers and consumers are joined. Do not carry frames, pairing
  // history, or timestamp state across a reconnect.
  stereo_queue_.clear();
  rgb_queue_.clear();
  imu_queue_.clear();
  imu_pending_.clear();
  depth_pending_.reset();
  derived_pending_.reset();
  cloud_pending_.reset();
  rgb_history_.clear();
  stereo_stamp_guard_ = {};
  rgb_stamp_guard_ = {};
  imu_aligner_ = {};
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::disconnect_device() {
  std::lock_guard<std::mutex> lock(device_mutex_);
  device_.reset();
  calibrated_ = false;
  {
    std::scoped_lock processors(depth_mutex_, rectifier_mutex_);
    depth_processor_.reset();
    rectifier_.reset();
  }
  unlock_camera();
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::lock_camera(const wwc::device_info& info) {
  std::string key = info.usb_port_id;
  if (key.empty()) key = info.stereo_node.empty() ? info.product_serial : info.stereo_node;
  for (auto& c : key) {
    if (c == '/') c = '_';
  }
#ifdef _WIN32
  std::replace(key.begin(), key.end(), '\\', '_');
  const auto path = "Global\\windwiz_camera_" + key;
  if (assignment_lock_ && assignment_lock_path_ == path) return true;
  unlock_camera();
  // Object lifetime tracks the handle, even when another executor thread stops the node.
  HANDLE handle = CreateEventA(nullptr, TRUE, FALSE, path.c_str());
  if (!handle) return false;
  if (GetLastError() == ERROR_ALREADY_EXISTS) {
    CloseHandle(handle);
    return false;
  }
  assignment_lock_ = handle;
#else
  const std::string path = "/tmp/windwiz_camera_" + key + ".lock";
  if (assignment_lock_fd_ >= 0 && assignment_lock_path_ == path) return true;
  unlock_camera();
  const int fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0666);
  if (fd < 0) return true;  // Locking is advisory; V4L2 still reports a busy camera.
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd);
    return false;
  }
  assignment_lock_fd_ = fd;
#endif
  assignment_lock_path_ = path;
  return true;
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::unlock_camera() {
#ifdef _WIN32
  if (assignment_lock_) CloseHandle(assignment_lock_);
  assignment_lock_ = nullptr;
#else
  if (assignment_lock_fd_ >= 0) {
    ::flock(assignment_lock_fd_, LOCK_UN);
    ::close(assignment_lock_fd_);
    assignment_lock_fd_ = -1;
  }
#endif
  assignment_lock_path_.clear();
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::lifecycle_loop() {
  using namespace std::chrono_literals;
  auto last_check = std::chrono::steady_clock::now();
  std::uint64_t last_frames = 0;
  auto frame_count = [this] {
    return stereo_capture_stats_.count + rgb_capture_stats_.count + imu_stats_.count;
  };
  while (!stopping_) {
    std::unique_lock<std::mutex> transition(transition_mutex_);
    if (kLifecycle && !lifecycle_active_) {
      transition.unlock();
      std::this_thread::sleep_for(100ms);
      continue;
    }
    if (!connected_) {
      if (connect_device()) {
        try {
          start_streams();
        } catch (const std::exception& e) {
          set_state("Error", e.what());
        }
      }
      if (!connected_) {
        // This also releases the assignment lock on open/profile/ROM failures.
        stop_streams();
        disconnect_device();
        transition.unlock();
        for (int i = 0; i < 10 && !stopping_ && lifecycle_active_; ++i)
          std::this_thread::sleep_for(100ms);
        continue;
      }
      last_check = std::chrono::steady_clock::now();
      last_frames = frame_count();
    }

    if (restart_requested_.exchange(false)) {
      RCLCPP_INFO(this->get_logger(), "Restarting camera streams");
      stop_streams();
      disconnect_device();
      continue;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now - last_check >= 2500ms) {
      const auto frames = frame_count();
      // Enumerating a live Windows source can fail if the driver is exclusive.
      // Probe only on inactivity and use the result once per check.
      if (frames == last_frames) {
        const bool present = device_present();
        if (!present || stereo_ || rgb_ || imu_) {
          if (!present)
            set_state("Disconnected", "camera disconnected, waiting for it to return");
          else
            RCLCPP_WARN(this->get_logger(), "No frames received for 2.5 s, restarting streams");
          stop_streams();
          disconnect_device();
        }
      }
      last_frames = frames;
      last_check = now;
    }
    transition.unlock();
    std::this_thread::sleep_for(200ms);
  }
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::on_stereo(const wwc::video_frame& frame) {
  if (!frame.data || frame.bytes == 0) return;
  stereo_capture_stats_.observe(frame.sequence, clock_now_ns(monotonic_clock));
  CopiedFrame copy;
  copy.width = frame.width;
  copy.height = frame.height;
  copy.stride = frame.stride;
  copy.sequence = frame.sequence;
  copy.timestamp_ns = frame.timestamp_ns;
  copy.data.assign(frame.data, frame.data + frame.bytes);
  {
    std::lock_guard<std::mutex> lock(stereo_queue_mutex_);
    if (stereo_queue_.size() >= kQueueLimit) stereo_queue_.pop_front();
    stereo_queue_.push_back(std::move(copy));
  }
  stereo_cv_.notify_one();
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::on_rgb(const wwc::video_frame& frame) {
  if (!frame.data || frame.bytes == 0) return;
  rgb_capture_stats_.observe(frame.sequence, clock_now_ns(monotonic_clock));
  CopiedFrame copy;
  copy.width = frame.width;
  copy.height = frame.height;
  copy.stride = frame.stride;
  copy.sequence = frame.sequence;
  copy.timestamp_ns = frame.timestamp_ns;
  copy.data.assign(frame.data, frame.data + frame.bytes);
  {
    std::lock_guard<std::mutex> lock(rgb_queue_mutex_);
    if (rgb_queue_.size() >= kQueueLimit) rgb_queue_.pop_front();
    rgb_queue_.push_back(std::move(copy));
  }
  rgb_cv_.notify_one();
}

template <typename BaseNode>
void CameraNodeImpl<BaseNode>::on_imu(const wwc::imu_sample& sample) {
  // Samples from one buffer share the host timestamp and arrive consecutively.
  std::lock_guard<std::mutex> lock(imu_queue_mutex_);
  if (!imu_pending_.empty() && imu_pending_.back().timestamp_ns != sample.timestamp_ns) {
    if (imu_queue_.size() >= 64) imu_queue_.pop_front();
    imu_queue_.push_back(std::move(imu_pending_));
    imu_pending_.clear();
    imu_cv_.notify_one();
  }
  imu_pending_.push_back(sample);
}

template <typename BaseNode>
std::int64_t CameraNodeImpl<BaseNode>::stamp_from_capture(std::uint64_t timestamp_ns) const {
  return monotonic_to_system_ns(timestamp_ns, clock_offset_ns_);
}

template <typename BaseNode>
bool CameraNodeImpl<BaseNode>::subscribers(const rclcpp::PublisherBase::SharedPtr& pub) const {
  return pub && (pub->get_subscription_count() + pub->get_intra_process_subscription_count()) > 0;
}

}  // namespace windwiz_camera

// Both explicit instantiations need all template definitions in this translation unit.
#include "stereo_publisher.ipp"
#include "imu_publisher.ipp"
#include "rgb_publisher.ipp"
#include "depth_publisher.ipp"
#include "compatibility_publisher.ipp"
#include "diagnostics.ipp"
#include "playback.ipp"

RCLCPP_COMPONENTS_REGISTER_NODE(windwiz_camera::CameraNode)

template class windwiz_camera::CameraNodeImpl<rclcpp::Node>;
template class windwiz_camera::CameraNodeImpl<rclcpp_lifecycle::LifecycleNode>;
