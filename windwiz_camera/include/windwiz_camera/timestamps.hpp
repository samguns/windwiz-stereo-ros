// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <optional>
#include <ctime>

namespace windwiz_camera {

#ifdef _WIN32
inline constexpr int monotonic_clock = 1;
inline constexpr int realtime_clock = 0;
#else
inline constexpr int monotonic_clock = CLOCK_MONOTONIC;
inline constexpr int realtime_clock = CLOCK_REALTIME;
#endif

std::int64_t clock_now_ns(int clock_id);

// Offset that converts CLOCK_MONOTONIC nanoseconds to the system clock.
std::int64_t monotonic_to_system_offset_ns();

std::int64_t monotonic_to_system_ns(std::uint64_t monotonic_ns, std::int64_t offset_ns);

// Applies the camera-to-IMU offset: t_imu = t_cam + timeshift_cam_imu.
// Returns the capture timestamp unchanged when correction is disabled or the offset is unavailable.
std::int64_t apply_timeshift(std::int64_t capture_ns, bool enabled, bool available, double timeshift_s);

// Rejects a timestamp that does not advance beyond the previous one for a stream.
class MonotonicGuard {
 public:
  bool accept(std::int64_t stamp_ns);
  std::uint64_t rejected() const { return rejected_; }

 private:
  std::optional<std::int64_t> last_;
  std::uint64_t rejected_ = 0;
};

// Aligns the IMU sensor clock to the host capture clock.
// Samples from one buffer share the host timestamp, while sensor-clock timestamps
// distinguish them. The newest sample in a buffer is anchored to that buffer time.
class ImuClockAligner {
 public:
  std::int64_t align(std::uint64_t host_timestamp_ns, std::uint64_t hw_timestamp_ns,
                     std::uint64_t newest_hw_in_buffer_ns);

 private:
  bool have_offset_ = false;
  std::int64_t offset_ns_ = 0;
  std::optional<std::int64_t> last_output_ns_;
};

}  // namespace windwiz_camera
