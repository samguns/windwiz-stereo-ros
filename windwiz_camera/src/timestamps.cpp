// SPDX-License-Identifier: Apache-2.0

#include "windwiz_camera/timestamps.hpp"

#include <chrono>

#include <algorithm>
#include <cmath>

namespace windwiz_camera {

std::int64_t clock_now_ns(int clock_id) {
#ifdef _WIN32
  using namespace std::chrono;
  if (clock_id == monotonic_clock)
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
  return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
#else
  timespec ts{};
  clock_gettime(clock_id, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
#endif
}

std::int64_t monotonic_to_system_offset_ns() {
  const auto mono_before = clock_now_ns(monotonic_clock);
  const auto system = clock_now_ns(realtime_clock);
  const auto mono_after = clock_now_ns(monotonic_clock);
  const auto mono = mono_before + (mono_after - mono_before) / 2;
  return system - mono;
}

std::int64_t monotonic_to_system_ns(std::uint64_t monotonic_ns, std::int64_t offset_ns) {
  return static_cast<std::int64_t>(monotonic_ns) + offset_ns;
}

std::int64_t apply_timeshift(std::int64_t capture_ns, bool enabled, bool available, double timeshift_s) {
  if (!enabled || !available || !std::isfinite(timeshift_s)) return capture_ns;
  return capture_ns + static_cast<std::int64_t>(std::llround(timeshift_s * 1e9));
}

bool MonotonicGuard::accept(std::int64_t stamp_ns) {
  if (last_ && stamp_ns <= *last_) {
    ++rejected_;
    return false;
  }
  last_ = stamp_ns;
  return true;
}

std::int64_t ImuClockAligner::align(std::uint64_t host_timestamp_ns,
                                    std::uint64_t hw_timestamp_ns,
                                    std::uint64_t newest_hw_in_buffer_ns) {
  const auto candidate_offset = static_cast<std::int64_t>(host_timestamp_ns) -
                                static_cast<std::int64_t>(newest_hw_in_buffer_ns);
  // Anchor the newest sample of each buffer to that buffer's capture time.
  offset_ns_ = candidate_offset;
  have_offset_ = true;

  auto output = static_cast<std::int64_t>(hw_timestamp_ns) + offset_ns_;
  if (last_output_ns_ && output <= *last_output_ns_) {
    output = *last_output_ns_ + 1;
  }
  last_output_ns_ = output;
  return output;
}

}  // namespace windwiz_camera
