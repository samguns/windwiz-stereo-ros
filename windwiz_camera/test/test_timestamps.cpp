// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <vector>

#include "windwiz_camera/timestamps.hpp"

using namespace windwiz_camera;

TEST(Timestamps, ConvertsMonotonicToSystemClock) {
  const std::int64_t offset = 1'700'000'000'000'000'000LL - 50'000'000'000LL;
  EXPECT_EQ(monotonic_to_system_ns(50'000'000'000ULL, offset), 1'700'000'000'000'000'000LL);
  EXPECT_EQ(monotonic_to_system_ns(50'020'000'000ULL, offset) -
                monotonic_to_system_ns(50'000'000'000ULL, offset),
            20'000'000LL);
}

TEST(Timestamps, MeasuredOffsetMatchesCurrentClocks) {
  const auto offset = monotonic_to_system_offset_ns();
  const auto mono = clock_now_ns(monotonic_clock);
  const auto system = clock_now_ns(realtime_clock);
  EXPECT_NEAR(static_cast<double>(mono + offset), static_cast<double>(system), 50e6);
}

TEST(Timestamps, MonotonicGuardRejectsNonIncreasingStamps) {
  MonotonicGuard guard;
  EXPECT_TRUE(guard.accept(100));
  EXPECT_TRUE(guard.accept(200));
  EXPECT_FALSE(guard.accept(200));
  EXPECT_FALSE(guard.accept(150));
  EXPECT_TRUE(guard.accept(201));
  EXPECT_EQ(guard.rejected(), 2u);
}

TEST(ImuTimestamps, SamplesSharingHostTimestampStayDistinctAndIncreasing) {
  ImuClockAligner aligner;
  const std::uint64_t host = 10'000'000'000ULL;
  const std::vector<std::uint64_t> hw = {5'000'000'000ULL, 5'001'000'000ULL, 5'002'000'000ULL,
                                         5'003'000'000ULL};
  std::vector<std::int64_t> out;
  for (auto t : hw) out.push_back(aligner.align(host, t, hw.back()));
  for (std::size_t i = 1; i < out.size(); ++i) {
    EXPECT_GT(out[i], out[i - 1]);
    EXPECT_EQ(out[i] - out[i - 1], 1'000'000LL);
  }
  EXPECT_EQ(out.back(), static_cast<std::int64_t>(host));
}

TEST(ImuTimestamps, ConsecutiveBuffersRemainIncreasing) {
  ImuClockAligner aligner;
  std::int64_t previous = 0;
  for (int buffer = 0; buffer < 20; ++buffer) {
    const std::uint64_t host = 20'000'000'000ULL + buffer * 5'000'000ULL;
    const std::uint64_t base = 7'000'000'000ULL + buffer * 5'000'000ULL;
    for (int i = 0; i < 5; ++i) {
      const std::uint64_t hw = base + i * 1'000'000ULL;
      const auto stamp = aligner.align(host, hw, base + 4'000'000ULL);
      EXPECT_GT(stamp, previous);
      previous = stamp;
    }
  }
}

TEST(Timestamps, TimeshiftCorrectionAddsOffsetWhenEnabled) {
  const std::int64_t capture = 1'700'000'000'000'000'000LL;
  const double cam0 = -0.004520097747445;
  const auto corrected = apply_timeshift(capture, true, true, cam0);
  EXPECT_NEAR(static_cast<double>(corrected - capture), cam0 * 1e9, 1000.0);
  EXPECT_EQ(corrected - capture, -4520098LL);
}

TEST(Timestamps, TimeshiftCorrectionKeepsCaptureTimeWhenDisabledOrUnavailable) {
  const std::int64_t capture = 1'700'000'000'000'000'000LL;
  EXPECT_EQ(apply_timeshift(capture, false, true, -0.004520097747445), capture);
  EXPECT_EQ(apply_timeshift(capture, true, false, -0.004520097747445), capture);
  EXPECT_EQ(apply_timeshift(capture, true, true, 0.0), capture);
}
