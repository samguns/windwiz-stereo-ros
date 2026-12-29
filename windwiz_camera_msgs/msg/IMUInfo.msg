# SPDX-License-Identifier: Apache-2.0

# frame_id identifies imu_gyro or imu_accel.
std_msgs/Header header
# Row-major 3x4 calibration matrix. Identity and zero bias indicate placeholders
# when the device has no measured intrinsics.
float64[12] data
# Per-axis variances. The driver leaves these zero when unknown.
float64[3] noise_variances
float64[3] bias_variances
