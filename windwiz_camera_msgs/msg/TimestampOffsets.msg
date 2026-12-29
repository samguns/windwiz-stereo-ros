# SPDX-License-Identifier: Apache-2.0

std_msgs/Header header
# Timestamp offset between each camera and the IMU, in seconds: timeshift_cam_imu = t_imu - t_cam.
float64 left_timeshift_cam_imu     # left stereo camera, cam0
bool left_timeshift_available
float64 right_timeshift_cam_imu    # right stereo camera, cam1
bool right_timeshift_available
float64 color_timeshift_cam_imu    # RGB camera, cam2
bool color_timeshift_available
string source                      # "rom" or "profile"
