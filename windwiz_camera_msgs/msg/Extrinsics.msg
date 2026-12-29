# SPDX-License-Identifier: Apache-2.0

# Transform from the source frame to the target frame.
# Rotation is a 3x3 matrix in column-major order, matching the RealSense extrinsics layout.
float64[9] rotation
# Translation in meters.
float64[3] translation
