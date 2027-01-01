# SPDX-License-Identifier: Apache-2.0

"""Checks that the driver sources define the topics, frames, and services in the contracts."""

import pathlib

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


def sources():
    text = []
    src = PACKAGE / "src"
    for path in [*src.glob("*.cpp"), *src.glob("*.ipp"), *(PACKAGE / "include").rglob("*.hpp")]:
        text.append(path.read_text())
    return "\n".join(text)


def test_stereo_topics_and_services():
    text = sources()
    for topic in [
        "left/image_raw",
        "left/image_rect_raw",
        "left/camera_info",
        "left/image_raw/camera_info",
        "right/image_raw",
        "right/image_rect_raw",
        "right/camera_info",
        "right/image_raw/camera_info",
        "extrinsics/depth_to_right",
        "device_info",
        "hw_reset",
    ]:
        assert f'"{topic}"' in text or f'/{topic}"' in text, topic


def test_other_stream_topics():
    text = sources()
    for topic in [
        "color/image_raw",
        "color/camera_info",
        "depth/image_rect_raw",
        "depth/camera_info",
        "depth/disparity",
        "aligned_depth_to_color/image_raw",
        "depth/color/points",
        "imu",
        "extrinsics/depth_to_color",
        "rgbd",
        "/diagnostics",
    ]:
        assert f'"{topic}"' in text, topic


def test_frame_names():
    text = sources()
    for frame in [
        "left_frame",
        "left_optical_frame",
        "right_frame",
        "right_optical_frame",
        "color_frame",
        "color_optical_frame",
        "depth_frame",
        "depth_optical_frame",
        "imu_optical_frame",
    ]:
        assert frame in text, frame


def test_compatibility_qos_is_reliable():
    text = (PACKAGE / "src" / "stereo_publisher.ipp").read_text()
    assert "KeepLast(2)).reliable()" in text


def test_native_sensor_qos_depths():
    text = (PACKAGE / "src" / "stereo_publisher.ipp").read_text()
    assert "const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(24)).reliable();" in text
    assert "const auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(256)).reliable();" in text
    assert 'make_image_publisher(topic("left/image_rect_raw"), sensor_qos, false)' in text
    assert 'make_image_publisher(topic("right/image_rect_raw"), sensor_qos, false)' in text
    assert 'make_image_publisher(topic("depth/image_rect_raw"), sensor_qos, true)' in text
    assert 'make_publisher<sensor_msgs::msg::Imu>(topic("imu"), imu_qos)' in text
    assert 'make_publisher<sensor_msgs::msg::Imu>(topic("gyro/sample"), imu_qos)' in text
    assert 'make_publisher<sensor_msgs::msg::Imu>(topic("accel/sample"), imu_qos)' in text
    assert 'imu_metadata ? imu_qos : sensor_qos' in text


def test_launch_files_exist():
    assert (PACKAGE / "launch" / "windwiz_launch.py").exists()
    compat = (PACKAGE / "launch" / "windwiz_vslam_compat.launch.py").read_text()
    assert "'publish_vslam_compat': 'true'" in compat


def test_message_definitions():
    msgs = PACKAGE.parent / "windwiz_camera_msgs"
    extrinsics = (msgs / "msg" / "Extrinsics.msg").read_text()
    assert "float64[9] rotation" in extrinsics
    assert "float64[3] translation" in extrinsics
    assert "json_data" in (msgs / "msg" / "Metadata.msg").read_text()
    info = (msgs / "srv" / "DeviceInfo.srv").read_text()
    for field in ["device_name", "serial_number", "firmware_version", "physical_port",
                  "usb_type_descriptor", "camera_count", "imu_count"]:
        assert field in info


def test_timestamp_offset_interface():
    text = sources()
    assert '"timestamp_offsets"' in text
    assert "apply_timeshift_cam_imu" in text
    msg = (PACKAGE.parent / "windwiz_camera_msgs" / "msg" / "TimestampOffsets.msg").read_text()
    for field in [
        "left_timeshift_cam_imu", "left_timeshift_available",
        "right_timeshift_cam_imu", "right_timeshift_available",
        "color_timeshift_cam_imu", "color_timeshift_available", "source",
    ]:
        assert field in msg
    assert "t_imu - t_cam" in msg


def test_imu_topic_layout():
    text = sources()
    for topic in ["gyro/sample", "accel/sample", "gyro/imu_info", "accel/imu_info"]:
        assert f'"{topic}"' in text, topic
    assert "unite_imu_method" in text
    assert "windwiz_camera_msgs::msg::IMUInfo" in text


def test_imu_info_schema():
    msg = PACKAGE.parent / "windwiz_camera_msgs" / "msg" / "IMUInfo.msg"
    fields = [line.split("#")[0].strip() for line in msg.read_text().splitlines()]
    assert list(filter(None, fields)) == [
        "std_msgs/Header header",
        "float64[12] data",
        "float64[3] noise_variances",
        "float64[3] bias_variances",
    ]


def _launch_arguments(path):
    import importlib.util
    import sys
    sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_multiple_device_launch_forwards_every_single_camera_argument():
    launch_dir = PACKAGE / "launch"
    single = _launch_arguments(launch_dir / "windwiz_launch.py")
    names = {argument.name for argument in single.configurable_arguments()}
    assert {"serial_no", "usb_port_id", "device_type", "enable_depth", "unite_imu_method",
            "use_lifecycle_node", "config_file"} <= names
    multiple = (launch_dir / "windwiz_multiple_devices.launch.py").read_text()
    assert "configurable_arguments()" in multiple
    assert "f'{argument.name}{index}'" in multiple


def test_device_type_and_initial_reset_and_assignment():
    text = sources()
    assert '"device_type"' in text
    assert '"initial_reset"' in text
    assert "hardware reset is unavailable" in text
    assert "assigned to another WindWiz driver node" in text


def test_compressed_image_transport():
    text = sources()
    assert "image_transport::create_publisher" in text
    assert "image_transport/compressedDepth" in text
    assert '".compressedDepth.depth_max"' in text
    assert 'declare_parameter<double>(depth_max, 100.0, descriptor)' in text
    assert 'deprecated_depth_max = "." + depth_max' in text
    package = (PACKAGE / "package.xml").read_text()
    assert "compressed_image_transport" in package
    assert "compressed_depth_image_transport" in package


def test_lifecycle_executable():
    assert (PACKAGE / "src" / "windwiz_camera_lifecycle_node.cpp").exists()
    cmake = (PACKAGE / "CMakeLists.txt").read_text()
    assert "windwiz_camera_lifecycle_node" in cmake
    launch = (PACKAGE / "launch" / "windwiz_launch.py").read_text()
    assert "use_lifecycle_node" in launch
    text = sources()
    for callback in ["on_configure", "on_activate", "on_deactivate", "on_cleanup"]:
        assert callback in text
