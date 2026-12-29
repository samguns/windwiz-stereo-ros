# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


STRING_ARGUMENTS = (
    'serial_no', 'usb_port_id', 'device_type', 'profile', 'rosbag_filename', 'depth_module.left_profile',
    'rgb_camera.color_profile', 'depth_module.preset', 'pointcloud.stream_filter', 'unite_imu_method',
)
BOOL_ARGUMENTS = (
    'enable_left', 'enable_right', 'enable_color',
    'enable_depth', 'enable_imu', 'align_depth.enable', 'pointcloud.enable',
    'enable_rgbd', 'publish_vslam_compat', 'apply_timeshift_cam_imu', 'initial_reset',
)


def configurable_arguments():
    """Launch arguments of the single-camera launch, reused by the multiple-device launch."""
    share = get_package_share_directory('windwiz_camera')
    descriptions = {
        'serial_no': 'Factory serial of the camera to open. A leading underscore is accepted. Empty selects the first connected camera.',
        'usb_port_id': 'USB port of the camera to open, for example 2-1.3',
        'device_type': 'Regular expression matched against the camera model',
        'profile': 'Optional calibration profile.json that replaces the calibration read from the camera ROM',
        'enable_left': 'Left stereo camera (cam0)',
        'enable_right': 'Right stereo camera (cam1)',
        'enable_color': 'RGB camera (cam2)',
        'unite_imu_method': '0: no combined imu topic, 1: copy (default), 2: linear interpolation',
        'apply_timeshift_cam_imu': 'Add each camera timeshift_cam_imu to its image timestamps',
        'initial_reset': 'Request a hardware reset at startup; reported as unavailable on WindWiz',
        'use_lifecycle_node': 'Start the driver as a lifecycle node',
    }
    defaults = {
        'config_file': os.path.join(share, 'config', 'windwiz.yaml'),
        'camera_namespace': 'camera',
        'camera_name': 'camera',
    }
    names = ['config_file', 'camera_namespace', 'camera_name', *STRING_ARGUMENTS, *BOOL_ARGUMENTS,
             'use_lifecycle_node']
    return [
        DeclareLaunchArgument(name, default_value=defaults.get(name, ''), description=descriptions.get(name, ''))
        for name in names
    ]


def launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration('config_file').perform(context)
    camera_namespace = LaunchConfiguration('camera_namespace').perform(context)
    camera_name = LaunchConfiguration('camera_name').perform(context)

    overrides = {
        'camera_namespace': camera_namespace,
        'camera_name': camera_name,
    }
    for name in STRING_ARGUMENTS:
        value = LaunchConfiguration(name).perform(context)
        if value != '':
            overrides[name] = int(value) if name == 'unite_imu_method' else value
    for name in BOOL_ARGUMENTS:
        value = LaunchConfiguration(name).perform(context)
        if value != '':
            overrides[name] = value.lower() in ('1', 'true', 'yes', 'on')

    parameters = []
    if params_file and os.path.exists(params_file):
        parameters.append(params_file)
    parameters.append(overrides)

    use_lifecycle = LaunchConfiguration('use_lifecycle_node').perform(context).lower() in ('1', 'true', 'yes', 'on')
    node_type = LifecycleNode if use_lifecycle else Node
    executable = 'windwiz_camera_lifecycle_node' if use_lifecycle else 'windwiz_camera_node'

    return [
        node_type(
            package='windwiz_camera',
            executable=executable,
            namespace=camera_namespace,
            name=camera_name,
            output='screen',
            parameters=parameters,
            emulate_tty=True,
        )
    ]


def generate_launch_description():
    return LaunchDescription(configurable_arguments() + [OpaqueFunction(function=launch_setup)])
