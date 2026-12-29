# SPDX-License-Identifier: Apache-2.0

"""Launch two WindWiz cameras.

Every launch argument of windwiz_launch.py is available for each camera with the
suffix 1 or 2. For example, enable_depth1 applies to the first camera and
enable_depth2 applies to the second camera.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _single_camera_launch():
    path = os.path.join(get_package_share_directory('windwiz_camera'), 'launch', 'windwiz_launch.py')
    spec = importlib.util.spec_from_file_location('windwiz_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return path, module


def _warn_unassigned(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if all(value(name) == '' for name in (
            'serial_no1', 'serial_no2', 'usb_port_id1', 'usb_port_id2', 'device_type1', 'device_type2')):
        return [LogInfo(msg=(
            'windwiz_multiple_devices: neither camera has serial_no, usb_port_id, or device_type. '
            'Both nodes select the first connected camera, and the second node reports that the camera '
            'is assigned to another node. Set serial_no1 and serial_no2, or usb_port_id1 and usb_port_id2.'))]
    return []


def generate_launch_description():
    launch_path, single = _single_camera_launch()
    base_arguments = single.configurable_arguments()

    actions = []
    forwarded = {}
    for index, (namespace, name) in ((1, ('camera1', 'camera1')), (2, ('camera2', 'camera2'))):
        forwarded[index] = {}
        for argument in base_arguments:
            suffixed = f'{argument.name}{index}'
            default = argument.default_value
            if argument.name == 'camera_namespace':
                default = namespace
            elif argument.name == 'camera_name':
                default = name
            actions.append(DeclareLaunchArgument(
                suffixed, default_value=default, description=f'Camera {index}: {argument.description or argument.name}'))
            forwarded[index][argument.name] = LaunchConfiguration(suffixed)

    actions.append(OpaqueFunction(function=_warn_unassigned))
    for index in (1, 2):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments=forwarded[index].items(),
        ))
    return LaunchDescription(actions)
