# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('windwiz_camera')
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=''),
        DeclareLaunchArgument('serial_no', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'windwiz_launch.py')),
            launch_arguments={
                'profile': LaunchConfiguration('profile'),
                'serial_no': LaunchConfiguration('serial_no'),
                'publish_vslam_compat': 'true',
            }.items(),
        ),
    ])
