# SPDX-License-Identifier: Apache-2.0

"""Show the WindWiz camera model in RViz2 together with the joint state publisher GUI."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('windwiz_description')

    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='camera',
                              description='Camera name, matching the driver camera_name'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='Frame prefix, matching the driver tf_prefix'),
        DeclareLaunchArgument('visual', default_value='mesh',
                              description="Visual representation: 'mesh' or 'box'"),
        DeclareLaunchArgument('use_nominal_extrinsics', default_value='true',
                              description='Include nominal sensor frames in the model'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'view_model.launch.py')),
            launch_arguments={
                'name': LaunchConfiguration('name'),
                'prefix': LaunchConfiguration('prefix'),
                'visual': LaunchConfiguration('visual'),
                'use_nominal_extrinsics': LaunchConfiguration('use_nominal_extrinsics'),
                'rviz_config': os.path.join(share, 'rviz', 'urdf_joint_default.rviz'),
            }.items(),
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
        ),
    ])
