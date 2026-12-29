# SPDX-License-Identifier: Apache-2.0

"""Show the WindWiz camera model and its frames in RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('windwiz_description')
    model = os.path.join(share, 'urdf', 'test_windwiz_camera.urdf.xacro')

    arguments = [
        DeclareLaunchArgument('name', default_value='camera',
                              description='Camera name, matching the driver camera_name'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='Frame prefix, matching the driver tf_prefix'),
        DeclareLaunchArgument('visual', default_value='mesh',
                              description="Visual representation: 'mesh' or 'box'"),
        DeclareLaunchArgument('use_nominal_extrinsics', default_value='true',
                              description='Include nominal sensor frames in the model'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'rviz', 'urdf.rviz'),
                              description='RViz2 configuration file'),
    ]

    description = ParameterValue(
        Command([
            'xacro ', model,
            ' name:=', LaunchConfiguration('name'),
            ' prefix:=', LaunchConfiguration('prefix'),
            ' visual:=', LaunchConfiguration('visual'),
            ' use_nominal_extrinsics:=', LaunchConfiguration('use_nominal_extrinsics'),
        ]),
        value_type=str,
    )

    return LaunchDescription(arguments + [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='windwiz_model_state_publisher',
            output='screen',
            parameters=[{'robot_description': description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
        ),
    ])
