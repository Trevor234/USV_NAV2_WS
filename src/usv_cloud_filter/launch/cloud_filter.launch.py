# Copyright 2026 jkjkzhang
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import (
    AndSubstitution, LaunchConfiguration, NotSubstitution, OrSubstitution, PathJoinSubstitution,
)
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('usv_cloud_filter'),
            'config', 'cloud_filter_params.yaml']),
        description='Point-cloud filter parameter file')

    body = LaunchConfiguration('body_cloud')
    independent = LaunchConfiguration('independent_scans')
    obstacle_filter = Node(
        package='usv_cloud_filter',
        executable='obstacle_filter',
        name='obstacle_filter',
        output='screen',
        parameters=[params_file, {
            'independent_scans': ParameterValue(independent, value_type=bool),
            'motion_compensation': ParameterValue(
                OrSubstitution(independent, body), value_type=bool),
        }],
    )

    return LaunchDescription([
        params_arg,
        DeclareLaunchArgument('body_cloud', default_value='false'),
        DeclareLaunchArgument(
            'independent_scans', default_value='false',
            description='Derive all avoidance clouds from the FCU-compensated raw LiDAR scan'),
        GroupAction([
            SetRemap(src='/cloud_registered', dst='/cloud_registered_body',
                     condition=IfCondition(AndSubstitution(body, NotSubstitution(independent)))),
            obstacle_filter,
        ]),
    ])
