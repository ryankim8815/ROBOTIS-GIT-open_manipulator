#!/usr/bin/env python3
#
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Dual OMX-AI teleoperation, same sequence as omx_ai.launch.py for two arm pairs.

1. Start the dual follower.
2. Move both follower arms to the initial pose (one executor per arm).
3. Start the dual leader once both executors have finished successfully.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration
from open_manipulator_bringup.omx_dual import ARM_SPACING_ENV
from open_manipulator_bringup.omx_dual import DEFAULT_ARM_SPACING
from open_manipulator_bringup.omx_dual import init_position_nodes
from open_manipulator_bringup.omx_dual import SIDES


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('open_manipulator_bringup'), 'launch')

    declared_arguments = [
        DeclareLaunchArgument(name, default_value='', description=description)
        for name, description in (
            ('follower_left_port', 'Serial port of the left follower (OMX-F)'),
            ('follower_right_port', 'Serial port of the right follower (OMX-F)'),
            ('leader_left_port', 'Serial port of the left leader (OMX-L)'),
            ('leader_right_port', 'Serial port of the right leader (OMX-L)'),
        )
    ] + [
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false',
            description='Use mock hardware for both followers and leaders'),
        DeclareLaunchArgument(
            'arm_spacing',
            default_value=EnvironmentVariable(ARM_SPACING_ENV, default_value=DEFAULT_ARM_SPACING),
            description=f'Follower link0 spacing in metres (default ${ARM_SPACING_ENV}, '
                        f'else {DEFAULT_ARM_SPACING})'),
        DeclareLaunchArgument(
            'mounting_file', default_value='',
            description='YAML with per-arm follower link0 poses; overrides arm_spacing'),
        DeclareLaunchArgument(
            'start_rviz', default_value='false', description='Show the followers in rviz2'),
    ]

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'omx_dual_follower_ai.launch.py')),
        launch_arguments={
            'left_port': LaunchConfiguration('follower_left_port'),
            'right_port': LaunchConfiguration('follower_right_port'),
            'use_mock_hardware': use_mock_hardware,
            'arm_spacing': LaunchConfiguration('arm_spacing'),
            'mounting_file': LaunchConfiguration('mounting_file'),
            'start_rviz': LaunchConfiguration('start_rviz'),
            'init_position': 'false',
        }.items(),
    )

    leader = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'omx_dual_leader_ai.launch.py')),
        launch_arguments={
            'left_port': LaunchConfiguration('leader_left_port'),
            'right_port': LaunchConfiguration('leader_right_port'),
            'use_mock_hardware': use_mock_hardware,
        }.items(),
    )

    # The executors wait for the follower action servers, then exit after the last step.
    executors = init_position_nodes()
    finished = {}

    def on_executor_exit(side):
        def handler(event, context):
            finished[side] = event.returncode
            if event.returncode != 0:
                return [LogInfo(msg=(
                    f'[omx_dual_ai] {side} initial pose failed (exit code {event.returncode}); '
                    'the leader is not started.'))]
            if len(finished) == len(SIDES) and all(code == 0 for code in finished.values()):
                return [
                    LogInfo(msg='[omx_dual_ai] both arms reached the initial pose. '
                                'Starting the dual leader...'),
                    leader,
                ]
            return [LogInfo(msg=f'[omx_dual_ai] {side} initial pose done.')]
        return handler

    return LaunchDescription(declared_arguments + [
        LogInfo(msg='[omx_dual_ai] starting the dual follower...'),
        follower,
        *executors.values(),
        *[
            RegisterEventHandler(OnProcessExit(
                target_action=executors[side], on_exit=on_executor_exit(side)))
            for side in SIDES
        ],
    ])
