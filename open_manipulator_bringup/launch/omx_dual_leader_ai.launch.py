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

"""Dual OMX-L leader (two arms, one controller_manager) under the /leader namespace."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from open_manipulator_bringup.omx_dual import check_ports
from open_manipulator_bringup.omx_dual import common_arguments
from open_manipulator_bringup.omx_dual import placement_text
from open_manipulator_bringup.omx_dual import resolve_arm_spacing
from open_manipulator_bringup.omx_dual import robot_description
from open_manipulator_bringup.omx_dual import SIDES
from open_manipulator_bringup.omx_dual import str_to_bool

NAMESPACE = 'leader'
CONTROLLER_MANAGER = f'/{NAMESPACE}/controller_manager'


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context) for name in (
        'left_port', 'right_port', 'use_mock_hardware', 'mock_sensor_commands',
        'arm_spacing', 'mounting_file', 'start_rviz')}
    use_mock_hardware = str_to_bool(arg['use_mock_hardware'])
    check_ports('omx_dual_leader', arg['left_port'], arg['right_port'], use_mock_hardware)
    arg['arm_spacing'] = resolve_arm_spacing('omx_dual_leader', arg['arm_spacing'])

    description = robot_description('omx_dual_leader', {
        'use_mock_hardware': str(use_mock_hardware).lower(),
        'mock_sensor_commands': str(str_to_bool(arg['mock_sensor_commands'])).lower(),
        'left_port': arg['left_port'],
        'right_port': arg['right_port'],
        'arm_spacing': arg['arm_spacing'],
        'mounting_file': arg['mounting_file'],
    })

    controller_config = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'config', 'omx_dual_leader_ai', 'hardware_controller_manager.yaml')
    rviz_config = os.path.join(
        get_package_share_directory('open_manipulator_description'),
        'rviz', 'omx_dual_leader.rviz')

    # TF frames are published as leader/<frame> so they do not clash with the follower's frames.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=NAMESPACE,
        parameters=[{'robot_description': description, 'frame_prefix': 'leader/'}],
        output='both',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=NAMESPACE,
        parameters=[controller_config],
        output='both',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=NAMESPACE,
        arguments=['joint_state_broadcaster', '-c', CONTROLLER_MANAGER],
        output='both',
    )

    # Gravity compensation controllers are defined in the config but not spawned,
    # matching omx_l_leader_ai.launch.py.
    side_spawners = {
        side: Node(
            package='controller_manager',
            executable='spawner',
            namespace=NAMESPACE,
            arguments=[
                f'{side}_trigger_position_controller',
                f'{side}_joint_trajectory_command_broadcaster',
                '-c', CONTROLLER_MANAGER,
                '--controller-ros-args', f'-r ~/joint_trajectory:=/leader/{side}/joint_trajectory',
            ],
            output='both',
        )
        for side in SIDES
    }

    # Same trigger spring command as omx_l_leader_ai.launch.py, once per side.
    trigger_commands = {
        side: ExecuteProcess(
            name=f'{side}_trigger_position_command',
            cmd=[
                'ros2', 'topic', 'pub', '-r', '50', '-t', '50', '-p', '50',
                f'/{NAMESPACE}/{side}_trigger_position_controller/commands',
                'std_msgs/msg/Float64MultiArray', 'data: [-0.7]',
            ],
        )
        for side in SIDES
    }

    actions = [
        LogInfo(msg=(
            f'[omx_dual_leader] hardware={"mock" if use_mock_hardware else "real"}, '
            f'left_port={arg["left_port"] or "-"}, right_port={arg["right_port"] or "-"}, '
            f'{placement_text(arg["arm_spacing"], arg["mounting_file"])} (display only)')),
        robot_state_publisher,
        control_node,
        joint_state_broadcaster_spawner,
        *side_spawners.values(),
    ]
    actions += [
        RegisterEventHandler(OnProcessExit(
            target_action=side_spawners[side], on_exit=[trigger_commands[side]]))
        for side in SIDES
    ]

    if str_to_bool(arg['start_rviz']):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[Node(
                package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
                output='both')])))

    return actions


def generate_launch_description():
    return LaunchDescription(common_arguments() + [OpaqueFunction(function=launch_setup)])
