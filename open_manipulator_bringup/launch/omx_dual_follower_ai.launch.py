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

"""Dual OMX-F follower (two arms, one controller_manager) under the /follower namespace."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from open_manipulator_bringup.omx_dual import check_ports
from open_manipulator_bringup.omx_dual import common_arguments
from open_manipulator_bringup.omx_dual import init_position_nodes
from open_manipulator_bringup.omx_dual import placement_text
from open_manipulator_bringup.omx_dual import resolve_arm_spacing
from open_manipulator_bringup.omx_dual import robot_description
from open_manipulator_bringup.omx_dual import SIDES
from open_manipulator_bringup.omx_dual import str_to_bool

NAMESPACE = 'follower'
CONTROLLER_MANAGER = f'/{NAMESPACE}/controller_manager'


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context) for name in (
        'left_port', 'right_port', 'use_mock_hardware', 'mock_sensor_commands',
        'arm_spacing', 'mounting_file', 'init_position', 'start_rviz', 'use_collision_monitor')}
    use_mock_hardware = str_to_bool(arg['use_mock_hardware'])
    check_ports('omx_dual_follower', arg['left_port'], arg['right_port'], use_mock_hardware)
    arg['arm_spacing'] = resolve_arm_spacing('omx_dual_follower', arg['arm_spacing'])

    description = robot_description('omx_dual_follower', {
        'use_mock_hardware': str(use_mock_hardware).lower(),
        'mock_sensor_commands': str(str_to_bool(arg['mock_sensor_commands'])).lower(),
        'left_port': arg['left_port'],
        'right_port': arg['right_port'],
        'arm_spacing': arg['arm_spacing'],
        'mounting_file': arg['mounting_file'],
    })

    bringup_share = get_package_share_directory('open_manipulator_bringup')
    controller_config = os.path.join(
        bringup_share, 'config', 'omx_dual_follower_ai', 'hardware_controller_manager.yaml')
    rviz_config = os.path.join(
        get_package_share_directory('open_manipulator_description'),
        'rviz', 'omx_dual_follower.rviz')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=NAMESPACE,
        parameters=[{'robot_description': description}],
        output='both',
    )

    # The controller_manager reads robot_description from /follower/robot_description.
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

    # Each arm controller follows its leader: ~/joint_trajectory <- /leader/<side>/joint_trajectory
    arm_controller_spawners = {
        side: Node(
            package='controller_manager',
            executable='spawner',
            namespace=NAMESPACE,
            arguments=[
                f'{side}_arm_controller', '-c', CONTROLLER_MANAGER,
                '--controller-ros-args', f'-r ~/joint_trajectory:=/leader/{side}/joint_trajectory',
            ],
            output='both',
        )
        for side in SIDES
    }

    actions = [
        LogInfo(msg=(
            f'[omx_dual_follower] hardware={"mock" if use_mock_hardware else "real"}, '
            f'left_port={arg["left_port"] or "-"}, right_port={arg["right_port"] or "-"}, '
            f'{placement_text(arg["arm_spacing"], arg["mounting_file"])}')),
        robot_state_publisher,
        control_node,
        joint_state_broadcaster_spawner,
        *arm_controller_spawners.values(),
    ]

    if str_to_bool(arg['use_collision_monitor']):
        # Stops the leader broadcasters (/collision_flag) before the arms get too close.
        actions.append(Node(
            package='open_manipulator_bringup',
            executable='omx_dual_collision_monitor',
            name='collision_monitor',
            namespace=NAMESPACE,
            parameters=[
                {'robot_description': description},
                os.path.join(bringup_share, 'config', 'omx_dual_follower_ai',
                             'collision_monitor.yaml'),
            ],
            output='both',
        ))

    if str_to_bool(arg['init_position']):
        executors = init_position_nodes(NAMESPACE)
        actions += [
            RegisterEventHandler(OnProcessExit(
                target_action=arm_controller_spawners[side], on_exit=[executors[side]]))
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
    return LaunchDescription(common_arguments() + [
        DeclareLaunchArgument(
            'init_position', default_value='false',
            description='Move both arms to the initial pose after the controllers start'),
        DeclareLaunchArgument(
            'use_collision_monitor', default_value='true',
            description='Stop leader commands when the two arms get too close'),
        OpaqueFunction(function=launch_setup),
    ])
