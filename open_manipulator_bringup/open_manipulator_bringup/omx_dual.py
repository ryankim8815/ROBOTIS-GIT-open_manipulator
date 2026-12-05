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

"""Shared helpers for the dual (bimanual) OMX launch files."""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node
import xacro

SIDES = ('left', 'right')
ARM_SPACING_ENV = 'OMX_DUAL_ARM_SPACING'
DEFAULT_ARM_SPACING = '0.368'


def str_to_bool(value):
    """Interpret a launch argument string as a boolean."""
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


def common_arguments():
    """Declare launch arguments shared by the dual follower and leader launch files."""
    return [
        DeclareLaunchArgument(
            'left_port', default_value='',
            description='Serial port of the left arm (required with use_mock_hardware:=false)'),
        DeclareLaunchArgument(
            'right_port', default_value='',
            description='Serial port of the right arm (required with use_mock_hardware:=false)'),
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false',
            description='Use mock hardware mirroring commands instead of DYNAMIXEL'),
        DeclareLaunchArgument(
            'mock_sensor_commands', default_value='false',
            description='Enable mock sensor commands'),
        DeclareLaunchArgument(
            'arm_spacing',
            default_value=EnvironmentVariable(ARM_SPACING_ENV, default_value=DEFAULT_ARM_SPACING),
            description=(
                'Distance in metres between the two link0 origins (arms face +X at y = +/- '
                f'spacing / 2). Defaults to ${ARM_SPACING_ENV}, else {DEFAULT_ARM_SPACING}')),
        DeclareLaunchArgument(
            'mounting_file', default_value='',
            description=(
                'YAML with per-arm link0 poses (left/right: xyz, rpy); overrides arm_spacing')),
        DeclareLaunchArgument(
            'start_rviz', default_value='false', description='Whether to execute rviz2'),
    ]


def check_ports(role, left_port, right_port, use_mock_hardware):
    """Reject missing or identical ports in real-hardware mode."""
    if use_mock_hardware:
        return
    missing = [name for name, port in (('left_port', left_port), ('right_port', right_port))
               if not port]
    if missing:
        raise RuntimeError(
            f'{role}: {" and ".join(missing)} required with use_mock_hardware:=false')
    left_real = os.path.realpath(left_port)
    if left_real == os.path.realpath(right_port):
        raise RuntimeError(
            f'{role}: left_port and right_port resolve to the same device ({left_real})')


def resolve_arm_spacing(role, arm_spacing):
    """Return arm_spacing as a string, using the default when empty (e.g. an empty env var)."""
    value = str(arm_spacing).strip() or DEFAULT_ARM_SPACING
    try:
        spacing = float(value)
    except ValueError:
        raise RuntimeError(f'{role}: arm_spacing must be a number in metres, got {value!r}')
    if spacing <= 0.0:
        raise RuntimeError(f'{role}: arm_spacing must be greater than 0, got {value}')
    return value


def placement_text(arm_spacing, mounting_file):
    """Describe the arm placement that the description will use."""
    if mounting_file:
        return f'mounting_file={mounting_file} (arm_spacing ignored)'
    return f'arm_spacing={arm_spacing} m (y = +/-{float(arm_spacing) / 2.0:g} m)'


def robot_description(model, mappings):
    """Expand urdf/omx_dual/<model>.urdf.xacro with the given xacro arguments."""
    path = os.path.join(
        get_package_share_directory('open_manipulator_description'),
        'urdf', 'omx_dual', f'{model}.urdf.xacro')
    return xacro.process_file(path, mappings=mappings).toxml()


def init_position_nodes(namespace='follower'):
    """Create one joint_trajectory_executor per follower arm (initial pose)."""
    params = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'config', 'omx_dual_follower_ai', 'initial_positions.yaml')
    return {
        side: Node(
            package='open_manipulator_bringup',
            executable='joint_trajectory_executor',
            name=f'{side}_init_position',
            namespace=namespace,
            parameters=[params],
            output='both',
        )
        for side in SIDES
    }
