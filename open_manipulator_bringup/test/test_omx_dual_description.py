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

"""Expand the OMX xacro models and check the single-arm and dual-arm robot descriptions."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro

DESCRIPTION = get_package_share_directory('open_manipulator_description')
BRINGUP = get_package_share_directory('open_manipulator_bringup')
MOUNTING_EXAMPLE = os.path.join(
    BRINGUP, 'config', 'omx_dual_follower_ai', 'mounting.example.yaml')


def expand(*parts, **mappings):
    path = os.path.join(DESCRIPTION, 'urdf', *parts)
    mappings = {key: str(value) for key, value in mappings.items()}
    return ET.fromstring(xacro.process_file(path, mappings=mappings).toxml())


def hardware_blocks(robot):
    return {block.get('name'): block for block in robot.findall('ros2_control')}


def params(block):
    return {param.get('name'): param.text for param in block.iter('param')}


def mount_xyz(robot):
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    return {
        side: [float(v) for v in joints[f'{side}_mount_joint'].find('origin').get('xyz').split()]
        for side in ('left', 'right')
    }


@pytest.mark.parametrize('model, gpio_ids, service_prefix', [
    ('omx_f', range(11, 17), 'dynamixel_hardware_interface/'),
    ('omx_l', range(1, 7), 'omx_l/'),
])
def test_single_arm_names_unchanged(model, gpio_ids, service_prefix):
    """The optional resource_prefix / hardware_namespace args default to the old names."""
    robot = expand(model, f'{model}.urdf.xacro')
    (block,) = hardware_blocks(robot).values()
    assert [gpio.get('name') for gpio in block.findall('gpio')] == [
        f'dxl{i}' for i in gpio_ids]
    assert params(block)['dynamixel_state_pub_msg_name'] == f'{service_prefix}dxl_state'


@pytest.mark.parametrize('model, names, namespace, gpio_count', [
    ('omx_dual_follower', ('LeftOMXF', 'RightOMXF'), '/follower', 12),
    ('omx_dual_leader', ('LeftOMXL', 'RightOMXL'), '/leader', 12),
])
def test_dual_hardware_resources_are_separate(model, names, namespace, gpio_count):
    robot = expand('omx_dual', f'{model}.urdf.xacro',
                   left_port='/dev/omx_left', right_port='/dev/omx_right')
    blocks = hardware_blocks(robot)
    assert tuple(blocks) == names

    gpio_names = [gpio.get('name') for block in blocks.values() for gpio in block.findall('gpio')]
    assert len(gpio_names) == gpio_count
    assert len(set(gpio_names)) == gpio_count

    for side, name in zip(('left', 'right'), names):
        block_params = params(blocks[name])
        assert block_params['port_name'] == f'/dev/omx_{side}'
        assert block_params['dynamixel_state_pub_msg_name'].startswith(f'{namespace}/{side}/')
        joint_names = [joint.get('name') for joint in blocks[name].findall('joint')]
        assert all(joint.startswith(f'{side}_') for joint in joint_names)


@pytest.mark.parametrize('model', ['omx_dual_follower', 'omx_dual_leader'])
def test_dual_mock_hardware(model):
    robot = expand('omx_dual', f'{model}.urdf.xacro', use_mock_hardware='true')
    plugins = {block.find('hardware/plugin').text for block in hardware_blocks(robot).values()}
    assert plugins == {'mock_components/GenericSystem'}


@pytest.mark.parametrize('mappings, expected_y', [
    ({}, 0.184),
    ({'arm_spacing': 0.42}, 0.21),
    ({'mounting_file': MOUNTING_EXAMPLE}, 0.184),
    ({'mounting_file': MOUNTING_EXAMPLE, 'arm_spacing': 1.0}, 0.184),
])
def test_dual_follower_placement(mappings, expected_y):
    xyz = mount_xyz(expand('omx_dual', 'omx_dual_follower.urdf.xacro', **mappings))
    assert xyz['left'] == pytest.approx([0.0, expected_y, 0.0])
    assert xyz['right'] == pytest.approx([0.0, -expected_y, 0.0])


def test_dual_follower_rejects_non_numeric_spacing():
    with pytest.raises(Exception):
        expand('omx_dual', 'omx_dual_follower.urdf.xacro', arm_spacing='abc')
