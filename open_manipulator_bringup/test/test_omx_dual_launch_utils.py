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

"""Tests for the argument checks shared by the dual OMX launch files."""

import os

from open_manipulator_bringup.omx_dual import check_ports
from open_manipulator_bringup.omx_dual import DEFAULT_ARM_SPACING
from open_manipulator_bringup.omx_dual import placement_text
from open_manipulator_bringup.omx_dual import resolve_arm_spacing
import pytest


def test_ports_not_required_in_mock_mode():
    check_ports('test', '', '', use_mock_hardware=True)


@pytest.mark.parametrize('left, right, message', [
    ('', '', 'left_port and right_port required'),
    ('/dev/a', '', 'right_port required'),
    ('', '/dev/b', 'left_port required'),
])
def test_missing_ports_rejected(left, right, message):
    with pytest.raises(RuntimeError, match=message):
        check_ports('test', left, right, use_mock_hardware=False)


def test_ports_resolving_to_same_device_rejected(tmp_path):
    link = tmp_path / 'alias'
    os.symlink(os.devnull, link)
    with pytest.raises(RuntimeError, match='same device'):
        check_ports('test', str(link), os.devnull, use_mock_hardware=False)


def test_distinct_ports_accepted():
    check_ports('test', '/dev/omx_a_follower', '/dev/omx_b_follower', use_mock_hardware=False)


@pytest.mark.parametrize('value, expected', [
    ('', DEFAULT_ARM_SPACING),
    ('  ', DEFAULT_ARM_SPACING),
    ('0.30', '0.30'),
    (' 0.42 ', '0.42'),
])
def test_resolve_arm_spacing(value, expected):
    assert resolve_arm_spacing('test', value) == expected


@pytest.mark.parametrize('value, message', [
    ('abc', 'must be a number'),
    ('0', 'greater than 0'),
    ('-0.1', 'greater than 0'),
])
def test_invalid_arm_spacing_rejected(value, message):
    with pytest.raises(RuntimeError, match=message):
        resolve_arm_spacing('test', value)


def test_placement_text():
    assert placement_text('0.42', '') == 'arm_spacing=0.42 m (y = +/-0.21 m)'
    assert 'arm_spacing ignored' in placement_text('0.42', '/tmp/mounting.yaml')
