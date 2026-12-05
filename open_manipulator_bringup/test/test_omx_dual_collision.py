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

"""Tests for the inter-arm clearance model used by omx_dual_collision_monitor."""

import math
import os

from ament_index_python.packages import get_package_share_directory
import numpy as np
from open_manipulator_bringup.omx_dual_collision import CollisionLatch
from open_manipulator_bringup.omx_dual_collision import DualArmClearance
from open_manipulator_bringup.omx_dual_collision import parse_segments
from open_manipulator_bringup.omx_dual_collision import segment_distance
import pytest
import xacro
import yaml

BRINGUP = get_package_share_directory('open_manipulator_bringup')
DESCRIPTION = get_package_share_directory('open_manipulator_description')


def load_capsules():
    path = os.path.join(BRINGUP, 'config', 'omx_dual_follower_ai', 'collision_monitor.yaml')
    with open(path) as f:
        return yaml.safe_load(f)['/**/collision_monitor']['ros__parameters']['capsules']


def follower_model(**mappings):
    path = os.path.join(DESCRIPTION, 'urdf', 'omx_dual', 'omx_dual_follower.urdf.xacro')
    mappings = {'use_mock_hardware': 'true', **{k: str(v) for k, v in mappings.items()}}
    return DualArmClearance(xacro.process_file(path, mappings=mappings).toxml(), load_capsules())


def pose(left=(0.0,) * 5, right=(0.0,) * 5):
    positions = {}
    for side, values in (('left', left), ('right', right)):
        positions.update({f'{side}_joint{i + 1}': v for i, v in enumerate(values)})
        positions[f'{side}_gripper_joint_1'] = 0.0
    return positions


@pytest.mark.parametrize('segments, expected', [
    (((0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)), 1.0),       # parallel
    (((0, 0, 0), (1, 0, 0), (0.5, -1, 1), (0.5, 1, 1)), 1.0),  # crossing at different heights
    (((0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)), 1.0),       # collinear, apart
    (((0, 0, 0), (0, 0, 0), (0, 3, 4), (0, 3, 4)), 5.0),       # two points
    (((0, 0, 0), (1, 0, 0), (0.5, 0, 0), (0.5, 0, 0)), 0.0),   # point on segment
])
def test_segment_distance(segments, expected):
    assert segment_distance(*segments) == pytest.approx(expected)


def test_parse_segments_rejects_bad_entries():
    with pytest.raises(ValueError):
        parse_segments(['too few fields'])
    with pytest.raises(ValueError):
        parse_segments(['c link0 0 0 0 0 0 0 -0.1'])


def test_forward_kinematics_matches_description():
    """End of the gripper capsule equals end_effector_link (from the URDF offsets)."""
    caps = follower_model().capsules(pose())
    gripper = {name: (p, q) for name, p, q, _ in caps['left']}['gripper']
    x = -0.01125 + 0.0415 + 0.162 + 0.0287 + 0.09193
    z = 0.034 + 0.0635 + 0.11315
    assert gripper[1] == pytest.approx(np.array([x, 0.184 - 0.0016, z]), abs=1e-6)


def test_required_joints_are_the_arm_joints():
    model = follower_model()
    expected = sorted(f'{s}_joint{i}' for s in ('left', 'right') for i in range(1, 6))
    assert model.required_joints == expected


def test_default_pose_is_clear():
    clearance, _ = follower_model().clearance(pose())
    assert clearance > 0.1


def test_arms_turned_towards_each_other_collide():
    # joint1 rotates about +Z: the left arm (+y) turns to -y, the right arm (-y) to +y.
    clearance, pair = follower_model().clearance(
        pose(left=(-math.pi / 2, 0, 0, 0, 0), right=(math.pi / 2, 0, 0, 0, 0)))
    assert clearance < 0.0
    assert pair is not None


def test_spacing_changes_clearance():
    reach_in = pose(left=(-math.pi / 2, 0, 0, 0, 0), right=(math.pi / 2, 0, 0, 0, 0))
    near, _ = follower_model(arm_spacing=0.6).clearance(reach_in)
    far, _ = follower_model(arm_spacing=1.2).clearance(reach_in)
    assert near < far
    assert far > 0.1


def test_missing_joint_raises():
    positions = pose()
    del positions['right_joint3']
    with pytest.raises(KeyError):
        follower_model().clearance(positions)


def test_latch_hysteresis():
    latch = CollisionLatch(margin=0.02, hysteresis=0.02)
    assert latch.update(0.10) is False
    assert latch.update(0.01) is True      # below margin -> raise
    assert latch.update(0.03) is True      # between margin and margin + hysteresis -> hold
    assert latch.update(0.05) is False     # above margin + hysteresis -> release


def test_latch_rejects_negative_values():
    with pytest.raises(ValueError):
        CollisionLatch(margin=-0.01, hysteresis=0.0)
