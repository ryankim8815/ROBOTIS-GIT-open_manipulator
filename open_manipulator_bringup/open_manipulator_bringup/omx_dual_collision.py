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
Inter-arm clearance for the dual OMX description (no ROS dependencies).

Each arm is approximated by capsules (segment + radius) defined in link frames. Forward
kinematics come from the robot description, so the result follows the configured arm
placement (arm_spacing / mounting_file).
"""

import math

import numpy as np
from urdf_parser_py.urdf import URDF
from urdf_parser_py.xml_reflection import core as urdf_xml_core


def _rotation(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


def _origin_transform(origin):
    """Return the homogeneous transform of a URDF <origin> (rpy = fixed-axis XYZ)."""
    transform = np.eye(4)
    if origin is None:
        return transform
    roll, pitch, yaw = origin.rpy if origin.rpy else (0.0, 0.0, 0.0)
    transform[:3, :3] = (
        _rotation((0, 0, 1), yaw) @ _rotation((0, 1, 0), pitch) @ _rotation((1, 0, 0), roll))
    transform[:3, 3] = origin.xyz if origin.xyz else (0.0, 0.0, 0.0)
    return transform


def segment_distance(p1, q1, p2, q2):
    """Return the minimum distance between segments p1-q1 and p2-q2."""
    p1, q1, p2, q2 = (np.asarray(v, dtype=float) for v in (p1, q1, p2, q2))
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    eps = 1e-12
    if a <= eps and e <= eps:
        return float(np.linalg.norm(r))
    if a <= eps:
        s, t = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = d1 @ r
        if e <= eps:
            s, t = min(max(-c / a, 0.0), 1.0), 0.0
        else:
            b = d1 @ d2
            denom = a * e - b * b
            s = min(max((b * f - c * e) / denom, 0.0), 1.0) if denom > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = min(max(-c / a, 0.0), 1.0), 0.0
            elif t > 1.0:
                s, t = min(max((b - c) / a, 0.0), 1.0), 1.0
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def parse_segments(entries):
    """
    Parse capsule definitions 'name link x1 y1 z1 x2 y2 z2 radius'.

    The link name has no left_/right_ prefix; it is applied per arm.
    """
    segments = []
    for entry in entries:
        fields = entry.split()
        if len(fields) != 9:
            raise ValueError(
                f'capsule needs 9 fields (name link x1 y1 z1 x2 y2 z2 radius): {entry!r}')
        values = [float(v) for v in fields[2:]]
        if values[6] < 0.0:
            raise ValueError(f'capsule radius must be >= 0: {entry!r}')
        segments.append((fields[0], fields[1], np.array(values[0:3]), np.array(values[3:6]),
                         values[6]))
    return segments


class DualArmClearance:
    """Minimum clearance between the capsules of two prefixed arms in one description."""

    def __init__(self, robot_description, segment_entries, sides=('left', 'right'),
                 fixed_capsules=('base',)):
        # ros2_control and collision materials are not URDF tags known to urdf_parser_py;
        # silence its warnings while parsing.
        previous_handler = urdf_xml_core.on_error
        urdf_xml_core.on_error = lambda message: None
        try:
            self._robot = URDF.from_xml_string(robot_description)
        finally:
            urdf_xml_core.on_error = previous_handler
        self._sides = sides
        self._segments = parse_segments(segment_entries)
        self._fixed = set(fixed_capsules)
        self._joints = {j.name: j for j in self._robot.joints}
        for side in sides:
            for _, link, *_ in self._segments:
                if f'{side}_{link}' not in self._robot.link_map:
                    raise ValueError(f'link {side}_{link} not in robot description')
        self.required_joints = sorted(
            {j.name for j in self._robot.joints
             if j.type in ('revolute', 'continuous', 'prismatic') and j.mimic is None
             and any(j.name.startswith(f'{s}_') for s in sides)
             and self._is_on_capsule_chain(j.name)})

    def _is_on_capsule_chain(self, joint_name):
        """Return True if the joint moves a link that carries a capsule."""
        links = {f'{side}_{link}' for side in self._sides for _, link, *_ in self._segments}
        for link in links:
            for name in self._robot.get_chain(self._robot.get_root(), link, links=False):
                if name == joint_name:
                    return True
        return False

    def _link_transform(self, link, positions, cache):
        if link in cache:
            return cache[link]
        if link not in self._robot.parent_map:
            cache[link] = np.eye(4)
            return cache[link]
        joint_name, parent = self._robot.parent_map[link]
        joint = self._joints[joint_name]
        transform = self._link_transform(parent, positions, cache)
        transform = transform @ _origin_transform(joint.origin)
        if joint.type in ('revolute', 'continuous', 'prismatic'):
            if joint.mimic is not None:
                value = (positions.get(joint.mimic.joint, 0.0) * (joint.mimic.multiplier or 1.0)
                         + (joint.mimic.offset or 0.0))
            else:
                value = positions[joint_name]
            axis = joint.axis if joint.axis else (1.0, 0.0, 0.0)
            motion = np.eye(4)
            if joint.type == 'prismatic':
                motion[:3, 3] = np.asarray(axis, dtype=float) * value
            else:
                motion[:3, :3] = _rotation(axis, value)
            transform = transform @ motion
        cache[link] = transform
        return transform

    def capsules(self, positions):
        """World-frame capsules {side: [(name, start, end, radius), ...]}."""
        cache = {}
        result = {}
        for side in self._sides:
            result[side] = []
            for name, link, start, end, radius in self._segments:
                transform = self._link_transform(f'{side}_{link}', positions, cache)
                result[side].append((
                    name,
                    (transform @ np.append(start, 1.0))[:3],
                    (transform @ np.append(end, 1.0))[:3],
                    radius))
        return result

    def clearance(self, positions):
        """
        Return (clearance_m, (left_capsule, right_capsule)) for the closest capsule pair.

        positions maps joint name to position; every name in required_joints must be present.
        Pairs where both capsules are fixed to the bases are skipped.
        """
        missing = [name for name in self.required_joints if name not in positions]
        if missing:
            raise KeyError(f'missing joint positions: {missing}')
        caps = self.capsules(positions)
        left_side, right_side = self._sides
        best = (math.inf, None)
        for name_a, p_a, q_a, r_a in caps[left_side]:
            for name_b, p_b, q_b, r_b in caps[right_side]:
                if name_a in self._fixed and name_b in self._fixed:
                    continue
                value = segment_distance(p_a, q_a, p_b, q_b) - r_a - r_b
                if value < best[0]:
                    best = (value, (name_a, name_b))
        return best


class CollisionLatch:
    """Raise below margin; release only above margin + hysteresis."""

    def __init__(self, margin, hysteresis):
        if margin < 0.0 or hysteresis < 0.0:
            raise ValueError('margin and hysteresis must be >= 0')
        self.margin = margin
        self.hysteresis = hysteresis
        self.active = False

    def update(self, clearance):
        if self.active:
            if clearance > self.margin + self.hysteresis:
                self.active = False
        elif clearance < self.margin:
            self.active = True
        return self.active
