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
Inter-arm collision monitor for the dual OMX follower.

Leader joint states are the commands the followers will track (the joint names match), so
the clearance is evaluated on the follower description with the leader positions. When it
drops below `margin`, /collision_flag is set; the leader joint_trajectory_command_broadcaster
then stops publishing and the followers hold their last pose. The flag is released above
`margin + hysteresis`. The follower's measured clearance is published for diagnostics only.
"""

from open_manipulator_bringup.omx_dual_collision import CollisionLatch
from open_manipulator_bringup.omx_dual_collision import DualArmClearance
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_msgs.msg import Float64


class DualArmCollisionMonitor(Node):

    def __init__(self):
        super().__init__('collision_monitor')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('capsules', [''])
        self.declare_parameter('margin', 0.06)
        self.declare_parameter('hysteresis', 0.02)
        self.declare_parameter('command_joint_states_topic', '/leader/joint_states')
        self.declare_parameter('state_joint_states_topic', '/follower/joint_states')
        self.declare_parameter('collision_topic', '/collision_flag')
        self.declare_parameter('publish_period', 0.1)

        description = self.get_parameter('robot_description').value
        if not description:
            raise RuntimeError('robot_description parameter is empty')
        capsules = [c for c in self.get_parameter('capsules').value if c.strip()]
        self.model = DualArmClearance(description, capsules)
        self.latch = CollisionLatch(
            self.get_parameter('margin').value, self.get_parameter('hysteresis').value)
        self.command_positions = {}
        self.state_positions = {}

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.flag_pub = self.create_publisher(
            Bool, self.get_parameter('collision_topic').value, latched)
        self.command_clearance_pub = self.create_publisher(Float64, '~/command_clearance', 10)
        self.state_clearance_pub = self.create_publisher(Float64, '~/state_clearance', 10)
        self.create_subscription(
            JointState, self.get_parameter('command_joint_states_topic').value,
            self.command_callback, 10)
        self.create_subscription(
            JointState, self.get_parameter('state_joint_states_topic').value,
            self.state_callback, 10)
        self.create_timer(self.get_parameter('publish_period').value, self.publish_flag)

        self.get_logger().info(
            f'Inter-arm collision monitor: {len(capsules)} capsules per arm, '
            f'margin {self.latch.margin} m, hysteresis {self.latch.hysteresis} m')

    def _clearance(self, positions, msg):
        positions.update(zip(msg.name, msg.position))
        try:
            return self.model.clearance(positions)
        except KeyError:
            return None

    def command_callback(self, msg):
        result = self._clearance(self.command_positions, msg)
        if result is None:
            return
        clearance, pair = result
        self.command_clearance_pub.publish(Float64(data=clearance))
        was_active = self.latch.active
        if self.latch.update(clearance) != was_active:
            if self.latch.active:
                self.get_logger().warn(
                    f'Arms too close ({clearance:.3f} m, {pair[0]} / {pair[1]}): '
                    'leader commands stopped')
            else:
                self.get_logger().info(f'Clearance restored ({clearance:.3f} m)')
            self.publish_flag()

    def state_callback(self, msg):
        result = self._clearance(self.state_positions, msg)
        if result is not None:
            self.state_clearance_pub.publish(Float64(data=result[0]))

    def publish_flag(self):
        self.flag_pub.publish(Bool(data=self.latch.active))


def main(args=None):
    rclpy.init(args=args)
    node = DualArmCollisionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
