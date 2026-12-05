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

"""Goal response handling of joint_trajectory_executor without a running ROS graph."""

from open_manipulator_bringup.joint_trajectory_executor import JointTrajectoryExecutor


class FakeLogger:

    def info(self, message):
        pass


class FakeGoalHandle:

    def __init__(self, accepted=True):
        self.accepted = accepted


class FakeFuture:

    def __init__(self, goal_handle):
        self._goal_handle = goal_handle

    def result(self):
        return self._goal_handle


def make_executor(current_step):
    # Bypass Node.__init__ (no rclpy context needed); only the fields used by the callback.
    executor = JointTrajectoryExecutor.__new__(JointTrajectoryExecutor)
    executor.current_step = current_step
    executor.goal_handle = None
    executor.goal_pending = True
    executor.get_logger = FakeLogger
    return executor


def test_response_for_current_step_is_kept():
    executor = make_executor(current_step=1)
    handle = FakeGoalHandle()
    executor.goal_response_callback(FakeFuture(handle), step=1)
    assert executor.goal_handle is handle
    assert executor.goal_pending is False


def test_stale_response_is_ignored():
    """A step reached before its goal response arrived must not block the next step."""
    executor = make_executor(current_step=1)
    executor.goal_response_callback(FakeFuture(FakeGoalHandle()), step=0)
    assert executor.goal_handle is None
    assert executor.goal_pending is False


def test_rejected_goal_is_not_kept():
    executor = make_executor(current_step=0)
    executor.goal_response_callback(FakeFuture(FakeGoalHandle(accepted=False)), step=0)
    assert executor.goal_handle is None
    assert executor.goal_pending is False


def test_callback_without_step_keeps_previous_behaviour():
    executor = make_executor(current_step=3)
    handle = FakeGoalHandle()
    executor.goal_response_callback(FakeFuture(handle))
    assert executor.goal_handle is handle
