"""Activate, move, deactivate the mock arm through ros2_control and check the brake order."""
from pathlib import Path
import sys
import unittest

from control_msgs.action import FollowJointTrajectory
import launch_testing.markers
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mock_system import Arm, description  # noqa: E402

POSES = [[0.0, 0.5, 1.0, 0.0, 0.6, 0.0], [1.0, 0.8, 1.2, 0.3, 1.1, -0.5], [0.0] * 6]


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return description()


class TestMockSystem(unittest.TestCase):

    def test_move_and_deactivate(self, proc_output):
        arm = Arm()
        self.addCleanup(arm.close)
        arm.wait_ready()
        self.assertEqual(arm.state(), 'active')
        for pose in POSES:
            result = arm.call(arm.send(pose, 1.5), 10).result
            self.assertEqual(result.error_code, FollowJointTrajectory.Result.SUCCESSFUL,
                             result.error_string)
            arm.wait(lambda: max(abs(a - b) for a, b in zip(arm.position(), pose)) < 1e-3,
                     2, f'pose {pose}, at {arm.position()}')
            if pose[1]:
                self.assertGreater(abs(arm.joints['joint2'][2]), 5.0)     # gravity shows as effort

        # stop in the middle of a move
        arm.send([0.0, 1.0, 0.0, 0.0, 0.0, 0.0], 3.0)
        arm.wait(lambda: arm.position()[1] > 0.2, 5, 'motion')
        self.assertTrue(arm.set_state('inactive').ok)
        self.assertEqual(arm.state(), 'inactive')

        arm.assert_restart_is_still()
        arm.assert_can_move_again()

        text = ''.join(e.text.decode() for e in proc_output)
        order = ['drives on', 'hold torque commanded', 'brake joint2 released',
                 'brake joint3 released', 'active', 'brake joint2 engaged',
                 'brake joint3 engaged', 'drives off']
        at = 0
        for step in order:
            at = text.find(f'{step}\x1b' if f'{step}\x1b' in text else f'{step}\n', at)
            self.assertGreaterEqual(at, 0, f'"{step}" is missing or out of order in:\n{text}')
