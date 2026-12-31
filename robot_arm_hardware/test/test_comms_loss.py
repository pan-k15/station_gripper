"""Silence on the bus while the arm moves: brakes on, hardware down, controller stopped."""
from pathlib import Path
import sys
import unittest

import launch_testing.markers
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mock_system import Arm, description  # noqa: E402


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return description(comms_loss_after='2.0')


class TestCommsLoss(unittest.TestCase):

    def test_brakes_engage(self, proc_output):
        arm = Arm()
        self.addCleanup(arm.close)
        arm.wait_ready()
        self.assertEqual(arm.state(), 'active')
        arm.send([0.5, 1.0, 0.5, 0.0, 0.0, 0.0], 20.0)
        proc_output.assertWaitFor('FAULT: comms loss', timeout=15)
        proc_output.assertWaitFor('drives off', timeout=5)
        text = ''.join(e.text.decode() for e in proc_output)
        last = [text.rfind(s) for s in ('brake joint2 engaged', 'brake joint3 engaged',
                                        'FAULT: comms loss', 'drives off')]
        self.assertEqual(last, sorted(last), text)
        self.assertEqual(arm.state(), 'unconfigured')
        arm.assert_restart_is_still()
        arm.assert_can_move_again()
