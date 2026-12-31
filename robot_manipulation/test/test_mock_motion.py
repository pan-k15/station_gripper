"""MoveIt with the closed-form solver on the mock arm."""
from pathlib import Path
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from robot_manipulation.arm import Arm, ArmError, JOINTS
from robot_manipulation.kinematics import tool_down
from robot_manipulation.moveit_config import named_poses
from robot_manipulation.scene import station_objects
from robot_simulation.layout import inbound_tote, load_station


def generate_test_description():
    def include(package, name, **arguments):
        path = Path(get_package_share_directory(package)) / 'launch' / name
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())
    return LaunchDescription([
        include('robot_simulation', 'station.launch.py', hardware='mock'),
        include('robot_manipulation', 'manipulation.launch.py', hardware='mock', detector='false'),
        launch_testing.actions.ReadyToTest()])


class TestMockMotion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_mock_motion')
        cls.arm = Arm(cls.node, 0.5)
        cls.executor = MultiThreadedExecutor(num_threads=4)
        cls.executor.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.executor.spin)
        cls.spin.start()
        cls.arm.wait_ready()
        cls.arm.add_objects(station_objects(load_station()))
        cls.tote = inbound_tote(load_station())

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.spin.join()
        rclpy.shutdown()

    def joints(self):
        return np.array([self.arm.joints[j] for j in JOINTS])

    def test_1_named_poses(self):
        for name in ('home', 'scan_inbound', 'above_outbound', 'stow', 'home'):
            self.arm.move_to(named_poses()[name])
            time.sleep(0.1)
            np.testing.assert_allclose(self.joints(), named_poses()[name], atol=0.002, err_msg=name)

    def test_2_inverse_keeps_away_from_the_tote(self):
        t = self.tote
        self.assertIsNotNone(self.arm.inverse((t.x, t.y, t.floor + 0.1), tool_down(0)))
        in_wall = (t.x - t.size[0] / 2, t.y, t.floor + 0.1)
        self.assertIsNone(self.arm.inverse(in_wall, tool_down(0)))
        self.assertIsNotNone(self.arm.inverse(in_wall, tool_down(0), avoid=False))

    def test_3_straight_line_and_its_speed(self):
        t, turn = self.tote, tool_down(0)
        self.arm.move_to(self.arm.inverse((t.x, t.y, t.top + 0.08), turn))
        path = self.arm.line([(t.x, t.y, t.floor + 0.1)], turn, 0.3)
        points = path.joint_trajectory.points
        xyz = np.array([self.arm.chain.pose(dict(zip(JOINTS, p.positions)))[1] for p in points])
        s = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points]
        self.assertLess(np.abs(xyz[:, :2] - [t.x, t.y]).max(), 0.001)
        self.assertLess((np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.diff(s)).max(), 0.301)
        self.arm.execute(path)
        self.assertIsNone(self.arm.line([(t.x + 0.25, t.y, t.floor + 0.1)], turn, 0.3))

    def test_4_plans_from_a_joint_limit(self):
        limit = self.arm.chain.limits['joint5'][1]
        self.arm.move_to([0.0, -0.3, 1.2, 0.0, limit, 0.0])
        self.arm.joints['joint5'] = limit + 0.005       # as measured now and then
        self.arm.plan_to(named_poses()['home'])
        self.arm.joints['joint5'] = limit + 0.05
        with self.assertRaises(ArmError):
            self.arm._state()
