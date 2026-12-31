"""The whole station in Gazebo: sensors, totes, vacuum, speed scaling and light curtains."""
import time
import unittest

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import SpeedScalingFactor
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
import launch_testing.markers
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from robot_interfaces.msg import VacuumState
from robot_interfaces.srv import SetVacuum
from robot_simulation.gz_world import GzWorld
from robot_simulation.layout import inbound_tote, load_items, load_station
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'joint{i}' for i in range(1, 7)]
STATION, ITEMS = load_station(), load_items()
ABOVE = 1.02                                            # m, 1.10 is out of reach over the far items
SPEED = 0.9                                             # rad/s, below the limits of all joints


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return LaunchDescription([
        IncludeLaunchDescription(PathJoinSubstitution(
            [FindPackageShare('robot_simulation'), 'launch', 'station.launch.py'])),
        ReadyToTest()])


def tool_down(x, y, z, yaw=0.0):
    """
    Joint angles, elbow up, for suction_tcp at x, y, z pointing straight down.

    The wrist camera sits 0.12 m beside the tool. Near the -Y end of the inbound tote it would hit the
    end wall, so there the wrist is turned over and the camera is on the other side.
    """
    rho, h = np.hypot(x, y), z + 0.173 - STATION['pedestal']['height'] - 0.16
    q1 = np.arctan2(y, x)
    q3 = np.arccos((rho ** 2 + h ** 2) / (2 * 0.35 ** 2) - 1)
    q2 = np.arctan2(rho, h) - q3 / 2
    q5 = np.pi - q2 - q3
    if y < inbound_tote(STATION).y - 0.1:
        return [q1, q2, q3, np.pi, -q5, q1 - yaw - np.pi]
    return [q1, q2, q3, 0.0, q5, q1 - yaw]


class TestStation(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_station', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        cls.last = {}
        for name, kind, qos in (
                ('joint_states', JointState, 10), ('vacuum/state', VacuumState, 10),
                ('inbound/tote_present', Bool, 10),
                ('light_curtain/left/broken', Bool, 10), ('light_curtain/right/broken', Bool, 10),
                ('wrist_camera/image', Image, qos_profile_sensor_data),
                ('wrist_camera/depth_image', Image, qos_profile_sensor_data),
                ('wrist_camera/camera_info', CameraInfo, qos_profile_sensor_data)):
            cls.node.create_subscription(
                kind, name, lambda m, n=name: cls.last.__setitem__(n, m), qos)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.scaling = cls.node.create_publisher(SpeedScalingFactor, 'speed_scaling', latched)
        cls.belt = cls.node.create_publisher(Float64, 'conveyor/cmd_vel', 10)
        cls.move = ActionClient(
            cls.node, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        cls.world = GzWorld()

    @classmethod
    def tearDownClass(cls):
        cls.world.close()
        cls.node.destroy_node()
        rclpy.shutdown()

    def now(self):
        """Seconds of the simulation: on a busy computer it runs slower than the clock on the wall."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def wait(self, done, timeout, what):
        end, wall = self.now() + timeout, time.monotonic() + timeout + 60
        while not done():
            self.assertLess(self.now(), end, f'timeout: {what}')
            self.assertLess(time.monotonic(), wall, f'the simulation hangs: {what}')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def pause(self, seconds):
        end, wall = self.now() + seconds, time.monotonic() + seconds + 60
        while self.now() < end:
            self.assertLess(time.monotonic(), wall, 'the simulation hangs')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def call(self, kind, name, request):
        client = self.node.create_client(kind, name)
        self.wait(client.service_is_ready, 20, name)
        future = client.call_async(request)
        self.wait(future.done, 10, name)
        self.assertTrue(future.result().success, future.result().message)

    def joints(self):
        m = self.last['joint_states']
        return np.array([m.position[m.name.index(j)] for j in JOINTS])

    def start(self, points):
        """Send a trajectory through joint space points, return the result future."""
        goal, at, t = FollowJointTrajectory.Goal(), self.joints(), 0.0
        goal.trajectory.joint_names = JOINTS
        for q in points:
            t += max(np.abs(np.array(q) - at).max() / SPEED * 1.5, 0.2)
            point = JointTrajectoryPoint(positions=[float(v) for v in q], velocities=[0.0] * 6)
            point.time_from_start.sec, point.time_from_start.nanosec = int(t), int(t % 1 * 1e9)
            goal.trajectory.points.append(point)
            at = np.array(q)
        return self.send(goal)

    def send(self, goal):
        future = self.move.send_goal_async(goal)
        self.wait(future.done, 5, 'goal')
        self.assertTrue(future.result().accepted)
        return future.result().get_result_async()

    def line(self, x, y, z0, z1):
        """Straight down or up, at 0.15 m/s on average."""
        goal, n = FollowJointTrajectory.Goal(), 20
        goal.trajectory.joint_names = JOINTS
        for i in range(1, n + 1):
            u, t = i / n, i / n * abs(z1 - z0) / 0.15
            q = tool_down(x, y, z0 + (z1 - z0) * (3 * u ** 2 - 2 * u ** 3))
            point = JointTrajectoryPoint(positions=[float(v) for v in q])
            point.time_from_start.sec, point.time_from_start.nanosec = int(t), int(t % 1 * 1e9)
            goal.trajectory.points.append(point)
        self.go(goal=goal)

    def go(self, *points, goal=None):
        future = self.send(goal) if goal else self.start(points)
        self.wait(future.done, 60, 'motion')
        result = future.result().result
        self.assertEqual(result.error_code, 0, result.error_string)

    def items(self):
        return self.world.poses('item_')

    def test_1_starts(self):
        self.wait(lambda: 'joint_states' in self.last and self.move.server_is_ready(), 60, 'arm')
        self.pause(1.0)
        t0, w0 = self.node.get_clock().now().nanoseconds, time.monotonic()
        self.pause(3.0)
        factor = (self.node.get_clock().now().nanoseconds - t0) * 1e-9 / (time.monotonic() - w0)
        print(f'real time factor {factor:.2f}')
        self.assertLess(np.abs(self.joints()).max(), 0.01)      # stands straight up

    def test_2_camera(self):
        names = ['wrist_camera/' + n for n in ('image', 'depth_image', 'camera_info')]
        self.wait(lambda: all(n in self.last for n in names), 20, 'camera')
        for n in names:
            self.assertEqual(self.last[n].header.frame_id, 'wrist_camera_optical_frame')
        self.assertEqual((self.last[names[0]].width, self.last[names[0]].encoding), (640, 'rgb8'))
        self.assertEqual(self.last[names[1]].encoding, '32FC1')

    def test_3_tote_arrives(self):
        self.assertFalse(self.last['inbound/tote_present'].data)
        self.call(Trigger, 'inbound/request_tote', Trigger.Request())
        self.wait(lambda: len(self.items()) == 8, 5, 'items')
        self.pause(1.0)
        self.assertEqual(self.last['vacuum/state'].pressure_kpa, 0.0)
        self.belt.publish(Float64(data=STATION['conveyor']['speed']))
        self.wait(lambda: self.last['inbound/tote_present'].data, 15, 'tote at the stop')
        self.belt.publish(Float64(data=0.0))
        self.pause(1.0)
        tote = inbound_tote(STATION)
        _, p = self.world.poses('tote_in_')['tote_in_1']
        print('tote off its place by', np.round((p - [tote.x, tote.y, tote.z]) * 1e3, 1), 'mm')
        self.assertLess(np.abs(p - [tote.x, tote.y, tote.z]).max(), 0.006)
        for name, (r, q) in self.items().items():
            self.assertTrue(tote.contains(*q), name)
            self.assertGreater(r[2, 2], 0.99, f'{name} fell over')

    def test_4_pick_and_release(self):
        self.call(SetVacuum, 'vacuum/set', SetVacuum.Request(command=SetVacuum.Request.GRIP))
        self.pause(0.5)
        self.assertFalse(self.last['vacuum/state'].gripped)     # nothing under the gripper
        self.assertGreater(self.last['vacuum/state'].pressure_kpa, -1.0)
        self.call(SetVacuum, 'vacuum/set', SetVacuum.Request(command=SetVacuum.Request.OFF))
        for wanted in ITEMS:
            # the one closest to the middle of the tote
            name = min((n for n in self.items() if wanted in n),
                       key=lambda n: abs(self.items()[n][1][1] + 0.022))
            _, p = self.items()[name]
            top = p[2] + ITEMS[wanted]['size'][2] / 2
            self.go(tool_down(p[0], p[1], ABOVE))
            self.line(p[0], p[1], ABOVE, top + 0.002)
            self.call(SetVacuum, 'vacuum/set', SetVacuum.Request(command=SetVacuum.Request.GRIP))
            t = self.now()
            self.wait(lambda: self.last['vacuum/state'].gripped, 0.5, f'grip on {name}')
            print(f'{name}: gripped after {self.now() - t:.2f} s')
            self.line(p[0], p[1], top + 0.002, ABOVE)
            self.pause(0.3)
            self.assertLess(self.last['vacuum/state'].pressure_kpa, -58.0)
            lifted = self.items()[name][1][2] - p[2]
            self.assertAlmostEqual(lifted, ABOVE - top - 0.002, delta=0.01, msg=name)
            self.line(p[0], p[1], ABOVE, top + 0.004)
            self.call(SetVacuum, 'vacuum/set', SetVacuum.Request(command=SetVacuum.Request.RELEASE))
            self.pause(0.15)
            self.assertTrue(self.last['vacuum/state'].release_on)
            self.pause(0.6)
            self.assertFalse(self.last['vacuum/state'].release_on)
            self.assertFalse(self.last['vacuum/state'].gripped)
            self.assertAlmostEqual(self.items()[name][1][2], p[2], delta=0.003, msg=name)
            self.line(p[0], p[1], top + 0.004, ABOVE)
        self.go([0.0] * 6)

    def test_5_speed_scaling(self):
        future = self.start([[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]])
        self.wait(lambda: self.joints()[0] > 0.3, 5, 'motion')
        self.scaling.publish(SpeedScalingFactor(factor=0.0))
        self.pause(0.2)
        held = self.joints()[0]
        self.pause(1.0)
        print(f'moved {abs(self.joints()[0] - held):.4f} rad from 0.2 s after the pause')
        self.assertLess(abs(self.joints()[0] - held), 0.005)
        self.assertFalse(future.done())
        self.scaling.publish(SpeedScalingFactor(factor=1.0))
        self.wait(future.done, 10, 'rest of the motion')
        self.assertEqual(future.result().result.error_code, 0)
        self.assertAlmostEqual(self.joints()[0], 1.0, delta=0.005)

    def test_6_light_curtains(self):
        c = STATION['light_curtains']
        for side in ('left', 'right'):
            topic = f'light_curtain/{side}/broken'
            self.wait(lambda t=topic: t in self.last, 10, topic)
            self.assertFalse(self.last[topic].data)
            a, b = np.array(c[side]['from']), np.array(c[side]['to'])
            for i, (along, z) in enumerate(((0.3, 0.3), (0.5, 0.9), (0.8, 1.2))):
                x, y = a + along * (b - a)
                name = f'intruder_{side}_{i}'
                sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="l">'
                       '<visual name="v"><geometry><box><size>0.1 0.1 0.1</size></box></geometry>'
                       '</visual></link></model></sdf>')
                self.assertTrue(self.world.create([(name, sdf, (x, y, z), (0, 0, 0, 1))]))
                self.wait(lambda t=topic: self.last[t].data, 2, f'{side} broken at {along}, {z}')
                self.assertTrue(self.world.remove([name]))
                self.wait(lambda t=topic: not self.last[t].data, 2, f'{side} clear')

    def test_7_tote_leaves(self):
        self.belt.publish(Float64(data=-STATION['conveyor']['speed']))
        self.wait(lambda: not self.world.poses('tote_in_'), 15, 'tote taken away')
        self.wait(lambda: not self.items(), 5, 'items taken away')
        self.belt.publish(Float64(data=0.0))
        self.pause(0.5)             # the tote feeder sees it a moment later than this test
        self.call(Trigger, 'inbound/request_tote', Trigger.Request())     # room for the next one
