"""ros2_control_node with the arm on the mock bus, and helpers to drive it."""
from pathlib import Path
import time

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import (
    ListControllers, ListHardwareComponents, SetHardwareComponentState,
    SwitchController)
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
import xacro

HERE = Path(__file__).resolve().parent
JOINTS = [f'joint{i}' for i in range(1, 7)]


def description(**mappings):
    urdf = xacro.process_file(str(HERE / 'mock_arm.urdf.xacro'), mappings=mappings).toxml()
    control = Node(package='controller_manager', executable='ros2_control_node',
                   parameters=[str(HERE / 'controllers.yaml')], output='both')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        control,
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'arm_controller']),
        ReadyToTest(),
    ]), {'control': control}


class Arm:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('test_arm')
        self.joints = {}
        self.node.create_subscription(JointState, 'joint_states', self._on_joints, 10)
        self.move = ActionClient(
            self.node, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        self.list = self.node.create_client(
            ListHardwareComponents, 'controller_manager/list_hardware_components')
        self.controllers = self.node.create_client(
            ListControllers, 'controller_manager/list_controllers')
        self.set = self.node.create_client(
            SetHardwareComponentState, 'controller_manager/set_hardware_component_state')

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def _on_joints(self, msg):
        self.joints = {n: (p, v, e) for n, p, v, e in
                       zip(msg.name, msg.position, msg.velocity, msg.effort)}

    def wait(self, done, timeout, what):
        end = time.monotonic() + timeout
        while not done():
            assert time.monotonic() < end, f'timeout: {what}'
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, future, timeout=5.0):
        self.wait(future.done, timeout, 'reply')
        return future.result()

    def wait_ready(self):
        self.wait(lambda: self.joints and self.move.server_is_ready(), 30, 'controllers')
        # the action server is there before the controller accepts goals
        self.wait(self._controllers_active, 30, 'active controllers')

    def _controllers_active(self):
        found = self.call(self.controllers.call_async(ListControllers.Request())).controller
        return len(found) == 2 and all(c.state == 'active' for c in found)

    def state(self):
        self.wait(self.list.service_is_ready, 5, 'controller_manager')
        reply = self.call(self.list.call_async(ListHardwareComponents.Request()))
        return reply.component[0].state.label

    def set_state(self, label):
        request = SetHardwareComponentState.Request(name='station_arm')
        request.target_state.label = label
        return self.call(self.set.call_async(request))

    def send(self, position, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(positions=[float(p) for p in position], velocities=[0.0] * 6)
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int(seconds % 1 * 1e9)
        goal.trajectory.points = [point]
        handle = self.call(self.move.send_goal_async(goal))
        assert handle.accepted
        return handle.get_result_async()

    def controller_states(self):
        found = self.call(self.controllers.call_async(ListControllers.Request())).controller
        return {c.name: c.state for c in found}

    def assert_restart_is_still(self):
        """Activate the arm again: whatever the controllers were doing, it must not move."""
        if self.state() == 'unconfigured':
            assert self.set_state('inactive').ok
        assert self.set_state('active').ok
        self.joints = {}
        # only now: after a fault the controller manager stops the controllers a moment later
        states = self.controller_states()
        print('controllers after the restart:', states)
        broadcaster = states['joint_state_broadcaster']
        if broadcaster != 'active':
            self.switch(['joint_state_broadcaster'], [])
        self.wait(lambda: self.joints, 5, 'joint states')
        before = self.position()
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            moved = max(abs(a - b) for a, b in zip(self.position(), before))
            assert moved < 1e-4, f'moved {moved} rad after the restart'

    def switch(self, start, stop):
        client = self.node.create_client(SwitchController, 'controller_manager/switch_controller')
        self.wait(client.service_is_ready, 5, 'switch_controller')
        request = SwitchController.Request(
            activate_controllers=start, deactivate_controllers=stop,
            strictness=SwitchController.Request.STRICT)
        assert self.call(client.call_async(request)).ok, f'switch {start} {stop}'

    def assert_can_move_again(self):
        """Restart the trajectory controller, then a normal move works."""
        if self.controller_states()['arm_controller'] == 'active':
            self.switch([], ['arm_controller'])
        self.switch(['arm_controller'], [])
        goal = [p + 0.1 for p in self.position()]
        self.call(self.send(goal, 1.0), 10)
        self.wait(lambda: max(abs(a - b) for a, b in zip(self.position(), goal)) < 1e-3,
                  2, 'move after the restart')

    def position(self):
        return [self.joints[j][0] for j in JOINTS]
