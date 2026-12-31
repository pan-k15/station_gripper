"""Moves the arm through MoveIt's move_group: free moves, straight lines, planning scene."""
import threading

from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
    PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from robot_manipulation.kinematics import Chain, limit_speed, quaternion

GROUP, TCP, WORLD = 'arm', 'suction_tcp', 'world'
JOINTS = [f'joint{i}' for i in range(1, 7)]
LIMIT_TOLERANCE = 0.015     # rad, below allowed_start_tolerance in moveit_config/controllers.yaml
ERRORS = {getattr(MoveItErrorCodes, n): n for n in dir(MoveItErrorCodes) if n.isupper()
          and isinstance(getattr(MoveItErrorCodes, n), int)}


class ArmError(RuntimeError):
    """A plan or a motion failed. The text says why."""


class Cancelled(ArmError):
    """Somebody called Arm.cancel()."""


def pose_message(position, rotation):
    p = Pose()
    p.position.x, p.position.y, p.position.z = map(float, position)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quaternion(rotation)
    return p


class Arm:
    """
    Calls block, so use them from a thread that is not needed to spin the node.

    The node has to spin in a MultiThreadedExecutor.
    """

    def __init__(self, node, max_speed):
        self.node, self.max_speed = node, max_speed
        self.group = ReentrantCallbackGroup()
        self.urdf = self.chain = None
        self.joints = {}
        self._cancel = threading.Event()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            String, 'robot_description', self._on_urdf, latched, callback_group=self.group)
        node.create_subscription(
            JointState, 'joint_states', self._on_joints, 10, callback_group=self.group)

        def service(kind, name):
            return node.create_client(kind, name, callback_group=self.group)
        self._ik = service(GetPositionIK, 'compute_ik')
        self._cartesian = service(GetCartesianPath, 'compute_cartesian_path')
        self._scene = service(ApplyPlanningScene, 'apply_planning_scene')
        self._plan = ActionClient(node, MoveGroup, 'move_action', callback_group=self.group)
        # an empty request cancels every goal of the controller, the arm then holds still
        self._stop = service(CancelGoal, 'arm_controller/follow_joint_trajectory/_action/cancel_goal')
        # not used for moving, only to see that the controller is there
        self._controller = ActionClient(node, FollowJointTrajectory,
                                        'arm_controller/follow_joint_trajectory',
                                        callback_group=self.group)
        self._execute = ActionClient(
            node, ExecuteTrajectory, 'execute_trajectory', callback_group=self.group)

    def _on_urdf(self, message):
        self.urdf, self.chain = message.data, Chain(message.data, TCP)

    def _on_joints(self, message):
        self.joints = dict(zip(message.name, message.position))

    # waiting

    def cancel(self):
        """Stop the running motion and make the blocked call raise Cancelled."""
        self._cancel.set()

    def resume(self):
        self._cancel.clear()

    def check(self):
        if self._cancel.is_set():
            raise Cancelled('cancelled')

    def wait_ready(self, timeout=60.0):
        for client in (self._ik, self._cartesian, self._scene):
            if not client.wait_for_service(timeout):
                raise ArmError(f'no service {client.srv_name}, is move_group running?')
        for client in (self._plan, self._execute):
            if not client.wait_for_server(timeout):
                raise ArmError('no move_group actions')
        if not self._controller.wait_for_server(timeout):
            raise ArmError('arm_controller is not active')
        waited = threading.Event()
        waited.wait(1.0)                        # move_group has to find the controller as well
        for _ in range(int(timeout * 10)):
            if self.chain and set(JOINTS) <= set(self.joints):
                return
            waited.wait(0.1)
        raise ArmError('no robot_description or joint_states')

    def result(self, future, what, timeout=None):
        """Result of a future, or ArmError after timeout [s] (None: as long as it takes)."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        waited = 0.0
        while not done.wait(0.05):
            waited += 0.05
            self.check()
            if timeout is not None and waited > timeout:
                raise ArmError(f'no answer: {what}')
        return future.result()

    def call(self, client, request, timeout=10.0):
        return self.result(client.call_async(request), client.srv_name, timeout)

    # planning

    def inverse(self, position, rotation, seed=None, avoid=True):
        """Joint angles for the TCP, collision-free if avoid, the nearest to seed, or None."""
        request = GetPositionIK.Request()
        r = request.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = GROUP, TCP, avoid
        r.robot_state = self._state(seed)
        r.pose_stamped.header.frame_id = WORLD
        r.pose_stamped.pose = pose_message(position, rotation)
        r.timeout = Duration(nanosec=50_000_000)
        reply = self.call(self._ik, request)
        if reply.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        found = dict(zip(reply.solution.joint_state.name, reply.solution.joint_state.position))
        return [found[j] for j in JOINTS]

    def _state(self, q=None):
        state = RobotState(is_diff=True)            # with the attached item of the planning scene
        if q is None:
            # A joint that stands at its limit is measured a little past it now and then, and MoveIt
            # does not plan from there. J4 is at its limit whenever the wrist is turned over.
            q = []
            for j in JOINTS:
                low, high = self.chain.limits[j]
                near = min(max(self.joints[j], low), high)
                if abs(near - self.joints[j]) > LIMIT_TOLERANCE:
                    raise ArmError(f'{j} is at {self.joints[j]:.3f} rad, outside its limits')
                q.append(near)
        state.joint_state.name, state.joint_state.position = JOINTS, [float(v) for v in q]
        return state

    def plan_to(self, goal, start=None, planners=(('pilz', 'PTP'), ('ompl', 'RRTConnect'))):
        """Trajectory to joint angles, or to a named pose of the SRDF given as {joint: angle}."""
        code = None
        for pipeline, planner in planners:
            request = MoveGroup.Goal()
            request.planning_options.plan_only = True
            request.planning_options.planning_scene_diff.is_diff = True
            request.planning_options.planning_scene_diff.robot_state.is_diff = True
            r = request.request
            r.group_name, r.pipeline_id, r.planner_id = GROUP, pipeline, planner
            r.start_state = self._state(start)
            r.allowed_planning_time, r.num_planning_attempts = 3.0, 1
            r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 1.0
            r.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=j, position=float(v), tolerance_above=1e-4,
                                tolerance_below=1e-4, weight=1.0) for j, v in zip(JOINTS, goal)])]
            handle = self.result(self._plan.send_goal_async(request), 'plan', 10.0)
            if not handle.accepted:
                raise ArmError('move_group refused the planning request')
            result = self.result(handle.get_result_async(), 'plan', 20.0).result
            code = result.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                return result.planned_trajectory
        raise ArmError(f'no path: {ERRORS.get(code, code)}')

    def line(self, waypoints, rotation, speed, start=None):
        """Trajectory of the TCP along straight lines, or None if it cannot follow them to the end."""
        request = GetCartesianPath.Request()
        request.header.frame_id = WORLD
        request.group_name, request.link_name = GROUP, TCP
        request.start_state = self._state(start)
        request.waypoints = [pose_message(p, rotation) for p in waypoints]
        request.max_step, request.avoid_collisions = 0.005, True
        request.revolute_jump_threshold = 0.5       # do not change over to another arm posture
        request.max_velocity_scaling_factor = request.max_acceleration_scaling_factor = 1.0
        request.cartesian_speed_limited_link, request.max_cartesian_speed = TCP, float(speed)
        reply = self.call(self._cartesian, request)
        if reply.fraction < 0.9999:
            return None
        # move_group lets the TCP go up to half as fast again as it was asked for
        limit_speed(self.chain, reply.solution.joint_trajectory, speed)
        return reply.solution

    # moving

    def execute(self, trajectory):
        points = trajectory.joint_trajectory.points
        if len(points) < 2:
            return
        limit_speed(self.chain, trajectory.joint_trajectory, self.max_speed)
        self.check()
        handle = self.result(self._execute.send_goal_async(
            ExecuteTrajectory.Goal(trajectory=trajectory)), 'execute', 10.0)
        if not handle.accepted:
            raise ArmError('move_group refused the trajectory')
        try:
            # no time limit: a broken light curtain may hold the arm
            code = self.result(handle.get_result_async(), 'execute').result.error_code.val
        except Cancelled:
            # move_group does not react to a cancelled goal, so the controller itself has to stop
            self._stop.call_async(CancelGoal.Request())
            raise
        if code != MoveItErrorCodes.SUCCESS:
            raise ArmError(f'the motion failed: {ERRORS.get(code, code)}')

    def move_to(self, goal):
        self.execute(self.plan_to(goal))

    def tcp(self):
        """Rotation matrix and position of suction_tcp in the world."""
        return self.chain.pose(self.joints)

    # planning scene

    def add_objects(self, objects):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = objects
        self._apply(scene)

    def remove_objects(self, names):
        self.add_objects([CollisionObject(id=n, operation=CollisionObject.REMOVE) for n in names])

    def attach(self, item):
        """Fix a collision object, given in suction_tcp, to the gripper."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
            link_name=TCP, object=item, touch_links=[TCP, 'suction_cups', 'gripper_link'])]
        self._apply(scene)

    def detach(self, name):
        """Take an attached object off, and out of the scene."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
            link_name=TCP, object=CollisionObject(id=name, operation=CollisionObject.REMOVE))]
        self._apply(scene)
        self.remove_objects([name])

    def _apply(self, scene):
        if not self.call(self._scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise ArmError('move_group did not take the planning scene')
