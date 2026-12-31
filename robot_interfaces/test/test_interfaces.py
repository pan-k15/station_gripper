"""Send every interface over real ROS 2 middleware once."""
import time

from action_msgs.msg import GoalStatus
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import SingleThreadedExecutor
from robot_interfaces.action import StationPick
from robot_interfaces.msg import VacuumState
from robot_interfaces.srv import DetectItem, SetVacuum

TIMEOUT = 10.0


@pytest.fixture
def ros():
    rclpy.init()
    node = rclpy.create_node('test_interfaces')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    yield node, executor
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def spin_until(executor, done):
    end = time.monotonic() + TIMEOUT
    while not done():
        assert time.monotonic() < end, 'timeout'
        executor.spin_once(timeout_sec=0.1)


def call(executor, future):
    spin_until(executor, future.done)
    return future.result()


def test_station_pick(ros):
    node, executor = ros
    states = [StationPick.Feedback.STATE_WAITING_TOTE, StationPick.Feedback.STATE_DETECTING,
              StationPick.Feedback.STATE_PICKING, StationPick.Feedback.STATE_PLACING,
              StationPick.Feedback.STATE_PAUSED_SAFETY]
    assert states == ['WAITING_TOTE', 'DETECTING', 'PICKING', 'PLACING', 'PAUSED_SAFETY']
    received = []

    def execute(handle):
        received.append(handle.request)
        for i, state in enumerate(states):
            handle.publish_feedback(StationPick.Feedback(state=state, picked_so_far=i))
        handle.succeed()
        return StationPick.Result(picked=handle.request.count, message='done')

    server = ActionServer(node, StationPick, 'test_station_pick', execute)
    client = ActionClient(node, StationPick, 'test_station_pick')
    spin_until(executor, client.server_is_ready)
    feedback = []
    goal = StationPick.Goal(item_class='box_small', count=3)
    handle = call(executor, client.send_goal_async(
        goal, feedback_callback=lambda m: feedback.append(m.feedback)))
    assert handle.accepted
    # rclpy drops feedback that is still queued when the result arrives, so read the feedback first
    spin_until(executor, lambda: len(feedback) == len(states))
    reply = call(executor, handle.get_result_async())

    assert (received[0].item_class, received[0].count) == ('box_small', 3)
    # defaults when the caller leaves them out
    assert received[0].source == StationPick.Goal.SOURCE_INBOUND == 'inbound'
    assert received[0].target == StationPick.Goal.TARGET_OUTBOUND == 'outbound'
    assert reply.status == GoalStatus.STATUS_SUCCEEDED
    assert (reply.result.picked, reply.result.message) == (3, 'done')
    assert [(f.state, f.picked_so_far) for f in feedback] == list(zip(states, range(5)))
    client.destroy()
    server.destroy()


def test_set_vacuum(ros):
    node, executor = ros
    assert (SetVacuum.Request.OFF, SetVacuum.Request.GRIP, SetVacuum.Request.RELEASE) == (0, 1, 2)

    def serve(request, response):
        response.success = request.command == SetVacuum.Request.GRIP
        return response

    node.create_service(SetVacuum, 'test_set_vacuum', serve)
    client = node.create_client(SetVacuum, 'test_set_vacuum')
    spin_until(executor, client.service_is_ready)
    assert call(executor, client.call_async(SetVacuum.Request(command=1))).success
    assert not call(executor, client.call_async(SetVacuum.Request())).success


def test_detect_item(ros):
    node, executor = ros

    def serve(request, response):
        response.success = request.item_class == 'pouch'
        response.suction_pose.header.frame_id = 'base_link'
        response.suction_pose.pose.position.x = 0.5
        response.patch_length = 0.08
        return response

    node.create_service(DetectItem, 'test_detect_item', serve)
    client = node.create_client(DetectItem, 'test_detect_item')
    spin_until(executor, client.service_is_ready)
    reply = call(executor, client.call_async(DetectItem.Request(item_class='pouch')))
    assert reply.success and reply.suction_pose.header.frame_id == 'base_link'
    assert reply.suction_pose.pose.position.x == 0.5
    assert reply.patch_length == pytest.approx(0.08)


def test_vacuum_state(ros):
    node, executor = ros
    got = []
    node.create_subscription(VacuumState, 'test_vacuum_state', got.append, 10)
    pub = node.create_publisher(VacuumState, 'test_vacuum_state', 10)
    spin_until(executor, lambda: pub.get_subscription_count() == 1)
    pub.publish(VacuumState(vacuum_on=True, pressure_kpa=-60.0, gripped=True))
    spin_until(executor, lambda: got)
    assert got[0].vacuum_on and got[0].gripped and not got[0].release_on
    assert got[0].pressure_kpa == -60.0
