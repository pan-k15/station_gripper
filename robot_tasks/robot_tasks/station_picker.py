"""
The station's job: pick items of one class from the inbound tote into the outbound tote.

Action    /station_pick (StationPick)
Services  /station/release_tote (Trigger): send the inbound tote away
          /station/outbound_emptied (Trigger): the outbound tote is empty again
"""
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.action import StationPick
from robot_manipulation.arm import ArmError, Cancelled
from robot_manipulation.pick_pipeline import PickError, PickPipeline
from robot_simulation.layout import load_station
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

F = StationPick.Feedback


class StationPicker(Node):
    def __init__(self):
        super().__init__('station_picker')
        self.p = {k: self.declare_parameter(k, v).value for k, v in {
            'tote_timeout': 60.0, 'release_tote': True, 'release_timeout': 15.0,
            'hardware': 'sim'}.items()}
        self.speed = load_station()['conveyor']['speed']
        self.pipeline = PickPipeline(self)
        self.ready = self.busy = self.present = False
        self.lock = threading.Lock()
        self.goal, self.state, self.picked, self.safety = None, '', 0, 'OK'
        both = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.belt = self.create_publisher(Float64, 'conveyor/cmd_vel', 10)
        self.create_subscription(Bool, 'inbound/tote_present', self._on_present, 10, callback_group=both)
        self.create_subscription(String, 'safety/state', self._on_safety, latched, callback_group=both)
        self.clear = self.create_client(Trigger, 'outbound/clear', callback_group=both)
        services = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, 'station/release_tote', self._on_release, callback_group=services)
        self.create_service(
            Trigger, 'station/outbound_emptied', self._on_emptied, callback_group=services)
        self.server = ActionServer(
            self, StationPick, 'station_pick', self._run, callback_group=both,
            goal_callback=self._on_goal, cancel_callback=self._on_cancel)
        threading.Thread(target=self._start, daemon=True).start()

    def _start(self):
        try:
            self.pipeline.start()
        except (PickError, ArmError) as error:
            self.get_logger().error(f'not ready, goals are refused: {error}')
            return
        self.ready = True
        self.get_logger().info('ready')

    # inputs

    def _on_present(self, message):
        self.present = message.data

    def _on_safety(self, message):
        self.safety = message.data
        if message.data == 'ESTOP':
            self.pipeline.arm.cancel()              # after a reset the arm does not go on by itself
        self._feedback()

    def _on_goal(self, goal):
        reason = None
        if not self.ready:
            reason = 'the station is not ready'
        elif goal.item_class not in self.pipeline.items:
            reason = f'unknown item class {goal.item_class}'
        elif goal.count < 1:
            reason = 'count is 0'
        elif (goal.source, goal.target) != (
                StationPick.Goal.SOURCE_INBOUND, StationPick.Goal.TARGET_OUTBOUND):
            reason = 'only inbound to outbound is possible'
        elif self.safety == 'ESTOP':
            reason = 'E-stop'
        with self.lock:
            if reason is None and self.busy:
                reason = 'there is already a job'
            if reason is None:
                self.busy = True
                return GoalResponse.ACCEPT
        self.get_logger().warning(f'goal refused: {reason}')
        return GoalResponse.REJECT

    def _on_cancel(self, _):
        self.pipeline.arm.cancel()
        return CancelResponse.ACCEPT

    # outputs

    def _feedback(self, state=None):
        self.state = state or self.state
        goal = self.goal
        if goal is not None and goal.is_active:
            goal.publish_feedback(F(
                state=F.STATE_PAUSED_SAFETY if self.safety != 'OK' else self.state,
                picked_so_far=self.picked))

    def _wait(self, condition, timeout):
        """Whether the condition became true within timeout [s] of the node clock."""
        begin, pause = self.get_clock().now(), threading.Event()
        while not condition():
            self.pipeline.arm.check()
            if (self.get_clock().now() - begin).nanoseconds * 1e-9 > timeout:
                return False
            pause.wait(0.02)
        return True

    # the job

    def _run(self, goal):
        self.goal, self.picked = goal, 0
        self.pipeline.arm.resume()
        if self.safety == 'ESTOP':
            self.pipeline.arm.cancel()
        wanted, message = goal.request, ''
        try:
            self._feedback(F.STATE_WAITING_TOTE)
            if not self.present:
                self.belt.publish(Float64(data=self.speed))
            came = self._wait(lambda: self.present, self.p['tote_timeout'])
            self.belt.publish(Float64(data=0.0))
            if not came:
                raise PickError('no tote came')
            self.pipeline.finish_last()
            while self.picked < wanted.count:
                self._feedback(F.STATE_DETECTING)
                self.pipeline.pick(wanted.item_class, lambda: self._feedback(F.STATE_PICKING))
                self._feedback(F.STATE_PLACING)
                self.pipeline.place()
                self.picked += 1
                self._feedback(F.STATE_PLACING)
            self.pipeline.go('home')
        except Cancelled:
            message = 'E-stop' if self.safety == 'ESTOP' else 'cancelled'
        except (PickError, ArmError) as error:
            message = str(error)
        finally:
            self.belt.publish(Float64(data=0.0))
        if message not in ('E-stop', 'cancelled') and not self.pipeline.held and self.get_parameter(
                'release_tote').value:
            message = message or self._release()
            if message and self.present:
                self._release()
        self.get_logger().info(
            f'{self.picked} of {wanted.count} {wanted.item_class} picked. {message}')
        result = StationPick.Result(picked=self.picked, message=message)
        if message == 'cancelled' and goal.is_cancel_requested:
            goal.canceled()
        elif self.picked == wanted.count:
            goal.succeed()
        else:
            goal.abort()
        self.goal, self.busy = None, False
        return result

    def _release(self):
        """Send the tote away. Returns the reason if it does not go."""
        try:
            if self.pipeline.arm.tcp()[1][2] < self.pipeline.inbound.top:
                self.pipeline.go('home')
            self.belt.publish(Float64(data=-self.speed))
            # the belt keeps running until the tote is at the entry, there it is taken over
            gone = self._wait(lambda: not self.present, self.p['release_timeout'])
            travel = abs(self.pipeline.inbound.y - self.pipeline.station['inbound']['entry'][1])
            self._wait(lambda: False, travel / self.speed + 1.0)
        except (Cancelled, ArmError) as error:
            return f'the tote was not released: {error}'
        finally:
            self.belt.publish(Float64(data=0.0))
        return '' if gone else 'the tote does not leave'

    def _on_release(self, _, response):
        with self.lock:
            if self.busy or not self.ready:
                response.message = 'there is a job' if self.busy else 'the station is not ready'
                return response
            self.busy = True
        self.pipeline.arm.resume()
        response.message = self._release()
        response.success, self.busy = not response.message, False
        return response

    def _on_emptied(self, _, response):
        with self.lock:
            if self.busy or not self.ready:
                response.message = 'there is a job' if self.busy else 'the station is not ready'
                return response
            self.busy = True
        try:
            if self.p['hardware'] == 'sim':         # Gazebo has nobody who could empty it
                self.pipeline.arm.resume()
                self.pipeline.arm.call(self.clear, Trigger.Request())
            self.pipeline.outbound_emptied()
            response.success = True
        except ArmError as error:
            response.message = str(error)
        finally:
            self.busy = False
        return response


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(StationPicker())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
