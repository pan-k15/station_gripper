"""
Stops the arm when a light curtain is broken or the E-stop is pressed.

Topics in   /light_curtain/{left,right}/broken (Bool), /estop (Bool, true = pressed)
Topics out  /speed_scaling (control_msgs/SpeedScalingFactor), /safety/state (String: OK PAUSED ESTOP)
Service     /safety/reset (Trigger): leave the E-stop, once the button is released

This is no replacement for safety-rated hardware: the real E-stop has to cut the drives by itself.
"""
import threading
import time

from action_msgs.srv import CancelGoal
from control_msgs.msg import SpeedScalingFactor
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from robot_tasks.safety_logic import ESTOP, OK, SafetyLogic

CONTROLLER, HARDWARE = 'arm_controller', 'station_arm'
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        p = {k: self.declare_parameter(k, v).value for k, v in {
            'rate': 50.0, 'clear_time': 1.0, 'ramp_time': 1.0, 'curtain_timeout': 0.5,
            'use_curtains': True, 'hardware': 'sim'}.items()}
        self.sim = p['hardware'] == 'sim'
        curtains = ['left', 'right'] if p['use_curtains'] else []
        self.logic = SafetyLogic(curtains, p['clear_time'], p['ramp_time'], p['curtain_timeout'])
        self.lock = threading.Lock()
        self.state, self.sent = '', None
        self.scaling = self.create_publisher(SpeedScalingFactor, 'speed_scaling', LATCHED)
        self.states = self.create_publisher(String, 'safety/state', LATCHED)
        fast, slow = MutuallyExclusiveCallbackGroup(), MutuallyExclusiveCallbackGroup()
        for name in curtains:
            self.create_subscription(
                Bool, f'light_curtain/{name}/broken',
                lambda m, n=name: self._on_curtain(n, m.data), 10, callback_group=fast)
        self.create_subscription(Bool, 'estop', self._on_estop, 10, callback_group=fast)
        self.create_service(Trigger, 'safety/reset', self._on_reset, callback_group=slow)
        clients = ReentrantCallbackGroup()
        self.switch = self.create_client(
            SwitchController, 'controller_manager/switch_controller', callback_group=clients)
        self.hardware = self.create_client(
            SetHardwareComponentState, 'controller_manager/set_hardware_component_state',
            callback_group=clients)
        self.cancel = self.create_client(
            CancelGoal, f'{CONTROLLER}/follow_joint_trajectory/_action/cancel_goal',
            callback_group=clients)
        self.stopping = threading.Lock()
        self.simulator = None
        if self.sim:
            from robot_tasks.gz_pause import GzPause
            self.simulator = GzPause()
        # steady time: simulated time stands still after an E-stop
        self.create_timer(1.0 / p['rate'], self._step, callback_group=fast,
                          clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def _on_curtain(self, name, broken):
        with self.lock:
            was = name in self.logic.broken(time.monotonic())
            self.logic.curtain(name, broken, time.monotonic())
        if broken and not was:
            self._step()                    # do not wait for the timer

    def _on_estop(self, message):
        with self.lock:
            new = message.data and not self.logic.latched
            self.logic.set_estop(message.data)
        if new:
            self._step()
            threading.Thread(target=self._stop, daemon=True).start()

    def _step(self):
        with self.lock:
            now = time.monotonic()
            state, scaling = self.logic.step(now)
            broken = self.logic.broken(now)
        if scaling != self.sent:
            self.sent = scaling
            message = SpeedScalingFactor(factor=float(scaling))
            self.scaling.publish(message)
        if state != self.state:
            self.state = state
            self.states.publish(String(data=state))
            if state == OK:
                self.get_logger().info('clear, the arm may move')
            else:
                self.get_logger().warning('E-STOP' if state == ESTOP else
                                          f'paused, light curtain: {", ".join(broken) or "just cleared"}')

    # E-stop

    def _stop(self):
        with self.stopping:
            if self.sim:
                ok = self.simulator.pause(True)
                self.get_logger().warning('Gazebo paused' if ok else 'Gazebo did NOT pause')
                return
            # Deactivating the hardware puts the brakes on first and then takes the torque off.
            # That may not wait for the controllers, so a failure of the first call does not matter.
            self._switch(stop=True)
            ok = self._set_hardware(State.PRIMARY_STATE_INACTIVE, 'inactive')
            self.get_logger().warning(
                'controllers stopped, brakes on' if ok else 'the hardware did NOT deactivate')

    def _on_reset(self, _, response):
        with self.stopping:
            with self.lock:
                if self.logic.estop:
                    response.message = 'the E-stop is still pressed'
                    return response
                if not self.logic.latched:
                    response.success, response.message = True, 'there was no E-stop'
                    return response
            # the scaling stays at 0 until the arm holds itself again
            if self.sim:
                # the old motion has to be gone before the speed comes back
                ok = self.simulator.pause(False) and self._cancel_motion()
            else:
                ok = self._set_hardware(State.PRIMARY_STATE_ACTIVE, 'active') and self._switch(stop=False)
            if ok:
                with self.lock:
                    ok = self.logic.reset()
            response.success = ok
            response.message = 'ready' if ok else 'the arm did not start again'
        return response

    def _call(self, client, request):
        if not client.wait_for_service(1.0):
            return None
        done, future = threading.Event(), client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        return future.result() if done.wait(5.0) else None

    def _cancel_motion(self):
        # An empty request means every goal. The controller never refuses to cancel; it answers with an
        # error code when there was nothing to cancel. So any answer means that nothing is left.
        return self._call(self.cancel, CancelGoal.Request()) is not None

    def _switch(self, stop):
        request = SwitchController.Request(strictness=SwitchController.Request.BEST_EFFORT)
        names = [CONTROLLER]
        request.deactivate_controllers, request.activate_controllers = (names, []) if stop else ([], names)
        reply = self._call(self.switch, request)
        return bool(reply and reply.ok)

    def _set_hardware(self, state, label):
        request = SetHardwareComponentState.Request(name=HARDWARE)
        request.target_state.id, request.target_state.label = state, label
        reply = self._call(self.hardware, request)
        return bool(reply and reply.ok and reply.state.id == state)


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(SafetyMonitor())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
