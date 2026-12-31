#!/usr/bin/env python3
"""
Vacuum gripper of the simulation.

Services  /vacuum/set (SetVacuum). Topic  /vacuum/state (VacuumState).
With the vacuum on, the item whose flat face is within reach of suction_tcp is attached.
"""
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.stringmsg_pb2 import StringMsg
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from robot_interfaces.msg import VacuumState
from robot_interfaces.srv import SetVacuum
from robot_simulation.geometry import face_distance, rotation
from robot_simulation.gz_world import GzWorld
from robot_simulation.layout import load_items
from tf2_ros import Buffer, TransformException, TransformListener

LINK, TCP = 'link6', 'suction_tcp'


class VacuumSim(Node):
    def __init__(self):
        super().__init__('vacuum_sim')
        for name in ('reach', 'max_tilt', 'grip_pressure', 'grip_threshold', 'pressure_lag',
                     'release_pulse', 'rate'):
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
        self.p = {n: self.get_parameter(n).value for n in self._parameters if n != 'use_sim_time'}
        self.items = load_items()
        self.world = GzWorld()
        self.on, self.release_until, self.held, self.pressure = False, None, '', 0.0
        self.tool = None                            # suction_tcp in link6, fixed
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.attach = self.world.node.advertise('/vacuum/attach', StringMsg)
        self.detach = self.world.node.advertise('/vacuum/detach', Empty)
        self.world.node.subscribe(StringMsg, '/vacuum/attached', self._on_attached)
        self.state = self.create_publisher(VacuumState, 'vacuum/state', 10)
        self.create_service(SetVacuum, 'vacuum/set', self._on_set)
        self.create_timer(1.0 / self.p['rate'], self._step)

    def _on_attached(self, message):
        if message.data != self.held:
            self.get_logger().info(f'holding {message.data}' if message.data else 'let go')
        self.held = message.data

    def _on_set(self, request, response):
        if request.command not in (request.OFF, request.GRIP, request.RELEASE):
            response.message = f'unknown command {request.command}'
            return response
        self.on = request.command == request.GRIP
        self.release_until = None
        if request.command == request.RELEASE:
            self.release_until = self.get_clock().now().nanoseconds + self.p['release_pulse'] * 1e9
        response.success = True
        return response

    def _reachable(self):
        """Name of the item under the gripper, or None."""
        if self.tool is None:
            try:
                t = self.tf.lookup_transform(LINK, TCP, Time()).transform
            except TransformException:
                return None
            q, p = t.rotation, t.translation
            self.tool = (rotation((q.x, q.y, q.z, q.w)), np.array([p.x, p.y, p.z]))
        link = self.world.poses(LINK).get(LINK)
        if link is None:
            return None
        tcp = (link[0] @ self.tool[0], link[1] + link[0] @ self.tool[1])
        best = None
        for name, pose in self.world.poses('item_').items():
            item = self.items[name[len('item_'):].rsplit('_', 1)[0]]
            d = face_distance(tcp, pose, item['size'], item['flat'], self.p['max_tilt'])
            if d is not None and abs(d) <= self.p['reach'] and (best is None or abs(d) < best[0]):
                best = (abs(d), name)
        return best and best[1]

    def _step(self):
        now = self.get_clock().now()
        if self.on and not self.held:
            name = self._reachable()
            if name:
                self.attach.publish(StringMsg(data=name))
        elif not self.on and self.held:
            self.detach.publish(Empty())
        if self.release_until is not None and now.nanoseconds > self.release_until:
            self.release_until = None
        target = self.p['grip_pressure'] if self.on and self.held else 0.0
        self.pressure += (target - self.pressure) * min(
            1.0, 1.0 / (self.p['rate'] * self.p['pressure_lag']))
        message = VacuumState(vacuum_on=self.on, release_on=self.release_until is not None,
                              pressure_kpa=self.pressure,
                              gripped=self.pressure < self.p['grip_threshold'])
        message.header.stamp = now.to_msg()
        message.header.frame_id = TCP
        self.state.publish(message)


def main():
    rclpy.init()
    node = VacuumSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.world.node.unsubscribe('/vacuum/attached')
    node.world.close()


if __name__ == '__main__':
    main()
