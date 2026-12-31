#!/usr/bin/env python3
"""
Stands in for the delivery robot and the tote sensor.

Services  /inbound/request_tote (Trigger): put a full tote at the conveyor entry.
          /outbound/clear (Trigger): empty the outbound tote.
Topic     /inbound/tote_present (Bool): a tote stands against the end stop.
A tote that the conveyor brings back to the entry is taken away.
"""
import random

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from robot_simulation.geometry import yaw_quaternion
from robot_simulation.gz_world import GzWorld
from robot_simulation.layout import cells, inbound_tote, load_items, load_station, outbound_tote, Tote
from robot_simulation.models import item_sdf, tote_sdf
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

PREFIX = 'tote_in_'
GAP = 0.001                                 # m, totes and items start just above their support


class ToteFeeder(Node):
    def __init__(self):
        super().__init__('tote_feeder')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('seed', 1)
        self.declare_parameter('items_per_class', 2)
        self.declare_parameter('present_tolerance', 0.005)
        self.random = random.Random(self.get_parameter('seed').value)
        self.tolerance = self.get_parameter('present_tolerance').value
        self.station, self.items = load_station(), load_items()
        self.entry = inbound_tote(self.station, 'entry')
        self.pick = inbound_tote(self.station, 'pick')
        self.outbound = outbound_tote(self.station)
        self.world = GzWorld()
        self.totes = self.count = 0
        self.arrived = set()
        self.present = self.create_publisher(Bool, 'inbound/tote_present', 10)
        # Gazebo calls block, so they stay out of the way of the sensor
        slow = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, 'inbound/request_tote', self._on_request, callback_group=slow)
        self.create_service(Trigger, 'outbound/clear', self._on_clear, callback_group=slow)
        self.create_timer(0.5, self._collect, callback_group=slow)
        self.create_timer(1.0 / self.get_parameter('rate').value, self._sense)

    def _tote_at(self, position):
        t = self.pick
        return Tote(position[0], position[1], position[2], t.size, t.wall)

    def _items_in(self, tote):
        return [n for n, (_, p) in self.world.poses('item_').items() if tote.contains(*p)]

    def _on_request(self, _, response):
        if self.world.poses(PREFIX):
            response.message = 'there is already a tote on the conveyor'
            return response
        self.totes += 1
        name = f'{PREFIX}{self.totes}'
        z = self.entry.z + GAP
        models = [(name, tote_sdf(name, self.entry, self.station['tote']['mass']),
                   (self.entry.x, self.entry.y, z), yaw_quaternion(0.0))]
        classes = [c for c in self.items for _ in range(self.get_parameter('items_per_class').value)]
        places = cells(self.entry)
        self.random.shuffle(classes)
        self.random.shuffle(places)
        for item_class, (x, y) in zip(classes, places):
            self.count += 1
            item = self.items[item_class]
            yaw = self.random.choice((0.0, 3.14159)) + self.random.uniform(-0.05, 0.05)
            n = f'item_{item_class}_{self.count}'
            models.append((n, item_sdf(n, item_class, item), (
                x + self.random.uniform(-0.004, 0.004), y + self.random.uniform(-0.002, 0.002),
                z + self.entry.wall + GAP + item['size'][2] / 2), yaw_quaternion(yaw)))
        response.success = self.world.create(models)
        response.message = f'{name} with {len(models) - 1} items' if response.success else \
            'Gazebo did not create the tote'
        self.get_logger().info(response.message)
        return response

    def _on_clear(self, _, response):
        names = self._items_in(self.outbound)
        response.success = self.world.remove(names)
        response.message = f'removed {len(names)} items'
        return response

    def _sense(self):
        there = False
        for name, (_, p) in self.world.poses(PREFIX).items():
            if self.pick.y - p[1] <= self.tolerance:
                there = True
                self.arrived.add(name)
        self.present.publish(Bool(data=there))

    def _collect(self):
        for name, (_, p) in self.world.poses(PREFIX).items():
            if name in self.arrived and p[1] <= self.entry.y + self.tolerance:
                names = self._items_in(self._tote_at(p))
                ok = self.world.remove([name, *names])
                self.arrived.discard(name)
                self.get_logger().info(
                    f'{name} taken away with {len(names)} items' if ok else
                    f'Gazebo did not remove all of {name}')


def main():
    rclpy.init()
    node = ToteFeeder()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.world.close()


if __name__ == '__main__':
    main()
