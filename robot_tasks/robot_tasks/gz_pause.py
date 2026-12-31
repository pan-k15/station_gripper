"""Pauses Gazebo. This process may not have Gazebo subscriptions, see robot_simulation gz_world.py."""
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node
from robot_simulation.gz_world import WORLD


class GzPause:
    def __init__(self):
        self.node = Node()

    def pause(self, on):
        ok, reply = self.node.request(
            f'/world/{WORLD}/control', WorldControl(pause=on), WorldControl, Boolean, 2000)
        return bool(ok and reply.data)
