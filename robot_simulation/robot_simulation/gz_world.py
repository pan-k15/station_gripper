"""Ground truth from Gazebo, and making and removing models."""
from concurrent.futures import ProcessPoolExecutor
import multiprocessing
import signal
import threading

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import numpy as np

from robot_simulation.geometry import rotation

WORLD = 'pick_station'
TIMEOUT_MS = 5000

# Node.request() keeps the interpreter lock while it waits. In a process that also has a Python
# subscription, the callback then blocks the thread that should deliver the reply, and the request
# times out. So the requests run in a process of their own, without subscriptions.
_node = None


def _start_requests():
    global _node
    signal.signal(signal.SIGINT, signal.SIG_IGN)        # the parent stops this process
    _node = Node()


def _create(models):
    request = EntityFactory_V()
    for name, sdf, position, quaternion in models:
        f = request.data.add()
        f.name, f.sdf, f.allow_renaming = name, sdf, False
        f.pose.position.x, f.pose.position.y, f.pose.position.z = map(float, position)
        (f.pose.orientation.x, f.pose.orientation.y, f.pose.orientation.z,
         f.pose.orientation.w) = map(float, quaternion)
    ok, reply = _node.request(
        f'/world/{WORLD}/create_multiple', request, EntityFactory_V, Boolean, TIMEOUT_MS)
    return bool(ok and reply.data)


def _remove(names):
    done = True
    for name in names:
        ok, reply = _node.request(f'/world/{WORLD}/remove', Entity(name=name, type=Entity.MODEL),
                                  Entity, Boolean, TIMEOUT_MS)
        done = bool(ok and reply.data) and done
    return done


def _move(models):
    request = Pose_V()
    for name, position, quaternion in models:
        p = request.pose.add()
        p.name = name
        p.position.x, p.position.y, p.position.z = map(float, position)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, quaternion)
    ok, reply = _node.request(f'/world/{WORLD}/set_pose_vector', request, Pose_V, Boolean, TIMEOUT_MS)
    return bool(ok and reply.data)


class GzWorld:
    def __init__(self):
        self.node = Node()
        self._lock = threading.Lock()
        self._poses = {}
        self._requests = ProcessPoolExecutor(
            1, mp_context=multiprocessing.get_context('spawn'), initializer=_start_requests)
        self.node.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._on_poses)

    def close(self):
        """Stop the callbacks before the interpreter goes, or the process crashes on exit."""
        self.node.unsubscribe(f'/world/{WORLD}/dynamic_pose/info')
        self._requests.shutdown()
        self.node = None

    def _on_poses(self, message):
        # models come in the world frame, links in the frame of their model
        poses = {p.name: ((p.position.x, p.position.y, p.position.z),
                          (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
                 for p in message.pose}
        with self._lock:
            self._poses = poses

    def poses(self, prefix=''):
        """{name: (rotation matrix, position)} of the models and links with this prefix."""
        with self._lock:
            found = {n: p for n, p in self._poses.items() if n.startswith(prefix)}
        return {n: (rotation(q), np.array(p)) for n, (p, q) in found.items()}

    def create(self, models):
        """Spawn (name, sdf, position, quaternion) models in one simulation step."""
        return self._requests.submit(_create, models).result()

    def remove(self, names):
        return self._requests.submit(_remove, list(names)).result()

    def move(self, models):
        """Put (name, position, quaternion) models somewhere else, in one simulation step."""
        return self._requests.submit(_move, list(models)).result()
