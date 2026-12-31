"""Forward kinematics from the URDF, and quaternions as x y z w."""
import xml.etree.ElementTree as ET

import numpy as np


def rpy_matrix(roll, pitch, yaw):
    return axis_rotation((0, 0, 1), yaw) @ axis_rotation((0, 1, 0), pitch) @ axis_rotation(
        (1, 0, 0), roll)


def axis_rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def quaternion(m):
    """Unit quaternion of a rotation matrix."""
    w = np.array([m[0, 0] - m[1, 1] - m[2, 2], m[1, 1] - m[0, 0] - m[2, 2],
                  m[2, 2] - m[0, 0] - m[1, 1], np.trace(m)])
    k = int(np.argmax(w))
    r = np.sqrt(1 + w[k]) * 2
    if k == 3:
        q = [(m[2, 1] - m[1, 2]) / r, (m[0, 2] - m[2, 0]) / r, (m[1, 0] - m[0, 1]) / r, r / 4]
    else:
        i, j, n = k, (k + 1) % 3, (k + 2) % 3
        q = [0.0] * 4
        q[i], q[j], q[n] = r / 4, (m[j, i] + m[i, j]) / r, (m[n, i] + m[i, n]) / r
        q[3] = (m[n, j] - m[j, n]) / r
    return tuple(float(v) for v in q)


def tool_down(yaw):
    """Orientation of suction_tcp pointing straight down, turned by yaw about the vertical."""
    return axis_rotation((0, 0, 1), yaw) @ axis_rotation((0, 1, 0), np.pi)


class Chain:
    """The joints from root to tip of a URDF."""

    def __init__(self, urdf, tip, root='world'):
        joints = {j.find('child').get('link'): j for j in ET.fromstring(urdf).findall('joint')}
        self.steps, self.limits, link = [], {}, tip
        while link != root:
            j = joints[link]
            o = j.find('origin')
            xyz, rpy = ([float(v) for v in o.get(k, '0 0 0').split()] if o is not None else [0.0] * 3
                        for k in ('xyz', 'rpy'))
            axis = None
            if j.get('type') != 'fixed':
                axis = [float(v) for v in j.find('axis').get('xyz').split()]
                limit = j.find('limit')
                self.limits[j.get('name')] = float(limit.get('lower')), float(limit.get('upper'))
            self.steps.insert(0, (j.get('name'), np.array(xyz), rpy_matrix(*rpy), axis))
            link = j.find('parent').get('link')

    def pose(self, q):
        """Rotation matrix and position of the tip, for {joint name: angle}."""
        r, p = np.eye(3), np.zeros(3)
        for name, xyz, fixed, axis in self.steps:
            p = p + r @ xyz
            r = r @ fixed
            if axis is not None:
                r = r @ axis_rotation(axis, q[name])
        return r, p

    def steps_height(self, joint):
        """Height of a joint above the first moving joint in the zero pose (None: the tip)."""
        height = 0.0
        for k, (name, xyz, _, axis) in enumerate(self.steps):
            moving = [i for i, s in enumerate(self.steps) if s[3] is not None][0]
            if k > moving:
                height += xyz[2]
            if name == joint:
                break
        return height


def limit_speed(chain, trajectory, limit):
    """Slow a JointTrajectory down evenly, so that the tip of the chain stays below limit [m/s]."""
    names, points = trajectory.joint_names, trajectory.points
    t = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points])
    xyz = np.array([chain.pose(dict(zip(names, p.positions)))[1] for p in points])
    dt = np.diff(t)
    if not len(dt):
        return 0.0
    speed = float(np.max(np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.maximum(dt, 1e-6)))
    k = speed / limit
    if k <= 1.0:
        return speed
    for p, s in zip(points, t * k):
        p.time_from_start.sec, p.time_from_start.nanosec = int(s), int(s % 1 * 1e9)
        p.velocities = [v / k for v in p.velocities]
        p.accelerations = [a / k ** 2 for a in p.accelerations]
    return limit
