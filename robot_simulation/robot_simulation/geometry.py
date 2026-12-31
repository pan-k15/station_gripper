"""Poses as (position, unit quaternion x y z w), and the test whether the gripper can hold a face."""
import numpy as np


def rotation(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_quaternion(yaw):
    return (0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2)))


def compose(a, b):
    """Rotation matrix and position of b, given in a, seen from the frame of a."""
    (ra, pa), (rb, pb) = a, b
    return ra @ rb, pa + ra @ pb


def face_distance(tcp, item, size, flat, max_tilt):
    """
    Signed distance [m] of the TCP from the item face it points at, or None if it cannot hold it.

    tcp and item are (rotation matrix, position); the tool points along +z of the TCP. The TCP has to
    be over a flat face, with the tool axis within max_tilt of the face normal.
    """
    axis = item[0].T @ -tcp[0][:, 2]                # from the item towards the gripper
    k = int(np.argmax(np.abs(axis)))
    if 'xyz'[k] not in flat or abs(axis[k]) < np.cos(max_tilt):
        return None
    local = item[0].T @ (tcp[1] - item[1])
    half = np.array(size) / 2
    if any(abs(local[i]) > half[i] for i in range(3) if i != k):
        return None
    return float(np.sign(axis[k]) * local[k] - half[k])
