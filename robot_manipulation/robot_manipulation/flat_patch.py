"""The largest flat patch of an item, from the depth image inside its 2D box."""
from dataclasses import dataclass

import cv2
import numpy as np
import open3d as o3d


@dataclass
class Patch:
    center: np.ndarray      # in the frame of the points
    rotation: np.ndarray    # x along the length, z out of the item
    length: float
    width: float
    hidden: bool = False    # something in front covers a part of it, so the centre is not the item's


def cloud(depth, box, k, margin):
    """Points of the depth image inside the box, in the optical frame, and their pixel mask."""
    h, w = depth.shape
    u0, v0 = (max(int(box[i]) - margin, 0) for i in (0, 1))
    u1, v1 = min(int(np.ceil(box[2])) + margin, w), min(int(np.ceil(box[3])) + margin, h)
    v, u = np.mgrid[v0:v1, u0:u1]
    z = depth[v0:v1, u0:u1]
    points = np.dstack([(u + 0.5 - k[2]) / k[0] * z, (v + 0.5 - k[5]) / k[4] * z, z])
    return points, np.isfinite(z) & (z > 0), (u0, v0)


def largest_patch(depth, box, k, up, tolerance=0.002, margin=4, min_points=200, planes=3):
    """
    Fit planes to the box and return the biggest flat patch that faces up, or None.

    up is the vertical in the optical frame, k the 3 x 3 camera matrix as a list.
    """
    points, left, (u0, v0) = cloud(depth, box, k, margin)
    centre = ((box[0] + box[2]) / 2 - u0, (box[1] + box[3]) / 2 - v0)
    best = None
    for _ in range(planes):
        if np.count_nonzero(left) < min_points:
            break
        flat = points[left]
        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(flat))
        plane, inliers = pcd.segment_plane(tolerance, 3, 200)
        on = np.zeros(left.shape, bool)
        rows, cols = np.nonzero(left)
        on[rows[inliers], cols[inliers]] = True
        left = left & ~on
        normal = np.array(plane[:3]) / np.linalg.norm(plane[:3])
        normal = normal if normal @ up > 0 else -normal
        if normal @ up < 0.8:
            continue
        patch = _rectangle(points, on, normal, centre, min_points, k)
        if patch and (best is None or patch.length * patch.width > best.length * best.width):
            best = patch
    if best:
        best.hidden = _covered(best, depth, k)
    return best


def _covered(patch, depth, k, outside=0.004, nearer=0.01, share=0.2):
    """Whether something nearer to the camera, or the image edge, cuts off a side of the patch."""
    x, y = patch.rotation[:, 0], patch.rotation[:, 1]
    a, b, along = patch.length / 2, patch.width / 2, np.linspace(-0.9, 0.9, 40)[:, None]
    for sign in (-1, 1):
        for side in (sign * (a + outside) * x + along * b * y, sign * (b + outside) * y + along * a * x):
            p = patch.center + side
            u = np.floor(p[:, 0] / p[:, 2] * k[0] + k[2]).astype(int)
            v = np.floor(p[:, 1] / p[:, 2] * k[4] + k[5]).astype(int)
            seen = (u >= 0) & (v >= 0) & (u < depth.shape[1]) & (v < depth.shape[0])
            cut = ~seen
            cut[seen] = depth[v[seen], u[seen]] < p[seen, 2] - nearer
            if np.mean(cut) > share:
                return True
    return False


def _rectangle(points, on, normal, centre, min_points, k):
    """Rectangle around the connected part of a plane that lies closest to the box centre."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats(on.astype(np.uint8), connectivity=4)
    big = [i for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= min_points]
    if not big:
        return None

    def away(i):
        rows, cols = np.nonzero(labels == i)
        return np.min((cols - centre[0]) ** 2 + (rows - centre[1]) ** 2)
    part = points[labels == min(big, key=away)]
    x = np.cross(normal, [0.0, 0.0, 1.0] if abs(normal[2]) < 0.9 else [0.0, 1.0, 0.0])
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    origin = part.mean(axis=0)
    flat = np.column_stack([(part - origin) @ x, (part - origin) @ y])
    (cx, cy), (a, b), angle = cv2.minAreaRect((flat * 1000).astype(np.float32))
    if a < b:
        a, b, angle = b, a, angle + 90
    # the pixels have to fill the rectangle, otherwise it is not one flat patch
    ray = origin / np.linalg.norm(origin)
    pixel = 1e6 * origin[2] ** 2 / (k[0] * k[4]) * ray[2] / max(abs(normal @ ray), 1e-3)
    if a * b <= 0 or len(part) * pixel < 0.75 * a * b:
        return None
    t = np.radians(angle)
    long = np.cos(t) * x + np.sin(t) * y
    return Patch(origin + (cx * x + cy * y) / 1000,
                 np.column_stack([long, np.cross(normal, long), normal]), a / 1000, b / 1000)
