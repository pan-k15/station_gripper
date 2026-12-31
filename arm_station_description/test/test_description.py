"""STEP 0 checks on station_arm.urdf. Run with pytest -s to see the summary."""
import math
import re
from pathlib import Path

import numpy as np
from urdf_parser_py.urdf import Box, Cylinder, Mesh, URDF

PKG = Path(__file__).resolve().parents[1]
ROBOT = URDF.from_xml_file(str(PKG / 'urdf/station_arm.urdf'))
ARM = [f'joint{i}' for i in range(1, 7)]
FRAMES = {'suction_tcp', 'wrist_camera_optical_frame'}      # pure frames, no mass on purpose


def pose(origin):
    t = np.eye(4)
    if origin is None:
        return t
    r, p, y = origin.rpy or (0, 0, 0)
    cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
    t[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
    t[:3, 3] = origin.xyz or (0, 0, 0)
    return t


def fk():
    """World pose of every link at the zero pose."""
    out, todo = {'base_link': np.eye(4)}, ['base_link']
    while todo:
        a = todo.pop()
        for name, child in ROBOT.child_map.get(a, []):
            out[child] = out[a] @ pose(ROBOT.joint_map[name].origin)
            todo.append(child)
    return out


def triangles(mesh):
    f = PKG / re.sub('^package://arm_station_description/', '', mesh.filename)
    raw = np.frombuffer(f.read_bytes(), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), offset=84)
    return raw['v'].astype(float) * np.array(mesh.scale)


def outside(p, collision):
    """How far points are outside one collision shape (a lower bound for boxes and cylinders), m."""
    t = np.linalg.inv(pose(collision.origin))
    q = p @ t[:3, :3].T + t[:3, 3]
    g = collision.geometry
    if isinstance(g, Box):
        return (np.abs(q) - np.array(g.size) / 2).max(1)
    if isinstance(g, Cylinder):
        return np.maximum(np.hypot(q[:, 0], q[:, 1]) - g.radius, np.abs(q[:, 2]) - g.length / 2)
    assert isinstance(g, Mesh)
    v = triangles(g)                                        # convex
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None]
    return (q @ n.T - np.einsum('ij,ij->i', n, v[:, 0])).max(1)


def test_links_and_joints():
    need = {'base_link', 'flange', 'suction_tcp', 'wrist_camera', 'wrist_camera_optical_frame'}
    assert need | {f'link{i}' for i in range(1, 7)} <= set(ROBOT.link_map)
    limits = dict(zip(ARM, (170, 120, 150, 180, 120, 360)))
    print()
    for j in ARM:
        k = ROBOT.joint_map[j]
        lo, hi = math.degrees(k.limit.lower), math.degrees(k.limit.upper)
        print(f'{j}: {k.parent} -> {k.child}, axis {k.axis}, {lo:.0f}..{hi:.0f} deg, '
              f'{math.degrees(k.limit.velocity):.0f} deg/s, {k.limit.effort:g} Nm')
        assert k.type == 'revolute'
        assert math.isclose(hi, limits[j], abs_tol=1e-3) and math.isclose(lo, -hi)


def test_geometry():
    t = fk()
    p = {k: v[:3, 3] for k, v in t.items()}
    d = [np.linalg.norm(p[b] - p[a]) for a, b in (
        ('base_link', 'link2'), ('link2', 'link3'), ('link3', 'link5'), ('link5', 'flange'))]
    print('\nlink lengths [m]:', np.round(d, 4), 'suction_tcp at', p['suction_tcp'].round(4))
    assert np.allclose(d, [0.16, 0.35, 0.35, 0.10], atol=1e-6)
    # spherical wrist: the J4, J5 and J6 axis lines share one point
    lines = [(p[f'link{i}'], t[f'link{i}'][:3, :3] @ ROBOT.joint_map[f'joint{i}'].axis) for i in (4, 5, 6)]
    a = sum(np.eye(3) - np.outer(u, u) for _, u in lines)
    b = sum((np.eye(3) - np.outer(u, u)) @ o for o, u in lines)
    c = np.linalg.solve(a, b)
    miss = max(np.linalg.norm(np.cross(c - o, u)) for o, u in lines)
    print(f'wrist centre {c.round(4)}, largest axis distance {miss:.1e} m')
    assert miss < 1e-6
    # the camera looks along the tool
    assert np.allclose(t['wrist_camera_optical_frame'][:3, 2], t['suction_tcp'][:3, 2], atol=1e-6)
    assert np.allclose(t['wrist_camera'][:3, 0], t['suction_tcp'][:3, 2], atol=1e-6)


def test_inertials():
    seen, total = [], 0.0
    print()
    for link in ROBOT.links:
        if link.name in FRAMES:
            assert link.inertial is None
            continue
        i = np.array(link.inertial.inertia.to_matrix())
        e = np.linalg.eigvalsh(i)
        print(f'{link.name:13s} {link.inertial.mass:7.4f} kg  com {np.round(link.inertial.origin.xyz, 4)}  '
              f'principal {e} kg m2')
        assert link.inertial.mass > 0 and e[0] > 0 and e[0] + e[1] >= e[2] * (1 - 1e-6)
        seen.append(tuple(e))
        total += link.inertial.mass
    print(f'total {total:.3f} kg')
    assert len(set(seen)) == len(seen)


def test_collision_covers_visual():
    print()
    # stop pins run in the groove of the neighbour link and are left out on purpose
    allowed = {'link1': 0.008, 'link2': 0.0075}
    for link in ROBOT.links:
        if link.name in FRAMES:
            continue
        gap = -1.0
        for v in link.visuals:
            tri = triangles(v.geometry).reshape(-1, 3)
            t = pose(v.origin)
            pts = np.unique(tri @ t[:3, :3].T + t[:3, 3], axis=0)
            gap = max(gap, np.min([outside(pts, c) for c in link.collisions], axis=0).max())
        print(f'{link.name:13s} mesh outside collision by {max(gap, 0) * 1e3:.2f} mm')
        assert gap < allowed.get(link.name, 0.005), link.name
