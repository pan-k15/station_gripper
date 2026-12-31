"""Kinematics, planning scene, flat patch and board detection, without ROS nodes."""
import cv2
import numpy as np
import pytest
from robot_manipulation import charuco
from robot_manipulation.kinematics import axis_rotation, Chain, limit_speed, quaternion, tool_down
from robot_manipulation.moveit_config import named_poses, robot_parameters
from robot_manipulation.scene import station_objects
from robot_simulation.geometry import rotation
from robot_simulation.layout import cells, inbound_tote, load_items, load_station
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

K = [468.0, 0.0, 320.0, 0.0, 468.0, 240.0, 0.0, 0.0, 1.0]
JOINTS = [f'joint{i}' for i in range(1, 7)]


@pytest.fixture(scope='module')
def urdf():
    return robot_parameters('mock')['robot_description']


def test_quaternion_and_back():
    random = np.random.default_rng(1)
    for _ in range(500):
        axis = random.normal(size=3)
        r = axis_rotation(axis / np.linalg.norm(axis), random.uniform(-np.pi, np.pi))
        assert np.allclose(rotation(quaternion(r)), r, atol=1e-9)


def test_tcp_in_the_zero_pose(urdf):
    r, p = Chain(urdf, 'suction_tcp').pose(dict.fromkeys(JOINTS, 0.0))
    assert np.allclose(r, np.eye(3)) and np.allclose(p, [0, 0, 0.75 + 0.16 + 0.35 + 0.35 + 0.173])


def test_scan_pose_looks_at_the_whole_inbound_tote(urdf):
    r, p = Chain(urdf, 'wrist_camera_optical_frame').pose(dict(zip(JOINTS, named_poses()['scan_inbound'])))
    assert r[2, 2] < -np.cos(np.radians(26))
    tote, wall = inbound_tote(load_station()), load_station()['tote']['wall']
    inside = np.array([tote.size[0] / 2 - wall, tote.size[1] / 2 - wall])
    for item in load_items().values():
        half = np.array(item['size'][:2]) / 2
        for cell in cells(tote):
            for x in (-1, 1):
                for y in (-1, 1):
                    corner = np.array([*(cell + half * [x, y]), tote.floor + item['size'][2]])
                    c = r.T @ (corner - p)
                    assert abs(c[0] / c[2] * K[0]) < 300 and abs(c[1] / c[2] * K[4]) < 220
                    # the line of sight has to pass over the rim, not through a wall
                    at_rim = corner + (p - corner) * (tote.top - corner[2]) / (p[2] - corner[2])
                    assert np.all(np.abs(at_rim[:2] - [tote.x, tote.y]) < inside - 0.008)


def test_tool_points_down_in_named_poses(urdf):
    chain = Chain(urdf, 'suction_tcp')
    for name in ('home', 'above_outbound'):
        r, _ = chain.pose(dict(zip(JOINTS, named_poses()[name])))
        assert r[2, 2] == pytest.approx(-1, abs=1e-3), name


def test_speed_limit_of_the_tcp(urdf):
    chain, path = Chain(urdf, 'suction_tcp'), JointTrajectory(joint_names=JOINTS)
    for i in range(21):
        path.points.append(JointTrajectoryPoint(
            positions=[0.05 * i, 1.2, 0.3, 0.0, 0.0, 0.0], velocities=[1.0] + [0.0] * 5,
            accelerations=[0.0] * 6))
        path.points[-1].time_from_start.nanosec = i * 45_000_000
    assert limit_speed(chain, path, 0.5) == 0.5
    t = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in path.points]
    xyz = [chain.pose(dict(zip(JOINTS, p.positions)))[1] for p in path.points]
    assert np.max(np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.diff(t)) == pytest.approx(0.5, 1e-3)
    assert limit_speed(chain, path, 0.6) < 0.6


def test_planning_scene_has_the_station():
    objects = {o.id: o for o in station_objects(load_station())}
    assert set(objects) == {'floor', 'conveyor', 'outbound_stand', 'inbound_tote', 'outbound_tote',
                            'light_curtain_posts'}
    assert len(objects['inbound_tote'].primitives) == 5
    assert len(objects['light_curtain_posts'].primitives) == 3


def render(boxes, tilt=0.0, z=0.55):
    """Depth image of boxes (x, y, length, width, height, yaw) on a floor z in front of the camera."""
    v, u = np.mgrid[0:480, 0:640]
    rays = np.dstack([(u + 0.5 - K[2]) / K[0], (v + 0.5 - K[5]) / K[4], np.ones(u.shape)])
    depth = np.full(u.shape, z)
    for x, y, a, b, h, yaw in boxes:
        n = axis_rotation((1, 0, 0), tilt) @ [0, 0, -1.0]
        top = np.array([x, y, z - h])
        d = (top @ n) / (rays @ n)
        local = rays * d[..., None] - top
        c, s = np.cos(yaw), np.sin(yaw)
        on = (np.abs(local[..., 0] * c + local[..., 1] * s) < a / 2) & (
            np.abs(-local[..., 0] * s + local[..., 1] * c) < b / 2)
        depth = np.where(on, np.minimum(d, depth), depth)
    return depth.astype(np.float32)


def pixels(x, y, a, b, h, z=0.55):
    r = np.hypot(a, b) / 2
    return [K[0] * (x - r) / (z - h) + 320, K[4] * (y - r) / (z - h) + 240,
            K[0] * (x + r) / (z - h) + 320, K[4] * (y + r) / (z - h) + 240]


@pytest.mark.parametrize('yaw', [0.0, 0.05, -0.4, 1.2])
def test_patch_on_a_box(yaw):
    from robot_manipulation.flat_patch import largest_patch
    noise = np.random.default_rng(1).normal(0, 0.0004, (480, 640)).astype(np.float32)
    item = (0.05, -0.03, 0.17, 0.13, 0.09, yaw)
    patch = largest_patch(render([item]) + noise, pixels(*item[:5]), K, np.array([0, 0, -1.0]))
    assert np.allclose(patch.center, [0.05, -0.03, 0.46], atol=0.0015)
    assert patch.length == pytest.approx(0.17, abs=0.004)
    assert patch.width == pytest.approx(0.13, abs=0.004)
    assert abs(patch.rotation[:, 0] @ [np.cos(yaw), np.sin(yaw), 0]) > np.cos(0.02)
    assert patch.rotation[2, 2] < -0.999 and np.linalg.det(patch.rotation) == pytest.approx(1)


def test_patch_leaves_out_the_neighbour_of_the_same_height():
    from robot_manipulation.flat_patch import largest_patch
    item, other = (0, 0, 0.165, 0.11, 0.10, 0.0), (0, 0.123, 0.165, 0.11, 0.10, 0.0)
    box = pixels(*item[:5])
    patch = largest_patch(render([item, other]), box, K, np.array([0, 0, -1.0]))
    assert np.allclose(patch.center, [0, 0, 0.45], atol=0.002)
    assert patch.width == pytest.approx(0.11, abs=0.004)


def test_partly_hidden_patch():
    from robot_manipulation.flat_patch import largest_patch
    item, up = (0, 0, 0.16, 0.12, 0.05, 0.0), np.array([0, 0, -1.0])
    lower = (0.0, 0.14, 0.16, 0.12, 0.03, 0.0)
    assert not largest_patch(render([item, lower]), pixels(*item[:5]), K, up).hidden
    wall = (0.13, 0, 0.20, 0.60, 0.25, 0.0)       # its edge is seen 30 mm inside the item
    assert largest_patch(render([item, wall]), pixels(*item[:5]), K, up).hidden


def test_no_big_patch_on_a_small_item():
    from robot_manipulation.flat_patch import largest_patch
    item = (0, 0, 0.05, 0.05, 0.05, 0.0)
    box = [285, 205, 355, 275]
    patch = largest_patch(render([item]), box, K, np.array([0, 0, -1.0]))
    assert patch is None or patch.width < 0.06 or patch.center[2] > 0.54


def test_board_pose():
    p = charuco.DEFAULTS
    scale = 4000
    image = charuco.draw(p, scale)
    r = axis_rotation((1, 0, 0), 0.3) @ axis_rotation((0, 0, 1), 0.2)
    t = np.array([-0.12, -0.08, 0.5])
    k = np.array(K).reshape(3, 3)
    h = k @ np.column_stack([r[:, 0], r[:, 1], t]) @ np.diag([1 / scale, 1 / scale, 1])
    # the board has to look like the camera sees it: pixel centres, dark letters on white
    seen = cv2.warpPerspective(image, h, (640, 480), flags=cv2.INTER_AREA, borderValue=255)
    found = charuco.find(p, cv2.aruco.CharucoDetector(charuco.board(p)), seen, k, np.zeros(5))
    assert found is not None
    assert np.allclose(found[1], t, atol=0.002) and np.allclose(found[0], r, atol=0.01)
    assert found[2] < 0.5
