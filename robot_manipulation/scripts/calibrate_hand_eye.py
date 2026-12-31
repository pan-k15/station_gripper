#!/usr/bin/env python3
"""
Moves the arm around the ChArUco board, lets easy_handeye2 take samples, and writes the result.

  ros2 run robot_manipulation calibrate_hand_eye.py --board 0.45 0.0 0.65 --out hand_eye.yaml
--board is about where the middle of the board lies in the world; 3 cm accuracy is enough. Needs
hand_eye.launch.py. In the simulation --sim-board puts a board there. The samples can also be taken by hand in the window of easy_handeye2.
"""
import argparse
from pathlib import Path
import sys
import tempfile
import threading

from ament_index_python.packages import get_package_share_directory
import cv2
from easy_handeye2_msgs.srv import ComputeCalibration, SetAlgorithm, TakeSample
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from robot_manipulation import charuco
from robot_manipulation.arm import Arm, ArmError, JOINTS
from robot_manipulation.kinematics import Chain
from robot_manipulation.moveit_config import named_poses
from robot_manipulation.scene import station_objects
from robot_simulation.geometry import rotation
from robot_simulation.layout import load_station
import yaml

SERVICES = '/easy_handeye2/calibration/'
# The views lie around this pose. It is lower than scan_inbound: close to the board the result is better.
START = [0.0325, -0.257, 1.1, 0.1165, 2.05, 0.0]
HALF = np.array([0.14, 0.10])                   # half size of the board, m
VIEW = np.array([0.60, 0.44])                   # tangents of the half opening angles, with some margin


def views(camera, target, count, random):
    """Joint angles from which the camera sees the whole board, each from another side."""
    found, axes = [], []
    corners = [target + [x * HALF[0], y * HALF[0], 0] for x in (-1, 1) for y in (-1, 1)]
    for _ in range(200000):
        q = np.array(START) + random.uniform(-1, 1, 6) * [0.7, 0.5, 0.7, 0.7, 0.7, 0.0]
        if abs(q[4]) > 2.05:
            continue
        r, p = camera.pose(dict(zip(JOINTS, q)))
        local = np.array([r.T @ (c - p) for c in corners])
        if not 0.30 < (r.T @ (target - p))[2] < 0.65 or np.any(local[:, 2] < 0.1):
            continue
        if np.any(np.abs(local[:, :2] / local[:, 2:]) > VIEW):
            continue
        # the samples have to differ in direction, that is what makes the result exact
        if all(np.linalg.norm(r - a) > 0.35 for a in axes):
            found.append(q)
            axes.append(r)
            if len(found) == count:
                break
    return found


def board_spread(samples, mount):
    """How far [mm] the board seems to move between the samples; it stands still, so this is the error."""
    def pose(t):
        r, p = t.rotation, t.translation
        return rotation((r.x, r.y, r.z, r.w)), np.array([p.x, p.y, p.z])
    (rc, pc), places = pose(mount), []
    for s in samples:
        (ra, pa), (_, pb) = pose(s.robot), pose(s.tracking)
        places.append(pa + ra @ (pc + rc @ pb))
    places = np.array(places)
    return round(float(1000 * np.linalg.norm(places - places.mean(axis=0), axis=1).max()), 2)


def put_board(folder, centre):
    """Lay the board of config/charuco.yaml in the Gazebo world."""
    from robot_simulation.gz_world import GzWorld
    config = Path(get_package_share_directory('robot_manipulation')) / 'config/charuco.yaml'
    p = yaml.safe_load(config.read_text())['/**']['ros__parameters']
    image = Path(folder) / 'charuco.png'
    cv2.imwrite(str(image), cv2.copyMakeBorder(        # the white margin of the sheet
        charuco.draw(p, 5000), 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255))
    # Gazebo turns the image by 90 deg on the top of a box
    y, x = (n * p['square_size'] + 0.04 for n in p['squares'])

    sdf = f"""<sdf version="1.9"><model name="charuco"><static>true</static><link name="link">
      <visual name="v"><geometry><box><size>{x} {y} 0.004</size></box></geometry><material>
      <diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal><albedo_map>{image}</albedo_map>
      <metalness>0</metalness><roughness>1</roughness></metal></pbr></material></visual>
      </link></model></sdf>"""
    world = GzWorld()
    try:
        if not world.create([('charuco', sdf, (*centre[:2], centre[2] + 0.002), (0, 0, 0, 1))]):
            raise SystemExit('Gazebo did not create the board')
    finally:
        world.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', type=float, nargs=3, default=[0.45, 0.0, 0.65])
    parser.add_argument('--samples', type=int, default=15)
    parser.add_argument('--speed', type=float, default=0.25, help='of the TCP, m/s')
    parser.add_argument('--algorithm', default='OpenCV/Park')
    parser.add_argument('--sim-board', action='store_true', help='put a board in Gazebo')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with tempfile.TemporaryDirectory() as folder:
        if args.sim_board:
            put_board(folder, args.board)
        calibrate(args)


def calibrate(args):
    rclpy.init()
    node = rclpy.create_node('calibrate_hand_eye')
    if args.sim_board:
        node.set_parameters([rclpy.Parameter('use_sim_time', value=True)])
    arm, log = Arm(node, args.speed), node.get_logger()

    def client(kind, name):
        c = node.create_client(kind, SERVICES + name, callback_group=arm.group)
        if not c.wait_for_service(60.0):
            raise SystemExit(f'no service {SERVICES + name}: start hand_eye.launch.py, board in view')
        return c
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        arm.wait_ready()
        arm.add_objects(station_objects(load_station()))
        camera = Chain(arm.urdf, 'wrist_camera_optical_frame')
        arm.move_to(START)
        take = client(TakeSample, 'take_sample')
        compute = client(ComputeCalibration, 'compute_calibration')
        algorithm = client(SetAlgorithm, 'set_algorithm')
        taken = 0
        for q in views(camera, np.array(args.board), 3 * args.samples, np.random.default_rng(1)):
            try:
                arm.move_to(q)
            except ArmError as error:
                log.info(f'left out a view: {error}')
                continue
            node.get_clock().sleep_for(Duration(seconds=1.0))   # the sample is 0.2 s old
            samples = arm.call(take, TakeSample.Request()).samples.samples
            now = len(samples)
            log.info(f'{now} samples' if now > taken else 'the board was not seen')
            taken = now
            if taken >= args.samples:
                break
        if taken < 5:
            raise SystemExit(f'only {taken} samples, too few')
        if not arm.call(algorithm, SetAlgorithm.Request(new_algorithm=args.algorithm)).success:
            raise SystemExit(f'easy_handeye2 does not know {args.algorithm}')
        reply = arm.call(compute, ComputeCalibration.Request())
        if not reply.valid:
            raise SystemExit('easy_handeye2 found no solution')
        t, parameters = reply.calibration.transform, reply.calibration.parameters
        result = {
            'parent_frame': parameters.robot_effector_frame,
            'child_frame': 'wrist_camera_optical_frame',
            'translation': [round(float(v), 6) for v in (
                t.translation.x, t.translation.y, t.translation.z)],
            'rotation': [round(float(v), 6) for v in (
                t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)],
            'samples': taken,
            'board_spread_mm': board_spread(samples, t)}
        args.out.write_text('# Camera on the arm, from calibrate_hand_eye.py. m, quaternion x y z w.\n'
                            + yaml.safe_dump(result, sort_keys=False))
        r_urdf, p_urdf = Chain(arm.urdf, 'wrist_camera_optical_frame', parameters.robot_effector_frame
                               ).pose({})
        r = rotation(result['rotation'])
        turn = np.degrees(np.arccos(np.clip((np.trace(r_urdf.T @ r) - 1) / 2, -1, 1)))
        off = 1000 * np.linalg.norm(p_urdf - result['translation'])
        log.info(f'the board stays in place within {result["board_spread_mm"]} mm')
        log.info(f'written to {args.out}; {off:.2f} mm and {turn:.3f} deg from the URDF')
        arm.move_to(named_poses()['home'])
    finally:
        executor.shutdown()
        spin.join()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
