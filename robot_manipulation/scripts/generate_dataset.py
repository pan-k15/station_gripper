#!/usr/bin/env python3
"""
Makes a YOLO dataset from rendered wrist camera images of the inbound tote.

Needs a running simulation (station.launch.py) and MoveIt (manipulation.launch.py detector:=false):
  ros2 run robot_manipulation generate_dataset.py --out datasets/items --images 400
The items are put in random places between the images. The boxes come from the true poses, and only
from the parts that the camera sees.
"""
import argparse
from pathlib import Path
import random
import sys
import threading

import cv2
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_manipulation.arm import Arm, ArmError
from robot_manipulation.kinematics import Chain
from robot_manipulation.moveit_config import named_poses
from robot_manipulation.scene import station_objects
from robot_simulation.geometry import rotation, yaw_quaternion
from robot_simulation.gz_world import GzWorld
from robot_simulation.layout import cells, inbound_tote, load_items, load_station
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger

JITTER = np.radians([4, 3, 3, 3, 2, 10])       # of the scan pose, per joint


def surface(size, n=16):
    """Points on the six faces of a box, in the frame of the box."""
    a = np.linspace(-0.5, 0.5, n)
    u, v = (g.ravel() for g in np.meshgrid(a, a))
    faces = []
    for k in range(3):
        for side in (-0.5, 0.5):
            p = np.insert(np.column_stack([u, v]), k, side, axis=1)
            faces.append(p * size)
    return np.vstack(faces)


def visible_box(points, depth, k, least=60):
    """2D box of the points that the camera sees (x0, y0, x1, y1), or None."""
    h, w = depth.shape
    u = points[:, 0] / points[:, 2] * k[0] + k[2]
    v = points[:, 1] / points[:, 2] * k[4] + k[5]
    inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v, z = u[inside], v[inside], points[inside, 2]
    seen = np.abs(depth[v.astype(int), u.astype(int)] - z) < 0.006
    if np.count_nonzero(seen) < least:
        return None
    return u[seen].min(), v[seen].min(), u[seen].max(), v[seen].max()


class Generator:
    def __init__(self, seed):
        self.node = rclpy.create_node('dataset_generator')
        self.random = random.Random(seed)
        self.items, self.station = load_items(), load_station()
        self.classes = list(self.items)
        self.tote = inbound_tote(self.station)
        self.world, self.bridge = GzWorld(), CvBridge()
        self.arm = Arm(self.node, 0.5)
        self.camera = None
        self.frame, self.present, self.new = None, False, threading.Condition()
        self.sync = message_filters.ApproximateTimeSynchronizer([message_filters.Subscriber(
            self.node, kind, f'/wrist_camera/{name}', qos_profile=qos_profile_sensor_data)
            for kind, name in ((Image, 'image'), (Image, 'depth_image'), (CameraInfo, 'camera_info'))],
            10, 0.02)
        self.sync.registerCallback(self._on_frame)
        self.node.create_subscription(Bool, '/inbound/tote_present', self._on_present, 10)
        self.belt = self.node.create_publisher(Float64, '/conveyor/cmd_vel', 10)
        self.request = self.node.create_client(
            Trigger, '/inbound/request_tote', callback_group=self.arm.group)
        self.wait = threading.Event().wait

    def _on_present(self, message):
        self.present = message.data

    def _on_frame(self, *messages):
        with self.new:
            self.frame = messages
            self.new.notify_all()

    def next_frame(self, delay):
        """The first images that are at least delay [s] of simulated time younger than now."""
        after = self.node.get_clock().now() + rclpy.duration.Duration(seconds=delay)
        with self.new:
            if not self.new.wait_for(lambda: self.frame and Time.from_msg(
                    self.frame[0].header.stamp) >= after, 10.0):
                raise RuntimeError('no images from the wrist camera')
            return self.frame

    def bring_tote(self):
        if not self.present:
            self.arm.call(self.request, Trigger.Request())
            for _ in range(200):
                self.belt.publish(Float64(data=self.station['conveyor']['speed']))
                if self.present:
                    break
                self.wait(0.1)
        self.belt.publish(Float64(data=0.0))
        if not self.present:
            raise RuntimeError('no tote on the conveyor')

    def shuffle(self, names):
        """Put some of the items in the tote, the others beside the station."""
        places = cells(self.tote)
        self.random.shuffle(places)
        inside = self.random.sample(names, self.random.randint(2, len(names)))
        moves = []
        for i, name in enumerate(names):
            size = self.items[name[5:].rsplit('_', 1)[0]]['size']
            if name in inside:
                x, y = places.pop()
                yaw = self.random.choice((0.0, np.pi)) + self.random.uniform(-0.12, 0.12)
                position = (x + self.random.uniform(-0.012, 0.012), y + self.random.uniform(-0.006, 0.006),
                            self.tote.floor + size[2] / 2 + 0.0005)
            else:
                yaw, position = 0.0, (-0.5, -0.8 + 0.2 * i, size[2] / 2 + 0.001)
            moves.append((name, position, yaw_quaternion(yaw)))
        if not self.world.move(moves):
            raise RuntimeError('Gazebo did not move the items')

    def sample(self, names):
        """An image and its labels: (class, x0, y0, x1, y1) in pixels."""
        image, depth, info = self.next_frame(0.2)
        depth = np.array(self.bridge.imgmsg_to_cv2(depth, '32FC1'))
        r, p = self.camera.pose(self.arm.joints)
        labels = []
        for name, (ri, pi) in self.world.poses('item_').items():
            item_class = name[5:].rsplit('_', 1)[0]
            points = surface(np.array(self.items[item_class]['size']) * 0.999)
            box = visible_box((points @ ri.T + pi - p) @ r, depth, info.k)
            if box:
                labels.append((self.classes.index(item_class), *box))
        return self.bridge.imgmsg_to_cv2(image, 'bgr8'), labels

    def run(self, out, count, share_val, per_view=10):
        self.arm.wait_ready()
        self.camera = Chain(self.arm.urdf, 'wrist_camera_optical_frame')
        self.arm.add_objects(station_objects(self.station))
        self.bring_tote()
        names = sorted(self.world.poses('item_'))
        scan = np.array(named_poses()['scan_inbound'])
        for split in ('train', 'val'):
            for kind in ('images', 'labels'):
                (out / kind / split).mkdir(parents=True, exist_ok=True)
        for i in range(count):
            if i % per_view == 0:
                for _ in range(50):
                    q = scan + JITTER * [self.random.uniform(-1, 1) for _ in scan] * (i > 0)
                    try:
                        self.arm.move_to(q)
                        break
                    except ArmError as error:
                        self.node.get_logger().info(f'another view: {error}')
                else:
                    raise RuntimeError('found no view of the tote')
            self.shuffle(names)
            image, labels = self.sample(names)
            h, w = image.shape[:2]
            split = 'val' if i % per_view < share_val * per_view else 'train'
            cv2.imwrite(str(out / 'images' / split / f'{i:05d}.png'), image)
            (out / 'labels' / split / f'{i:05d}.txt').write_text(''.join(
                f'{c} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} {(x1 - x0) / w:.6f} '
                f'{(y1 - y0) / h:.6f}\n' for c, x0, y0, x1, y1 in labels))
            if (i + 1) % 50 == 0:
                self.node.get_logger().info(f'{i + 1} of {count} images')
        # no path in it: train_detector.py fills in where the dataset is
        (out / 'data.yaml').write_text('train: images/train\nval: images/val\nnames:\n' + ''.join(
            f'  {i}: {c}\n' for i, c in enumerate(self.classes)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=Path('datasets/items'))
    parser.add_argument('--images', type=int, default=400)
    parser.add_argument('--val', type=float, default=0.2, help='share of the images for validation')
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    generator = Generator(args.seed)
    generator.node.set_parameters([rclpy.Parameter('use_sim_time', value=True)])
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(generator.node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        generator.run(args.out, args.images, args.val)
    finally:
        generator.world.close()
        rclpy.shutdown()
        spin.join()


if __name__ == '__main__':
    main()
