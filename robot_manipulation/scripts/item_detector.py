#!/usr/bin/env python3
"""
Finds items in the wrist camera view.

Service  /detect_item (DetectItem): YOLO box -> depth crop -> plane fit -> centre of the flat patch.
"""
from pathlib import Path
import threading

from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_interfaces.srv import DetectItem
from robot_manipulation.flat_patch import largest_patch
from robot_manipulation.kinematics import quaternion
from robot_simulation.geometry import rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO
import yaml

WORLD, CAMERA = 'world', 'wrist_camera_optical_frame'


class ItemDetector(Node):
    def __init__(self):
        super().__init__('item_detector')
        self.p = {k: self.declare_parameter(k, v).value for k, v in {
            'weights': 'models/items.pt', 'device': '', 'confidence': 0.5, 'image_size': 640,
            'min_patch': 0.06, 'plane_tolerance': 0.002, 'hand_eye': ''}.items()}
        share = Path(get_package_share_directory('robot_manipulation'))
        weights = share / self.p['weights']         # an absolute path stays as it is
        if not weights.is_file():
            raise SystemExit(f'no detector weights at {weights}: see "Item detector" in README.md')
        self.model = YOLO(str(weights))
        self.names = {name: i for i, name in self.model.names.items()}
        self.mount = self._hand_eye(share)
        self.bridge = CvBridge()
        self.frame, self.arrived = None, threading.Condition()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        images = MutuallyExclusiveCallbackGroup()
        topics = [message_filters.Subscriber(
            self, kind, f'wrist_camera/{name}', qos_profile=qos_profile_sensor_data,
            callback_group=images) for kind, name in (
                (Image, 'image'), (Image, 'depth_image'), (CameraInfo, 'camera_info'))]
        self.sync = message_filters.ApproximateTimeSynchronizer(topics, 10, 0.02)
        self.sync.registerCallback(self._on_frame)
        self._predict(np.zeros((480, 640, 3), np.uint8))        # the first call is slow
        self.create_service(DetectItem, 'detect_item', self._on_detect,
                            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'ready, classes {sorted(self.names)}')

    def _hand_eye(self, share):
        """(parent frame, rotation, position) of the calibrated camera, or None: use the URDF."""
        if not self.p['hand_eye']:
            return None
        c = yaml.safe_load((share / self.p['hand_eye']).read_text())
        return c['parent_frame'], rotation(c['rotation']), np.array(c['translation'])

    def _on_frame(self, *messages):
        with self.arrived:
            self.frame = messages
            self.arrived.notify_all()

    def _next_frame(self, after, timeout=5.0):
        """The first images taken after this time, so not while the arm still moved."""
        with self.arrived:
            ok = self.arrived.wait_for(
                lambda: self.frame and Time.from_msg(self.frame[0].header.stamp) >= after, timeout)
            return self.frame if ok else None

    def _predict(self, bgr):
        return self.model.predict(
            bgr, conf=self.p['confidence'], imgsz=self.p['image_size'],
            device=self.p['device'] or None, verbose=False)[0].boxes

    def _camera(self, stamp):
        """Rotation matrix and position of the optical frame in the world."""
        frame = self.mount[0] if self.mount else CAMERA
        t = self.tf.lookup_transform(WORLD, frame, stamp, rclpy.duration.Duration(seconds=1)).transform
        q, p = t.rotation, t.translation
        r, p = rotation((q.x, q.y, q.z, q.w)), np.array([p.x, p.y, p.z])
        return (r @ self.mount[1], p + r @ self.mount[2]) if self.mount else (r, p)

    def _on_detect(self, request, response):
        if request.item_class not in self.names:
            response.message = f'unknown item class {request.item_class}'
            return response
        frame = self._next_frame(self.get_clock().now())
        if frame is None:
            response.message = 'no image from the wrist camera'
            return response
        image, depth, info = frame
        try:
            r, p = self._camera(Time.from_msg(image.header.stamp))
        except TransformException as error:
            response.message = f'no camera pose: {error}'
            return response
        found = self._predict(self.bridge.imgmsg_to_cv2(image, 'bgr8'))
        metres = np.array(self.bridge.imgmsg_to_cv2(depth, '32FC1'))
        scores = [(float(c), b) for c, b, k in zip(
            found.conf, found.xyxy.cpu().numpy(), found.cls) if int(k) == self.names[request.item_class]]
        response.message = f'no {request.item_class} in view'
        for score, box in sorted(scores, key=lambda s: -s[0]):
            response.message = f'no flat patch on the {request.item_class}'
            patch = largest_patch(metres, box, info.k, r.T @ [0, 0, 1], self.p['plane_tolerance'])
            if patch is None or patch.width < self.p['min_patch']:
                continue
            if patch.hidden:        # its centre and direction would be wrong
                response.message = f'the {request.item_class} is partly hidden'
                continue
            pose = response.suction_pose
            pose.header.frame_id, pose.header.stamp = WORLD, image.header.stamp
            c, q = p + r @ patch.center, quaternion(r @ patch.rotation)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, c)
            (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
             pose.pose.orientation.w) = q
            response.confidence = score
            response.patch_length, response.patch_width = float(patch.length), float(patch.width)
            response.success, response.message = True, ''
            break
        return response


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(ItemDetector())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
