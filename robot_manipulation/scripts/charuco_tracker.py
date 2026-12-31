#!/usr/bin/env python3
"""
Publishes the pose of the ChArUco board seen by the wrist camera on /tf.

With --draw board.png it only writes the board for printing (300 dpi) and stops.
"""
import argparse
import sys

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_manipulation import charuco
from robot_manipulation.kinematics import quaternion
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster


class CharucoTracker(Node):
    def __init__(self):
        super().__init__('charuco_tracker')
        self.p = {k: self.declare_parameter(k, v).value for k, v in charuco.DEFAULTS.items()}
        self.detector = cv2.aruco.CharucoDetector(charuco.board(self.p))
        self.bridge, self.tf, self.info = CvBridge(), TransformBroadcaster(self), None
        self.create_subscription(CameraInfo, 'wrist_camera/camera_info', self._on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, 'wrist_camera/image', self._on_image, qos_profile_sensor_data)

    def _on_info(self, message):
        self.info = np.array(message.k).reshape(3, 3), np.array(message.d)

    def _on_image(self, message):
        if self.info is None:
            return
        found = charuco.find(
            self.p, self.detector, self.bridge.imgmsg_to_cv2(message, 'mono8'), *self.info)
        if found is None:
            self.get_logger().warning('the board is not in view', throttle_duration_sec=5.0)
            return
        r, p, error = found
        if error > self.p['max_error']:
            self.get_logger().warning(
                f'the board does not fit its description, {error:.1f} px off: check the square size',
                throttle_duration_sec=5.0)
            return
        t = TransformStamped()
        t.header.stamp = message.header.stamp
        t.header.frame_id, t.child_frame_id = self.p['camera_frame'], self.p['board_frame']
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p)
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = quaternion(r)
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--draw', metavar='PNG')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    node = CharucoTracker()
    if args.draw:
        cv2.imwrite(args.draw, charuco.draw(node.p, 300 / 0.0254))
        return
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
