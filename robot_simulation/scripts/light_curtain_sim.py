#!/usr/bin/env python3
"""Turn the lidar fans of the simulated light curtains into /light_curtain/<side>/broken (Bool)."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_simulation.layout import load_station
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def broken(ranges, angles, length, height, margin):
    """Whether a beam from half height ends inside the curtain, away from its edges."""
    ranges = np.asarray(ranges, float)
    ok = np.isfinite(ranges)
    along, up = ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])
    return bool(np.any((along < length - margin) & (np.abs(up) < height / 2 - margin)))


class LightCurtainSim(Node):
    def __init__(self):
        super().__init__('light_curtain_sim')
        self.declare_parameter('margin', 0.03)
        margin = self.get_parameter('margin').value
        c = load_station()['light_curtains']
        for side in ('left', 'right'):
            # from the lidar at the inner face of the first post to the inner face of the second
            length = float(np.hypot(*np.subtract(c[side]['to'], c[side]['from']))) - c['post'] - 0.005
            publisher = self.create_publisher(Bool, f'light_curtain/{side}/broken', 10)
            self.create_subscription(
                LaserScan, f'light_curtain/{side}/scan',
                lambda m, p=publisher, n=length: p.publish(Bool(data=broken(
                    m.ranges, m.angle_min + m.angle_increment * np.arange(len(m.ranges)),
                    n, c['height'], margin))), qos_profile_sensor_data)


def main():
    rclpy.init()
    try:
        rclpy.spin(LightCurtainSim())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
