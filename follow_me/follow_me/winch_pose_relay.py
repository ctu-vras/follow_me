#!/usr/bin/env python3
from math import cos, sin

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class WinchPoseRelay(Node):

    def __init__(self):
        super().__init__('winch_pose_relay')
        self.spherical = None
        self.pub = self.create_publisher(PoseStamped, 'followme_target_pose', 10)
        self.create_subscription(Vector3, 'followme_target', self.on_target, 10)
        self.create_subscription(
            Vector3, 'followme_target_spherical', self.on_spherical, 10)

    def on_spherical(self, msg):
        # x = distance (unused), y = pitch [rad], z = yaw [rad]
        self.spherical = msg

    def on_target(self, msg):
        if self.spherical is None:
            self.get_logger().warning(
                'Waiting for followme_target_spherical', throttle_duration_sec=5.0)
            return

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'followme_winch'

        pose.pose.position.x = msg.x
        pose.pose.position.y = msg.y
        pose.pose.position.z = msg.z

        # Quaternion from yaw (Z) * pitch (Y), roll = 0
        cp, sp = cos(-self.spherical.y / 2), sin(-self.spherical.y / 2)
        cy, sy = cos(self.spherical.z / 2), sin(self.spherical.z / 2)
        pose.pose.orientation.x = -sy * sp
        pose.pose.orientation.y = cy * sp
        pose.pose.orientation.z = sy * cp
        pose.pose.orientation.w = cy * cp

        self.pub.publish(pose)


def main(args=None):
    try:
        with rclpy.init(args=args):
            rclpy.spin(WinchPoseRelay())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
