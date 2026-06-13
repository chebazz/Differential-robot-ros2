#!/usr/bin/env python3
"""
Republica /kinect/image_raw con el timestamp actual del sistema.
kinect_ros2 publica la imagen RGB con sec=0, lo que impide que
RTAB-Map la sincronice con la imagen de profundidad.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class TimestampFixer(Node):
    def __init__(self):
        super().__init__('kinect_timestamp_fixer')
        self.pub = self.create_publisher(Image, '/kinect/image_fixed', 10)
        self.create_subscription(Image, '/kinect/image_raw', self._cb, 10)

    def _cb(self, msg: Image):
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = TimestampFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
