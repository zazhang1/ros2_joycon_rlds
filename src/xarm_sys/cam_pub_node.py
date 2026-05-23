#!/usr/bin/env python3
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DualCameraNode(Node):
    def __init__(self):
        super().__init__('dual_cam_node')
        self.bridge = CvBridge()

        self.declare_parameter('cam1_index', 4)
        self.declare_parameter('cam2_index', 10)
        cam1_index = int(self.get_parameter('cam1_index').value)
        cam2_index = int(self.get_parameter('cam2_index').value)

        self.cam0 = cv2.VideoCapture(cam1_index, cv2.CAP_V4L2)
        self.cam6 = cv2.VideoCapture(cam2_index, cv2.CAP_V4L2)

        if not self.cam0.isOpened():
            raise RuntimeError(f'Cannot open camera index {cam1_index}')
        if not self.cam6.isOpened():
            raise RuntimeError(f'Cannot open camera index {cam2_index}')

        self.pub_cam1 = self.create_publisher(Image, '/cam_1', 10)
        self.pub_cam2 = self.create_publisher(Image, '/cam_2', 10)

        self.timer = self.create_timer(0.03, self.publish_images)

    def publish_images(self):
        ret0, frame0 = self.cam0.read()
        ret6, frame6 = self.cam6.read()

        if ret0:
            ros_img0 = self.bridge.cv2_to_imgmsg(frame0, encoding='bgr8')
            self.pub_cam1.publish(ros_img0)
        else:
            self.get_logger().warn('Failed to capture image from cam_1')

        if ret6:
            ros_img6 = self.bridge.cv2_to_imgmsg(frame6, encoding='bgr8')
            self.pub_cam2.publish(ros_img6)
        else:
            self.get_logger().warn('Failed to capture image from cam_2')

    def destroy_node(self):
        if self.cam0.isOpened():
            self.cam0.release()
        if self.cam6.isOpened():
            self.cam6.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = DualCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
