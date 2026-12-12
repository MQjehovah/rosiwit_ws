#!/usr/bin/env python
import unittest

import rospy
import rostest
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class CameraNodeSyntheticTest(unittest.TestCase):
    def test_topics(self):
        raw = rospy.wait_for_message('/camera_fisheye/image_raw', Image, timeout=10.0)
        comp = rospy.wait_for_message('/camera_fisheye/image_compressed',
                                      CompressedImage, timeout=10.0)
        info = rospy.wait_for_message('/camera_fisheye/camera_info',
                                      CameraInfo, timeout=10.0)

        self.assertEqual(raw.width, 1280)
        self.assertEqual(raw.height, 720)
        self.assertEqual(raw.encoding, 'bgr8')
        self.assertEqual(raw.header.frame_id, 'camera_fisheye_link')

        self.assertEqual(comp.format, 'jpeg')
        self.assertGreater(len(comp.data), 0)
        self.assertEqual(comp.header.frame_id, 'camera_fisheye_link')

        self.assertEqual(info.width, 1280)
        self.assertEqual(info.height, 720)
        self.assertEqual(info.distortion_model, 'omnidir_mei')
        self.assertEqual(len(info.D), 5)
        self.assertGreater(info.K[0], 0.0)
        self.assertGreater(info.K[4], 0.0)
        self.assertEqual(info.header.frame_id, 'camera_fisheye_link')

        # The three messages are published in the same loop iteration.
        self.assertLess(abs((raw.header.stamp - info.header.stamp).to_sec()), 0.5)
        self.assertLess(abs((comp.header.stamp - info.header.stamp).to_sec()), 0.5)


if __name__ == '__main__':
    rospy.init_node('test_camera_node_synthetic')
    rostest.rosrun('rosiwit_camera_ros1', 'camera_node_synthetic',
                   CameraNodeSyntheticTest)
