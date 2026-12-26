#!/usr/bin/env python
"""Synthetic ROS1 TF and semantic image regression. Use smoke_movebase.sh only."""
from __future__ import print_function

import os
import signal
import subprocess
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PointStamped, TransformStamped
from sensor_msgs.msg import Image


def wait_for(predicate):
    deadline = time.time() + 5.
    while not predicate():
        if time.time() > deadline:
            raise RuntimeError("rear inspection timed out")
        time.sleep(.02)


def check_frames():
    output = []
    sub = rospy.Subscriber("/inspection_test/cleaning_defect", PointStamped, output.append)
    pub = rospy.Publisher("/inspection_test/rear_floor_labels", Image, queue_size=1)
    tf = tf2_ros.TransformBroadcaster()
    wait_for(lambda: sub.get_num_connections() and pub.get_num_connections())
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.child_frame_id = "test_base"
    transform.transform.rotation.w = 1.
    start = rospy.Time.now() - rospy.Duration(2.)
    # The pose at capture differs from the most recently received transform.
    for i in range(11):
        transform.header.stamp = start + rospy.Duration(.1*i)
        transform.transform.translation.x = 1. + .1*i
        tf.sendTransform(transform)
        time.sleep(.04)
    frame = Image()
    frame.header.frame_id = "test_base"
    frame.header.stamp = start + rospy.Duration(.5)
    frame.encoding = "mono8"
    frame.width, frame.height, frame.step = 4, 1, 4
    frame.data = [0, 1, 2, 3]
    pub.publish(frame)
    wait_for(lambda: len(output) >= 3)
    pub.publish(frame)  # duplicate exposure
    time.sleep(.1)
    frame.header.stamp = start + rospy.Duration(.3)
    pub.publish(frame)  # old frame
    time.sleep(.15)
    assert len(output) == 3, len(output)
    for i, msg in enumerate(output):
        assert msg.header.stamp == start + rospy.Duration(.5)
        assert msg.header.frame_id == "map"
        assert abs(msg.point.x - 1.275) < 1e-6, msg
        assert abs(msg.point.y - (.5-i)*.05) < 1e-6, msg
        assert msg.point.z == (1, 2, 0)[i], msg
    print("[PASS] rear semantic labels, exposure TF, unknown, duplicate and late frames")


if __name__ == "__main__":
    if not os.environ.get("ROS_MASTER_URI", "").startswith("http://127.0.0.1:"):
        raise RuntimeError("private smoke master required")
    rospy.init_node("rear_labels_smoke")
    node = subprocess.Popen(["rosrun", "rosiwit_navigation_ros1", "rear_inspection_node",
                             "__ns:=/inspection_test", "_semantic_bev:=true",
                             "_base_frame:=test_base", "_pixel_m:=0.05",
                             "_front_x_m:=-0.2", "_label_tile_px:=1"])
    try:
        check_frames()
    finally:
        node.send_signal(signal.SIGINT)
        node.wait()
    assert node.returncode == 0, node.returncode
