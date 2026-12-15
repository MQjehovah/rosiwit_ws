#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Ground-plane 3DoF visual odometry node (independent plugin).

Why:
  The 3D LiDAR is unobservable along a long featureless corridor; a regular
  6DoF RGB-D PnP over coplanar floor points has planar ambiguity and drifts
  in pitch/height.  This node looks at the downward camera, projects tracked
  floor pixels onto the known ground plane (z=0) using intrinsics + static
  camera extrinsic, and estimates planar rigid motion (x, y, yaw) with a
  2D RANSAC.  It publishes cumulative pose in base frame for core onRelative.

Topics:
  ~color_topic  /camera_02/color/image_raw
  ~info_topic   /camera_02/color/camera_info
  ~out_topic    /slam/vo_odom  (geometry_msgs/PoseWithCovarianceStamped)

Extrinsic defaults are base_footprint <- camera_02_color_optical_frame
(14004361, from /tf_static): xyz=(0.526,-0.012,0.724),
quat_xyzw=(-0.639, 0.643, -0.298, 0.298).  Override via ~camera_xyz /
~camera_quat_xyzw for another camera/mount.
"""
from __future__ import print_function

import math
import os
import sys
import time

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import CameraInfo, Image

try:
    import cv_bridge
except Exception:
    cv_bridge = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from planar_vo import (backproject_to_ground, compose_planar_pose,
                       fit_rigid_2d_ransac, quat_to_matrix)


def _to_floats(value):
    """Accept YAML/ROS list or launch-string '[1, 2, 3]' / '1,2,3'."""
    if isinstance(value, str):
        value = value.strip().strip('[]').replace(',', ' ').split()
    return [float(v) for v in value]


class VoGroundNode(object):
    def __init__(self):
        self.color_topic = rospy.get_param(
            '~color_topic', '/camera_02/color/image_raw')
        self.info_topic = rospy.get_param(
            '~info_topic', '/camera_02/color/camera_info')
        self.out_topic = rospy.get_param('~out_topic', '/slam/vo_odom')
        self.camera_xyz = _to_floats(rospy.get_param(
            '~camera_xyz', [0.526, -0.012, 0.724]))
        self.camera_quat = _to_floats(rospy.get_param(
            '~camera_quat_xyzw', [-0.639, 0.643, -0.298, 0.298]))
        self.ground_z = float(rospy.get_param('~ground_z', 0.0))
        self.min_range = float(rospy.get_param('~min_range', 0.30))
        self.max_range = float(rospy.get_param('~max_range', 3.50))
        self.max_features = int(rospy.get_param('~max_features', 150))
        self.min_inliers = int(rospy.get_param('~min_inliers', 20))
        # 2026-12-15 CPU 优化: 全分辨率特征每 redetect_interval 帧重提一次,
        # 中间帧沿用上一帧特征做 LK 连续跟踪; 10Hz 下仍输出 10Hz 位姿。
        self.redetect_interval = int(rospy.get_param('~redetect_interval', 5))
        # 2026-12-15 实车录包复验: 0.05m 阈值会把抛光地砖反光/边缘点当内点,
        # 拟合出约 ±4deg/m 的系统偏航; 收紧到 0.015m 后 95/95 帧保留,
        # 位移 3.17m / 航向 -0.54deg, 与定位航向 -0.8deg、轮速 3.25m 一致。
        self.inlier_thresh_m = float(
            rospy.get_param('~inlier_thresh_m', 0.015))
        self.ransac_iters = int(rospy.get_param('~ransac_iters', 25))
        self.use_glare_mask = bool(
            rospy.get_param('~use_glare_mask', True))
        self.glare_threshold = float(
            rospy.get_param('~glare_threshold', 200.0))
        self.glare_dilate_px = int(
            rospy.get_param('~glare_dilate_px', 15))
        self.glare_erode_px = int(
            rospy.get_param('~glare_erode_px', 5))
        self.max_dt = float(rospy.get_param('~max_dt', 0.5))
        self.max_speed = float(rospy.get_param('~max_speed', 2.5))
        self.max_yaw_rate = float(rospy.get_param('~max_yaw_rate', 2.0))
        self.pose_frame = rospy.get_param('~pose_frame', 'vo_ground')
        self.log_interval = int(rospy.get_param('~log_interval', 30))

        self.R_bc = quat_to_matrix(*[float(v) for v in self.camera_quat])
        self.t_bc = [float(v) for v in self.camera_xyz]
        self.K = None
        self.D = None
        self.have_info = False

        self.bridge = cv_bridge.CvBridge() if cv_bridge is not None else None
        self.pub = rospy.Publisher(self.out_topic,
                                   PoseWithCovarianceStamped, queue_size=5)
        self.info_sub = rospy.Subscriber(
            self.info_topic, CameraInfo, self.info_cb, queue_size=1)
        self.color_sub = rospy.Subscriber(
            self.color_topic, Image, self.color_cb, queue_size=2)

        self.prev_gray = None
        self.prev_pts = None          # np.float32 (N,1,2)
        self.prev_floor = []          # list of (x,y) or None per feature
        self.prev_stamp = None
        self.frames_since_detect = 0
        self.pose = (0.0, 0.0, 0.0)   # cumulative x,y,yaw in base start frame
        self.last_pub_stamp = None
        self.gap_pending = False
        self.frame_count = 0
        self.ok_count = 0
        self.fail_count = 0
        self.reanchor_count = 0
        self.last_warn_t = 0.0

        print('[vo_ground] color=%s info=%s out=%s xyz=%s quat=%s' %
              (self.color_topic, self.info_topic, self.out_topic,
               self.t_bc, self.camera_quat))

    def info_cb(self, msg):
        if msg.width <= 0 or msg.height <= 0:
            return
        k = msg.K
        self.K = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))
        self.D = list(msg.D) if msg.D else []
        if any(abs(float(d)) > 1e-6 for d in self.D):
            print('[vo_ground] WARN non-zero camera distortion ignored: %s' %
                  (self.D,))
        self.have_info = True

    def warn_throttle(self, text, period=2.0):
        now = time.time()
        if now - self.last_warn_t >= period:
            self.last_warn_t = now
            rospy.logwarn(text)

    def _floor_for_pixels(self, pixels):
        return backproject_to_ground(
            pixels, self.K, self.R_bc, self.t_bc,
            ground_z=self.ground_z, min_range=self.min_range,
            max_range=self.max_range)

    def _feature_mask(self, gray):
        if not self.use_glare_mask:
            return None
        hi = cv2.threshold(gray, self.glare_threshold, 255,
                           cv2.THRESH_BINARY)[1]
        if self.glare_dilate_px > 1:
            hi = cv2.dilate(hi, np.ones((self.glare_dilate_px,
                                         self.glare_dilate_px), np.uint8))
        mask = cv2.bitwise_not(hi)
        if self.glare_erode_px > 1:
            mask = cv2.erode(mask, np.ones((self.glare_erode_px,
                                            self.glare_erode_px), np.uint8))
        return mask

    def _detect_and_store(self, gray, stamp):
        self.frames_since_detect = 0
        mask = self._feature_mask(gray)
        pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_features,
                                      qualityLevel=0.01, minDistance=8,
                                      mask=mask)
        if (pts is None or len(pts) == 0) and mask is not None:
            # 极端光照下高光 mask 可能把地面全盖住，退回无 mask。
            pts = cv2.goodFeaturesToTrack(gray,
                                          maxCorners=self.max_features,
                                          qualityLevel=0.01, minDistance=8)
        if pts is None or len(pts) == 0:
            self.prev_gray = None
            self.prev_pts = None
            self.prev_floor = []
            self.prev_stamp = stamp
            return 0
        pts = np.asarray(pts, dtype=np.float32).reshape(-1, 2)
        pixels = [(float(p[0]), float(p[1])) for p in pts]
        self.prev_floor = self._floor_for_pixels(pixels)
        self.prev_pts = pts.reshape(-1, 1, 2)
        self.prev_gray = gray
        self.prev_stamp = stamp
        return len(pts)

    def _msg_to_gray(self, msg):
        if msg.encoding == 'mono8':
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.step == msg.width:
                return buf.reshape(msg.height, msg.width).copy()
            return buf.reshape(msg.height, msg.step)[:, :msg.width].copy()
        if msg.encoding in ('rgb8', 'bgr8'):
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            arr = buf.reshape(msg.height, msg.step)[:, :msg.width * 3]
            arr = arr.reshape(msg.height, msg.width, 3)
            if msg.step != msg.width * 3:
                arr = np.ascontiguousarray(arr)
            code = (cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                    else cv2.COLOR_BGR2GRAY)
            return cv2.cvtColor(arr, code)
        if self.bridge is not None:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        raise ValueError('unsupported image encoding: %s' % msg.encoding)

    def color_cb(self, msg):
        if not self.have_info or self.K is None:
            return
        try:
            gray = self._msg_to_gray(msg)
        except Exception as e:
            self.warn_throttle('[vo_ground] image decode failed: %s' % e)
            return

        stamp = msg.header.stamp.to_sec()
        self.frame_count += 1

        if (self.prev_gray is None or self.prev_pts is None or
                len(self.prev_pts) < 2 or self.prev_stamp is None or
                stamp <= self.prev_stamp or
                stamp - self.prev_stamp > self.max_dt):
            if self.last_pub_stamp is not None and self.prev_stamp is not None:
                self.gap_pending = True
            self._detect_and_store(gray, stamp)
            return

        dt = stamp - self.prev_stamp
        cur_pts, status, err = cv2.calcOpticalFlowPyrLK(
            self.prev_gray, gray, self.prev_pts, None,
            winSize=(21, 21), maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT,
                      20, 0.03))
        if cur_pts is None or status is None:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self._detect_and_store(gray, stamp)
            return

        matched_prev = []
        matched_cur_pixels = []
        for i in range(len(self.prev_pts)):
            if not status[i, 0] or err[i, 0] > 30.0:
                continue
            pf = self.prev_floor[i]
            if pf is None:
                continue
            u, v = float(cur_pts[i, 0, 0]), float(cur_pts[i, 0, 1])
            if u < 0.0 or v < 0.0 or u >= gray.shape[1] or v >= gray.shape[0]:
                continue
            matched_prev.append(pf)
            matched_cur_pixels.append((u, v))

        if len(matched_prev) < self.min_inliers:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_ground] track weak: matches=%d (fail=%d)' %
                               (len(matched_prev), self.fail_count))
            self._detect_and_store(gray, stamp)
            return

        cur_floor = self._floor_for_pixels(matched_cur_pixels)
        P = []
        Q = []
        for p, q in zip(matched_prev, cur_floor):
            if q is None:
                continue
            P.append(p)
            Q.append(q)

        if len(P) < self.min_inliers:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_ground] floor projection weak: pairs=%d' %
                               len(P))
            self._detect_and_store(gray, stamp)
            return

        res = fit_rigid_2d_ransac(
            P, Q, threshold=self.inlier_thresh_m,
            iterations=self.ransac_iters, min_inliers=self.min_inliers,
            seed=self.frame_count)
        if not res['ok']:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_ground] ransac failed: pairs=%d (fail=%d)' %
                               (len(P), self.fail_count))
            self._detect_and_store(gray, stamp)
            return

        step = math.hypot(res['tx'], res['ty'])
        max_step = self.max_speed * dt + 0.05
        max_yaw = self.max_yaw_rate * dt + 0.03
        if step > max_step or abs(res['theta']) > max_yaw:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle(
                '[vo_ground] delta rejected step=%.3f dt=%.3f yaw=%.3f' %
                (step, dt, res['theta']))
            self._detect_and_store(gray, stamp)
            return

        self.pose = compose_planar_pose(self.pose, res)
        reanchor = bool(self.gap_pending and self.last_pub_stamp is not None)
        if reanchor:
            self.reanchor_count += 1
        self.publish(stamp, res, reanchor)
        self.last_pub_stamp = stamp
        self.gap_pending = False
        self.ok_count += 1

        if self.ok_count % self.log_interval == 1:
            print('[vo_ground] inl=%d pairs=%d step=%.3fm yaw=%.2fdeg '
                  'rms=%.3f dt=%.3f pose=(%.2f,%.2f,%.1fdeg) '
                  'ok=%d fail=%d reanchor=%d' %
                  (res['inliers'], len(P), step,
                   math.degrees(res['theta']), res['rms'], dt,
                   self.pose[0], self.pose[1],
                   math.degrees(self.pose[2]),
                   self.ok_count, self.fail_count, self.reanchor_count))

        # CPU 优化: 中间帧继续跟踪当前特征；按间隔或数量下降时再重提。
        if (len(matched_cur_pixels) >= max(2, self.max_features // 2) and
                self.frames_since_detect + 1 < self.redetect_interval):
            self.prev_pts = np.asarray(
                matched_cur_pixels, dtype=np.float32).reshape(-1, 1, 2)
            self.prev_floor = cur_floor
            self.prev_gray = gray
            self.prev_stamp = stamp
            self.frames_since_detect += 1
        else:
            self._detect_and_store(gray, stamp)

    def publish(self, stamp, res, reanchor):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = rospy.Time.from_sec(stamp)
        msg.header.frame_id = self.pose_frame
        x, y, yaw = self.pose
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        c = [0.0] * 36
        # NOTE layout accepted by Ros1SlamInterface::voOdomCB + core onRelative:
        # diag indices 0..2 -> rotation (core cov 0..2), 3..5 -> translation
        # (core cov 3..5).  Keep same convention as vo_rgbd_node.cpp.
        rot_var = (0.02 * 0.02) if not reanchor else 1.0e4
        if reanchor:
            trans_var = 1.0e4
        else:
            st = max(0.03, 0.03 + res['rms'])
            trans_var = st * st
        c[0] = c[7] = c[14] = rot_var
        c[21] = c[28] = c[35] = trans_var
        msg.pose.covariance = tuple(c)
        self.pub.publish(msg)


def main():
    rospy.init_node('vo_ground')
    VoGroundNode()
    rospy.spin()


if __name__ == '__main__':
    main()
