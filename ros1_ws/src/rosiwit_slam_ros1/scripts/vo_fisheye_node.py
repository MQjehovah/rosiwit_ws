#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Top-view fisheye ceiling-plane 3DoF VO auxiliary node.

Uses the calibrated MEI fisheye model and a horizontal ceiling plane in
base_footprint to turn tracked pixels into planar rigid motion (x, y, yaw).
Publishes cumulative planar pose on /slam/vo_odom for the existing core
relative-observation fusion path. It is auxiliary only: no map writes and no
replacement of LiDAR localization.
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
from planar_vo import (backproject_mei_to_plane, compose_planar_pose,
                       fit_rigid_2d_ransac, mei_unproject_ray,
                       quat_to_matrix)


def _to_floats(value):
    if isinstance(value, str):
        value = value.strip().strip('[]').replace(',', ' ').split()
    return [float(v) for v in value]


class VoFisheyeNode(object):
    def __init__(self):
        self.image_topic = rospy.get_param(
            '~image_topic', '/camera_fisheye/image_raw')
        self.info_topic = rospy.get_param(
            '~info_topic', '/camera_fisheye/camera_info')
        self.out_topic = rospy.get_param('~out_topic', '/slam/fisheye_vo_odom')
        self.camera_xyz = _to_floats(rospy.get_param(
            '~camera_xyz', [0.0, 0.0, 1.5]))
        self.camera_quat = _to_floats(rospy.get_param(
            '~camera_quat_xyzw', [0.0, 0.0, 0.0, 1.0]))
        self.ceiling_z = float(rospy.get_param('~ceiling_z', 3.0))
        self.process_width = int(rospy.get_param('~process_width', 640))
        self.max_features = int(rospy.get_param('~max_features', 350))
        self.min_inliers = int(rospy.get_param('~min_inliers', 25))
        self.redetect_interval = int(rospy.get_param('~redetect_interval', 3))
        self.inlier_thresh_m = float(
            rospy.get_param('~inlier_thresh_m', 0.08))
        self.ransac_iters = int(rospy.get_param('~ransac_iters', 60))
        self.min_range = float(rospy.get_param('~min_range', 0.8))
        self.max_range = float(rospy.get_param('~max_range', 12.0))
        self.use_glare_mask = bool(
            rospy.get_param('~use_glare_mask', True))
        self.glare_threshold = float(
            rospy.get_param('~glare_threshold', 215.0))
        self.glare_dilate_px = int(rospy.get_param('~glare_dilate_px', 15))
        self.max_dt = float(rospy.get_param('~max_dt', 0.5))
        self.max_speed = float(rospy.get_param('~max_speed', 1.8))
        self.max_yaw_rate = float(rospy.get_param('~max_yaw_rate', 2.0))
        self.pose_frame = rospy.get_param('~pose_frame', 'vo_fisheye')
        self.log_interval = int(rospy.get_param('~log_interval', 30))
        self.output_scale = float(rospy.get_param('~output_scale', 1.0))

        if len(self.camera_xyz) < 3 or len(self.camera_quat) < 4:
            raise ValueError('camera_xyz needs 3 values and camera_quat_xyzw needs 4')
        if self.ceiling_z <= self.camera_xyz[2] + 0.1:
            raise ValueError('ceiling_z must be above camera_xyz[2] in base frame')
        if self.min_range <= 0.0 or self.max_range <= self.min_range:
            raise ValueError('invalid min_range/max_range')
        if self.process_width <= 0:
            self.process_width = 0

        self.R_bc = quat_to_matrix(*[float(v) for v in self.camera_quat])
        self.t_bc = [float(v) for v in self.camera_xyz[:3]]

        self.K = None          # scaled (fx, fy, cx, cy)
        self.xi = None
        self.dist = None
        self.proc_w = 0
        self.proc_h = 0
        self.have_info = False
        self.valid_mask = None

        self.prev_gray = None
        self.prev_pts = None
        self.prev_plane = []
        self.prev_stamp = None
        self.frames_since_detect = 0
        self.pose = (0.0, 0.0, 0.0)
        self.last_pub_stamp = None
        self.gap_pending = False
        self.frame_count = 0
        self.ok_count = 0
        self.fail_count = 0
        self.reanchor_count = 0
        self.last_warn_t = 0.0

        self.bridge = cv_bridge.CvBridge() if cv_bridge is not None else None
        self.pub = rospy.Publisher(self.out_topic,
                                   PoseWithCovarianceStamped, queue_size=5)
        self.info_sub = rospy.Subscriber(
            self.info_topic, CameraInfo, self.info_cb, queue_size=1)
        self.image_sub = rospy.Subscriber(
            self.image_topic, Image, self.image_cb, queue_size=2)

        print('[vo_fisheye] image=%s info=%s out=%s xyz=%s quat=%s ceiling_z=%.2f' %
              (self.image_topic, self.info_topic, self.out_topic,
               self.t_bc, self.camera_quat, self.ceiling_z))

    def warn_throttle(self, text, period=2.0):
        now = time.time()
        if now - self.last_warn_t >= period:
            self.last_warn_t = now
            rospy.logwarn(text)

    def info_cb(self, msg):
        if msg.width <= 0 or msg.height <= 0:
            return
        if msg.distortion_model not in ('omnidir_mei', 'mei'):
            self.warn_throttle(
                '[vo_fisheye] unsupported distortion_model: %s' %
                msg.distortion_model)
            return
        if len(msg.D) < 5:
            self.warn_throttle(
                '[vo_fisheye] MEI D needs [xi,k1,k2,p1,p2], got %d' %
                len(msg.D))
            return
        k = msg.K
        if len(k) < 9 or float(k[0]) <= 0.0 or float(k[4]) <= 0.0:
            return
        scale = 1.0
        if self.process_width > 0 and self.process_width < msg.width:
            scale = float(self.process_width) / float(msg.width)
        pw = max(2, int(round(msg.width * scale)))
        ph = max(2, int(round(msg.height * scale)))
        self.K = (float(k[0]) * scale, float(k[4]) * scale,
                  float(k[2]) * scale, float(k[5]) * scale)
        self.xi = float(msg.D[0])
        self.dist = [float(msg.D[1]), float(msg.D[2]),
                     float(msg.D[3]), float(msg.D[4])]
        self.proc_w = pw
        self.proc_h = ph
        self.have_info = True
        self.valid_mask = None

    def _build_valid_mask(self):
        if self.valid_mask is not None:
            return self.valid_mask
        w, h = self.proc_w, self.proc_h
        mask = np.zeros((h, w), dtype=np.uint8)
        step = 6
        for v in range(step // 2, h, step):
            for u in range(step // 2, w, step):
                ray = mei_unproject_ray((u, v), self.K, self.xi, self.dist)
                if ray is None:
                    continue
                rx = (self.R_bc[0][0] * ray[0] + self.R_bc[0][1] * ray[1] +
                      self.R_bc[0][2] * ray[2])
                ry = (self.R_bc[1][0] * ray[0] + self.R_bc[1][1] * ray[1] +
                      self.R_bc[1][2] * ray[2])
                rz = (self.R_bc[2][0] * ray[0] + self.R_bc[2][1] * ray[1] +
                      self.R_bc[2][2] * ray[2])
                if abs(rz) < 1e-6:
                    continue
                s = (self.ceiling_z - self.t_bc[2]) / rz
                if s < self.min_range or s > self.max_range:
                    continue
                mask[max(0, v - step // 2):min(h, v + step // 2 + 1),
                     max(0, u - step // 2):min(w, u + step // 2 + 1)] = 255
        self.valid_mask = mask
        n = int(np.count_nonzero(mask))
        print('[vo_fisheye] valid mask %dx%d coverage=%.1f%%' %
              (w, h, 100.0 * n / max(1, w * h)))
        return mask

    def _plane_for_pixels(self, pixels):
        return backproject_mei_to_plane(
            pixels, self.K, self.xi, self.dist, self.R_bc, self.t_bc,
            self.ceiling_z, min_range=self.min_range,
            max_range=self.max_range)

    def _feature_mask(self, gray):
        mask = self._build_valid_mask().copy()
        if self.use_glare_mask:
            hi = cv2.threshold(gray, self.glare_threshold, 255,
                               cv2.THRESH_BINARY)[1]
            if self.glare_dilate_px > 1:
                hi = cv2.dilate(hi, np.ones((self.glare_dilate_px,
                                             self.glare_dilate_px), np.uint8))
            mask = cv2.bitwise_and(mask, cv2.bitwise_not(hi))
        return mask

    def _msg_to_gray(self, msg):
        if msg.encoding == 'mono8':
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.step == msg.width:
                gray = buf.reshape(msg.height, msg.width).copy()
            else:
                gray = buf.reshape(msg.height, msg.step)[:, :msg.width].copy()
        elif msg.encoding in ('rgb8', 'bgr8'):
            buf = np.frombuffer(msg.data, dtype=np.uint8)
            arr = buf.reshape(msg.height, msg.step)[:, :msg.width * 3]
            arr = arr.reshape(msg.height, msg.width, 3)
            if msg.step != msg.width * 3:
                arr = np.ascontiguousarray(arr)
            code = (cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                    else cv2.COLOR_BGR2GRAY)
            gray = cv2.cvtColor(arr, code)
        else:
            if self.bridge is None:
                raise ValueError('unsupported image encoding: %s' % msg.encoding)
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if gray.shape[1] != self.proc_w or gray.shape[0] != self.proc_h:
            gray = cv2.resize(gray, (self.proc_w, self.proc_h),
                              interpolation=cv2.INTER_AREA)
        return gray

    def _detect_and_store(self, gray, stamp):
        self.frames_since_detect = 0
        mask = self._feature_mask(gray)
        pts = cv2.goodFeaturesToTrack(gray, maxCorners=self.max_features,
                                      qualityLevel=0.01, minDistance=10,
                                      mask=mask)
        if pts is None or len(pts) == 0:
            self.prev_gray = None
            self.prev_pts = None
            self.prev_plane = []
            self.prev_stamp = stamp
            return 0
        pts = np.asarray(pts, dtype=np.float32).reshape(-1, 2)
        pixels = [(float(p[0]), float(p[1])) for p in pts]
        plane = self._plane_for_pixels(pixels)
        kept_pts = []
        kept_plane = []
        for p, q in zip(pixels, plane):
            if q is None:
                continue
            kept_pts.append(p)
            kept_plane.append(q)
        if len(kept_pts) < 2:
            self.prev_gray = None
            self.prev_pts = None
            self.prev_plane = []
            self.prev_stamp = stamp
            return 0
        self.prev_pts = np.asarray(kept_pts, dtype=np.float32).reshape(-1, 1, 2)
        self.prev_plane = kept_plane
        self.prev_gray = gray
        self.prev_stamp = stamp
        return len(kept_pts)

    def image_cb(self, msg):
        if not self.have_info or self.K is None:
            return
        try:
            gray = self._msg_to_gray(msg)
        except Exception as e:
            self.warn_throttle('[vo_fisheye] image decode failed: %s' % e)
            return
        stamp = msg.header.stamp.to_sec()
        self.frame_count += 1

        if (self.prev_gray is None or self.prev_pts is None or
                len(self.prev_pts) < 2 or self.prev_stamp is None or
                stamp <= self.prev_stamp or stamp - self.prev_stamp > self.max_dt):
            if self.last_pub_stamp is not None and self.prev_stamp is not None:
                self.gap_pending = True
            self._detect_and_store(gray, stamp)
            return

        dt = stamp - self.prev_stamp
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03)
        cur_pts, status, err = cv2.calcOpticalFlowPyrLK(
            self.prev_gray, gray, self.prev_pts, None,
            winSize=(21, 21), maxLevel=3, criteria=criteria)
        if cur_pts is None or status is None:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self._detect_and_store(gray, stamp)
            return
        back_pts, status2, err2 = cv2.calcOpticalFlowPyrLK(
            gray, self.prev_gray, cur_pts, None,
            winSize=(21, 21), maxLevel=3, criteria=criteria)
        if back_pts is None or status2 is None:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self._detect_and_store(gray, stamp)
            return

        matched_prev = []
        matched_cur_pixels = []
        for i in range(len(self.prev_pts)):
            if not status[i, 0] or not status2[i, 0]:
                continue
            if err[i, 0] > 30.0:
                continue
            dx = float(back_pts[i, 0, 0] - self.prev_pts[i, 0, 0])
            dy = float(back_pts[i, 0, 1] - self.prev_pts[i, 0, 1])
            if dx * dx + dy * dy > 1.0:
                continue
            u = float(cur_pts[i, 0, 0])
            v = float(cur_pts[i, 0, 1])
            if u < 0.0 or v < 0.0 or u >= gray.shape[1] or v >= gray.shape[0]:
                continue
            matched_prev.append(self.prev_plane[i])
            matched_cur_pixels.append((u, v))

        if len(matched_prev) < self.min_inliers:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_fisheye] track weak: matches=%d (fail=%d)' %
                               (len(matched_prev), self.fail_count))
            self._detect_and_store(gray, stamp)
            return

        cur_plane = self._plane_for_pixels(matched_cur_pixels)
        P = []
        Q = []
        next_cur_pixels = []
        next_plane = []
        for p, pixel, q in zip(matched_prev, matched_cur_pixels, cur_plane):
            if p is None or q is None:
                continue
            P.append(p)
            Q.append(q)
            next_cur_pixels.append(pixel)
            next_plane.append(q)
        if len(P) < self.min_inliers:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_fisheye] plane projection weak: pairs=%d' % len(P))
            self._detect_and_store(gray, stamp)
            return

        res = fit_rigid_2d_ransac(
            P, Q, threshold=self.inlier_thresh_m,
            iterations=self.ransac_iters, min_inliers=self.min_inliers,
            seed=self.frame_count)
        if not res['ok']:
            self.fail_count += 1
            self.gap_pending = self.last_pub_stamp is not None
            self.warn_throttle('[vo_fisheye] ransac failed: pairs=%d (fail=%d)' %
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
                '[vo_fisheye] delta rejected step=%.3f dt=%.3f yaw=%.3f' %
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
            print('[vo_fisheye] inl=%d pairs=%d step=%.3fm yaw=%.2fdeg '
                  'rms=%.3f dt=%.3f pose=(%.2f,%.2f,%.1fdeg) ok=%d fail=%d reanchor=%d' %
                  (res['inliers'], len(P), step,
                   math.degrees(res['theta']), res['rms'], dt,
                   self.pose[0], self.pose[1], math.degrees(self.pose[2]),
                   self.ok_count, self.fail_count, self.reanchor_count))

        if (len(next_cur_pixels) >= max(2, self.max_features // 2) and
                self.frames_since_detect + 1 < max(1, self.redetect_interval)):
            self.prev_pts = np.asarray(
                next_cur_pixels, dtype=np.float32).reshape(-1, 1, 2)
            self.prev_plane = next_plane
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
        msg.pose.pose.position.x = x * self.output_scale
        msg.pose.pose.position.y = y * self.output_scale
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        c = [0.0] * 36
        # 与 vo_ground_node.py / vo_rgbd_node.cpp 保持同一核心协方差布局:
        # 0..2 旋转方差, 3..5 平移方差.
        rot_var = (0.02 * 0.02) if not reanchor else 1.0e4
        if reanchor:
            trans_var = 1.0e4
        else:
            st = max(0.05, 0.05 + res['rms'])
            trans_var = st * st
        c[0] = c[7] = c[14] = rot_var
        c[21] = c[28] = c[35] = trans_var
        msg.pose.covariance = tuple(c)
        self.pub.publish(msg)


def main():
    rospy.init_node('vo_fisheye')
    try:
        VoFisheyeNode()
    except Exception as e:
        rospy.logfatal('[vo_fisheye] init failed: %s' % e)
        return 1
    rospy.spin()
    return 0


if __name__ == '__main__':
    sys.exit(main())
