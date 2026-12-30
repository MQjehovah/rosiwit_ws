#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地面平面约束 3DoF 下视 VO 纯逻辑单测（不需要 ROS / numpy / cv2）。

    python3 -m unittest test_planar_vo
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'scripts'))
from planar_vo import (backproject_mei_to_plane, backproject_to_ground,
                       compose_planar_pose, fit_rigid_2d_ransac,
                       mei_project_ray, mei_unproject_ray,
                       quat_to_matrix, wrap_pi)


def rot2(theta, x, y):
    c, s = math.cos(theta), math.sin(theta)
    return c * x - s * y, s * x + c * y


class TestGroundProjection(unittest.TestCase):

    def test_center_pixel_maps_straight_below_camera(self):
        # optical: x right, y down, z forward; camera looking straight down.
        # base: x forward, y left, z up. R columns = optical axes in base.
        R = [[1.0, 0.0, 0.0],
             [0.0, -1.0, 0.0],
             [0.0, 0.0, -1.0]]
        t = [0.5, 0.0, 2.0]
        K = (500.0, 500.0, 320.0, 240.0)
        pts = backproject_to_ground([(320.0, 240.0)], K, R, t,
                                    ground_z=0.0, min_range=0.2, max_range=5.0)
        self.assertIsNotNone(pts[0])
        self.assertAlmostEqual(pts[0][0], 0.5, places=6)
        self.assertAlmostEqual(pts[0][1], 0.0, places=6)

    def test_off_center_pixel_scales_by_height(self):
        R = [[1.0, 0.0, 0.0],
             [0.0, -1.0, 0.0],
             [0.0, 0.0, -1.0]]
        t = [0.0, 0.0, 2.0]
        K = (500.0, 500.0, 320.0, 240.0)
        # ray optical (1, 0, 1) -> base (1, 0, -1), s = 2 -> (2, 0)
        pts = backproject_to_ground([(820.0, 240.0)], K, R, t,
                                    ground_z=0.0, min_range=0.2, max_range=5.0)
        self.assertIsNotNone(pts[0])
        self.assertAlmostEqual(pts[0][0], 2.0, places=6)
        self.assertAlmostEqual(pts[0][1], 0.0, places=6)

    def test_ray_pointing_up_or_too_far_is_rejected(self):
        # identity rotation: optical z = base +z (up), never hits floor below.
        R = [[1.0, 0.0, 0.0],
             [0.0, 1.0, 0.0],
             [0.0, 0.0, 1.0]]
        t = [0.0, 0.0, 2.0]
        K = (500.0, 500.0, 320.0, 240.0)
        pts = backproject_to_ground([(320.0, 240.0)], K, R, t)
        self.assertIsNone(pts[0])


class TestMeiCeilingProjection(unittest.TestCase):

    K = (395.25739185174621, 394.69340494369482,
         637.82735935830669, 381.52058773770023)
    XI = 0.95003092478841078
    D = [-0.33827532837570151, 0.073280030045564187,
         0.0023528733586185434, -0.0043414834283467679]
    R_UP = [[1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0]]   # optical z = base +z (looking up)

    def test_center_pixel_hits_ceiling_above_camera(self):
        pts = backproject_mei_to_plane(
            [(self.K[2], self.K[3])], self.K, self.XI, self.D,
            self.R_UP, [0.2, -0.1, 1.5], 3.0,
            min_range=1.0, max_range=3.0)
        self.assertIsNotNone(pts[0])
        self.assertAlmostEqual(pts[0][0], 0.2, places=6)
        self.assertAlmostEqual(pts[0][1], -0.1, places=6)

    def test_project_then_backproject_roundtrip(self):
        # point on ceiling in base frame relative to camera at (0,0,1.5)
        p_cam = [0.8, -0.5, 1.5]
        uv = mei_project_ray(p_cam, self.K, self.XI, self.D)
        self.assertIsNotNone(uv)
        pts = backproject_mei_to_plane(
            [uv], self.K, self.XI, self.D,
            self.R_UP, [0.0, 0.0, 1.5], 3.0,
            min_range=0.5, max_range=5.0)
        self.assertIsNotNone(pts[0])
        self.assertAlmostEqual(pts[0][0], 0.8, places=5)
        self.assertAlmostEqual(pts[0][1], -0.5, places=5)

    def test_wrong_direction_or_too_far_is_rejected(self):
        R_DOWN = [[1.0, 0.0, 0.0],
                  [0.0, -1.0, 0.0],
                  [0.0, 0.0, -1.0]]
        center = [(self.K[2], self.K[3])]
        self.assertIsNone(backproject_mei_to_plane(
            center, self.K, self.XI, self.D, R_DOWN,
            [0.0, 0.0, 1.5], 3.0, min_range=0.5, max_range=5.0)[0])
        self.assertIsNone(backproject_mei_to_plane(
            center, self.K, self.XI, self.D, self.R_UP,
            [0.0, 0.0, 1.5], 3.0, min_range=0.5, max_range=1.0)[0])

    def test_invalid_calibration_returns_none(self):
        self.assertIsNone(mei_unproject_ray(
            (self.K[2], self.K[3]), self.K, self.XI, [0.0]))
        self.assertIsNone(mei_project_ray(
            [0.0, 0.0, -1.0], self.K, self.XI, self.D))


class TestPlanarRigidRansac(unittest.TestCase):

    def _points(self, n=40):
        pts = []
        for i in range(n):
            x = 1.0 + 0.13 * i
            y = -0.7 + 0.37 * (i % 7)
            pts.append((x, y))
        return pts

    def test_recovers_pure_forward_translation(self):
        Q = self._points()
        P = [(x + 1.25, y) for x, y in Q]
        res = fit_rigid_2d_ransac(P, Q, threshold=0.05, iterations=80,
                                  min_inliers=20, seed=1)
        self.assertTrue(res['ok'])
        self.assertAlmostEqual(res['theta'], 0.0, places=5)
        self.assertAlmostEqual(res['tx'], 1.25, places=5)
        self.assertAlmostEqual(res['ty'], 0.0, places=5)
        self.assertEqual(res['inliers'], len(Q))

    def test_recovers_rotation_and_translation(self):
        Q = self._points()
        theta, tx, ty = 0.08, 0.35, -0.22
        P = []
        for x, y in Q:
            rx, ry = rot2(theta, x, y)
            P.append((rx + tx, ry + ty))
        res = fit_rigid_2d_ransac(P, Q, threshold=0.05, iterations=80,
                                  min_inliers=20, seed=2)
        self.assertTrue(res['ok'])
        self.assertAlmostEqual(res['theta'], theta, places=5)
        self.assertAlmostEqual(res['tx'], tx, places=5)
        self.assertAlmostEqual(res['ty'], ty, places=5)

    def test_rejects_outliers(self):
        Q = self._points()
        P = [(x + 0.8, y - 0.1) for x, y in Q]
        # 10 gross outlier matches
        for i in range(10):
            Q.append((2.0 + 0.1 * i, 1.5))
            P.append((5.0 - 0.2 * i, -3.0))
        res = fit_rigid_2d_ransac(P, Q, threshold=0.05, iterations=120,
                                  min_inliers=20, seed=3)
        self.assertTrue(res['ok'])
        self.assertAlmostEqual(res['theta'], 0.0, places=4)
        self.assertAlmostEqual(res['tx'], 0.8, places=4)
        self.assertAlmostEqual(res['ty'], -0.1, places=4)
        self.assertGreaterEqual(res['inliers'], len(Q) - 10 - 1)
        self.assertLessEqual(res['inliers'], len(Q) - 10)

    def test_fails_when_too_few_valid_points(self):
        res = fit_rigid_2d_ransac([(0.0, 0.0)], [(0.0, 0.0)],
                                  threshold=0.05, iterations=20, min_inliers=5)
        self.assertFalse(res['ok'])


class TestQuaternion(unittest.TestCase):

    def test_yaw_90_maps_forward_to_left(self):
        R = quat_to_matrix(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
        x = R[0][0]
        y = R[1][0]
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 1.0, places=6)
        self.assertAlmostEqual(R[2][2], 1.0, places=6)


class TestPlanarPoseCompose(unittest.TestCase):

    def test_forward_delta_with_heading_rotates_in_world(self):
        # heading +90deg (facing +y), forward 1m in body -> +1m in world y
        x, y, yaw = compose_planar_pose((0.0, 0.0, math.pi / 2),
                                        dict(theta=0.0, tx=1.0, ty=0.0))
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 1.0, places=6)
        self.assertAlmostEqual(yaw, math.pi / 2, places=6)

    def test_yaw_wraps_pi(self):
        x, y, yaw = compose_planar_pose((0.0, 0.0, 3.0),
                                        dict(theta=0.5, tx=0.0, ty=0.0))
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 0.0, places=6)
        self.assertAlmostEqual(yaw, wrap_pi(3.5), places=6)


if __name__ == '__main__':
    unittest.main()
