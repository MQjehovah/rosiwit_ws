#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""反光板对纯逻辑库的离线单测 (不需要 ROS)。

    python3 -m unittest test_reflector_pairs
"""
import math
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'scripts'))
from reflector_pairs import (BoardMatcher, ObservationLog, PairDetector,
                             PairMatcher, canonical_axis, cluster_centroids,
                             make_observation, pair_to_body, read_jsonl,
                             scan_to_xyz, solve_2d, wrap_pi)

CODES = [(0.20, 'A-1'), (0.29, 'A-2'), (0.41, 'B-1'), (0.50, 'B-2')]
IDENTITY_R = np.eye(3)
ZERO_T = (0.0, 0.0, 0.0)


def blob(x, y, z, n=5, intensity=200.0):
    return [(x, y, z, intensity)] * n


def pair_body_from_known(kx, ky, kyaw, pose, sep, name):
    """已知 map 系板对 + 真值位姿 -> body 系观测 (无噪声)。"""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = kx - pose[0], ky - pose[1]
    bx = c * dx + s * dy
    by = -s * dx + c * dy
    yaw = canonical_axis(math.cos(kyaw - pose[2]), math.sin(kyaw - pose[2]))
    return dict(name=name, code=sep, sep=sep, sep_err=0.0,
                x=bx, y=by, z=0.1, yaw=yaw)


class Scan2DTest(unittest.TestCase):
    def test_converts_polar_scan_to_xyz_and_filters_intensity_and_range(self):
        # 0 deg range 1m -> (1,0,0); 90 deg range 2m -> (0,2,0)
        # 180 deg low intensity -> filtered; 270 deg inf -> filtered
        ranges = [1.0, 2.0, 3.0, float('inf')]
        intens = [900.0, 900.0, 100.0, 900.0]
        xyz, it = scan_to_xyz(ranges, intens, angle_min=0.0,
                              angle_increment=math.pi / 2.0,
                              intensity_min=500.0, min_range=0.1,
                              max_range=30.0)
        self.assertEqual((2, 3), xyz.shape)
        self.assertAlmostEqual(1.0, xyz[0, 0], places=6)
        self.assertAlmostEqual(0.0, xyz[0, 1], places=6)
        self.assertAlmostEqual(0.0, xyz[0, 2], places=6)
        self.assertAlmostEqual(0.0, xyz[1, 0], places=6)
        self.assertAlmostEqual(2.0, xyz[1, 1], places=6)
        self.assertEqual([900.0, 900.0], list(it))

    def test_missing_intensity_is_rejected_when_threshold_enabled(self):
        xyz, it = scan_to_xyz([1.0, 2.0], [], 0.0, 0.1,
                              intensity_min=500.0)
        self.assertEqual(0, len(xyz))
        self.assertEqual(0, len(it))


class ClusterTest(unittest.TestCase):
    def test_splits_blobs_and_drops_low_intensity_and_near_artifacts(self):
        pts = (blob(3.0, 0.0, 0.0) + blob(3.0, 0.6, 0.0)
               + [(0.11, 0.06, -0.02, 150.0)] * 7           # 雷达近距伪影
               + [(5.0, 5.0, 0.0, 40.0)] * 5)               # 低强度墙面
        xyz = np.array([p[:3] for p in pts])
        it = np.array([p[3] for p in pts])
        out = cluster_centroids(xyz, it, intensity_min=150.0, min_range=0.3,
                                link_dist=0.2, min_pts=3, max_pts=300)
        self.assertEqual(2, len(out))
        ys = sorted(c[1] for c in out)
        self.assertAlmostEqual(0.0, ys[0], places=4)
        self.assertAlmostEqual(0.6, ys[1], places=4)


    def test_max_extent_rejects_wide_specular_wall_band(self):
        # 镜面墙带: 沿切向连续宽 0.6m; 真正反光板是窄簇
        wide = [(5.0, y, 0.0, 900.0) for y in np.linspace(0.0, 0.6, 15)]
        narrow = [(5.0, y, 0.0, 900.0) for y in (1.0, 1.05, 1.10)]
        pts = wide + narrow
        xyz = np.array([p[:3] for p in pts])
        it = np.array([p[3] for p in pts])
        out = cluster_centroids(xyz, it, intensity_min=100.0, min_range=0.3,
                                link_dist=0.08, min_pts=2, max_pts=300,
                                max_extent=0.25)
        self.assertEqual(1, len(out))
        self.assertAlmostEqual(1.05, out[0][1], places=3)

    def test_link_distance_must_be_smaller_than_the_pair_gap(self):
        # 这是现场踩过的坑: link_dist=0.20 会把间距 0.199m 的那对连成一个簇,
        # 间距编码直接消失。0.08 才能把两块板分开。
        pts = blob(3.0, 0.0, 0.0) + blob(3.0, 0.199, 0.0)
        xyz = np.array([p[:3] for p in pts])
        it = np.array([p[3] for p in pts])
        merged = cluster_centroids(xyz, it, intensity_min=150.0, min_range=0.3,
                                   link_dist=0.20, min_pts=3, max_pts=300)
        split = cluster_centroids(xyz, it, intensity_min=150.0, min_range=0.3,
                                  link_dist=0.08, min_pts=3, max_pts=300)
        self.assertEqual(1, len(merged))
        self.assertEqual(2, len(split))


class PairDetectorTest(unittest.TestCase):
    def setUp(self):
        self.det = PairDetector(CODES, tol=0.035, dz_max=0.15, max_range=12.0)

    def test_identifies_pair_by_separation(self):
        clusters = [(3.0, 0.0, 0.0), (3.0, 0.20, 0.0),      # 20cm -> A-1
                    (6.0, 0.0, 0.0), (6.0, 0.50, 0.0)]      # 50cm -> B-2
        pairs = self.det.detect(clusters)
        self.assertEqual(2, len(pairs))
        names = sorted(p['name'] for p in pairs)
        self.assertEqual(['A-1', 'B-2'], names)
        for p in pairs:
            self.assertLess(p['sep_err'], 1e-6)

    def test_rejects_separation_that_matches_no_code(self):
        pairs = self.det.detect([(3.0, 0.0, 0.0), (3.0, 0.35, 0.0)])
        self.assertEqual([], pairs)

    def test_each_cluster_used_once_when_pairs_overlap(self):
        # 3 块板等距 20cm: (0,0.20) 与 (0.20,0.40) 都是 20cm 候选, 只能取一组
        pairs = self.det.detect([(4.0, 0.0, 0.0), (4.0, 0.20, 0.0), (4.0, 0.40, 0.0)])
        self.assertEqual(1, len(pairs))
        a, b = pairs[0]['members']
        self.assertNotEqual(a, b)

    def test_ignores_pairs_beyond_max_range(self):
        pairs = self.det.detect([(20.0, 0.0, 0.0), (20.0, 0.20, 0.0)])
        self.assertEqual([], pairs)

    def test_rejects_pairs_at_different_heights(self):
        pairs = self.det.detect([(3.0, 0.0, 0.0), (3.0, 0.20, 0.5)])
        self.assertEqual([], pairs)

    def test_center_and_axis(self):
        pairs = self.det.detect([(3.0, 0.0, 0.0), (3.0, 0.50, 0.0)])
        self.assertEqual(1, len(pairs))
        p = pairs[0]
        self.assertAlmostEqual(3.0, p['center'][0], places=6)
        self.assertAlmostEqual(0.25, p['center'][1], places=6)
        self.assertAlmostEqual(0.0, p['axis'][0], places=6)
        self.assertAlmostEqual(1.0, p['axis'][1], places=6)


class BoardMatcherTest(unittest.TestCase):
    """单块反光贴按墙面地图位置关联 -> 沿廊位姿修正 (不依赖间距编码)。"""

    def _body_board(self, lx, ly, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = lx - pose[0], ly - pose[1]
        return dict(name='', x=c * dx + s * dy, y=-s * dx + c * dy, z=0.0)

    def test_single_board_corrects_translation_only(self):
        known = [dict(name='N1', x=10.0, y=0.0)]
        mb = BoardMatcher(known, assoc_gate=3.0, max_correction=3.0,
                          sigma_xy=0.08)
        true_pose = (0.0, 0.0, 0.0)
        wrong_pose = (0.6, 0.0, 0.0)       # 当前沿廊偏 0.6m
        bodies = [self._body_board(10.0, 0.0, true_pose)]
        fix = mb.match(bodies, wrong_pose)
        self.assertIsNotNone(fix)
        self.assertEqual(1, fix['n_boards'])
        self.assertAlmostEqual(0.0, fix['x'], places=6)
        self.assertAlmostEqual(0.0, fix['y'], places=6)
        self.assertAlmostEqual(0.0, fix['yaw'], places=6)
        self.assertGreater(fix['sigma_yaw'], 1.0)   # 单板不能可靠定航向

    def test_two_boards_correct_translation_and_yaw(self):
        known = [dict(name='N1', x=10.0, y=0.0),
                 dict(name='N2', x=20.0, y=5.0)]
        mb = BoardMatcher(known, assoc_gate=3.0, max_correction=3.0,
                          sigma_xy=0.08)
        true_pose = (1.0, 2.0, 0.1)
        wrong_pose = (1.6, 2.0, 0.1 + math.radians(2.0))
        bodies = [self._body_board(k['x'], k['y'], true_pose) for k in known]
        fix = mb.match(bodies, wrong_pose)
        self.assertIsNotNone(fix)
        self.assertEqual(2, fix['n_boards'])
        self.assertAlmostEqual(true_pose[0], fix['x'], places=5)
        self.assertAlmostEqual(true_pose[1], fix['y'], places=5)
        self.assertAlmostEqual(true_pose[2], fix['yaw'], places=5)

    def test_rejects_boards_far_from_map_landmarks(self):
        mb = BoardMatcher([dict(name='N1', x=10.0, y=0.0)],
                          assoc_gate=3.0, max_correction=3.0)
        bodies = [self._body_board(30.0, 0.0, (0.0, 0.0, 0.0))]
        self.assertIsNone(mb.match(bodies, (0.0, 0.0, 0.0)))

    def test_rejects_excessive_pose_correction(self):
        mb = BoardMatcher([dict(name='N1', x=10.0, y=0.0)],
                          assoc_gate=3.0, max_correction=1.0)
        # 观测到的板离地标 2.5m (在 assoc_gate 内), 但修正量超过 max_correction
        bodies = [dict(name='', x=12.5, y=0.0, z=0.0)]
        self.assertIsNone(mb.match(bodies, (0.0, 0.0, 0.0)))

    def test_associates_nearest_and_uses_each_landmark_once(self):
        known = [dict(name='N1', x=10.0, y=0.0),
                 dict(name='N2', x=12.0, y=0.0)]
        mb = BoardMatcher(known, assoc_gate=3.0, max_correction=3.0)
        # 两个观测都靠近 N1/N2; 最近分配应一对一, 而不是都配到 N1
        bodies = [self._body_board(10.1, 0.0, (0.0, 0.0, 0.0)),
                  self._body_board(12.2, 0.0, (0.0, 0.0, 0.0))]
        fix = mb.match(bodies, (0.0, 0.0, 0.0))
        self.assertIsNotNone(fix)
        self.assertEqual(2, fix['n_boards'])
        self.assertEqual(['N1', 'N2'], sorted(fix['names']))


class AxisTest(unittest.TestCase):
    def test_150_degrees_is_equivalent_to_minus_30(self):
        a = canonical_axis(math.cos(math.radians(150)), math.sin(math.radians(150)))
        self.assertAlmostEqual(math.radians(-30), a, places=6)

    def test_minus_90_stays_inside_half_circle(self):
        a = canonical_axis(0.0, -1.0)
        self.assertLessEqual(abs(a), math.pi * 0.5 + 1e-9)

    def test_wrap_pi(self):
        self.assertAlmostEqual(-math.pi + 0.1, wrap_pi(math.pi + 0.1), places=9)


class BodyFrameTest(unittest.TestCase):
    def test_identity_extrinsics_keeps_coordinates(self):
        pr = dict(name='A-1', code=0.2, sep=0.2, sep_err=0.0,
                  center=(3.0, 0.5, 0.1), axis=(0.0, 1.0, 0.0))
        pb = pair_to_body(pr, IDENTITY_R, ZERO_T)
        self.assertAlmostEqual(3.0, pb['x'], places=6)
        self.assertAlmostEqual(0.5, pb['y'], places=6)
        self.assertAlmostEqual(math.pi * 0.5, abs(pb['yaw']), places=6)

    def test_rotates_90_degrees_and_translates(self):
        R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        pr = dict(name='A-1', code=0.2, sep=0.2, sep_err=0.0,
                  center=(1.0, 0.0, 0.0), axis=(1.0, 0.0, 0.0))
        pb = pair_to_body(pr, R, (0.5, 0.0, 0.0))
        self.assertAlmostEqual(0.5, pb['x'], places=6)
        self.assertAlmostEqual(1.0, pb['y'], places=6)


class ObservationTest(unittest.TestCase):
    def test_observation_has_no_map_coordinates(self):
        pb = dict(name='A-1', code=0.2, sep=0.2, sep_err=0.01,
                  x=2.0, y=0.3, z=0.1, yaw=0.05)
        obs = make_observation(pb, 1234.5, session='s1')
        self.assertEqual('reflector_pair', obs['type'])
        self.assertEqual('A-1', obs['key'])
        self.assertAlmostEqual(2.0, obs['x'], places=6)
        self.assertAlmostEqual(0.3, obs['y'], places=6)
        self.assertNotIn('map_x', obs)
        self.assertNotIn('map_y', obs)

    def test_observation_can_mark_source(self):
        pb = dict(name='A-1', code=0.2, sep=0.2, sep_err=0.01,
                  x=2.0, y=0.3, z=0.0, yaw=0.05)
        obs = make_observation(pb, 1.0, source='2d')
        self.assertEqual('2d', obs['source'])

    def test_yaw_sigma_is_weaker_for_a_short_pair(self):
        short = make_observation(dict(name='A-1', code=0.2, sep=0.20, sep_err=0.0,
                                      x=0, y=0, z=0, yaw=0), 1.0)
        wide = make_observation(dict(name='B-2', code=0.5, sep=0.50, sep_err=0.0,
                                     x=0, y=0, z=0, yaw=0), 1.0)
        self.assertGreater(short['sigma_yaw'], wide['sigma_yaw'])
        self.assertAlmostEqual(math.atan2(0.05, 0.20), short['sigma_yaw'], places=4)

    def test_jsonl_roundtrip(self):
        d = tempfile.mkdtemp()
        path = os.path.join(d, 'obs.jsonl')
        log = ObservationLog(path)
        obs = make_observation(dict(name='A-1', code=0.2, sep=0.2, sep_err=0.0,
                                    x=1, y=2, z=0.1, yaw=0.0), 10.0, 's')
        self.assertTrue(log.write(obs, 10.0))
        log.close()
        rows = read_jsonl(path)
        self.assertEqual(1, len(rows))
        self.assertEqual('A-1', rows[0]['key'])


class Solve2DTest(unittest.TestCase):
    def test_maps_source_onto_target(self):
        # 契约: solve_2d(target, source) 返回 (yaw, tx, ty), 使 R*source + t = target
        target = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)]
        yaw, tx, ty = 0.3, 1.5, -2.0
        c, s = math.cos(yaw), math.sin(yaw)
        source = [(c * x - s * y + tx, s * x + c * y + ty) for (x, y) in target]
        gy, gx, gy2, rms = solve_2d(target, source)
        cc, ss = math.cos(gy), math.sin(gy)
        for (kx, ky), (dx, dy) in zip(target, source):
            self.assertAlmostEqual(kx, cc * dx - ss * dy + gx, places=6)
            self.assertAlmostEqual(ky, ss * dx + cc * dy + gy2, places=6)
        self.assertLess(rms, 1e-9)


class PairMatcherTest(unittest.TestCase):
    def setUp(self):
        self.known = [dict(name='A-1', x=10.0, y=0.0, yaw=0.0),
                      dict(name='B-2', x=10.0, y=4.0, yaw=0.0)]
        self.true_pose = (8.0, 2.0, 0.10)
        self.drift_pose = (7.6, 2.3, 0.15)

    def test_two_pairs_give_accurate_pose_and_tight_yaw(self):
        body = [pair_body_from_known(k['x'], k['y'], k['yaw'], self.true_pose,
                                     0.5, k['name']) for k in self.known]
        m = PairMatcher(self.known)
        fix = m.match(body, self.drift_pose)
        self.assertIsNotNone(fix)
        self.assertAlmostEqual(self.true_pose[0], fix['x'], places=6)
        self.assertAlmostEqual(self.true_pose[1], fix['y'], places=6)
        self.assertAlmostEqual(self.true_pose[2], fix['yaw'], places=6)
        self.assertEqual(2, fix['n_pairs'])
        # 2 对可见: yaw 由长基线质心给出, sigma 很小
        self.assertLess(fix['sigma_yaw'], 0.03)

    def test_single_pair_gives_full_pose_but_weak_yaw(self):
        k = self.known[0]
        body = [pair_body_from_known(k['x'], k['y'], k['yaw'], self.true_pose,
                                     0.20, k['name'])]
        m = PairMatcher(self.known)
        fix = m.match(body, self.drift_pose)
        self.assertIsNotNone(fix)
        self.assertAlmostEqual(self.true_pose[0], fix['x'], places=6)
        self.assertAlmostEqual(self.true_pose[1], fix['y'], places=6)
        self.assertAlmostEqual(self.true_pose[2], fix['yaw'], places=6)
        self.assertEqual(1, fix['n_pairs'])
        # 一对 20cm 板: 板轴噪声约 asin(0.05/0.20) ~ 14deg, 必须如实标出来
        self.assertGreater(fix['sigma_yaw'], 0.20)

    def test_rejects_correction_beyond_limit(self):
        body = [pair_body_from_known(k['x'], k['y'], k['yaw'], self.true_pose,
                                     0.5, k['name']) for k in self.known]
        m = PairMatcher(self.known, max_correction=0.1)
        self.assertIsNone(m.match(body, self.drift_pose))

    def test_rejects_excessive_yaw_correction(self):
        body = [pair_body_from_known(k['x'], k['y'], k['yaw'],
                                     (7.6, 2.3, 0.9), 0.5, k['name'])
                for k in self.known]
        m = PairMatcher(self.known, max_correction_deg=20.0, max_correction=10.0)
        self.assertIsNone(m.match(body, self.drift_pose))

    def test_ignores_unknown_pair_names(self):
        body = [dict(name='Z-9', code=0.2, sep=0.2, sep_err=0.0,
                     x=1.0, y=0.0, z=0.0, yaw=0.0)]
        self.assertIsNone(PairMatcher(self.known).match(body, self.drift_pose))

    def test_no_known_landmarks_means_no_fix(self):
        body = [pair_body_from_known(10.0, 0.0, 0.0, self.true_pose, 0.2, 'A-1')]
        self.assertIsNone(PairMatcher([]).match(body, self.drift_pose))


if __name__ == '__main__':
    unittest.main()
