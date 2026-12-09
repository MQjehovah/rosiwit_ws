# -*- coding: utf-8 -*-
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from landmark_observations import (Observation, Pose, body_to_map, build_landmarks,
                                   map_to_body)


class TestLandmarkObservations(unittest.TestCase):
    def test_body_map_roundtrip(self):
        p = Pose(1, 0.0, 12.0, -3.0, 0.7)
        bx, by = 1.2, -0.4
        mx, my = body_to_map(bx, by, p)
        bx2, by2 = map_to_body(mx, my, p)
        self.assertAlmostEqual(bx, bx2, places=9)
        self.assertAlmostEqual(by, by2, places=9)

    def _obs_for(self, truth, poses, key="K", noise=0.02, seed=0):
        rnd = random.Random(seed)
        out = []
        for p in poses:
            bx, by = map_to_body(truth[0], truth[1], p)
            out.append(Observation("s", p.kf, p.t, "reflector", key,
                                   bx + rnd.gauss(0, noise), by + rnd.gauss(0, noise),
                                   0.0))
        return out

    def test_pose_change_moves_landmark(self):
        truth = (10.0, 5.0)
        poses = [Pose(i + 1, i * 1.0, i * 0.5, 0.0, 0.0) for i in range(10)]
        obs = self._obs_for(truth, poses)
        lms = build_landmarks(obs, {p.kf: p for p in poses}, min_obs=3)
        self.assertEqual(len(lms), 1)
        self.assertLess(math.hypot(lms[0]["x"] - truth[0], lms[0]["y"] - truth[1]), 0.05)
        # 模拟后端把位姿整体平移 (2, -1): 观测不变, 坐标应跟着走
        for p in poses:
            p.x += 2.0
            p.y -= 1.0
        lms2 = build_landmarks(obs, {p.kf: p for p in poses}, min_obs=3)
        self.assertLess(math.hypot(lms2[0]["x"] - (truth[0] + 2.0),
                                   lms2[0]["y"] - (truth[1] - 1.0)), 0.05)

    def test_outliers_are_downweighted(self):
        truth = (0.0, 0.0)
        poses = [Pose(i + 1, i * 1.0, 0.0, 0.0, 0.0) for i in range(20)]
        obs = self._obs_for(truth, poses, noise=0.01)
        # 20% 离群
        for i in range(4):
            obs[i].x += 0.8
            obs[i].y -= 0.6
        lms = build_landmarks(obs, {p.kf: p for p in poses}, min_obs=3)
        self.assertLess(math.hypot(lms[0]["x"], lms[0]["y"]), 0.05)

    def test_grouping_by_key(self):
        poses = [Pose(i + 1, 0.0, 0.0, 0.0, 0.0) for i in range(5)]
        a = self._obs_for((1.0, 1.0), poses, key="A")
        b = self._obs_for((5.0, 5.0), poses, key="B")
        lms = build_landmarks(a + b, {p.kf: p for p in poses}, min_obs=3)
        self.assertEqual(len(lms), 2)
        self.assertEqual({lm["key"] for lm in lms}, {"A", "B"})


if __name__ == "__main__":
    unittest.main()
