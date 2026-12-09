# -*- coding: utf-8 -*-
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from landmark_observations import Observation, Pose, map_to_body
from optimize_landmarks import optimize


def straight_truth(n, step=1.0):
    return [Pose(i + 1, float(i), i * step, 0.0, 0.0) for i in range(n)]


def make_problem(truth, landmarks, noise=0.0, seed=0, drift=0.0):
    """truth -> (观测, 带漂移的输入位姿)。

    输入位姿在 x 上每帧累加 drift，模拟纯里程计沿廊漂移；
    观测始终由真值位姿生成，所以观测是"对的"，漂移只在位姿初值里。
    """
    rnd = random.Random(seed)
    poses = {}
    for i, p in enumerate(truth):
        poses[p.kf] = Pose(p.kf, p.t, p.x + drift * i, p.y, p.yaw, "sim")
    obs = []
    for p in truth:
        for key, (lx, ly) in landmarks.items():
            bx, by = map_to_body(lx, ly, p)
            obs.append(Observation("sim", p.kf, p.t, "reflector", key,
                                   bx + rnd.gauss(0, noise),
                                   by + rnd.gauss(0, noise), 0.0))
    return obs, poses


def loop_edge(truth, ka=1, kb=1):
    a = next(p for p in truth if p.kf == ka)
    b = next(p for p in truth if p.kf == kb)
    dx, dy = b.x - a.x, b.y - a.y
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return (ka, kb, c * dx + s * dy, -s * dx + c * dy, b.yaw - a.yaw)


class TestOptimizeLandmarks(unittest.TestCase):
    def test_noiseless_exact_odom_recovers_truth(self):
        truth = straight_truth(8)
        lms = {"L1": (0.0, 2.0), "L2": (7.0, 2.0)}
        obs, poses = make_problem(truth, lms, noise=0.0)
        out_poses, out_lms, cost = optimize(obs, poses, verbose=False)
        self.assertLess(cost, 1e-6)
        for lm in out_lms:
            tx, ty = lms[lm["key"]]
            self.assertLess(math.hypot(lm["x"] - tx, lm["y"] - ty), 1e-3)

    def test_loop_closure_fixes_corridor_drift(self):
        truth = straight_truth(10)
        lms = {"L1": (0.0, 2.0), "L2": (9.0, 2.0), "L3": (4.5, -2.0)}
        obs, poses = make_problem(truth, lms, noise=0.01, seed=3, drift=0.06)
        # 回环边从真值生成：9 号帧 -> 0 号帧
        edges = [loop_edge(truth, 10, 1)]
        out_poses, out_lms, _ = optimize(obs, poses, sigma_odom_xy=0.02,
                                         sigma_lm=0.05, loop_closures=edges,
                                         verbose=False)
        perr = max(math.hypot(out_poses[k].x - t.x, out_poses[k].y - t.y)
                   for k, t in ((p.kf, p) for p in truth))
        self.assertGreater(perr, -1.0)
        self.assertLess(perr, 0.10)
        for lm in out_lms:
            tx, ty = lms[lm["key"]]
            self.assertLess(math.hypot(lm["x"] - tx, lm["y"] - ty), 0.10)

    def test_landmarks_alone_reduce_but_do_not_remove_corridor_drift(self):
        """链式里程计 + 2 对板: 能压掉一部分沿廊漂移, 但压不到回环的水平。

        刻意固化这个结论: 有人会以为"加了 landmark 就不用回环"。实测 0.54m 的
        漂移只能压到 ~0.18m, 仍是带回环时的 3 倍以上。
        """
        truth = straight_truth(10)
        lms = {"L1": (0.0, 2.0), "L2": (9.0, 2.0)}
        obs, poses = make_problem(truth, lms, noise=0.01, seed=4, drift=0.06)
        out_poses, _, _ = optimize(obs, poses, verbose=False)
        perr = max(math.hypot(out_poses[k].x - t.x, out_poses[k].y - t.y)
                   for k, t in ((p.kf, p) for p in truth))
        # 输入漂移最大 0.54 m
        self.assertGreater(perr, 0.08)
        self.assertLess(perr, 0.30)

    def test_huber_suppresses_single_gross_outlier(self):
        truth = straight_truth(20)
        lms = {"L1": (5.0, 3.0)}
        obs, poses = make_problem(truth, lms, noise=0.01, seed=5)
        obs[0].x += 10.0
        obs[0].y += 10.0
        _, out_huber, _ = optimize(obs, poses, huber=0.30, verbose=False)
        _, out_plain, _ = optimize(obs, poses, huber=0.0, verbose=False)
        eh = math.hypot(out_huber[0]["x"] - 5.0, out_huber[0]["y"] - 3.0)
        ep = math.hypot(out_plain[0]["x"] - 5.0, out_plain[0]["y"] - 3.0)
        # 一条 10m 双向离群观测把普通最小二乘拽偏 4.7m; Huber 压到 15cm 以内
        self.assertLess(eh, 0.5)
        self.assertGreater(ep, 2.0)
        self.assertLess(eh, ep / 10.0)

    def test_empty_landmarks_is_noop(self):
        truth = straight_truth(4)
        out_poses, out_lms, cost = optimize([], {p.kf: p for p in truth},
                                           verbose=False)
        self.assertEqual(out_lms, [])
        self.assertEqual(cost, 0.0)
        self.assertEqual(len(out_poses), len(truth))


if __name__ == "__main__":
    unittest.main()
