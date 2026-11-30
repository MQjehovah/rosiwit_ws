# -*- coding: utf-8 -*-
"""合成数据回归: 已知参数必须被恢复 (无外部真值, 三源互验).

运行: python3 tools/calib/test_calib.py
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_lib as C


def synth(s_w=1.03, s_theta=0.98, g=1.05, bias=0.002, tau=0.03):
    dt = 0.05
    t = np.arange(0.0, 120.0, dt)
    # 8 字: 双向 yaw 激励, 速度有快有慢
    x = 4.0 * np.sin(0.20 * t)
    y = 2.0 * np.sin(0.40 * t)
    dx = np.gradient(x, dt)
    dy = np.gradient(y, dt)
    yaw = np.unwrap(np.arctan2(dy, dx))
    ref = [C.PoseSample(float(t[i]), float(x[i]), float(y[i]), float(yaw[i]))
           for i in range(len(t))]

    step = np.hypot(np.diff(x), np.diff(y))
    yaw_step = np.diff(yaw)
    oy = np.concatenate([[yaw[0]], yaw[0] + np.cumsum(yaw_step / s_theta)])
    ox = np.concatenate([[x[0]], x[0] + np.cumsum(step / s_w * np.cos(oy[1:]))])
    oy_ = np.concatenate([[y[0]], y[0] + np.cumsum(step / s_w * np.sin(oy[1:]))])
    odom = [C.PoseSample(float(t[i]), float(ox[i]), float(oy_[i]), float(oy[i]))
            for i in range(len(t))]

    # IMU: 200Hz, 带时间偏移与噪声
    ti = np.arange(0.0, 120.0, 0.005)
    w_true = np.interp(ti - tau, t, np.gradient(yaw, dt))
    imu_w = w_true / g + bias + np.random.default_rng(7).normal(0.0, 2e-4, len(ti))
    return ref, odom, ti, imu_w


def check(name, got, want, tol, problems):
    if abs(got - want) > tol:
        problems.append(f"{name}: got {got:.6f}, want {want:.6f} (tol {tol})")


def main():
    ref, odom, ti, imu_w = synth()
    res = C.solve(ref, odom, ti, imu_w, seg_s=2.0, iterations=2)
    problems = []
    if not res.segments:
        print("FAIL: no segments")
        return 1
    check("wheel_scale", res.wheel_scale, 1.03, 0.01, problems)
    check("yaw_scale", res.yaw_scale, 0.98, 0.02, problems)
    check("gyro_scale", res.gyro_scale, 1.05, 0.02, problems)
    check("gyro_bias", res.gyro_bias, 0.002, 0.0008, problems)
    check("tau_imu", res.tau_imu, 0.03, 0.02, problems)
    print("params:", C.report_dict(res)["wheel_scale"], res.yaw_scale, res.gyro_scale,
          res.gyro_bias, res.tau_imu)
    print("residuals:", res.residuals)
    if problems:
        print("FAIL")
        for p in problems:
            print("  ", p)
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
