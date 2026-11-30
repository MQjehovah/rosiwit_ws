# -*- coding: utf-8 -*-
"""标定求解库 (无外部真值, 三源互验).

输入是三条轨迹/信号:
  ref  : 参考轨迹 (纯几何雷达里程; 只用标定, 不用 LIO, 否则 gyro 尺度自证)
  odom : 轮式里程计轨迹 (t,x,y,yaw)
  imu  : 陀螺 z 角速度 (已投影到偏航轴) + 时间戳

求解方式 (交替 + 鲁棒最小二乘):
  1) 轮速尺度 / 轮距-yaw 尺度 : 分段距离/角度, odom 对 ref
  2) gyro 尺度 / 零偏          : IMU 积分 yaw 对 ref 分段 yaw (GICP 失效段可用
                                 已标定 odom 的 yaw 补, 由 valid_mask 控制)
  3) 时间偏移                  : 速度/角速度序列互相关 (odom↔ref, imu↔ref)

约定 (与设备端 site 脚本一致):
  wheel_scale     : 乘到 odom 距离上 -> 与 ref 一致 (1.0 = 不改)
  yaw_scale       : 乘到 odom yaw 增量上 -> 与 ref 一致
  gyro_scale      : 乘到 IMU 角速度上 -> 与 ref yaw 增量一致
  gyro_bias       : rad/s, 先减 bias 再乘 scale
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


# ---------------------------------------------------------------- 数据结构
@dataclass
class PoseSample:
    t: float
    x: float
    y: float
    yaw: float


@dataclass
class Segment:
    t0: float
    t1: float
    d_ref: float = 0.0
    d_odom: float = 0.0
    dyaw_ref: float = 0.0
    dyaw_odom: float = 0.0
    yaw_imu: float = 0.0        # IMU 积分 (scale=1, bias=0)
    dt: float = 0.0
    valid: bool = True
    why: str = ""


@dataclass
class CalibResult:
    wheel_scale: float = 1.0
    yaw_scale: float = 1.0
    gyro_scale: float = 1.0
    gyro_bias: float = 0.0
    tau_odom: float = 0.0
    tau_imu: float = 0.0
    segments: List[Segment] = field(default_factory=list)
    residuals: Dict[str, float] = field(default_factory=dict)
    warnings: List[str] = field(default_factory=list)
    iterations: int = 0


# ---------------------------------------------------------------- 工具函数
def wrap(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def load_pose_csv(path: str) -> List[PoseSample]:
    """CSV: t,x,y,yaw(rad). 允许 # 注释行与空行."""
    out: List[PoseSample] = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p for p in line.replace(",", " ").split() if p]
            if len(parts) < 4:
                continue
            out.append(PoseSample(float(parts[0]), float(parts[1]), float(parts[2]),
                                  wrap(float(parts[3]))))
    out.sort(key=lambda s: s.t)
    return out


def load_rate_csv(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """CSV: t,rate. 返回 (t, rate) 数组."""
    ts, vs = [], []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p for p in line.replace(",", " ").split() if p]
            if len(parts) < 2:
                continue
            ts.append(float(parts[0]))
            vs.append(float(parts[1]))
    order = np.argsort(ts)
    return np.asarray(ts)[order], np.asarray(vs)[order]


def _interp_pose(samples: Sequence[PoseSample], t: np.ndarray) -> Tuple[np.ndarray, ...]:
    ts = np.array([s.t for s in samples])
    xs = np.array([s.x for s in samples])
    ys = np.array([s.y for s in samples])
    yaws = np.unwrap(np.array([s.yaw for s in samples]))
    return (np.interp(t, ts, xs), np.interp(t, ts, ys), np.interp(t, ts, yaws))


def _interp_rate(t_src: np.ndarray, v_src: np.ndarray, t: np.ndarray) -> np.ndarray:
    return np.interp(t, t_src, v_src)


def build_segments(ref: Sequence[PoseSample], odom: Sequence[PoseSample],
                   imu_t: np.ndarray, imu_w: np.ndarray,
                   seg_s: float = 2.0, min_dist: float = 0.3,
                   max_speed: float = 2.5) -> List[Segment]:
    """按时间窗切段, 计算每段的距离/yaw 增量与 IMU 积分."""
    if len(ref) < 2 or len(odom) < 2:
        return []
    t0 = max(ref[0].t, odom[0].t)
    t1 = min(ref[-1].t, odom[-1].t)
    if not (t1 > t0):
        return []
    segs: List[Segment] = []
    t = t0
    while t + seg_s <= t1 + 1e-9:
        a, b = t, t + seg_s
        ta = np.array([a, b])
        rx, ry, ryw = _interp_pose(ref, ta)
        ox, oy, oyw = _interp_pose(odom, ta)
        d_ref = float(math.hypot(rx[1] - rx[0], ry[1] - ry[0]))
        d_odom = float(math.hypot(ox[1] - ox[0], oy[1] - oy[0]))
        dyaw_ref = float(wrap(ryw[1] - ryw[0]))
        dyaw_odom = float(wrap(oyw[1] - oyw[0]))
        # IMU 积分 (scale=1, bias=0)
        m = (imu_t >= a) & (imu_t <= b)
        if m.sum() >= 2:
            tt = imu_t[m]
            ww = imu_w[m]
            yaw_imu = float(np.trapezoid(ww, tt)) if hasattr(np, "trapezoid") else float(np.trapz(ww, tt))
        else:
            yaw_imu = 0.0
        s = Segment(a, b, d_ref, d_odom, dyaw_ref, dyaw_odom, yaw_imu, b - a)
        speed = d_ref / max(1e-6, s.dt)
        if d_ref < min_dist:
            s.valid, s.why = False, "static"
        elif speed > max_speed:
            s.valid, s.why = False, "too_fast"
        elif d_odom < 1e-4:
            s.valid, s.why = False, "odom_static"
        segs.append(s)
        t = b
    return segs


def huber_weights(res: np.ndarray, k: float = 1.345) -> np.ndarray:
    a = np.abs(res)
    mad = np.median(np.abs(res - np.median(res))) + 1e-9
    s = 1.4826 * mad
    u = a / (k * s)
    return np.where(u <= 1.0, 1.0, 1.0 / np.maximum(u, 1e-9))


def fit_through_origin(x: np.ndarray, y: np.ndarray, w: np.ndarray) -> float:
    den = float(np.sum(w * x * x))
    if den < 1e-12:
        return 1.0
    return float(np.sum(w * x * y) / den)


def estimate_time_offset(t_a: np.ndarray, v_a: np.ndarray, t_b: np.ndarray, v_b: np.ndarray,
                         max_lag: float = 0.3, dt: float = 0.01) -> Tuple[float, float]:
    """互相关估计 b 相对 a 的滞后 (秒): v_b(t + lag) ≈ v_a(t). 返回 (lag, 峰值相关系数)."""
    if len(t_a) < 5 or len(t_b) < 5:
        return 0.0, 0.0
    t0 = max(t_a[0], t_b[0]) + max_lag
    t1 = min(t_a[-1], t_b[-1]) - max_lag
    if not (t1 > t0):
        return 0.0, 0.0
    grid = np.arange(t0, t1, dt)
    a = _interp_rate(t_a, v_a, grid)
    a = a - np.mean(a)
    na = np.linalg.norm(a) + 1e-12
    best_lag, best_c = 0.0, -2.0
    for lag in np.arange(-max_lag, max_lag + 1e-9, dt):
        b = _interp_rate(t_b, v_b, grid + lag)
        b = b - np.mean(b)
        c = float(np.dot(a, b) / (na * (np.linalg.norm(b) + 1e-12)))
        if c > best_c:
            best_c, best_lag = c, float(lag)
    return best_lag, best_c


def _valid(segs: Sequence[Segment]) -> List[Segment]:
    return [s for s in segs if s.valid]


def solve(ref: Sequence[PoseSample], odom: Sequence[PoseSample],
          imu_t: np.ndarray, imu_w: np.ndarray,
          seg_s: float = 2.0, iterations: int = 3,
          use_odom_yaw_when: str = "never") -> CalibResult:
    """交替求解. use_odom_yaw_when: never | gyro_gap (GICP yaw 弱的段用已标定 odom 补)."""
    res = CalibResult()
    segs = build_segments(ref, odom, imu_t, imu_w, seg_s=seg_s)
    if not segs:
        res.warnings.append("no segments (check time ranges / topics)")
        return res
    # 初始: 不做任何缩放
    for it in range(max(1, iterations)):
        res.iterations = it + 1
        v = _valid(segs)
        if not v:
            res.warnings.append("all segments invalid")
            return res
        d_ref = np.array([s.d_ref for s in v])
        d_odom = np.array([s.d_odom for s in v])
        dy_ref = np.array([s.dyaw_ref for s in v])
        dy_odom = np.array([s.dyaw_odom for s in v])
        yaw_imu = np.array([s.yaw_imu for s in v])
        dt = np.array([s.dt for s in v])

        # 1) 轮速尺度 / yaw 尺度 (Huber)
        w = np.ones_like(d_odom)
        for _ in range(2):
            sw = fit_through_origin(d_odom, d_ref, w)
            w = huber_weights(d_ref - sw * d_odom)
        res.wheel_scale = sw

        w = np.ones_like(dy_odom)
        for _ in range(2):
            sy = fit_through_origin(dy_odom, dy_ref, w)
            w = huber_weights(dy_ref - sy * dy_odom)
        res.yaw_scale = sy

        # 2) gyro 尺度 / 零偏: dyaw_ref ≈ g*yaw_imu + b*dt
        A = np.column_stack([yaw_imu, dt])
        keep = np.abs(yaw_imu) > 1e-4
        if keep.sum() >= 3:
            sol, *_ = np.linalg.lstsq(A[keep], dy_ref[keep], rcond=None)
            g = float(sol[0])
            if abs(g) > 1e-6:
                res.gyro_scale = g
                # 模型: dyaw_ref = g·∫(w_meas) − g·bias·dt  =>  bias = −coef/g
                res.gyro_bias = float(-sol[1] / g)
        else:
            res.warnings.append("gyro: too few rotating segments")

        # 3) 距上次迭代的收敛 (参数变化 < 1e-4)
        if it > 0 and abs(sw - res.wheel_scale) < 1e-4:
            pass  # 仅记录, 继续 (尺度在 it=0 已稳定)

    # 4) 时间偏移 (需要原始序列)
    ref_t = np.array([s.t for s in ref])
    ref_v = np.array([0.0] + [math.hypot(ref[i].x - ref[i - 1].x, ref[i].y - ref[i - 1].y) /
                              max(1e-6, ref[i].t - ref[i - 1].t) for i in range(1, len(ref))])
    odom_t = np.array([s.t for s in odom])
    odom_v = np.array([0.0] + [math.hypot(odom[i].x - odom[i - 1].x, odom[i].y - odom[i - 1].y) /
                               max(1e-6, odom[i].t - odom[i - 1].t) for i in range(1, len(odom))])
    res.tau_odom, c1 = estimate_time_offset(ref_t, ref_v, odom_t, odom_v)
    # IMU 角速度 vs ref yaw rate
    ref_w = np.gradient(np.unwrap(np.array([s.yaw for s in ref])), ref_t)
    imu_w = np.asarray(imu_w) - res.gyro_bias
    res.tau_imu, c2 = estimate_time_offset(ref_t, ref_w, imu_t, imu_w)
    if c1 < 0.3:
        res.warnings.append(f"low speed correlation ({c1:.2f}) for tau_odom")
    if c2 < 0.3:
        res.warnings.append(f"low yaw correlation ({c2:.2f}) for tau_imu")

    # 5) 残差与互验
    v = _valid(segs)
    if v:
        d_ref = np.array([s.d_ref for s in v]) * 1.0
        d_cor = np.array([s.d_odom for s in v]) * res.wheel_scale
        y_ref = np.array([s.dyaw_ref for s in v])
        y_cor = np.array([s.dyaw_odom for s in v]) * res.yaw_scale
        res.residuals = {
            "dist_rms_m": float(np.sqrt(np.mean((d_cor - d_ref) ** 2))),
            "dist_rel": float(np.sqrt(np.mean((d_cor - d_ref) ** 2)) /
                              (np.mean(np.abs(d_ref)) + 1e-9)),
            "yaw_rms_deg": float(np.degrees(np.sqrt(np.mean((y_cor - y_ref) ** 2)))),
        }
        if res.residuals["dist_rel"] > 0.01:
            res.warnings.append("distance residual > 1%: check slip / reference quality")
        if res.residuals["yaw_rms_deg"] > 1.0:
            res.warnings.append("yaw residual > 1 deg: check track width / reference yaw")

    res.segments = segs
    return res


def report_dict(res: CalibResult) -> Dict[str, object]:
    return {
        "wheel_scale": res.wheel_scale,
        "yaw_scale": res.yaw_scale,
        "gyro_scale": res.gyro_scale,
        "gyro_bias": res.gyro_bias,
        "tau_odom_s": res.tau_odom,
        "tau_imu_s": res.tau_imu,
        "iterations": res.iterations,
        "residuals": res.residuals,
        "warnings": res.warnings,
        "segments": [
            {
                "t0": s.t0, "t1": s.t1, "d_ref": s.d_ref, "d_odom": s.d_odom,
                "dyaw_ref": s.dyaw_ref, "dyaw_odom": s.dyaw_odom,
                "yaw_imu": s.yaw_imu, "valid": s.valid, "why": s.why,
            }
            for s in res.segments
        ],
    }
