# -*- coding: utf-8 -*-
"""无外部真值标定求解 (odom / IMU / 雷达几何三源互验).

用法:
  python3 tools/calib/solve_calib.py \
      --ref /tmp/calib/ref.csv --odom /tmp/calib/odom.csv --imu /tmp/calib/imu.csv \
      --out /tmp/calib/calib_report.yaml

产物:
  calib_report.yaml : 参数 + 残差 + 警告
  segments.csv      : 每段 ref/odom 的距离与 yaw (即"雷达里程供 odom 标定"的明细)
"""
import argparse
import csv
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_lib as C


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", required=True, help="参考轨迹 CSV (t,x,y,yaw)")
    ap.add_argument("--odom", required=True, help="轮式 odom CSV (t,x,y,yaw)")
    ap.add_argument("--imu", required=True, help="陀螺偏航角速度 CSV (t,rate)")
    ap.add_argument("--out", default="calib_report.yaml")
    ap.add_argument("--seg", type=float, default=2.0, help="分段长度 (s)")
    ap.add_argument("--iterations", type=int, default=2)
    args = ap.parse_args()

    ref = C.load_pose_csv(args.ref)
    odom = C.load_pose_csv(args.odom)
    imu_t, imu_w = C.load_rate_csv(args.imu)
    if min(len(ref), len(odom), len(imu_t)) < 10:
        print("ERROR: too few samples", file=sys.stderr)
        return 1

    res = C.solve(ref, odom, imu_t, imu_w, seg_s=args.seg, iterations=args.iterations)
    rep = C.report_dict(res)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        yaml.safe_dump(rep, f, allow_unicode=True, sort_keys=False)

    seg_path = os.path.join(os.path.dirname(os.path.abspath(args.out)), "segments.csv")
    with open(seg_path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t0", "t1", "d_ref", "d_odom", "dyaw_ref", "dyaw_odom", "yaw_imu",
                    "valid", "why"])
        for s in res.segments:
            w.writerow([f"{s.t0:.3f}", f"{s.t1:.3f}", f"{s.d_ref:.5f}", f"{s.d_odom:.5f}",
                        f"{s.dyaw_ref:.6f}", f"{s.dyaw_odom:.6f}", f"{s.yaw_imu:.6f}",
                        int(s.valid), s.why])

    print("== calibration ==")
    print(f"wheel_scale = {res.wheel_scale:.6f}")
    print(f"yaw_scale   = {res.yaw_scale:.6f}")
    print(f"gyro_scale  = {res.gyro_scale:.6f}")
    print(f"gyro_bias   = {res.gyro_bias:.6f} rad/s")
    print(f"tau_odom    = {res.tau_odom:.4f} s")
    print(f"tau_imu     = {res.tau_imu:.4f} s")
    print("residuals   =", res.residuals)
    for wmsg in res.warnings:
        print("WARN:", wmsg)
    print(f"report: {args.out}")
    print(f"segments: {seg_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
