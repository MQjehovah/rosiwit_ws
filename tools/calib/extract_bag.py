# -*- coding: utf-8 -*-
"""从 rosbag 导出标定输入 (位姿轨迹 + 陀螺偏航角速度).

用法示例:
  python3 tools/calib/extract_bag.py calib.bag --out /tmp/calib \
      --ref /lio_odom --odom /odom --imu /imu

说明:
  * ref 必须是**纯几何雷达里程** (标定参考). 不要用 /lio_odom 之外的 LIO 结果,
    否则 gyro 尺度会自证. 若参考轨迹是离线导出的 CSV, 直接给 solve_calib.py.
  * IMU 俯装时 gyro.z 不是偏航角速度; 用 --up x,y,z 指定机体系 up 方向
    (与位姿融合层同口径: yaw_rate = ω·up).
"""
import argparse
import math
import os
import sys


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--out", default="/tmp/calib")
    ap.add_argument("--ref", default="/lio_odom", help="参考轨迹 topic (纯几何雷达里程)")
    ap.add_argument("--odom", default="/odom")
    ap.add_argument("--imu", default="/imu")
    ap.add_argument("--up", default="0,0,1", help="机体系 up 方向 (IMU 系), 俯装时改这里")
    args = ap.parse_args()

    import rosbag  # 仅在有 ROS 的机器上可用

    try:
        up = [float(v) for v in args.up.split(",")]
        n = math.sqrt(sum(v * v for v in up))
        up = [v / n for v in up]
    except Exception:
        print("bad --up", file=sys.stderr)
        return 2

    os.makedirs(args.out, exist_ok=True)
    ref_f = open(os.path.join(args.out, "ref.csv"), "w", encoding="utf-8")
    odom_f = open(os.path.join(args.out, "odom.csv"), "w", encoding="utf-8")
    imu_f = open(os.path.join(args.out, "imu.csv"), "w", encoding="utf-8")
    ref_f.write("# t,x,y,yaw\n")
    odom_f.write("# t,x,y,yaw\n")
    imu_f.write("# t,yaw_rate\n")

    n_ref = n_odom = n_imu = 0
    with rosbag.Bag(args.bag, "r") as bag:
        for topic, msg, t in bag.read_messages(topics=[args.ref, args.odom, args.imu]):
            stamp = msg.header.stamp.to_sec() if hasattr(msg, "header") else t.to_sec()
            if topic in (args.ref, args.odom):
                if hasattr(msg, "pose"):
                    p = msg.pose.pose if hasattr(msg.pose, "pose") else msg.pose
                else:
                    p = msg
                yaw = yaw_from_quat(p.orientation)
                line = f"{stamp:.6f},{p.position.x:.6f},{p.position.y:.6f},{yaw:.6f}\n"
                if topic == args.ref:
                    ref_f.write(line)
                    n_ref += 1
                else:
                    odom_f.write(line)
                    n_odom += 1
            else:
                w = msg.angular_velocity
                rate = w.x * up[0] + w.y * up[1] + w.z * up[2]
                imu_f.write(f"{stamp:.6f},{rate:.6f}\n")
                n_imu += 1
    ref_f.close()
    odom_f.close()
    imu_f.close()
    print(f"ref={n_ref} ({args.ref})  odom={n_odom} ({args.odom})  imu={n_imu} ({args.imu})")
    print(f"written to {args.out}")
    if n_ref < 10 or n_odom < 10 or n_imu < 10:
        print("WARN: too few samples (check topic names / bag)", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
