# Offline frontend evaluation helpers

Small, ROS1/Python2 scripts used for the FASTER-LIO Phase 2 offline comparison
(design doc `docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md` §15).
No bag or result file is committed.

## Source bag

| item | value |
|---|---|
| file | `remap_20261202.bag` (930 MB, 126 s) |
| sha256 | `9e3a1007f774ff01b6774fdb20936a2cc04a3591357e06f03f632d30665e4fd5` |
| topics used | `/vanjee_points722`, `/vanjee_lidar_imu_packets`, `/tf`, `/tf_static`, `/odom` |
| recorded outputs | `/lio_odom`, `/global_map`, `/mapping_path`, `/slam/debug/state` |

The recorded outputs come from `rosiwit_slam_ros1_node` running `SlamPipeline` with
`modules.frontend: faster_lio_frontend` and `fast_lio2_frontend` (same bag, same temporary
config, `OMP_NUM_THREADS=4`).

## Commands

```bash
# 1) /lio_odom -> TUM, and print topic counts / map size / path poses
python2 extract_bag.py <out>/topics.bag <out>/run

# 2) de-duplicate /lio_odom by header stamp, nearest-stamp pairing (<=20 ms),
#    SE(3) alignment (no scale), residual report
python2 compare_traj.py <out_fl>/run_tum.txt <out_flio2>/run_tum.txt

# 3) dominant plane (ground) of the last /global_map message
python2 map_plane.py <out>/topics.bag
```

Requires ROS1 Melodic (for `rosbag`) and NumPy; run with `python2` (Melodic's `rosbag`
Python bindings are Python 2).

## Reference output (2026-12-11)

```
$ python2 extract_bag.py out_fl/topics.bag out_fl/run
odom_msgs=6726 map_msgs=3 map_points=9877 map_frame=map path_poses=1246
t=[1796220281.362, 1796220407.457] path_len=22.02m x=[-0.02, 8.45] y=[-1.51, 2.53] z=[-3.62, 0.17]
first=(0.000,-0.311,-1.035) last=(6.149,-0.450,-0.822)

$ python2 extract_bag.py out_flio2/topics.bag out_flio2/run
odom_msgs=6709 map_msgs=3 map_points=10746 map_frame=map path_poses=1243
t=[1796220281.672, 1796220407.457] path_len=21.74m x=[-0.03, 8.60] y=[-1.22, 4.33] z=[-1.09, -0.97]
first=(-0.006,0.454,-0.980) last=(6.253,0.260,-1.059)

$ python2 compare_traj.py out_fl/run_tum.txt out_flio2/run_tum.txt
out_fl/run_tum.txt: rows=6726 unique_stamps=1246
out_flio2/run_tum.txt: rows=6709 unique_stamps=1243
paired unique stamps=1243/1246 (99.8%), max_dt=0.000000s
trans residual after SE(3) alignment: mean=0.042m median=0.039m p95=0.087m max=0.159m
constant frame rotation R: 42.44deg
rotation residual after alignment: mean=1.28deg p95=2.19deg max=5.19deg
...
path_len A=22.01m B=21.74m

$ python2 map_plane.py out_fl/topics.bag
points=9877 frame=map
dominant plane: inliers=1904 (19.3%) normal=[-0.0024 0.6771 0.7359] angle_to_z=42.62deg

$ python2 map_plane.py out_flio2/topics.bag
points=10746 frame=map
dominant plane: inliers=1956 (18.2%) normal=[0.0066 0.0141 0.9999] angle_to_z=0.89deg
```

### Why `/lio_odom` rows != frames

`/lio_odom` (ROS1 outputs interface) is a high-rate publisher: it repeats the same pose
several times per lidar frame (about 5.4x). In the reference run it has 6726 raw rows but
only **1246 unique header stamps** (FASTER-LIO) and 6709 / **1243** (fast_lio2); the unique
stamp counts equal `/mapping_path`'s pose counts. `compare_traj.py` de-duplicates by header
stamp first, so each lidar frame counts exactly once. The earlier "6711" was the count of
raw rows that found a <20 ms match; the corrected count is **1243 unique stamps**
(1243/1246 FL frames; the 3 unmatched are the FL startup frames before FL2's first pose).

`extract_bag.py` prints `path_len` over the raw rows; duplicate rows add zero distance, so the
reference run reports 22.02 m there while `compare_traj.py` (de-duplicated) reports 22.01 m.
The small difference is float accumulation order, not a different trajectory.
