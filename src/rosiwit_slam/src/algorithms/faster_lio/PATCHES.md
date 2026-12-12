# PATCHES — local changes to vendored Faster-LIO

Upstream: https://github.com/gaoxiang12/faster-lio
Pinned commit: `8038fbac95283708fe2aa30658b7e116a7ace6d8`
License: GPL-2.0 (see `LICENSE` / `NOTICE`)

This file records every deviation of
`src/rosiwit_slam/src/algorithms/faster_lio` (sources) and
`src/rosiwit_slam/include/algorithms/faster_lio` (headers) from the pinned
upstream commit.

## Status

Task 1 (vendoring): no source patches. Three upstream blobs were CRLF in the
archive and are committed as LF because of the repo-wide `.gitattributes`
(`* text=auto eol=lf`); content is unchanged:

- `include/IKFoM_toolkit/mtk/types/S2.hpp`
- `include/ivox3d/eigen_types.h`
- `include/ivox3d/hilbert.hpp`

Task 2 (ROS decoupling + GCC 7.5 PSTL): source patches **applied on
2026-12-11**; see the table below. No LIO math, residuals, covariance, or iVox
indexing/lookup semantics were changed.

## Applied patches — Task 2 (2026-12-11)

| # | File | Diff summary | Reason |
|---|------|--------------|--------|
| 1 | `include/common_lib.h` | Removed `eigen_conversions/eigen_msg.h`, `nav_msgs/Odometry.h`, `sensor_msgs/Imu.h`; added `slam_core/slam_types.h` and `IMUSample`/`PoseStamped`/`IMUPtr` aliases; `MeasureGroup::imu_` is now `std::deque<IMUPtr>`; removed `DEBUG_FILE_DIR` / `ROOT_DIR`; removed the unused `<unsupported/Eigen/ArpackSupport>` include (fails under the project-wide `EIGEN_MPL2_ONLY`). | Core must build without ROS. |
| 2 | `include/imu_processing.hpp` | Removed ROS message includes; `sensor_msgs::Imu` → `IMUSample` (`acc`/`gyro`/`time`); `last_imu_`/`v_imu_` hold `IMUPtr`; removed `fout_imu_` and the `ROOT_DIR` debug log; `ROS_ASSERT` → `CHECK`; added `inline` to the header-defined free function and out-of-class member definitions (ODR: the core header is now included by the test TU as well as `laser_mapping.cc`). | Remove ROS message dependency; multi-TU link. |
| 3 | `include/laser_mapping.h` | Removed `ros/ros.h`, `sensor_msgs/*`, `nav_msgs/*`, `livox_ros_driver/*`, `tf`, `pointcloud_preprocess.h`, `preprocess_`, `InitROS`, `LoadParams(ros::NodeHandle)`, `SubAndPubToROS`, callbacks, publishers, TF frames and message members. Added `inputCloud(cloud,start,end)`, `inputImu(IMUSample)`, `processOnce()`, `getOdometry/getBodyCloud/getWorldCloud/getGlobalMap`. Kept `Run`, `SyncPackages`, `ObsModel`, `MapIncremental`, `IMUProcess`, iVox. | Non-ROS entry points; Phase 1 excludes Livox preprocessing. |
| 4 | `src/laser_mapping.cc` | Removed ROS publishers/subscribers/TF/Livox callbacks and `Publish*`/`Savetrajectory`/`Finish`; params are YAML-only (`publish`/`pcd_save`/ROS topics ignored); `inputCloud` records frame start/end; `processOnce` is the synchronous pipeline; added core getters and `getGlobalMap` (iVox LRU current nodes only). PSTL: `MapIncremental` serial (shared `points_to_add`/`point_no_need_downsample` appends); both `ObsModel` loops use `#pragma omp parallel for` over independent per-point/per-row state. `#include <execution>` removed. **Config contract:** required keys are validated with `as<T>()` and fail `InitWithoutROS` when missing/invalid — `mapping` section, `mapping/{extrinsic_T,extrinsic_R,gyr_cov,acc_cov,b_gyr_cov,b_acc_cov,det_range}`, `filter_size_surf`, `filter_size_map`, `ivox_grid_resolution`. Lenient optional keys use defaults — `max_iteration` (4), `esti_plane_threshold` (0.1), `cube_side_length` (200), `ivox_nearby_type` (18), `mapping/extrinsic_est_en` (true), `preprocess/lidar_type` (ignored by the ROS-free core). | ROS decoupling + GCC 7.5 has no PSTL; no silent zero-extrinsic fallback. |
| 5 | `include/ivox3d/ivox3d.h` | Removed `#include <execution>`; `AddPoints` serial (shared `grids_map_`/`grids_cache_` mutation); `GetClosestPoint(cloud, …)` uses `#pragma omp parallel for` over independent output slots; added read-only `GetAllPoints` for map export. Indexing/lookup math unchanged. | GCC 7.5 has no PSTL; serial/locked inserts. |
| 6 | `include/use-ikfom.hpp` | Added `inline` to `process_noise_cov`, `get_f`, `df_dx`, `df_dw`, `SO3ToEuler` (ODR for the multi-TU test link). Mathematical expressions unchanged. | Header is now included by more than one TU. |
| 7 | *new* `include/glog/logging.h` | Minimal shim: `LOG(INFO/WARNING/ERROR)` → `std::cerr`, `CHECK` → `std::cerr` + `abort`, `DLOG` → `LOG`, `VLOG` → discarded stream, `InitGoogleLogging`/`ShutdownGoogleLogging` no-ops. CMake does `find_package(glog QUIET)` (fallback `find_path`/`find_library`): when system glog is found it links it and adds `vendor/include` with `-idirafter` so system headers win (Ceres also needs `DCHECK*`/`CHECK_*`); when glog is not found it adds `vendor/include` with `-I` so the shim wins and no glog library is required. | Self-contained Phase 1 build without system glog; headers and libraries stay consistent; no shadowing of Ceres. |
| 8 | *new* `include/faster_lio/Pose6D.h` | Plain `faster_lio::Pose6D` struct with `offset_time` + `boost::array<double,{3,3,3,3,9}>`, matching the upstream `msg/Pose6D.msg` field types. | Remove the generated ROS message dependency. |
| 9 | `src/pointcloud_preprocess.cc` / `include/pointcloud_preprocess.h` | **No change**; excluded from the Phase 1 build. | Livox-specific preprocessing is out of scope for Phase 1. |
| 10 | `include/options.h` / `src/options.cc` | Reviewed; **no change needed** (already ROS-free). | — |
| 11 | `include/utils.h` / `src/utils.cc` | Reviewed; **no change needed** (only glog formatting + timing helpers; no ROS). | — |

## Build integration (not a source patch)

`src/rosiwit_slam/CMakeLists.txt` adds `src/algorithms/faster_lio/{laser_mapping,options,utils}.cc`
to `rosiwit_slam`, adds `-idirafter include/algorithms/faster_lio`, keeps
yaml-cpp/OpenMP, and does **not** add `-march=native` (the flag was never
present in this repo). `pointcloud_preprocess.cc` stays out of the build.

## Rules for future patches

- Do not change LIO math, iVox indexing semantics, or IKFoM behaviour.
- Keep changes mechanical (types, transport, build compatibility).
- Add one row per touched file (or per logical change) with a short diff
  summary; update the Status section.
