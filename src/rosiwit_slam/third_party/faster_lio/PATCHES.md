# PATCHES — local changes to vendored Faster-LIO

Upstream: https://github.com/gaoxiang12/faster-lio
Pinned commit: `8038fbac95283708fe2aa30658b7e116a7ace6d8`
License: GPL-2.0 (see `LICENSE` / `NOTICE`)

This file records every deviation of
`src/rosiwit_slam/third_party/faster_lio` from the pinned upstream commit.

## Status

Task 1 (vendoring): **no source patches**. All vendored files are verbatim
copies of the pinned commit, except the line-ending normalization noted below
(repo-wide `.gitattributes` is `* text=auto eol=lf`).

- `include/IKFoM_toolkit/mtk/types/S2.hpp`: upstream blob is CRLF; normalized
  to LF on commit. No content change.
- `include/ivox3d/eigen_types.h`: upstream blob is CRLF; normalized to LF.
- `include/ivox3d/hilbert.hpp`: upstream blob is CRLF; normalized to LF.

## Planned patches — Task 2 (ROS decoupling + GCC 7.5 PSTL)

Status of every row below is **planned / not applied yet**. Task 2 must update
this table with the actual diff summary (and date) as each change lands.

| # | File | Planned change | Reason |
|---|------|----------------|--------|
| 1 | `include/common_lib.h` | Drop `ros/ros.h`, `sensor_msgs/*`, `nav_msgs/*`, `tf`, `eigen_conversions`; replace ROS `MeasureGroup::imu_` with core IMU queue; replace ROS `Pose6D` with plain struct include; drop `ROOT_DIR`. | Core must build without ROS. |
| 2 | `include/imu_processing.hpp` | `sensor_msgs::Imu` → `IMUSample`. | Remove ROS message dependency. |
| 3 | `include/laser_mapping.h` | Remove ROS/Livox includes, `Publish*`, `SubAndPubToROS`, `LoadParams(ros::NodeHandle)`, `preprocess_`; add `InitWithoutROS`, `inputCloud`, `inputImu`, `processOnce`, const getters. Keep `Run`, `SyncPackages`, `ObsModel`, `MapIncremental`, `IMUProcess`, iVox. | Non-ROS entry points + Phase 1 excludes Livox preprocessing. |
| 4 | `src/laser_mapping.cc` | Remove ROS publishers/subscribers, Livox callback, `pointcloud_preprocess` usage; point-cloud input via `inputCloud`; replace 3 `par_unseq`/`unseq` sites (implementations: serialize or `#pragma omp parallel for` for loops without shared writes); keep `points_to_add.emplace_back` and iVox insertion serial/locked. | ROS decoupling + GCC 7.5 has no PSTL. |
| 5 | `include/ivox3d/ivox3d.h` | Replace 2 `par_unseq`/`unseq` sites with OpenMP/serial equivalents; no shared writes. | GCC 7.5 has no PSTL. |
| 6 | `include/options.h` | Keep yaml-cpp parsing; ignore ROS topic fields; `ROOT_DIR`/file logging optional. | Non-ROS config. |
| 7 | `src/options.cc` | Same as options.h: yaml-cpp only, no ROS. | Non-ROS config. |
| 8 | `include/utils.h` | Drop ROS-dependent helpers; keep math/utility code. | Remove ROS dependency. |
| 9 | `src/utils.cc` | Drop ROS-dependent code; keep used helpers. | Remove ROS dependency. |
| 10 | *new* `include/glog/logging.h` | Minimal shim: `LOG`/`CHECK`/`DLOG`/`VLOG` → `std::cerr` + abort; `InitGoogleLogging` no-op. | Upstream depends on system glog; shim keeps Phase 1 self-contained. |
| 11 | *new* `include/faster_lio/Pose6D.h` | Plain `Pose6D` struct replacing `faster_lio::Pose6D` ROS message. | Remove message dependency. |
| 12 | `src/pointcloud_preprocess.cc` / `include/pointcloud_preprocess.h` | **No change**; excluded from the Phase 1 build. Reference only. | Livox-specific preprocessing is out of scope for Phase 1. |

## Rules for future patches

- Do not change LIO math, iVox indexing semantics, or IKFoM behaviour.
- Keep changes mechanical (types, transport, build compatibility).
- Add one row per touched file (or per logical change) with a short diff
  summary; update the Status section.
