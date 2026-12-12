# vendor: fast_gicp (SMRT-AIST)

来源: https://github.com/SMRT-AIST/fast_gicp @ 0e7ec14 (2026-11-26)
位置: 仓库根目录 `vendor/fast_gicp` —— 原样 vendor 的第三方代码都放这里；
`src/*/third_party` 不复存在，私有化后的代码进 `src/<pkg>/{include,src}/algorithms`。

## 为什么搬出来

它原先作为独立 ROS 包放在 `ros1_ws/src/fast_gicp`，但核心
(`src/rosiwit_slam`) 只是拿它当算法库用，不需要 ROS 依赖，也不需要
CUDA / python 绑定 / 离线对齐工具。

## 保留了什么

只保留 SLAM 实际用到的 CPU 路径：

```
include/fast_gicp/gicp/fast_gicp.hpp
include/fast_gicp/gicp/gicp_settings.hpp
include/fast_gicp/gicp/lsq_registration.hpp
include/fast_gicp/gicp/impl/fast_gicp_impl.hpp
include/fast_gicp/gicp/impl/lsq_registration_impl.hpp
include/fast_gicp/so3/so3.hpp
src/fast_gicp.cpp
src/lsq_registration.cpp
```

## 去掉了什么

- `cuda/`、`fast_vgicp_cuda`、`ndt_cuda`（目标平台 aarch64，无 CUDA）
- `fast_vgicp` / `fast_gicp_st` / `experimental/fast_gicp_mp`（核心未使用）
- `src/align.cpp`、`src/kitti.cpp`、`src/python/`、`src/test/`、`docker/`、`scripts/`
- 上游 `thirdparty/{Sophus,Eigen,nvbio}` 子模块（CPU 路径不需要）

## 本地补丁（必须保留）

`pcl::PointXYZINormal` 的显式实例化。上游只有 PointXYZ / PointXYZI /
PointNormal / PointXYZRGB，而 SLAM 的 `PointType = pcl::PointXYZINormal`，
不补会在链接期 undefined reference。

- `src/fast_gicp.cpp:9`
- `src/lsq_registration.cpp:9`

更新上游时，重新拷贝后把这两行补回来。

## 另外几处本地修改

`include/fast_gicp/gicp/fast_gicp.hpp` 里增加了目标协方差缓存的开关与统计
（`setTargetCovarianceReuseEnabled` / `clearTargetCovarianceCache` /
`targetCovCacheStats`），核心的 `gicp_matcher.cpp` 依赖这三处：
定位时同一份地图连续配准可以复用目标点协方差，省掉每帧重算。

## 构建

`src/rosiwit_slam/CMakeLists.txt` 通过 `ROSIWIT_FAST_GICP_DIR`
指向 `../../vendor/fast_gicp`，显式列出两个 .cpp（不在 `src/` 下，GLOB
收不到），并把 `include/` 加进 include 路径。核心恒定定义
`ROSIWIT_USE_FAST_GICP`，`matcher=fast_gicp` 不再有"未找到就退化"的分支。
