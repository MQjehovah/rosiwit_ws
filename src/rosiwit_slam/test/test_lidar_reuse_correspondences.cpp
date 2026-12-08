// test/test_lidar_reuse_correspondences.cpp
//
// 2026-12-08 性能: 同一帧的 IEKF 多次迭代复用第 0 轮的对应关系 (kNN 邻居 + 平面度 + 选点)。
//
// 背景: updateLossFunc 被 IESKF 每次迭代调用; 每轮对每个点都重做 5 近邻搜索 + 3x3 协方差
// 特征分解。迭代之间状态只差几毫米, 这两步的输入几乎不变 (AO3 回放: 前端单帧 ~107ms,
// 这部分是最大单项)。复用后只按当前位姿重算残差:
//   点-面: n·(p_world - nearest)   (法向与最近地图点沿用第 0 轮)
//   点-点: |p_world - nearest|     (方向/间距按当前位姿重算)
//
// 本文件的契约:
//   1) 开关默认关 (出厂行为不变);
//   2) 开着时一帧只做一轮 kNN (点数 x 1), 关着时每轮都做 (点数 x 迭代数);
//   3) 复用后的最终位姿与完整搜索几乎一致 (只差线性化点)。
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "algorithms/fast_lio2/map_builder/commons.h"
#include "algorithms/fast_lio2/map_builder/ieskf.h"
#include "algorithms/fast_lio2/map_builder/lidar_processor.h"

namespace {

struct Scene {
    Config cfg;
    std::shared_ptr<IESKF> kf;
    std::unique_ptr<LidarProcessor> lp;
    size_t n_points = 0;

    State run(bool reuse, int iters) {
        cfg = Config();
        cfg.scan_resolution = 0.0;
        cfg.enable_genz_weight = true;
        cfg.genz_p2p_cov_scale = 0.05;
        cfg.lidar_cov_inv = 5000.0;
        cfg.map_resolution = 0.3;
        cfg.min_effective_points = 1;
        cfg.convergence_check = false;          // 跑满 iters 轮, 才能数清 kNN 次数
        cfg.reuse_correspondences = reuse;

        kf = std::make_shared<IESKF>();
        kf->P().setIdentity();
        kf->setMaxIter(static_cast<size_t>(iters));
        lp.reset(new LidarProcessor(cfg, kf));

        // 一面墙 (x=5 平面), 0.05 m 网格
        PointVec map_pts;
        for (int iy = 0; iy < 20; ++iy) {
            for (int iz = 0; iz < 20; ++iz) {
                PointType p;
                p.x = 5.0f;
                p.y = static_cast<float>(iy) * 0.05f;
                p.z = static_cast<float>(iz) * 0.05f;
                map_pts.push_back(p);
            }
        }
        lp->initCloudMap(map_pts);

        // 扫描: 沿墙法向错开 0.03 m (有点-面残差, 位姿会被拉动)
        CloudType::Ptr cloud(new CloudType);
        for (const PointType& p : map_pts) {
            PointType q = p;
            q.x += 0.03f;
            cloud->push_back(q);
        }
        cloud->width = static_cast<uint32_t>(cloud->size());
        cloud->height = 1;
        cloud->is_dense = true;
        n_points = cloud->size();

        SyncPackage pkg;
        pkg.cloud = cloud;
        pkg.cloud_start_time = 0.0;
        pkg.cloud_end_time = 0.1;
        lp->process(pkg);
        return kf->x();
    }
};

}  // namespace

TEST(LidarReuseCorrespondences, OffByDefault) {
    Config c;
    EXPECT_FALSE(c.reuse_correspondences);
}

// 开着复用: 一帧只做一轮 kNN
TEST(LidarReuseCorrespondences, OnlyFirstIterationSearches) {
    Scene s;
    s.run(true, 5);
    EXPECT_LE(s.lp->knnSearchPoints(), s.n_points);
}

// 关着: 每轮迭代都做 (5 轮)
TEST(LidarReuseCorrespondences, FullSearchEveryIterationWithoutReuse) {
    Scene s;
    s.run(false, 5);
    EXPECT_GE(s.lp->knnSearchPoints(), 3 * s.n_points);
}

// 复用只改线性化点: 最终位姿必须几乎一致 (墙沿 x 错开 0.03 m, 10 cm / 0.05 m/s 是很宽的门限)
TEST(LidarReuseCorrespondences, FinalPoseStaysClose) {
    Scene a;
    Scene b;
    const State sa = a.run(false, 5);
    const State sb = b.run(true, 5);
    EXPECT_LT((sa.t_wi - sb.t_wi).norm(), 0.10);
    EXPECT_LT(std::fabs(sa.v.norm() - sb.v.norm()), 0.05);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
