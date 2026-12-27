#include <gtest/gtest.h>
#include <fast_gicp/gicp/fast_gicp.hpp>
#include <pcl/search/kdtree.h>
#include <cmath>
#include <random>

namespace {
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;

class Probe : public fast_gicp::FastGICP<Point, Point> {
public:
    void prepare(const Cloud::Ptr& source, const Cloud::Ptr& target, bool enabled,
                 const std::vector<uint8_t>& mask = {}) {
        setNumThreads(2);
        setCorrespondenceReuse(enabled);
        setMaxCorrespondenceDistance(0.45);
        setInputSource(source);
        setInputTarget(target);
        setTargetMask(mask);
        setMaximumIterations(1);
        Cloud output;
        align(output);
    }

    void query(const Eigen::Isometry3d& pose) { update_correspondences(pose); }
    const auto& indices() const { return correspondences_; }
    const auto& distances() const { return sq_distances_; }
    size_t regions() const { return regions_.size(); }
};

Cloud::Ptr cloud(int seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> coord(-2.f, 2.f);
    Cloud::Ptr points(new Cloud);
    for (int i = 0; i < 512; ++i) {
        Point p;
        p.x = coord(rng); p.y = coord(rng); p.z = coord(rng);
        points->push_back(p);
    }
    return points;
}

void compare(Probe& ref, Probe& cached, const Eigen::Isometry3d& pose) {
    ref.query(pose);
    cached.query(pose);
    ASSERT_EQ(ref.indices(), cached.indices());
    for (size_t i = 0; i < ref.indices().size(); ++i) {
        EXPECT_FLOAT_EQ(ref.distances()[i], cached.distances()[i]) << i;
    }
}

TEST(GicpReuse, MatchesFreshQueriesAcrossIterationsGatesAndTargetChanges) {
    Probe ref, cached;
    auto source = cloud(3588);
    for (int seed : {10, 11}) {
        auto target = cloud(seed);
        // Exact duplicate and tied nearest points must retain k=1 tie breaking.
        (*target)[0] = (*source)[0];
        (*target)[1] = (*source)[0];
        ref.prepare(source, target, false);
        cached.prepare(source, target, true);
        ASSERT_EQ(source->size(), cached.regions());
        ASSERT_EQ(0u, ref.regions());
        for (int i = 0; i < 50; ++i) {
            Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
            pose.translation() = Eigen::Vector3d(.008*i, .02*std::sin(i*.2), 0.);
            pose.rotate(Eigen::AngleAxisd(i*.002, Eigen::Vector3d::UnitZ()));
            compare(ref, cached, pose);
        }
    }
}

TEST(GicpReuse, MaskDisablesReuseAndNextAlignmentResetsRegions) {
    Probe ref, cached;
    auto source = cloud(1), target = cloud(2);
    cached.prepare(source, target, true);
    std::vector<uint8_t> mask(target->size());
    for (size_t i = 0; i < mask.size(); i += 2) mask[i] = 1;
    ref.prepare(source, target, false, mask);
    cached.prepare(source, target, true, mask);
    EXPECT_EQ(0u, cached.regions());
    compare(ref, cached, Eigen::Isometry3d::Identity());
    cached.prepare(source, target, false);
    EXPECT_EQ(0u, cached.regions());
}
}  // namespace
