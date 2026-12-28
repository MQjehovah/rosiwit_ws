#include <gtest/gtest.h>
#include "algorithms/localization/dynamic/body_fixed_guard.h"
#include "algorithms/localization/localization_factory.h"

using namespace rosiwit_slam;
namespace {
void add(CloudType& scan, float x, float y, float z) {
    PointType p{};
    p.x = x; p.y = y; p.z = z;
    scan.push_back(p);
}

// Two distant fixed panels and a large return 1.2 m from the lidar.
// In the map the latter is at its initial world location.
CloudType::Ptr scene(double dx, bool follows, bool background = true) {
    CloudType::Ptr scan(new CloudType);
    for (int i=-12; i<=12; ++i)
        for (int j=0; j<14; ++j)
            add(*scan, 1.22-(follows ? 0 : dx), i*.11+.02, j*.11+.02);
    if (background) {
        for (int sign : {-1,1})
            for (int i=0; i<12; ++i)
                for (int j=0; j<8; ++j)
                    add(*scan, sign*3.45-dx, sign*(.42+i*.12), j*.13+.02);
    }
    return scan;
}

BodyFixedGuard::Result feed(BodyFixedGuard& guard, int i, const CloudType::Ptr& scan,
                            bool apply=true, double step=.14, size_t minimum=50) {
    PoseStamped wheel;
    wheel.time = 1+i*.2;
    wheel.trans.x() = step*i;
    guard.onOdom(wheel);
    return guard.inspect(scan, wheel.time, minimum, apply);
}

TEST(BodyFixedGuard, SuppressPersistentBodyReturnsOnlyWithBackgroundSupport) {
    BodyFixedGuard guard;
    for (int i=0; i<12; ++i) {
        auto scan = scene(i*.14,true);
        auto r = feed(guard,i,scan);
        ASSERT_EQ(scan->size(),542u);
        if (i<2) { EXPECT_FALSE(r.block_write); continue; }
        EXPECT_TRUE(r.block_write);
        EXPECT_EQ(r.removed,350u);
        EXPECT_EQ(r.scan->size(),192u);
    }
    guard.reset();
    EXPECT_FALSE(feed(guard,0,scene(0,true)).block_write);
}

TEST(BodyFixedGuard, FixedGeometryAndStoppedRobotRemainUnchanged) {
    for (double step : {.14,0.}) {
        BodyFixedGuard guard;
        for (int i=0; i<10; ++i) {
            auto scan = scene(i*step,false);
            auto r = feed(guard,i,scan,true,step);
            EXPECT_FALSE(r.block_write);
            EXPECT_EQ(scan,r.scan);
        }
    }
}

TEST(BodyFixedGuard, WheelSpinOrFrozenSceneBlocksWritesButCannotProveWhatToRemove) {
    BodyFixedGuard guard;
    for (int i=0; i<=3; ++i) {
        auto scan = scene(0,true);
        auto r = feed(guard,i,scan);
        EXPECT_EQ(scan,r.scan);
        EXPECT_EQ(r.block_write,i>=2);
    }
    auto fresh = scene(.42,true);
    EXPECT_TRUE(guard.inspect(fresh,3.,50,true).block_write);
    for (int i=11; i<18; ++i) {
        auto r = feed(guard,i,scene(i*.14,false));
        if (i>=14) EXPECT_FALSE(r.block_write);
    }
}

TEST(BodyFixedGuard, SparseAfterMatcherDownsamplingCannotBeFiltered) {
    BodyFixedGuard guard;
    for (int i=0; i<3; ++i) feed(guard,i,scene(i*.14,true));
    PoseStamped wheel;
    wheel.time=1.6;
    wheel.trans.x()=.42;
    guard.onOdom(wheel);
    auto scan=scene(.42,true);
    auto r=guard.inspect(scan,wheel.time,50,true,1.);
    EXPECT_TRUE(r.block_write);
    EXPECT_EQ(scan,r.scan);
}

TEST(BodyFixedGuard, ObserveAndSparseBackgroundDoNotChangeMatcherInput) {
    for (bool apply : {true,false}) {
        BodyFixedGuard guard;
        for (int i=0; i<4; ++i) {
            auto scan = scene(i*.14,true);
            auto r = feed(guard,i,scan,apply,.14,apply ? 300 : 50);
            EXPECT_EQ(scan,r.scan);
            if (i>=2) {
                EXPECT_GE(r.candidates,36u);
                EXPECT_EQ(r.block_write,apply);
            }
        }
    }
}

TEST(BodyFixedGuard, ParallelCorridorDoesNotVoteForBodyFixedCluster) {
    BodyFixedGuard guard;
    CloudType::Ptr walls(new CloudType);
    for (int side : {-1,1})
        for (int x=-60;x<=60;++x)
            for (int z=0;z<10;++z) add(*walls,.10*x,side*.95,.12*z);
    for (int i=0;i<8;++i) {
        auto r=feed(guard,i,walls);
        EXPECT_FALSE(r.block_write);
        EXPECT_EQ(r.scan,walls);
    }
}

TEST(BodyFixedGuard, FastGicpKeepsForwardMotionWhenForegroundFollowsBase) {
    BodyFixedGuard guard;
    BodyFixedGuard::Result r;
    for (int i=0; i<4; ++i) r=feed(guard,i,scene(.14*i,true));
    auto matcher = LocalizationFactory::createMatcher("fast_gicp");
    ASSERT_TRUE(matcher);
    ScanMatcherConfig cfg;
    cfg.voxel_resolution = .15;
    cfg.max_correspondence_dist = 1.2;
    matcher->configure(cfg);
    matcher->setTarget(scene(0,false));
    PoseStamped guess;
    guess.trans.x() = .42;
    MatchResult raw, filtered;
    ASSERT_TRUE(matcher->match(scene(.42,true),guess,raw));
    ASSERT_TRUE(matcher->match(r.scan,guess,filtered));
    std::cout << "GICP x: true=.42 raw=" << raw.pose.trans.x()
              << " guarded=" << filtered.pose.trans.x() << std::endl;
    EXPECT_NEAR(filtered.pose.trans.x(),.42,.04);
    const double raw_error = std::abs(raw.pose.trans.x()-guess.trans.x());
    EXPECT_LT(raw.pose.trans.x(),guess.trans.x()-.01);
    EXPECT_LT(std::abs(filtered.pose.trans.x()-guess.trans.x()), .25*raw_error);
}
TEST(BodyFixedGuard, RoomWithForegroundAtDefaultMatcherResolution) {
    auto room = [](double dx) {
        CloudType::Ptr scan(new CloudType);
        auto point = [&](double x,double y,double z) { add(*scan,x,y,z); };
        for (int j=-4; j<=14; ++j) {
            const double z = j*.14+.02;
            for (int i=-16;i<=16;++i) point(1.6,.14*i+.01,z);
            for (int side : {-1,1})
                for (int i=-30;i<=30;++i) {
                    point(side*4.4-dx,.14*i+.01,z);
                    point(.14*i+.01-dx,side*4.4,z);
                }
        }
        return scan;
    };
    BodyFixedGuard guard;
    BodyFixedGuard::Result r;
    for (int i=0; i<=5; ++i) {
        PoseStamped odom;
        odom.time = 1+.1*i;
        odom.trans.x() = .08*i;
        guard.onOdom(odom);
        r = guard.inspect(room(.08*i),odom.time,50,true,.30);
    }
    ASSERT_GT(r.removed,500u);
    ASSERT_TRUE(r.block_write);
    auto matcher = LocalizationFactory::createMatcher("fast_gicp");
    ASSERT_TRUE(matcher);
    ScanMatcherConfig cfg;
    cfg.voxel_resolution = .30;
    cfg.max_iterations = 12;
    cfg.max_correspondence_dist = 1.2;
    cfg.min_coverage_points = 800;
    matcher->configure(cfg);
    matcher->setTarget(room(0));
    PoseStamped guess;
    guess.trans.x() = .40;
    MatchResult raw, filtered;
    ASSERT_TRUE(matcher->match(room(.40),guess,raw));
    ASSERT_TRUE(matcher->match(r.scan,guess,filtered));
    std::cout << "Room x: true=.40 raw=" << raw.pose.trans.x()
              << " guarded=" << filtered.pose.trans.x() << " removed=" << r.removed << std::endl;
    EXPECT_NEAR(filtered.pose.trans.x(),.4,.03);
    EXPECT_LT(std::abs(filtered.pose.trans.x()-.4),std::abs(raw.pose.trans.x()-.4));
}
}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
