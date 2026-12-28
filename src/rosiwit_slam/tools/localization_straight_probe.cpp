// Offline diagnostic. No ROS topics, device access or changes to the input YAML.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/localization_pipeline.h"

namespace {
using namespace rosiwit_slam;

struct Fixture {
    std::string dir, map, config;
    Fixture() {
        char path[] = "/tmp/loc-straight-XXXXXX";
        if (!mkdtemp(path)) throw std::runtime_error("mkdtemp failed");
        dir = path;
        map = dir + "/room.pcd";
        config = dir + "/probe.yaml";
    }
    ~Fixture() {
        std::remove(config.c_str());
        std::remove(map.c_str());
        rmdir(dir.c_str());
    }
};

PoseStamped pose(double t, double x, double y = 0.) {
    PoseStamped p;
    p.time = t;
    p.trans = V3D(x, y, 0.);
    p.rot.setIdentity();
    return p;
}

IMUSample sample(double t, double rate = 0.) {
    IMUSample s;
    s.time = t;
    s.acc = V3D(0., 0., 9.81);
    s.gyro = V3D(0., 0., rate);
    return s;
}

// Same asymmetric room as makeRoomWithRotatedPillars(false) in test_absolute_anchor.
CloudType room() {
    CloudType cloud;
    auto add = [&](double x, double y, double z) {
        PointType p{};
        p.x = x;
        p.y = y;
        p.z = z;
        cloud.push_back(p);
    };
    for (double u = 0; u <= 8; u += .05) {
        for (double z = .2; z <= 2; z += .1) {
            add(u, 0, z);
            add(u, 8, z);
            add(0, u, z);
            add(8, u, z);
        }
    }
    const double pillars[][2] = {{2.3, 2.2}, {3.1, 5.4}, {6.2, 4.1}};
    for (const auto& c : pillars)
        for (double z = 0.; z <= 2.; z += .05)
            for (double a = 0.; a < 6.28; a += .2)
                add(c[0] + .2 * std::cos(a), c[1] + .2 * std::sin(a), z);
    return cloud;
}

void run(const Fixture& files, const CloudType& map, const char* source,
         double speed, double angle_gate, double jump) {
    auto cfg = YAML::LoadFile(source);
    cfg["localization"]["deskew"]["min_angle_deg"] = angle_gate;
    std::ofstream yaml(files.config);
    yaml << cfg;
    yaml.close();
    if (!yaml) throw std::runtime_error("cannot write probe configuration");

    LocalizationPipeline lp;
    if (!lp.init(files.config)) throw std::runtime_error("pipeline init failed");
    lp.setMap(files.map);
    lp.setInitPose(pose(1., 2., 4.));
    double dx = 0., dy = 0., dyaw = 0., max_gap = 0.;
    int count = 0;
    for (int i = 0; i < 40; ++i) {
        const double t = 1. + i * .1;
        for (int j = 1; j <= 10; ++j) {
            const double stamp = t + j * .01;
            lp.onImu(sample(stamp));
            if (j % 2 == 0) lp.onOdom(pose(stamp, (stamp - 1.) * speed));
        }
        LidarFrame f;
        f.start_time = t;
        f.end_time = t + .1;
        f.cloud.reset(new CloudType);
        f.cloud->reserve(map.size());
        const double end_x = 2. + speed * (f.end_time - 1.);
        // Approximate a rotating scan using azimuth. No occlusion or range noise.
        for (const auto& p : map) {
            const double u = (std::atan2(p.y - 4., p.x - end_x) + M_PI) / (2. * M_PI);
            const double x = end_x - .1 * speed * (1. - u) + (i == 28 ? jump : 0.);
            PointType q{};
            q.x = p.x - x;
            q.y = p.y - 4.;
            q.z = p.z;
            q.curvature = 100. * u;
            f.cloud->push_back(q);
        }
        lp.onLidar(f);
        PoseStamped frame, high;
        if (!lp.getPose(frame) || !lp.predictAt(f.end_time, high))
            throw std::runtime_error("missing localization output");
        if (i < 10) continue;
        ++count;
        const double gap = (frame.trans - high.trans).norm();
        max_gap = std::max(max_gap, gap);
        dx += frame.trans.x() - end_x;
        dy += std::abs(frame.trans.y() - 4.);
        dyaw += std::abs(std::atan2(frame.rot(1, 0), frame.rot(0, 0)));
        if ((i == 28 && jump != 0.) || gap > .01)
            std::printf("PROBE frame=%d injected_m=%.3f score=%.3f t=%.3f "
                        "frame_x=%.5f prediction_x=%.5f frame_vs_prediction_m=%.5f\n",
                        i + 1, i == 28 ? jump : 0., lp.confidence(), f.end_time,
                        frame.trans.x(), high.trans.x(), gap);
    }
    std::printf("PROBE v=%.2f gate_deg=%.2f jump_m=%.2f samples=%d accepted=%d "
                "mean_dx_m=%.5f mean_abs_y_m=%.5f mean_abs_yaw_deg=%.5f max_gap_m=%.5f\n",
                speed, angle_gate, jump, count, static_cast<int>(lp.fusionDiag().accepted),
                dx/count, dy/count, dyaw*180./M_PI/count, max_gap);
}

void checkImu() {
    PoseFusionConfig cfg;
    cfg.up_body_valid = true;
    cfg.up_body = V3D::UnitZ();
    EkfPoseFusion f;
    f.configure(cfg);
    auto report = [&](double t) {
        const auto p = f.predict(t);
        std::printf("PROBE query=%.3f yaw_deg=%.4f\n", t,
                    std::atan2(p.rot(1, 0), p.rot(0, 0)) * 180. / M_PI);
    };
    f.reset(pose(1., 0.));
    f.onImu(sample(1., .6));
    f.onImu(sample(1.01, .6));
    report(1.50);
    report(1.52);
    f.reset(pose(2., 0.));
    f.onImu(sample(2.));
    report(2.05);
    f.onImu(sample(2.01));
    report(2.05);
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: localization_straight_probe path/to/default.yaml\n");
        return 2;
    }
    try {
        Fixture files;
        const auto map = room();
        if (pcl::io::savePCDFileBinary(files.map, map) != 0)
            throw std::runtime_error("cannot write test map");
        for (double v : {.4, .8})
            for (double gate : {.2, 0.}) run(files, map, argv[1], v, gate, 0.);
        run(files, map, argv[1], .8, .2, .35);
        checkImu();
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "probe failed: %s\n", ex.what());
        return 1;
    }
    return 0;
}
