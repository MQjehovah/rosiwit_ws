// Standalone reproduction for localization-standard-jitter-audit.md. Room and scan model from localization_straight_probe.cpp.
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
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"

namespace rosiwit_slam {
struct LocalizationTestAccess {
    static double learnedRoll(const LocalizationPipeline& lp) { return lp.m_tilt_vec.x(); }
    static void checkTilt() {
        LocalizationPipeline lp;
        lp.m_base_r_valid = true;
        lp.m_base_r.setIdentity();
        lp.m_fix_planar = true;
        lp.m_lock_roll_pitch = false;
        lp.m_tilt_output = false;
        lp.m_tilt_sigma_deg = .03;
        lp.resetMapTilt();
        PoseStamped raw;
        raw.rot = Eigen::AngleAxisd(.02, V3D::UnitX()).toRotationMatrix();
        const Eigen::Matrix2d cov = 1e-9 * Eigen::Matrix2d::Identity();
        PoseStamped used = raw;
        lp.planarizePose(used);
        lp.updateMapTilt(used, cov);
        const double projected = lp.m_tilt_vec.norm();
        lp.resetMapTilt();
        lp.updateMapTilt(raw, cov);
        std::printf("FLOW tilt_projected_rad=%.6f tilt_raw_rad=%.6f\n",
                    projected, lp.m_tilt_vec.norm());
    }
};
}  // namespace rosiwit_slam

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
        std::remove((dir + "/room.overlay.pcd").c_str());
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

void run(const Fixture& files, const CloudType& map, double speed, int offset_ms, bool alternate, double roll = 0.) {
    LocalizationPipeline lp;
    if (!lp.init(files.config)) throw std::runtime_error("pipeline init failed");
    lp.setMountExtrinsic(M3D::Identity(), M3D::Identity(), V3D::Zero(), V3D::Zero());
    if (!lp.setMap(files.map)) throw std::runtime_error("map load failed");
    lp.setInitPose(pose(1., 2., 4.));
    double dx = 0., prev_x = 0., vmin = 1e9, vmax = -1e9, max_revision = 0.;
    int count = 0, prev = 0;
    LidarFrame last_frame, older_frame;
    for (int i = 0; i < 40; ++i) {
        const double t = 1. + i * .1;
        const int offset = alternate ? (i % 2 == 0 ? -30 : 20) : offset_ms;
        const int last = (i + 1) * 10 + offset / 10;
        for (int j = prev + 1; j <= last; ++j) lp.onImu(sample(1. + j * .01));
        prev = last;
        for (int k = 1; k <= 5; ++k) {
            const double tm = 1. + (i * 5 + k) * .02;
            lp.onOdom(pose(tm, (tm - 1.) * speed));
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
            const double x = end_x - .1 * speed * (1. - u);
            PointType q{};
            q.x = p.x - x;
            q.y = p.y - 4.;
            q.z = p.z;
            if (roll != 0.) {
                // Inject a fixed sensor-to-map tilt before any scan processing.
                const double y = q.y;
                q.y = std::cos(roll) * y + std::sin(roll) * q.z;
                q.z = -std::sin(roll) * y + std::cos(roll) * q.z;
            }
            q.curvature = 100. * u;
            f.cloud->push_back(q);
        }
        PoseStamped before, after, frame;
        const double query = f.end_time + .04;
        const bool have_before = lp.predictAt(query, before);
        if (i == 38) older_frame = f;
        if (i == 39) last_frame = f;
        lp.onLidar(f);
        if (!lp.getPose(frame)) throw std::runtime_error("missing frame pose");
        // 初值注入会清空 IMU 历史。首帧只能读同刻快照，不能假装已有未来预测。
        const bool predicted = lp.predictAt(query, after);
        if (!predicted && (i != 0 || !lp.predictAt(f.end_time, after)))
            throw std::runtime_error("missing pose after initialization");
        if (i < 10) continue;
        if (!have_before) throw std::runtime_error("missing pre-match prediction");
        dx += frame.trans.x() - end_x;
        max_revision = std::max(max_revision, std::abs(after.trans.x() - before.trans.x()));
        if (count++) {
            const double v = (frame.trans.x() - prev_x) / .1;
            vmin = std::min(vmin, v);
            vmax = std::max(vmax, v);
        }
        prev_x = frame.trans.x();
    }
    const int accepted = static_cast<int>(lp.fusionDiag().accepted);
    if (roll != 0.) {
        std::printf("FLOW pipeline_roll_rad=%.6f estimated_rad=%.6f accepted=%d\n",
                    roll, LocalizationTestAccess::learnedRoll(lp), accepted);
        return;
    }
    if (speed == .8 && !alternate && offset_ms == 20) {
        // Frame ends at 5.0, IMU present through 5.02. Simulate a late odom TF.
        for (int lag : {0, 10, 20, 40, 80}) {
            const double t = 5. - lag * .001;
            PoseStamped p;
            const bool ok = lp.predictAt(t, p);
            std::printf("FLOW tf_lag_ms=%d ok=%d stamp=%.3f x=%.6f closure_mm=%.3f\n",
                        lag, int(ok), p.time, p.trans.x(),
                        1000 * (p.trans.x() - speed * (t - 1.) - 2.));
        }
        for (int k = 1; k <= 300; ++k) {
            const double t = 5.02 + k * .01;
            lp.onImu(sample(t));
            if (k % 2 == 0) lp.onOdom(pose(t, speed * (t - 1.)));
        }
        PoseStamped stale, pred;
        const bool got = lp.getPose(stale);
        const bool ok = lp.predictAt(8.02, pred);
        std::printf("FLOW lidar_outage=3s localized=%d got_pose=%d frame_t=%.3f fit=%.4f "
                    "prediction_ok=%d prediction_x=%.5f\n",
                    int(lp.getStatus() == ILocalization::LOCALIZED), int(got), stale.time,
                    lp.confidence(), int(ok), pred.trans.x());
    }
    if (speed == .8 && !alternate && offset_ms == 0) {
        const auto before = lp.fusionDiag();
        lp.onLidar(last_frame);
        const auto duplicate = lp.fusionDiag();
        PoseStamped latest;
        if (!lp.getPose(latest)) throw std::runtime_error("missing duplicate result");
        std::printf("FLOW duplicate_delta=%d stamp=%.4f\n",
                    int(duplicate.accepted - before.accepted), latest.time);
        lp.onLidar(older_frame);
        const auto older = lp.fusionDiag();
        if (!lp.getPose(latest)) throw std::runtime_error("missing stale result");
        std::printf("FLOW old_stamp=%.4f stale_delta=%d accepted_delta=%d x=%.5f\n",
                    latest.time, int(older.rejected_stale - duplicate.rejected_stale),
                    int(older.accepted - duplicate.accepted), latest.trans.x());
    }
    const auto label = alternate ? std::string("alternating") : std::to_string(offset_ms);
    std::printf("JITTER v=%.1f offset_ms=%s mean_dx_mm=%.3f vmin=%.4f vmax=%.4f "
                "max_revision_mm=%.3f accepted=%d\n", speed, label.c_str(), dx * 1000 / count,
                vmin, vmax, max_revision * 1000, accepted);
}

double yaw(const PoseStamped& p) {
    return std::atan2(p.rot(1, 0), p.rot(0, 0)) * 180. / M_PI;
}

void checkTiming() {
    PoseFusionConfig cfg;
    cfg.up_body_valid = true;
    cfg.up_body = V3D::UnitZ();
    cfg.chi2_gate = 0.;
    EkfPoseFusion f;
    f.configure(cfg);
    MotionPriorConfig mc;
    mc.imu_calib_samples = 0;
    EkfMotionPrior prior;
    prior.configure(mc);
    f.reset(pose(4., 0.));
    prior.reset(pose(4., 0.));
    for (double t : {4., 4.01}) {
        f.onImu(sample(t, .6));
        prior.onImu(sample(t, .6));
    }
    const auto z = f.predict(4.04);
    f.onMatch(z, Eigen::Matrix<double, 6, 6>::Identity() * 1e-4, MatchResult{});
    prior.onAnchor(z);
    std::printf("JITTER zero_innovation_deg=%.5f fused_deg=%.5f prior_deg=%.5f\n",
                yaw(z), yaw(f.predict(4.04)), yaw(prior.predict(4.04)));
    f.reset(pose(1., 0.));
    f.onImu(sample(1., .6));
    f.onImu(sample(1.01, .6));
    const double before = yaw(f.predict(1.21));
    f.onImu(sample(1.61));
    std::printf("JITTER gap_before_deg=%.5f gap_after_deg=%.5f\n", before, yaw(f.predict(1.21)));
    f.reset(pose(3., 0.));
    f.onMatch(pose(3., .10), Eigen::Matrix<double, 6, 6>::Identity() * 1e-4, MatchResult{});
    std::printf("FLOW seed_accepted=%d at_seed=%.5f seed_plus_10us=%.5f\n",
                int(f.diag().accepted), f.predict(3.).trans.x(), f.predict(3.00001).trans.x());
    prior.reset(pose(2., 0.));
    for (double t : {2., 2.01, 2.02}) prior.onImu(sample(t));
    prior.onAnchor(pose(2.02, .06));
    std::printf("FLOW prior_tail=%.5f tail_plus_10us=%.5f\n",
                prior.predict(2.02).trans.x(), prior.predict(2.02001).trans.x());
    mc.imu_calib_samples = 200;
    mc.static_gyro_std = .02;
    mc.static_accel_std = .15;
    mc.gravity = 9.81;
    prior.configure(mc);
    prior.reset(pose(5., 0.));
    for (int i = 1; i <= 200; ++i) {
        const double t = 5. + i * .005;
        prior.onImu(sample(t, .10));
        if (i % 4 == 0) {
            auto odom = pose(t, 0.);
            odom.rot = Eigen::AngleAxisd(.10 * (t - 5.), V3D::UnitZ()).toRotationMatrix();
            prior.onOdom(odom);
        }
    }
    prior.resetPose(pose(6., 0.));
    for (int i = 1; i <= 201; ++i) prior.onImu(sample(6. + i * .005));
    std::printf("FLOW slow_spin_bias=%.5f still_deg=%.5f\n",
                prior.gyroBias().z(), yaw(prior.predict(7.005)));
    prior.reset(pose(5., 0.));
    for (int i = 1; i <= 200; ++i) prior.onImu(sample(5. + i * .005, .25));
    prior.resetPose(pose(6., 0.));
    for (int i = 1; i <= 201; ++i) prior.onImu(sample(6. + i * .005));
    std::printf("JITTER learned_bias_rad_s=%.5f still_deg=%.5f\n",
                prior.gyroBias().z(), yaw(prior.predict(7.005)));
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        Fixture files;
        const auto map = room();
        if (pcl::io::savePCDFileBinary(files.map, map) != 0) throw std::runtime_error("map save failed");
        const auto cfg = YAML::LoadFile(argv[1]);
        std::ofstream yaml(files.config);
        yaml << cfg;
        yaml.close();
        if (!yaml) throw std::runtime_error("cannot write probe configuration");
        for (double v : {.4, .8}) {
            for (int offset : {0, 20, -10, -30}) run(files, map, v, offset, false);
            run(files, map, v, 0, true);
        }
        run(files, map, .4, 0, false, .02);
        checkTiming();
        rosiwit_slam::LocalizationTestAccess::checkTilt();
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "probe failed: %s\n", ex.what());
        return 1;
    }
    return 0;
}
