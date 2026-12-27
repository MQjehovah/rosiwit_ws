// Offline characterization, no ROS, map or device. These are measurements, not pass criteria.
#include "algorithms/localization/corridor_monitor.h"
#include "algorithms/localization/corridor_relock.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"

#include <cmath>
#include <iomanip>
#include <iostream>

namespace {
using namespace rosiwit_slam;
using Cov = Eigen::Matrix<double, 6, 6>;

PoseStamped pose(double t, double x, double yaw = 0.) {
    PoseStamped p{};
    p.time = t;
    p.trans = V3D(x, 0., 0.);
    p.rot = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix();
    return p;
}

void imu(EkfPoseFusion& filter, double t, double yaw_rate = 0.) {
    IMUSample m{};
    m.time = t;
    m.gyro = V3D(0., 0., yaw_rate);
    m.acc = V3D(0., 0., 9.81);
    filter.onImu(m);
}

void weakMatch(EkfPoseFusion& filter, const PoseStamped& p) {
    MatchResult m;
    m.pose = p;
    m.converged = true;
    m.fitness = 0.98;
    m.trans_observability_valid = true;
    m.trans_ratio = 0.02;
    m.trans_weak_dir = V3D::UnitX();
    filter.onMatch(p, Cov::Identity(), m);
}

void displacement(double wheel_step, double matched_step) {
    EkfPoseFusion filter;
    filter.configure(PoseFusionConfig{});
    filter.reset(pose(1., 0.));
    for (int i = 0; i < 3; ++i) {
        const double t = 1. + i * 0.1;
        imu(filter, t);
        filter.onOdom(pose(t, wheel_step * i));
        if (i < 2) weakMatch(filter, pose(t, matched_step * i));
    }
    std::cout << "weak_axis wheel_m=" << wheel_step << " match_m=" << matched_step
              << " weight=" << filter.diag().odom_weight << '\n';
}

// Both trajectories have exactly the same yaw. Only the middle translation differs.
void yawAfterSpike(bool spike) {
    EkfPoseFusion filter;
    filter.configure(PoseFusionConfig{});
    filter.reset(pose(1., 0.));
    for (int i = 0; i < 3; ++i) {
        const double t = 1. + 0.1 * i;
        imu(filter, t, 0.5);
        const auto p = pose(t, spike && i == 1 ? 0.32 : 0.05 * i, i * 0.05);
        filter.onOdom(p);
        if (i == 0) weakMatch(filter, p);
        if (i == 1) std::cout << "yaw spike=" << spike << " middle_weight=" << filter.diag().odom_weight;
    }
    std::cout << " recovery_weight=" << filter.diag().odom_weight << '\n';
}

void pivot() {
    EkfPoseFusion filter;
    PoseFusionConfig cfg;
    cfg.lever_valid = true;
    cfg.lever_arm = V3D(0.5, 0., 0.);
    filter.configure(cfg);
    auto p = pose(1., 0.);
    p.trans = cfg.lever_arm;
    filter.reset(p);
    const double omega = std::acos(-1.) / 4.;
    for (int i = 0; i <= 400; ++i) {
        const double t = 1. + i * 0.01;
        imu(filter, t, omega);
        if (i % 5 == 0) {
            auto sensor = pose(t, 0., omega * (t - 1.));
            sensor.trans = sensor.rot * cfg.lever_arm;
            filter.onOdom(sensor);
        }
    }
    const auto end = filter.predict(5.);
    const V3D axle = end.trans - end.rot * cfg.lever_arm;
    std::cout << "pivot_180 sensor_chord_m=" << (end.trans - p.trans).norm()
              << " axle_error_m=" << axle.norm() << " speed_mps=" << end.vel.norm() << '\n';
}

void travel(double amplitude) {
    CorridorMonitor monitor;
    monitor.configure(CorridorConfig{});
    CorridorInput in;
    in.trans_valid = in.converged = true;
    in.trans_ratio = 0.02;
    in.weak_dir = V3D::UnitX();
    CorridorOutput out;
    for (int i = 0; i <= 300; ++i) {
        in.time = 1. + i * 0.1;
        in.pos.x() = amplitude * std::sin(i * std::acos(-1.) / 5.);
        out = monitor.update(in);
    }
    std::cout << "stationary jitter_m=" << amplitude << " net_m=" << in.pos.x()
              << " travel_m=" << out.axis_travel << " corridor=" << (out.state == CorridorState::Corridor)
              << " suspect=" << (out.state == CorridorState::Suspect) << '\n';
}
} // namespace

int main() {
    std::cout << std::fixed << std::setprecision(4);
    displacement(0.05, 0.);
    displacement(0.05, 0.04);
    displacement(0.05, 0.05);
    displacement(0., 0.05);
    displacement(0.05, -0.05);
    yawAfterSpike(false);
    yawAfterSpike(true);
    pivot();
    travel(0.);
    travel(0.02);
    rosiwit_slam::CorridorRelockConfig cfg;
    cfg.stall = rosiwit_slam::SlipMode::Observe;
    for (double dt : {3., 30., 300.})
        std::cout << "frozen elapsed_s=" << dt << " submit_due="
                  << rosiwit_slam::corridorRelockSubmitDue(1. + dt, 2., 1., 2., cfg)
                  << " stall_probe_due=" << rosiwit_slam::stallProbeDue(1.+dt,1.,1.,cfg) << '\n';
}
