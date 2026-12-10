// src/algorithms/localization/constraints/planar_constraint.cpp
#include "algorithms/localization/constraints/planar_constraint.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <unordered_map>
#include <vector>

namespace rosiwit_slam {

int64_t PlanarConstraint::key(int cx, int cy) {
    return (static_cast<int64_t>(cx) << 32) ^ (static_cast<unsigned int>(cy));
}

void PlanarConstraint::setMountExtrinsic(const M3D& r_base_lidar) {
    m_R_bl = r_base_lidar;
    m_have_mount = true;
}

void PlanarConstraint::setMap(const CloudType::Ptr& base_map) {
    m_cells.clear();
    if (!base_map || base_map->empty()) return;
    m_cell = m_cfg.cell > 0 ? m_cfg.cell : 1.0;

    // 1) 每格最低 z
    std::unordered_map<int64_t, double> minz;
    minz.reserve(base_map->size());
    for (const auto& p : base_map->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int cx = static_cast<int>(std::floor(p.x / m_cell));
        const int cy = static_cast<int>(std::floor(p.y / m_cell));
        const int64_t k = key(cx, cy);
        auto it = minz.find(k);
        if (it == minz.end()) minz[k] = p.z;
        else if (p.z < it->second) it->second = p.z;
    }

    // 2) 收集每格地面带点, 求均值 z + 法向(PCA 最小特征向量)
    struct Acc { Eigen::Vector3d sum = Eigen::Vector3d::Zero(); Eigen::Matrix3d sq = Eigen::Matrix3d::Zero(); int n = 0; };
    std::unordered_map<int64_t, Acc> acc;
    const double band = m_cfg.ground_band > 0 ? m_cfg.ground_band : 0.3;
    for (const auto& p : base_map->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int cx = static_cast<int>(std::floor(p.x / m_cell));
        const int cy = static_cast<int>(std::floor(p.y / m_cell));
        const int64_t k = key(cx, cy);
        auto mit = minz.find(k);
        if (mit == minz.end() || p.z > mit->second + band) continue;
        Acc& a = acc[k];
        const Eigen::Vector3d v(p.x, p.y, p.z);
        a.sum += v;
        a.sq += v * v.transpose();
        ++a.n;
    }

    for (auto& kv : acc) {
        Cell c;
        if (kv.second.n < 3) { c.ok = false; m_cells[kv.first] = c; continue; }
        const Eigen::Vector3d mean = kv.second.sum / kv.second.n;
        Eigen::Matrix3d cov = kv.second.sq / kv.second.n - mean * mean.transpose();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        Eigen::Vector3d n = es.eigenvectors().col(0);
        if (n.z() < 0) n = -n;               // 朝上
        c.z = mean.z();
        c.n = n;
        c.ok = (n.z() > std::cos(m_cfg.max_tilt_deg * M_PI / 180.0));
        m_cells[kv.first] = c;
    }

    // 全图地面高度中值: 局部最低点带被桩子/结构污染时, 用它作回退基准.
    // 只统计"正常法向"的格子, 避免墙面/结构底部混进来.
    std::vector<double> zs;
    zs.reserve(m_cells.size());
    for (const auto& kv : m_cells)
        if (kv.second.ok && std::isfinite(kv.second.z)) zs.push_back(kv.second.z);
    m_ground_ref_valid = zs.size() >= 20;
    if (m_ground_ref_valid) {
        std::sort(zs.begin(), zs.end());
        m_ground_ref_z = zs[zs.size() / 2];
    }
}

const PlanarConstraint::Cell* PlanarConstraint::query(double x, double y) const {
    const int cx = static_cast<int>(std::floor(x / m_cell));
    const int cy = static_cast<int>(std::floor(y / m_cell));
    // 就近搜索 3x3
    const Cell* best = nullptr;
    for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) {
            auto it = m_cells.find(key(cx + dx, cy + dy));
            if (it == m_cells.end() || !it->second.ok) continue;
            if (!best) best = &it->second;
        }
    return best;
}

void PlanarConstraint::apply(PoseStamped& pose, const CloudType::Ptr& scan,
                             const CloudType::Ptr& ground_scan) {
    {
        // 启动后打 3 条: 确认到底调没调进来、mode 是什么 (现场排查用)
        static int once = 0;
        if (once < 3) {
            ++once;
            std::cout << "[planar] enter mode=" << m_cfg.mode
                      << " scan=" << (scan ? scan->size() : 0)
                      << " max_tilt=" << m_cfg.max_tilt_deg
                      << " max_correction=" << m_cfg.max_correction_deg << std::endl;
        }
    }
    if (m_cfg.mode == "none") return;

    if (m_cfg.mode == "lock_zrp") {
        // 由核心 LocalizationPipeline::planarizePose() 每帧执行:
        // 先扣安装角, 锁 body 的 z/roll/pitch, 再贴回安装角 (不再在这里抹掉安装角).
        return;
    }

    if (m_cfg.mode == "scan_plane") {
        applyScanPlane(pose, scan);
        return;
    }

    if (m_cfg.mode != "ground_plane") return;

    applyGroundPlane(pose, ground_scan ? ground_scan : scan);
}

void PlanarConstraint::applyScanPlane(PoseStamped& pose, const CloudType::Ptr& scan) {
    // 诊断: 每 10 次一条, 所有返回路径都打 why=..., 现场不用再猜卡在哪一步
    float zlo = 0.0f, zhi = 0.0f;
    int cf = 0, cc = 0, floor_sel = 0;
    double up_z = 0.0, nm_z = 0.0, ang_deg = 0.0;
    double gz = 0.0, F = 0.0, dz = 0.0;
    bool have_g = false;
    auto report = [&](const char* why) {
        static int n = 0;
        if (++n % 10 != 0) return;
        std::cout.setf(std::ios::fixed);
        std::cout.precision(3);
        std::cout << "[planar] why=" << why
                  << " n=" << (scan ? scan->size() : 0)
                  << " zlo=" << zlo << " zhi=" << zhi
                  << " cf=" << cf << " cc=" << cc << " floor=" << floor_sel
                  << " up_z=" << up_z << " nm_z=" << nm_z << " ang=" << ang_deg
                  << " rpy=" << (std::atan2(pose.rot(2, 1), pose.rot(2, 2)) * 57.2957795)
                  << "," << (std::asin(std::min(1.0, std::max(-1.0, -pose.rot(2, 0)))) * 57.2957795)
                  << " gz=" << gz << " have_g=" << (have_g ? 1 : 0)
                  << " F=" << F << " cur=" << pose.trans.z() << " dz=" << dz
                  << std::endl;
        std::cout.unsetf(std::ios::fixed);
    };

    if (!scan || scan->size() < 200) { report("no_scan"); return; }

    // 按 z 分位取地板/天花板带 (小房间里天花板通常比地板点更多)
    std::vector<float> zs;
    zs.reserve(scan->size());
    for (const auto& p : scan->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        zs.push_back(p.z);
    }
    if (zs.size() < 200) { report("few_z"); return; }
    const size_t lo_i = zs.size() / 20;             // 5%
    const size_t hi_i = zs.size() * 19 / 20;        // 95%
    std::nth_element(zs.begin(), zs.begin() + lo_i, zs.end());
    zlo = zs[lo_i];
    std::nth_element(zs.begin(), zs.begin() + hi_i, zs.end());
    zhi = zs[hi_i];

    auto fitBand = [&](double lo, double hi, Eigen::Vector3d& n, int& cnt,
                       Eigen::Vector3d& centroid) {
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        Eigen::Matrix3d sq = Eigen::Matrix3d::Zero();
        cnt = 0;
        for (const auto& p : scan->points) {
            if (!std::isfinite(p.z) || p.z < lo || p.z > hi) continue;
            const Eigen::Vector3d v(p.x, p.y, p.z);
            sum += v;
            sq += v * v.transpose();
            ++cnt;
        }
        if (cnt < 50) return false;
        const Eigen::Vector3d mean = sum / static_cast<double>(cnt);
        Eigen::Matrix3d cov = sq / static_cast<double>(cnt) - mean * mean.transpose();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) return false;
        n = es.eigenvectors().col(0);
        if (n.z() < 0) n = -n;   // 统一朝上
        centroid = mean;
        return true;
    };

    Eigen::Vector3d nf, nc;
    Eigen::Vector3d meanf = Eigen::Vector3d::Zero(), meanc = Eigen::Vector3d::Zero();
    const bool okf = fitBand(zlo - 0.2, zlo + 0.35, nf, cf, meanf);
    const bool okc = fitBand(zhi - 0.35, zhi + 0.2, nc, cc, meanc);
    Eigen::Vector3d up;
    const bool use_floor = okf && (!okc || cf + 100 >= cc);   // 地板更可靠时优先
    if (okc && !use_floor) up = nc;
    else if (okf) up = nf;
    else { report("no_band"); return; }
    floor_sel = use_floor ? 1 : 0;

    const double cos_tilt = std::cos(m_cfg.max_tilt_deg * M_PI / 180.0);
    up_z = up.z();
    // 只做"它是不是一个水平面"的粗筛(墙面法向≈0), 不用 35° 那么严:
    // 雷达俯装 39° 时, 车体系里的地面法向本来就偏离 z 轴 ~39°(up_z≈0.78),
    // 真正"是否竖直"由 map 系的 nm_z 判断。
    if (up_z < 0.5) { report("band_tilt"); return; }

    // 位姿把它转到 map 系后, 还应该保持竖直
    const Eigen::Vector3d n_m = pose.rot * up;
    nm_z = n_m.z();
    if (nm_z < cos_tilt) { report("map_tilt"); return; }
    const double ang = std::acos(std::min(1.0, std::max(-1.0, nm_z)));
    ang_deg = ang * 180.0 / M_PI;
    if (ang_deg > m_cfg.max_correction_deg) { report("jump"); return; }   // 跳变: 不信
    if (ang >= 1e-4) {
        Eigen::Vector3d axis = n_m.cross(Eigen::Vector3d::UnitZ());
        const double s = axis.norm();
        if (s < 1e-9) { report("axis0"); return; }
        axis /= s;
        pose.rot = Eigen::AngleAxisd(ang, axis).toRotationMatrix() * pose.rot;
    }

    // z: 只要"地板可靠"就修, 与"转动用哪个面"无关 (小房间天花板常比地面点多)
    if (!okf || cf < 50 || nf.z() < 0.5) { report("z_no_floor"); return; }
    if (m_store) {
        Eigen::Vector3d gn;
        if (m_store->groundAt(pose.trans.x(), pose.trans.y(), gz, gn)) have_g = true;
    }
    if (!have_g) {
        const Cell* c = query(pose.trans.x(), pose.trans.y());
        if (c) { gz = c->z; have_g = true; }
    }
    if (!have_g) { report("z_no_ground"); return; }

    // 把地板平面转到 map 系, 求它在机器人 (x,y) 处的高度 F。
    // 用 F 与地图地面 gz 对齐, 不需要"传感器离地高"这种假设量(实机该量会随
    // 安装/外参变化, 且符号极易搞反): 点云地板落到地图地面上, z 就是对的。
    const Eigen::Vector3d c_m = pose.rot * meanf + pose.trans;
    const Eigen::Vector3d n_m_f = pose.rot * nf;
    if (n_m_f.z() < cos_tilt) { report("z_floor_tilt"); return; }   // 地板在 map 系也应水平
    F = c_m.z() - (n_m_f.x() * (pose.trans.x() - c_m.x()) +
                   n_m_f.y() * (pose.trans.y() - c_m.y())) / n_m_f.z();

    dz = gz - F;
    if (!std::isfinite(dz) || std::fabs(dz) > 5.0) { report("z_jump"); return; }   // 数据异常, 别把车甩飞
    const double max_dz = 0.3;
    if (dz > max_dz) dz = max_dz;
    if (dz < -max_dz) dz = -max_dz;
    report("z_apply");
    pose.trans.z() += dz;
}

bool PlanarConstraint::fitFloorBody(const CloudType& scan, Eigen::Vector3d& n_body,
                                    Eigen::Vector3d& c_body) const {
    if (scan.size() < 200) return false;
    const M3D R_bl = m_have_mount ? m_R_bl : M3D::Identity();

    // 车体系 z 的 5% 分位 = 地板带基准 (俯装雷达在雷达系里地板是斜的, 必须先换到车体系)
    std::vector<double> zs;
    zs.reserve(scan.size());
    // 每 0.2m 柱的最高点: 用来区分"地面"和"墙底边/货架底边" (后者上方有竖直结构)
    std::unordered_map<int64_t, double> col_maxz;
    const double col = 0.2;
    for (const auto& p : scan.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d pb = R_bl * Eigen::Vector3d(p.x, p.y, p.z);
        zs.push_back(pb.z());
        const int cx = static_cast<int>(std::floor(pb.x() / col));
        const int cy = static_cast<int>(std::floor(pb.y() / col));
        const int64_t k = key(cx, cy);
        auto it = col_maxz.find(k);
        if (it == col_maxz.end()) col_maxz[k] = pb.z();
        else if (pb.z() > it->second) it->second = pb.z();
    }
    if (zs.size() < 200) return false;
    const size_t lo_i = zs.size() / 20;
    std::nth_element(zs.begin(), zs.begin() + lo_i, zs.end());
    const double zlo = zs[lo_i];
    const double lo = zlo - 0.2;
    const double hi = zlo + 0.35;

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sq = Eigen::Matrix3d::Zero();
    std::vector<Eigen::Vector3d> inliers;
    inliers.reserve(scan.size());
    for (const auto& p : scan.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d pb = R_bl * Eigen::Vector3d(p.x, p.y, p.z);
        if (pb.z() < lo || pb.z() > hi) continue;
        sum += pb;
        sq += pb * pb.transpose();
        inliers.push_back(pb);
    }
    const int min_pts = m_cfg.floor_min_points > 0 ? m_cfg.floor_min_points : 80;
    if (static_cast<int>(inliers.size()) < min_pts) return false;
    const int cnt = static_cast<int>(inliers.size());

    // 墙底边/货架底边: 候选"地面"点上方同一柱还有大量竖直结构 -> 不是地面.
    int covered = 0;
    for (const auto& pb : inliers) {
        const int cx = static_cast<int>(std::floor(pb.x() / col));
        const int cy = static_cast<int>(std::floor(pb.y() / col));
        const auto it = col_maxz.find(key(cx, cy));
        if (it != col_maxz.end() && it->second > pb.z() + 0.3) ++covered;
    }
    if (covered * 2 > cnt) return false;

    const Eigen::Vector3d mean = sum / static_cast<double>(cnt);
    Eigen::Matrix3d cov = sq / static_cast<double>(cnt) - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    if (es.info() != Eigen::Success) return false;
    Eigen::Vector3d n = es.eigenvectors().col(0);
    if (n.z() < 0) n = -n;
    if (n.z() < std::cos(m_cfg.max_tilt_deg * M_PI / 180.0)) return false;
    // 地面必须是"面片", 不是墙底边/货架底边那种细线或圆环: 平面内两个方向都要有延展.
    const Eigen::Vector3d ev = es.eigenvalues();   // 升序: ev(0)=法向 ~0
    if (ev(2) < 0.05 || ev(1) < 0.05 * ev(2)) return false;
    n_body = n;
    c_body = mean;
    return true;
}

bool PlanarConstraint::robustGroundAt(double x, double y, double& gz,
                                      Eigen::Vector3d& gn) const {
    // 中心 + 0.4/0.8m 八方向: 桩子/结构只污染少数采样, 中值仍在地面.
    static const double ox[9] = {0.0, 0.4, -0.4, 0.0, 0.0, 0.8, -0.8, 0.0, 0.0};
    static const double oy[9] = {0.0, 0.0, 0.0, 0.4, -0.4, 0.0, 0.0, 0.8, -0.8};
    const double cos_tilt = std::cos(m_cfg.max_tilt_deg * M_PI / 180.0);
    std::vector<double> zs;
    zs.reserve(9);
    Eigen::Vector3d center_n = Eigen::Vector3d::UnitZ();
    bool center_ok = false;
    for (int i = 0; i < 9; ++i) {
        const double sx = x + ox[i];
        const double sy = y + oy[i];
        double z = 0.0;
        Eigen::Vector3d n = Eigen::Vector3d::UnitZ();
        bool ok = false;
        if (m_store) {
            ok = m_store->groundAt(sx, sy, z, n);
        } else {
            // 精确格: 不用 query 的 3x3 就近合并, 否则低结构会污染邻格
            const int cx = static_cast<int>(std::floor(sx / m_cell));
            const int cy = static_cast<int>(std::floor(sy / m_cell));
            const auto it = m_cells.find(key(cx, cy));
            if (it != m_cells.end() && it->second.ok) {
                z = it->second.z;
                n = it->second.n;
                ok = true;
            }
        }
        if (ok && std::isfinite(z) && n.z() >= cos_tilt) {
            zs.push_back(z);
            if (i == 0) { center_n = n; center_ok = true; }
        }
    }
    gn = center_ok ? center_n : Eigen::Vector3d::UnitZ();
    if (zs.size() < 3) {
        // 邻域被结构占满: 用全图地面中值作回退基准 (全图基准按水平面处理).
        if (m_ground_ref_valid) { gz = m_ground_ref_z; gn = Eigen::Vector3d::UnitZ(); return true; }
        return false;
    }
    std::sort(zs.begin(), zs.end());
    const double med = zs[zs.size() / 2];
    const double spread = m_cfg.ground_spread > 0.0 ? m_cfg.ground_spread : 0.15;
    std::vector<double> kept;
    kept.reserve(zs.size());
    for (double z : zs)
        if (std::fabs(z - med) <= spread) kept.push_back(z);
    if (kept.size() < 3) {
        if (m_ground_ref_valid) { gz = m_ground_ref_z; gn = Eigen::Vector3d::UnitZ(); return true; }
        return false;
    }
    const double local = kept[kept.size() / 2];
    const double step = m_cfg.max_z_step > 0.0 ? m_cfg.max_z_step : 0.3;
    // 局部地面与全图中值差太多 -> 局部是桩子/结构底部, 用全图基准.
    if (m_ground_ref_valid && std::fabs(local - m_ground_ref_z) > step) {
        gz = m_ground_ref_z;
        gn = Eigen::Vector3d::UnitZ();
        return true;
    }
    gz = local;
    return true;
}

bool PlanarConstraint::groundZAt(double x, double y, double& z) const {
    Eigen::Vector3d n = Eigen::Vector3d::UnitZ();
    if (m_store && m_store->groundAt(x, y, z, n)) return true;
    const Cell* c = query(x, y);
    if (c) { z = c->z; return true; }
    if (m_ground_ref_valid) { z = m_ground_ref_z; return true; }
    return false;
}

void PlanarConstraint::applyGroundPlane(PoseStamped& pose, const CloudType::Ptr& ground_scan) {
    const M3D R_bl = m_have_mount ? m_R_bl : M3D::Identity();
    M3D R_base = pose.rot * R_bl.transpose();

    Eigen::Vector3d n_body, c_body;
    if (!ground_scan || !fitFloorBody(*ground_scan, n_body, c_body)) {
        // 地面被遮挡: 保持车体水平, z 不动. 不让匹配器在弱几何下的错误姿态落进输出.
        const double yaw = std::atan2(R_base(1, 0), R_base(0, 0));
        pose.rot = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix() * R_bl;
        return;
    }

    const double cos_tilt = std::cos(m_cfg.max_tilt_deg * M_PI / 180.0);
    double gz = 0.0;
    Eigen::Vector3d gn = Eigen::Vector3d::UnitZ();
    if (!robustGroundAt(pose.trans.x(), pose.trans.y(), gz, gn)) return;

    // roll/pitch: 把**扫描地面在 map 系的法向**对到地图地面法向.
    // 不能用 pose.rot*UnitZ 当"车体上轴" —— 雷达俯装时它不是竖直的, 会把安装角拧平.
    const Eigen::Vector3d n_map = R_base * n_body;
    if (n_map.z() >= cos_tilt && gn.z() >= cos_tilt) {
        const double dot = std::min(1.0, std::max(-1.0, n_map.dot(gn)));
        const double ang = std::acos(dot);
        if (ang <= m_cfg.max_correction_deg * M_PI / 180.0) {
            Eigen::Quaterniond qa;
            qa.setFromTwoVectors(n_map, gn);
            R_base = qa.toRotationMatrix() * R_base;
            pose.rot = R_base * R_bl;
        }
    }

    // z: 扫描地板平面在 map 系的高度 F; 让它落到地图地面 gz 上.
    const Eigen::Vector3d n_map2 = R_base * n_body;
    if (n_map2.z() < cos_tilt) return;
    const Eigen::Vector3d c_map = R_base * c_body + pose.trans;
    const double F = c_map.z() - (n_map2.x() * (pose.trans.x() - c_map.x()) +
                                  n_map2.y() * (pose.trans.y() - c_map.y())) / n_map2.z();
    const double dz = gz - F;
    if (!std::isfinite(dz) || std::fabs(dz) > 5.0) return;   // 数据异常, 不甩飞
    const double step = m_cfg.max_z_step > 0.0 ? m_cfg.max_z_step : 0.3;
    pose.trans.z() += std::max(-step, std::min(step, dz));
}

bool PlanarConstraint::estimateGroundDz(const PoseStamped& pose, const CloudType& scan,
                                        double& dz, double& z_floor_body) const {
    if (scan.size() < 200) return false;

    std::vector<float> zs;
    zs.reserve(scan.size());
    for (const auto& p : scan.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        zs.push_back(p.z);
    }
    if (zs.size() < 200) return false;
    const size_t lo_i = zs.size() / 20;   // 5%
    std::nth_element(zs.begin(), zs.begin() + lo_i, zs.end());
    const float zlo = zs[lo_i];

    // 地面带: 最低 5% 附近, PCA 取法向; 必须本身是水平面(排除墙/货架)
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d sq = Eigen::Matrix3d::Zero();
    int cnt = 0;
    for (const auto& p : scan.points) {
        if (!std::isfinite(p.z) || p.z < zlo - 0.2 || p.z > zlo + 0.35) continue;
        const Eigen::Vector3d v(p.x, p.y, p.z);
        sum += v;
        sq += v * v.transpose();
        ++cnt;
    }
    if (cnt < 50) return false;
    const Eigen::Vector3d mean = sum / static_cast<double>(cnt);
    Eigen::Matrix3d cov = sq / static_cast<double>(cnt) - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    if (es.info() != Eigen::Success) return false;
    Eigen::Vector3d n = es.eigenvectors().col(0);
    if (n.z() < 0) n = -n;
    if (n.z() < 0.5) return false;
    z_floor_body = mean.z() - (n.x() * mean.x() + n.y() * mean.y()) / n.z();

    // 地面平面在 map 系、机器人 (x,y) 处的高度
    const Eigen::Vector3d c_m = pose.rot * mean + pose.trans;
    const Eigen::Vector3d n_m = pose.rot * n;
    if (n_m.z() < 0.5) return false;
    const double F = c_m.z() - (n_m.x() * (pose.trans.x() - c_m.x()) +
                                n_m.y() * (pose.trans.y() - c_m.y())) / n_m.z();

    // 地图地面 (优先统一底座, 退回本类的地面模型)
    double gz = 0.0;
    bool have = false;
    if (m_store) {
        Eigen::Vector3d gn;
        if (m_store->groundAt(pose.trans.x(), pose.trans.y(), gz, gn)) have = true;
    }
    if (!have) {
        const Cell* c = query(pose.trans.x(), pose.trans.y());
        if (c) { gz = c->z; have = true; }
    }
    if (!have) return false;

    dz = gz - F;
    if (!std::isfinite(dz) || std::fabs(dz) > 5.0) return false;
    return true;
}

} // namespace rosiwit_slam