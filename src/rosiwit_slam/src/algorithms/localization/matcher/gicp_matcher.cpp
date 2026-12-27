// src/algorithms/localization/matcher/gicp_matcher.cpp
#include "algorithms/localization/local_map/beam_visibility.h"
#include "algorithms/localization/matcher/gicp_matcher.h"
#include "algorithms/localization/localization_utils.h"
#include "algorithms/localization/registration_metrics.h"
#include <fast_gicp/gicp/fast_gicp.hpp>
#include <Eigen/LU>
#include <chrono>
#include <cstdlib>
#include <limits>

namespace rosiwit_slam {

// 诊断探针开关 (与 localization_pipeline.cpp 同一环境变量, 默认静默)
static const bool kLocProbe = std::getenv("ROSIWIT_LOC_PROBE") != nullptr;

void GicpMatcher::configure(const ScanMatcherConfig& cfg) {
    m_cfg = cfg;
    if (!m_gicp) return;   // 子类自带求解器 (如 LioMatcher), 不配置引擎
    m_gicp_lsq = dynamic_cast<fast_gicp::LsqRegistration<PointType, PointType>*>(m_gicp.get());
    // 线程数由配置给 (matcher.num_threads; 工厂里的 4 只是构造时的缺省值)
    if (auto* fg = dynamic_cast<fast_gicp::FastGICP<PointType, PointType>*>(m_gicp.get())) {
        fg->setNumThreads(std::max(1, m_cfg.num_threads));
        fg->setCorrespondenceReuse(m_cfg.correspondence_reuse);
    }
    m_gicp->setMaximumIterations(m_cfg.max_iterations);
    m_gicp->setMaxCorrespondenceDistance(m_cfg.max_correspondence_dist);
    m_gicp->setTransformationEpsilon(m_cfg.transformation_epsilon);
    // 2026-11-26: 关闭 fitness epsilon —— PCL 的收敛判据在它 >0 时每轮迭代都再扫
    //   一遍近邻算 MSE (迭代成本翻倍), 而位姿收敛由 transformation_epsilon 判定即可。
    m_gicp->setEuclideanFitnessEpsilon(1e-6);   // 2026-11-26 20:5x: 回到原值 (静止自转回归)
    if (m_gicp_lsq) fast_gicp::setTargetCovarianceReuseEnabled<PointType>(m_cfg.target_cov_reuse);
    // PCL 基类 (Registration::initCompute, 每次 align 开头调用) 在换了目标后的第一次 align 里给它自己的
    // tree_ 建索引 —— FastGICP 从不用这棵树 (有自己的 search_target_), 这 ~20ms (9 万点) 却落在跟踪线程
    // 换目标后的第一帧上 (2026-11-27 实测每个新目标第一次 align 比之后多 ~40ms)。按 PCL 的开关不再重算。
    if (m_gicp_lsq) m_gicp->setSearchMethodTarget(m_gicp->getSearchMethodTarget(), true);
}

void GicpMatcher::setTargetCovReuseEnabled(bool on) {
    fast_gicp::setTargetCovarianceReuseEnabled<PointType>(on);
}

void GicpMatcher::clearTargetCovarianceCache() {
    fast_gicp::clearTargetCovarianceCache<PointType>();
}

void GicpMatcher::targetCovReuseStats(size_t& hits, size_t& miss, size_t& redo, size_t& entries) {
    fast_gicp::targetCovCacheStats<PointType>(hits, miss, entries, &redo);
}

size_t GicpMatcher::setFrameVisibility(const BeamRays* world,
        const std::shared_ptr<const IMapMaintainer::DeadSet>& excluded, double voxel) {
    auto* fg = dynamic_cast<fast_gicp::FastGICP<PointType,PointType>*>(m_gicp.get());
    if (!fg) return 0;
    const bool check = excluded && !excluded->empty() && voxel > 0;
    if (!m_target || (!world && !check)) { fg->setTargetMask({}); return 0; }
    const BeamRays empty;
    BeamVisibility visible(world ? *world : empty);
    std::vector<uint8_t> mask(m_target->size(), 0);
    size_t hidden = 0;
    for (size_t i = 0; i < mask.size(); ++i) {
        const auto& p = m_target->points[i];
        if ((check && excluded->count(IMapMaintainer::voxelKeyOf(int(std::floor(p.x/voxel)),
                int(std::floor(p.y/voxel)), int(std::floor(p.z/voxel))))) ||
                (world && visible.hidden(p.getVector3fMap()))) {
            mask[i] = 1;
            ++hidden;
        }
    }
    if (!hidden) mask.clear();
    fg->setTargetMask(std::move(mask));
    return hidden;
}

void GicpMatcher::setTarget(const CloudType::Ptr& target) { setTargetImpl(target, false); }

void GicpMatcher::setTargetVoxelized(const CloudType::Ptr& target) {
    setTargetImpl(target, true);
}

void GicpMatcher::setTarget(const CloudType::Ptr& target, const std::vector<float>& w) {
    // 非 voxelized 路径还会再降采样一次, 点下标对不上 -> 权重只能丢弃。
    // 只有"目标不降采样"(target_voxel=0) 时, 传进来的目标与权重才同 index。
    if (m_cfg.targetVoxel() <= 0.0) setTargetImpl(target, true, &w);
    else                             setTargetImpl(target, false, nullptr);
}

void GicpMatcher::setTargetVoxelized(const CloudType::Ptr& target,
                                     const std::vector<float>& w) {
    setTargetImpl(target, true, &w);
}

void GicpMatcher::setTargetVoxelized(const CloudType::Ptr& target, const std::vector<float>& w,
                                     const TargetQual& qual) {
    setTargetImpl(target, true, &w, &qual);
}

void GicpMatcher::setTargetImpl(const CloudType::Ptr& target, bool voxelized,
                                const std::vector<float>* w, const TargetQual* qual) {
    // 调用方声明目标已按同一分辨率体素化 -> 不再跑一遍 VoxelGrid (每次建目标省 ~30ms);
    // 已经是每体素一个点的云再降采样结果不变, 只省时间。
    m_target = voxelized ? target : downsampleCloud(target, m_cfg.targetVoxel());
    if (!m_target) m_target.reset(new CloudType());
    // w 与点同 index 才收 (voxelized 才能保证); 否则清空 = w_support 未填 (-1)。
    if (voxelized && w && w->size() == m_target->size()) m_target_w = *w;
    else                                                 m_target_w.clear();
    // 旁算通道同理 (与 w 一起收、一起作废)。
    m_target_qual = TargetQual{};
    if (voxelized && w && w->size() == m_target->size() && qual && qual->q.size() == m_target->size() &&
        qual->anchor.size() == m_target->size())
        m_target_qual = *qual;
    // 退化目标守卫: 点数过少时 GICP 协方差估计无意义且会段错误, 置空让 match() 走拒绝分支
    if (m_target->size() < static_cast<size_t>(std::max(1, m_cfg.min_match_points)))
        m_target->clear();
    if (m_target_w.size() != m_target->size()) m_target_w.clear();   // 目标被清空/截断时权重同步作废
    if (m_target_qual.q.size() != m_target->size()) m_target_qual = TargetQual{};
    if (!m_target->empty()) m_kdtree.setInputCloud(m_target);
    // 目标的全部预处理在 setTarget 里做完 (谁调 setTarget 谁付钱): 上面的 KD 树 + 这里交给 GICP
    // (PCL 的目标树 + 目标协方差, 9 万点约 200ms)。之前 setInputTarget 推迟到第一次 align 才调,
    // 后台线程建好的备用匹配器其实没建完, 切换后跟踪线程的第一帧要替它算协方差 (2026-11-27)。
    // 目标指针不变时 align 里不会再设 (见 align), 所以这里只在新目标上花一次。
    if (!m_target->empty() && m_gicp) m_gicp->setInputTarget(m_target);
}

bool GicpMatcher::align(const CloudType::Ptr& src, const Eigen::Matrix4d& guess_T,
                        Eigen::Matrix4d& T_out, int& iterations) {
    Eigen::Matrix4f g = guess_T.cast<float>();
    // 调试: ROSIWIT_GICP_LM_TRACE=N -> 前 N 次对齐打印 fast_gicp 的逐轮 LM 表 (到 stderr)。
    // 2026-11-27: 用它确认真实扫描下求解器第 ~4 轮就到了对应关系切换造成的步长噪声底 (1~5mm),
    // 之后的迭代步长不再变小 —— 按 1e-6 的"收敛"判据永远跑满 max_iterations。
    static int lm_trace_left = [] {
        const char* e = std::getenv("ROSIWIT_GICP_LM_TRACE");
        return e ? std::atoi(e) : 0;
    }();
    if (m_gicp_lsq) m_gicp_lsq->setDebugPrint(lm_trace_left-- > 0);
    m_gicp->setInputSource(src);
    // 目标已在 setTarget 里交给 GICP (树 + 协方差都在那边算)。这里的指针判断只是兜底:
    // PCL 1.8 setInputTarget 无条件置脏并重建目标树, GICP 子类再重算 20NN 协方差, 目标没变时绝不能重设。
    if (m_gicp->getInputTarget() != m_target && m_target && !m_target->empty()) m_gicp->setInputTarget(m_target);
    CloudType aligned;
    // 单帧求解时间预算 (0=off): 到点停止外层迭代, 第一轮总会执行。
    if (m_gicp_lsq) m_gicp_lsq->setTimeLimitMs(m_cfg.time_limit_ms);
    m_gicp->align(aligned, g);
    if (auto* fg = dynamic_cast<fast_gicp::FastGICP<PointType,PointType>*>(m_gicp.get()))
        if (!fg->enoughVisibleCorrespondences(std::max(3, m_cfg.min_match_points))) return false;
    iterations = m_gicp->getMaximumIterations();
    // fast_gicp: iterations = 实际执行的外层迭代次数 (收敛了还是跑满上限 —— 求解器成本的主项)
    if (m_name == "fast_gicp" && m_gicp_lsq) iterations = m_gicp_lsq->performedIterations();
    // fast_gicp 的 LsqRegistration 从不设置 converged_ (基类初值恒 false) —— 不能用它
    // 判失败; 只校验解的有限性, 收敛与否交给评分 (覆盖率/残差) 判。
    if (m_name != "fast_gicp" && !m_gicp->hasConverged()) return false;
    T_out = m_gicp->getFinalTransformation().cast<double>();
    return T_out.allFinite();
}

bool GicpMatcher::match(const CloudType::Ptr& scan, const PoseStamped& guess,
                        MatchResult& out) {
    // [MatchProbe] 每 512 次打一条分解计时 —— 定位输出 10Hz(雷达 15.8Hz)瓶颈定位用
    static int probe_n = 0;
    const bool probe = (++probe_n % 512 == 0);
    const auto t0 = std::chrono::steady_clock::now();
    double ms_ds = 0, ms_df = 0, ms_gicp = 0, ms_eval = 0;
    out.ms_solver = 0.0;
    out.ms_eval = 0.0;
    auto ms_since = [](const std::chrono::steady_clock::time_point& t) {
        return std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - t).count();
    };

    out = MatchResult();
    if (!m_target || m_target->empty()) return false;
    CloudType::Ptr src = downsampleCloud(scan, m_cfg.scanVoxel());
    if (!src || src->empty()) return false;
    out.visible = static_cast<int>(src->size());   // 动态滤除前的可见点数
    CloudType::Ptr src_all = src;                  // 诚实覆盖率用(不剔除)
    if (probe) ms_ds = ms_since(t0);
    const Eigen::Matrix4d guess_T = poseToMatrix(guess);
    // 高度带裁剪 (map 系): 去掉地面/贴地点, 上界默认 10000 = 不裁天花板.
    // 地图没有地面点, 扫描地面点参与配准只会永远"配不上", 把 coverage 分母撑大
    // (实测地面约占降采样后源点的 13%, 匹配度因此被压低 ~10 个百分点).
    // 注意: 裁剪按**猜测位姿**投到 map 系, 与后面配准用的是同一个 T, 不会引入额外误差.
    if (m_cfg.match_z_filter && m_cfg.match_z_max > m_cfg.match_z_min) {
        CloudType::Ptr kept(new CloudType());
        kept->reserve(src->size());
        if (m_cfg.crop_r_valid) {
            // 安装外参已注入: 转到 base_footprint 系裁剪 (地面 z=0), 与位姿 z 无关.
            // 离地高度 = (R·p + t).z: 平移项 t 是雷达安装高度 (本机 0.844m), 不能省 ——
            // 省了裁剪面就在 0.99m 而不是 0.15m (2026-11-23).
            const Eigen::Matrix3d& R = m_cfg.crop_r;
            const double z_off = m_cfg.crop_t.z();
            for (const auto& p : src->points) {
                const double zf = R(2, 0) * p.x + R(2, 1) * p.y + R(2, 2) * p.z + z_off;
                if (zf > m_cfg.match_z_min && zf < m_cfg.match_z_max) kept->push_back(p);
            }
        } else {
            // 兜底(无外参): 按 guess 投到 map 系; 依赖位姿 z, 仅用于单测/仿真.
            const Eigen::Matrix3d Rz = guess_T.block<3, 3>(0, 0);
            const double tz = guess_T(2, 3);
            for (const auto& p : src->points) {
                const double wz = Rz(2, 0) * p.x + Rz(2, 1) * p.y + Rz(2, 2) * p.z + tz;
                if (wz > m_cfg.match_z_min && wz < m_cfg.match_z_max) kept->push_back(p);
            }
        }
        src = kept;
    }
    if (m_cfg.dynamic_filter && m_cfg.dynamic_dist > 0) {
        // 源点在雷达系, 目标地图在世界系; 必须用 guess 变换后再查地图.
        src = filterByMapProximity(src, m_kdtree, guess_T, m_cfg.dynamic_dist);
        if (!src || src->empty()) return false;
    }
    if (probe) ms_df = ms_since(t0) - ms_ds;

    // 退化扫描守卫(崩溃根因): 16 点扫描进 PCL GICP = 段错误, 见 ScanMatcherConfig 注释
    if (src->size() < static_cast<size_t>(std::max(1, m_cfg.min_match_points))) return false;

    const auto t1 = std::chrono::steady_clock::now();
    Eigen::Matrix4d T;
    // 求解核心可替换 (GICP 引擎 / LioMatcher 的 iEKF 点到面); 评分在下面共用
    if (!align(src, guess_T, T, out.iterations)) {
        out.converged = false;
        return false;
    }
    ms_gicp = ms_since(t1);                    // 每帧都记: 帧耗时分解 (FramePerf) 要用
    out.ms_solver = ms_gicp;
    out.time_limited = (m_gicp_lsq && m_gicp_lsq->wasTimeLimited());
    out.pose = matrixToPose(T, guess.time);
    // roll/pitch 的边缘协方差 (rad², 雷达中心参数化)。fast_gicp 的 Hessian 用"绕地图原点的旋转 + 平移"的
    // 左扰动 d=(ω, t_delta): 雷达自身位移 dp = t_delta + ω × p  (p = 雷达在 map 系的位置 = T 的平移),
    // 即 d = J (ω, dp), J = [I 0; [p]× I]。H' = Jᵀ H J, 协方差 = H'⁻¹, 取 ω 的 x/y 分量块 (其余自由度
    // 自然被边缘化)。这一块与地图原点在哪无关, 只取决于这帧点云自身的几何。
    if (m_gicp_lsq) {
        const Eigen::Matrix<double, 6, 6>& H = m_gicp_lsq->getFinalHessian();
        const Eigen::Vector3d p = T.block<3, 1>(0, 3);
        Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Identity();
        J.block<3, 3>(3, 0) << 0.0, -p.z(), p.y(), p.z(), 0.0, -p.x(), -p.y(), p.x(), 0.0;
        const Eigen::Matrix<double, 6, 6> Hp = J.transpose() * H * J;
        const Eigen::Matrix<double, 6, 6> cov = Hp.fullPivLu().inverse();
        const Eigen::Matrix2d c2 = cov.block<2, 2>(0, 0);
        if (c2.allFinite() && c2(0, 0) > 0.0 && c2(1, 1) > 0.0) out.tilt_cov = c2;
    }
    const auto t2 = std::chrono::steady_clock::now();
    const CoverageStats cs = ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, T, m_cfg.inlier_dist, 3000,
                                              m_target_w.empty() ? nullptr : &m_target_w,
                                              m_target_qual.q.empty() ? nullptr : &m_target_qual);
    ms_eval = ms_since(t2);
    out.ms_eval = ms_eval;
    out.fitness = cs.coverage;
    out.q_support = cs.q_support;            // 旁算诊断 (2026-12-27): 没有通道时是 −1
    out.stable_coverage = cs.stable_coverage;
    // 退化扫描打折 (2026-11-23): 参与配准的点太少时 "覆盖率" 没有统计意义 ——
    // 被近处物体包围 (实车: 雷达四面 0.6~3.7m 全是遮挡, 降采样后仅 240 点) 时任何位姿
    // 都能拿 1.000, 节点据此判 "localized after 3 healthy frames" 并把位姿冻住.
    // 按点数线性下调, 让分数诚实; 正常扫描 (4400~5100 点) 不受影响.
    if (m_cfg.min_coverage_points > 0 &&
        src->size() < static_cast<size_t>(m_cfg.min_coverage_points) &&
        cs.inliers < m_cfg.min_inliers_full_score) {   // 绝对内点够多 -> 不打折
        out.fitness = cs.coverage * static_cast<double>(src->size()) /
                      static_cast<double>(m_cfg.min_coverage_points);
    }
    // [FitSweep] 低分帧诊断: 以当前位姿为中心, 在 yaw/roll/pitch 上小范围扫描覆盖率,
    // 判断偏差主轴 —— 哪个轴能把覆盖率救回来, 偏的就是哪个轴 (约定/时序/安装角).
    if (kLocProbe && out.fitness < 0.6 && m_target && !m_target->empty()) {
        static int sweep_n = 0;
        if (++sweep_n % 5 == 0) {
            std::cout << "[FitSweep] base=" << out.fitness;
            for (double dy : {-10.0, -5.0, -2.0, 0.0, 2.0, 5.0, 10.0}) {
                Eigen::Matrix4d Tp = T;
                Tp.block<3,3>(0,0) =
                    Eigen::AngleAxisd(dy * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix()
                    * T.block<3,3>(0,0);
                std::cout << " yaw" << dy << "="
                          << ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, Tp, m_cfg.inlier_dist).coverage;
            }
            for (double dx : {-0.5, -0.25, 0.25, 0.5}) {
                Eigen::Matrix4d Tp = T;
                Tp(0,3) += dx;
                std::cout << " x" << dx << "="
                          << ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, Tp, m_cfg.inlier_dist).coverage;
            }
            for (double dy : {-0.5, -0.25, 0.25, 0.5}) {
                Eigen::Matrix4d Tp = T;
                Tp(1,3) += dy;
                std::cout << " y" << dy << "="
                          << ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, Tp, m_cfg.inlier_dist).coverage;
            }
            for (double dz : {-0.2, 0.2}) {
                Eigen::Matrix4d Tp = T;
                Tp(2,3) += dz;
                std::cout << " z" << dz << "="
                          << ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, Tp, m_cfg.inlier_dist).coverage;
            }
            std::cout << std::endl;
        }
    }
    // 诚实覆盖率: 同一阈值, 但分母是未做动态剔除的全部降采样点
    if (src_all && src_all != src)
        out.fitness_all = ::rosiwit_slam::evaluateCoverage(m_kdtree, *src_all, T, m_cfg.inlier_dist).coverage;
    else
        out.fitness_all = cs.coverage;
    out.rmse = cs.mean_dist;
    out.inliers = cs.inliers;
    out.w_support = cs.w_support;   // P4: 加权锚定判据 (已确认结构支撑比例)
    out.correspondences = cs.total;
    out.residual = evaluatePoint2PlaneResidual(m_kdtree, *src, T,
                                               m_cfg.max_correspondence_dist);
    // ---- 方向可观测性 (2026-11-25): gicp 本身不提供 JtJ, 所以 degeneracy 相关
    // 判据在 gicp 下一直是空转(日志里 eig 恒为 1.000 = 默认值). 这里用内点的局部
    // 平面法向补算一个 6x6 信息矩阵并上报, 先用于诊断/标定; 不置 has_hessian
    // (原因见下面的注释). 有效平面点不足时保持原行为.
    Eigen::Matrix<double, 6, 6> H_obs = Eigen::Matrix<double, 6, 6>::Zero();
    int obs_used = 0;
    {
        Eigen::Matrix<double, 6, 1> lam;
        Eigen::Matrix<double, 6, 6> vecs;
        double ratio = 1.0;
        int dirs = 0;
        if (evaluateObservability(m_kdtree, *src, T,
                                  m_cfg.max_correspondence_dist, m_cfg.inlier_dist,
                                  lam, vecs, ratio, dirs, &H_obs, &obs_used)) {
            // **故意不置 out.has_hessian** (2026-11-25 回归实测):
            // 置位后 pipeline 的 degeneracy_partial_update 会立刻按
            // degeneracy_ratio_soft(0.05) 削最弱方向; 而本估计器在正常帧算出的
            // λmin/λmax 只有 ~4e-3 (>=0.05 的帧为 0%), 于是每帧都把修正压到 ~8%,
            // 位姿跟不上 -> SUCCESS 99.8% 掉到 85.6%. 两者量纲/加权口径不同,
            // 要启用必须先用现场数据重标定 soft 门限, 不能直接打开.
            out.hess_eigvals = lam;
            out.hess_eigvecs = vecs;
            out.smallest_eig_ratio = ratio;
            out.degenerate_dirs = dirs;
            out.degenerate = (ratio < 2e-3);
        }
    }
    if (probe) {
        std::cout << "[MatchProbe] match_index=" << probe_n
                  << " scan_points=" << scan->size()
                  << " source_points=" << src->size()
                  << " target_points=" << m_target->size()
                  << " downsample_ms=" << ms_ds
                  << " dynamic_filter_ms=" << ms_df
                  << " gicp_ms=" << ms_gicp
                  << " evaluate_ms=" << ms_eval
                  << " total_ms=" << ms_ds + ms_df + ms_gicp + ms_eval << std::endl;
    }
    const double s = out.residual > 0 ? out.residual * out.residual
                                      : (out.rmse > 0 ? out.rmse * out.rmse : 1.0);
    out.cov = Eigen::Matrix<double, 6, 6>::Identity() * s;
    // ★方向协方差 (2026-11-26 根因修复): 匹配是"预测的函数", 不是绝对观测 ——
    //   在弱观测方向 (对称走廊的 yaw) 它几乎不含信息, 各向同性协方差却把它当
    //   全信息用 (增益~0.95), 闭环积分出恒定的匹配偏置 -> 重定位后 yaw 自转/子图糊。
    //   旋转块用内点几何的真实信息 H_rot = Σ((q-t)×n)(...)ᵀ/N:
    //     cov_rot = (residual²/N)·H_rot⁻¹   [rad²], 弱方向自动放大, 增益随之趋零;
    //   信息下限取 λmax·1e-3 (防无限大), 与 rot_cov_floor 配合。
    {
        const Eigen::Matrix3d H_rot = H_obs.block<3, 3>(0, 0);
        if (obs_used >= 30 && H_rot.allFinite()) {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es_rot(H_rot);
            if (es_rot.info() == Eigen::Success) {
                const Eigen::Vector3d lv = es_rot.eigenvalues();   // 升序
                const double lm = lv(2);
                if (lm > 1e-12) {
                    // 2026-12-03: 弱方向不再用特征值下限 (λmax·1e-3) 截断方差, 改成方差上限
                    // kRotVarCap (σ≈29°)。原来一个 yaw 退化的匹配 (电梯内 fitness 0.06,
                    // 单帧 yaw 新息 27~32°) 仍报 σ≈9° 的"测量", 融合层于是给它 ~70% 的
                    // yaw 增益, 并把垃圾 yaw 新息学成 -2°/s 的陀螺零偏 (remap_20261203)。
                    // 诚实的大方差让 yaw 增益和零偏学习增益按可观测性自动收敛, 不需要门控。
                    constexpr double kRotVarCap = 0.25;   // rad², 单方向方差上限
                    Eigen::Vector3d cv;
                    for (int i = 0; i < 3; ++i) {
                        const double li = std::max(lv(i), lm * 1e-9);
                        cv(i) = std::min((s / static_cast<double>(obs_used)) / li, kRotVarCap);
                    }
                    const Eigen::Matrix3d C =
                        es_rot.eigenvectors() * cv.asDiagonal() *
                        es_rot.eigenvectors().transpose();
                    for (int i = 0; i < 3; ++i) {
                        out.cov(i, i) = std::max(C(i, i), s);
                    }
                }
            }
        }
        // ---- 平移可观测性 / 方向协方差 (2026-11-29/30): 长走廊沿廊方向不可观测.
        //   总是算 trans_ratio / trans_weak_dir / sigma_axis (供上层走廊模式与沿轴搜索);
        //   并把**完整 3×3 协方差**写进 cov 的平移块: 融合层在它的特征基里逐方向做增益,
        //   沿廊弱方向自动不跟。trans_cov_floor_ratio 只用于给弱方向方差封顶 (防止 λ≈0 爆掉)。
        {
            const Eigen::Matrix3d H_tr = H_obs.block<3, 3>(3, 3);
            if (obs_used >= 30 && H_tr.allFinite()) {
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es_tr(H_tr);
                if (es_tr.info() == Eigen::Success) {
                    const Eigen::Vector3d lv = es_tr.eigenvalues();   // 升序
                    const double lm = lv(2);
                    if (lm > 1e-12) {
                        out.trans_ratio = std::max(0.0, lv(0) / lm);
                        out.trans_observability_valid = true;
                        out.trans_weak_dir = es_tr.eigenvectors().col(0).normalized();
                        // 弱方向信息量下限 (λ 不低于 λmax·fl), 防止 λ≈0 方差爆掉。
                        // <=0 = 关闭各向异性 (λ 统一取 λmax -> 各向同性, 与旧注释一致)。
                        const double fl = (m_cfg.trans_cov_floor_ratio > 0.0)
                            ? std::max(1e-6, std::min(1.0, m_cfg.trans_cov_floor_ratio))
                            : 1.0;
                        Eigen::Vector3d cv;
                        double cv_min = std::numeric_limits<double>::max();
                        for (int i = 0; i < 3; ++i) {
                            const double li = std::max(lv(i), lm * fl);
                            // 方差 = (残差方差/点数)/λ
                            cv(i) = (s / static_cast<double>(obs_used)) / li;
                            cv_min = std::min(cv_min, cv(i));
                        }
                        // 以 s 为"最小方差"下限, 但**按比例**抬高所有方向,
                        // 保留强弱方向的比值; 逐方向 max(cv_i, s) 会把二者都压到 s,
                        // 3×3 各向异性被抹平 -> 方向性增益退化成各向同性 (2026-11-30)。
                        if (cv_min > 0.0 && cv_min < s) cv *= (s / cv_min);
                        const Eigen::Matrix3d C =
                            es_tr.eigenvectors() * cv.asDiagonal() *
                            es_tr.eigenvectors().transpose();
                        out.cov.block<3, 3>(3, 3) = C;
                        for (int i = 0; i < 3; ++i) {
                            out.cov(3 + i, 3 + i) = C(i, i);   // 旧消费者仍读对角线
                        }
                        out.trans_sigma_axis = std::sqrt(cv(0));   // 弱方向标准差 (m)
                    }
                }
            }
        }
    }
    out.converged = true;
    return true;
}

double GicpMatcher::evaluateResidual(const CloudType::Ptr& scan, const PoseStamped& pose) {
    if (!m_target || m_target->empty()) return -1.0;
    CloudType::Ptr src = downsampleCloud(scan, m_cfg.voxel_resolution);
    return evaluatePoint2PlaneResidual(m_kdtree, *src, poseToMatrix(pose),
                                       m_cfg.max_correspondence_dist);
}

double GicpMatcher::evaluatePoseCoverage(const CloudType::Ptr& scan, const PoseStamped& pose) {
    // 与 match() 完全同口径: 同一降采样体素 / 高度带裁剪 / 动态滤波 / inlier_dist /
    // 点数打折. 区别只是不跑 GICP 求解, 直接在给定位姿上评分.
    if (!m_target || m_target->empty() || !scan || scan->empty()) return -1.0;
    CloudType::Ptr src = downsampleCloud(scan, m_cfg.scanVoxel());
    if (!src || src->empty()) return -1.0;
    const Eigen::Matrix4d T = poseToMatrix(pose);
    if (m_cfg.match_z_filter && m_cfg.match_z_max > m_cfg.match_z_min) {
        CloudType::Ptr kept(new CloudType());
        kept->reserve(src->size());
        if (m_cfg.crop_r_valid) {
            const Eigen::Matrix3d& R = m_cfg.crop_r;
            const double z_off = m_cfg.crop_t.z();
            for (const auto& p : src->points) {
                const double zf = R(2, 0) * p.x + R(2, 1) * p.y + R(2, 2) * p.z + z_off;
                if (zf > m_cfg.match_z_min && zf < m_cfg.match_z_max) kept->push_back(p);
            }
        } else {
            const Eigen::Matrix3d Rz = T.block<3, 3>(0, 0);
            const double tz = T(2, 3);
            for (const auto& p : src->points) {
                const double wz = Rz(2, 0) * p.x + Rz(2, 1) * p.y + Rz(2, 2) * p.z + tz;
                if (wz > m_cfg.match_z_min && wz < m_cfg.match_z_max) kept->push_back(p);
            }
        }
        src = kept;
    }
    if (m_cfg.dynamic_filter && m_cfg.dynamic_dist > 0) {
        src = filterByMapProximity(src, m_kdtree, T, m_cfg.dynamic_dist);
        if (!src || src->empty()) return -1.0;
    }
    if (src->size() < static_cast<size_t>(std::max(1, m_cfg.min_match_points))) return -1.0;
    const CoverageStats cs =
        ::rosiwit_slam::evaluateCoverage(m_kdtree, *src, T, m_cfg.inlier_dist, 3000,
                                         m_target_w.empty() ? nullptr : &m_target_w);
    double fitness = cs.coverage;
    if (m_cfg.min_coverage_points > 0 &&
        src->size() < static_cast<size_t>(m_cfg.min_coverage_points) &&
        cs.inliers < m_cfg.min_inliers_full_score) {
        fitness = cs.coverage * static_cast<double>(src->size()) /
                  static_cast<double>(m_cfg.min_coverage_points);
    }
    return fitness;
}

} // namespace rosiwit_slam
