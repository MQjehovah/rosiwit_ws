// include/algorithms/localization/fusion/trans_cov_update.h
//
// 平移观测的 Kalman 更新 —— 完整 (3x3) 先验协方差 (2026-12-05 长走廊).
//
// 背景: 融合层原来只维护平移协方差的对角线, 增益在观测协方差 R 的特征基里逐方向取标量
// (directional_update.h). 对角 P 表达不了"沿廊不准、横向准": 走廊里沿弱轴不可观, 横向每帧
// 都被观测, 旧实现只好整个平移协方差都不收缩. 更糟的是, 一旦 P 真的沿走廊变长而 R 的基
// 不与它对齐 (各向同性的反光板观测就是), "逐方向各乘一个标量增益"会对同一份方差重复扣减,
// 结果变负 —— 对角近似只在对角 P 下成立.
//
// 这里用完整协方差的标准形式:
//   S = P + R,  K = P S⁻¹  (对称),  d = K e,  χ² = eᵀ S⁻¹ e
// 两条现场语义不改, 只是换成在完整协方差下自洽的表达:
//   - 单方向增益上限 gain_max: 在 K 自己的特征基里逐方向截断 (P、R 同轴时与旧的逐方向限幅
//     完全相同);
//   - "沿轴不修" (走廊 hold): 把弱方向的行列清零 —— K 在该方向特征值为 0, 后验协方差在该
//     方向精确不变, 其余方向照常收缩 (旧实现是整个不缩).
// 后验协方差取合同变换 P⁺ = G P G, G = U diag(√(1-κ)) Uᵀ (U, κ = K 的特征基/特征值):
//   P 为对角时就是逐方向的 (1-κ)·p (与旧规则一致), 完整 P 时保留交叉项, 且恒为半正定.
//
// 纯 Eigen, 无 PCL/ROS 依赖.
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>

namespace rosiwit_slam {

struct TransUpdateResult {
    Eigen::Matrix3d K = Eigen::Matrix3d::Zero();      // 增益 (world 系, 对称): d = K e
    Eigen::Vector3d gain = Eigen::Vector3d::Zero();   // K 的特征值升序 = 各独立方向的增益 (限幅后)
    Eigen::Matrix3d cov_post = Eigen::Matrix3d::Zero();   // 后验协方差
    double chi2 = 0.0;                                // 新息的 Mahalanobis 距离 (仅平移)
    bool ok = false;                                  // false = 输入非有限 / 数值失败, 调用方回退
};

/// @param P          先验平移协方差 (world, 3x3)
/// @param R          平移观测协方差 (world, 3x3, 可各向异性、可不满秩)
/// @param e          平移新息 (world)
/// @param gain_max   单方向增益上限 (0~1)
/// @param cov_floor  协方差下限 (m²): R 的最小特征值抬到它 (保持比例), P⁺ 的特征值不低于它
/// @param hold_valid / hold_dir   没被观测的方向 (单位向量): 增益为 0, 协方差在该方向不收缩
inline TransUpdateResult transCovUpdate(const Eigen::Matrix3d& P, const Eigen::Matrix3d& R,
                                        const Eigen::Vector3d& e, double gain_max,
                                        double cov_floor, bool hold_valid = false,
                                        const Eigen::Vector3d& hold_dir = Eigen::Vector3d::Zero()) {
    TransUpdateResult out;
    if (!P.allFinite() || !R.allFinite() || !e.allFinite()) return out;

    // ---- 观测协方差: 对称化 + 特征值整理 (与旧 directionalTransUpdate 同一套) ----
    // 全零/负特征值给个小正数; 各向异性只截断数值上的极端 (kMaxAniso 倍); 再整体放大到
    // "最小方差 = 下限". 必须保持特征值比例: 逐方向取 max(λ, floor) 会把强弱方向一起抬平.
    const Eigen::Matrix3d Rs = 0.5 * (R + R.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Rs);
    if (es.info() != Eigen::Success) return out;
    Eigen::Vector3d lam = es.eigenvalues();
    for (int i = 0; i < 3; ++i) {
        if (lam(i) < 1e-12) lam(i) = 1e-12;
    }
    {
        constexpr double kMaxAniso = 1.0e6;
        const double lo = lam.minCoeff();
        lam = lam.array().max(lo).min(lo * kMaxAniso).matrix();
        const double emin = lam.minCoeff();
        const double floor = std::max(0.0, cov_floor);
        if (floor > 0.0 && emin < floor) lam *= (floor / emin);
    }
    const Eigen::Matrix3d Rt = es.eigenvectors() * lam.asDiagonal() * es.eigenvectors().transpose();

    // ---- S = P + R,  K = P S⁻¹,  χ² = eᵀ S⁻¹ e ----
    const Eigen::Matrix3d Ps = 0.5 * (P + P.transpose());
    const Eigen::Matrix3d S = Ps + Rt;
    Eigen::LDLT<Eigen::Matrix3d> ldlt(S);
    if (ldlt.info() != Eigen::Success) return out;
    const Eigen::Matrix3d S_inv = ldlt.solve(Eigen::Matrix3d::Identity());
    const Eigen::Vector3d S_e = ldlt.solve(e);
    if (!S_inv.allFinite() || !S_e.allFinite()) return out;
    out.chi2 = e.dot(S_e);

    Eigen::Matrix3d K = 0.5 * (Ps * S_inv + S_inv * Ps);
    // ---- 没被观测的方向: 行列清零 (之后它是 K 的 0 特征方向) ----
    if (hold_valid) {
        const Eigen::Matrix3d Q = Eigen::Matrix3d::Identity() - hold_dir * hold_dir.transpose();
        K = Q * K * Q;
    }
    // ---- 单方向增益上限: 在 K 自己的特征基里逐方向截断 ----
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ek(K);
    if (ek.info() != Eigen::Success) return out;
    Eigen::Vector3d kap = ek.eigenvalues();
    const double gmax = std::max(0.0, gain_max);
    for (int i = 0; i < 3; ++i) kap(i) = std::min(gmax, std::max(0.0, kap(i)));
    const Eigen::Matrix3d U = ek.eigenvectors();
    out.K = U * kap.asDiagonal() * U.transpose();
    out.gain = kap;

    // ---- 后验协方差: P⁺ = G P G ----
    const Eigen::Matrix3d G = U * (Eigen::Vector3d::Ones() - kap).cwiseSqrt().asDiagonal() * U.transpose();
    Eigen::Matrix3d Pp = G * Ps * G;
    Pp = 0.5 * (Pp + Pp.transpose());
    {
        const double floor = std::max(0.0, cov_floor);
        if (floor > 0.0) {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> ep(Pp);
            if (ep.info() == Eigen::Success) {
                Eigen::Vector3d lp = ep.eigenvalues();
                for (int i = 0; i < 3; ++i) lp(i) = std::max(lp(i), floor);
                Pp = ep.eigenvectors() * lp.asDiagonal() * ep.eigenvectors().transpose();
            }
        }
    }
    out.cov_post = 0.5 * (Pp + Pp.transpose());
    out.ok = true;
    return out;
}

}  // namespace rosiwit_slam
