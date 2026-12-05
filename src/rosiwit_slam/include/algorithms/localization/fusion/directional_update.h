// include/algorithms/localization/fusion/directional_update.h
//
// 平移观测的"方向性"更新 (2026-11-30 长走廊).
//
// 背景: 匹配协方差 R 只有在观测各向同性时才能按世界坐标轴逐轴取增益。
// 长走廊里平移信息矩阵有一个近零特征方向 (沿廊), 其方差比横向大 2~4 个数量级;
// 旧实现把 C = V·diag(λ⁻¹)·Vᵀ 取了对角线, 斜走廊时把弱方向方差摊到 x/y 两个轴,
// 结果既降权过头 (横向修正不足) 又漏权 (沿廊仍被拉走)。
//
// 这里在 R 的特征基里逐方向做标量增益, 等价于"只对可观测方向做修正":
//   ê   = Vᵀ e                (新息投影)
//   P_i = Σ_j V(j,i)² P_j     (对角先验协方差投影; 交叉项缺失见 R1)
//   k_i = min(k_max, P_i / (P_i + max(r_i, floor)))
//   d   = V (k ∘ ê)
// 对角 P 下这是精确解; 全协方差 P 需要投影 P 的完整矩阵 (本仓库 ESKF 不维护,
// 见实施计划 R1: 以"对角 P + 完整 3×3 R"为准)。
//
// 2026-12-05: ESKF 的平移协方差已升级为完整矩阵, 融合层改用 trans_cov_update.h
// (K = P (P+R)⁻¹). 本文件不再被融合层使用, 保留作"对角 P 下的参考解":
// test_trans_cov_update.cpp 用它校验新实现在 P 为对角时数值不变.
//
// 纯 Eigen, 无 PCL/ROS 依赖, 便于离线单测。
#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_slam {

struct DirectionalTransResult {
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();    // world 系平移修正量
    Eigen::Vector3d gain = Eigen::Vector3d::Zero();     // 各主方向增益 (诊断)
    Eigen::Vector3d eigvals = Eigen::Vector3d::Zero();  // R 的特征值 (诊断; 已含 floor)
    Eigen::Matrix3d eigvecs = Eigen::Matrix3d::Identity();
    double chi2 = 0.0;                                  // 方向性卡方 (仅平移部分)
    bool ok = false;                                    // false = 调用方回退 legacy
};

/// @param err     world 系平移新息
/// @param P       位姿协方差对角 (0..2 rot, 3..5 trans)
/// @param R       平移观测协方差 (world, 3×3, 可各向异性)
/// @param gain_max 单方向增益上限
/// @param cov_floor 观测方差下限 (m²), 防止 0 方差导致增益尖峰
/// @param in_place 原地旋转帧: 平移修正置零 (与 legacy 语义一致)
inline DirectionalTransResult directionalTransUpdate(const Eigen::Vector3d& err,
                                                     const Eigen::Matrix<double, 6, 1>& P,
                                                     const Eigen::Matrix3d& R,
                                                     double gain_max,
                                                     double cov_floor,
                                                     bool in_place) {
    DirectionalTransResult out;
    // 输入体检: 任何非有限值都明确失败, 由调用方回退 legacy, 不在这里猜。
    if (!err.allFinite() || !R.allFinite() || !P.allFinite()) return out;

    const Eigen::Matrix3d Rs = 0.5 * (R + R.transpose());   // 数值对称化
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(Rs);
    if (es.info() != Eigen::Success) return out;

    out.eigvecs = es.eigenvectors();
    out.eigvals = es.eigenvalues();
    for (int i = 0; i < 3; ++i) {
        if (out.eigvals(i) < 1e-12) out.eigvals(i) = 1e-12;   // 全零 R 的保护
    }
    // 方差下限要**保留特征值比例**, 不能逐方向取 max:
    //   max(λ_i, floor) 会把强弱方向一起抬到 floor, R 变成 floor·I,
    //   方向性增益退化成各向同性 (2026-11-30 长走廊复核)。
    // 做法: 先把各向异性限制在 kMaxAniso 倍内, 再整体放大到"最小方差 = floor"。
    {
        constexpr double kMaxAniso = 1.0e6;   // 只截断数值上的极端各向异性 (原有测试用到 1e4)
        const double lo = out.eigvals.minCoeff();
        out.eigvals = out.eigvals.array().max(lo).min(lo * kMaxAniso).matrix();
        const double emin = out.eigvals.minCoeff();
        const double floor = std::max(0.0, cov_floor);
        if (floor > 0.0 && emin < floor) out.eigvals *= (floor / emin);
    }

    const Eigen::Vector3d e_hat = out.eigvecs.transpose() * err;
    Eigen::Vector3d k;
    double chi2 = 0.0;
    for (int i = 0; i < 3; ++i) {
        // 对角 P 投影到该主方向: p_i = Σ_j V(j,i)²·P_j
        double p_i = 0.0;
        for (int j = 0; j < 3; ++j) {
            p_i += out.eigvecs(j, i) * out.eigvecs(j, i) * P(3 + j);
        }
        p_i = std::max(p_i, 0.0);
        const double s = p_i + out.eigvals(i);
        k(i) = (s > 1e-12) ? std::min(std::max(gain_max, 0.0), p_i / s) : 0.0;
        chi2 += (s > 1e-12) ? (e_hat(i) * e_hat(i) / s) : 0.0;
    }
    out.gain = k;
    out.chi2 = chi2;
    if (k.allFinite() && std::isfinite(chi2)) {
        out.delta = out.eigvecs * (k.asDiagonal() * e_hat);
        if (!out.delta.allFinite()) out.delta.setZero();
        out.ok = true;
    }
    if (in_place) out.delta.setZero();
    return out;
}

/// 方向性更新后的协方差 (对角近似): p_j' = Σ_i V(j,i)²·(1-k_i)·p_i, 其中
/// p_i = Σ_m V(m,i)²·P_m 是**先验投影到该特征方向**的方差; 只更新平移块 (3..5),
/// 旋转块原样保留, 再对角化 (丢掉新产生的交叉项, 与 R1 的"对角 P"约定一致)。
inline Eigen::Matrix<double, 6, 1> directionalTransCovUpdate(const Eigen::Matrix<double, 6, 1>& P,
                                                            const Eigen::Vector3d& gain,
                                                            const Eigen::Matrix3d& eigvecs,
                                                            double cov_floor) {
    Eigen::Matrix<double, 6, 1> out = P;
    const double floor = std::max(0.0, cov_floor);
    double p_new[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i) {
        const double k = std::min(std::max(gain(i), 0.0), 1.0);
        // 先验对角阵投影到该特征方向: p_i = Σ_m V(m,i)²·P_m。
        // 旧实现这里误用了 P(3+i) (世界轴 i 的方差), 只有 V≈单位阵时才等价;
        // 斜走廊 + P 各向异性时会把后验协方差算偏 (2026-11-30 复核)。
        double p_i = 0.0;
        for (int m = 0; m < 3; ++m) {
            const double vm = eigvecs(m, i);
            p_i += vm * vm * std::max(P(3 + m), 0.0);
        }
        for (int j = 0; j < 3; ++j) {
            const double v = eigvecs(j, i);
            p_new[j] += v * v * (1.0 - k) * p_i;
        }
    }
    for (int j = 0; j < 3; ++j) {
        out(3 + j) = std::max(p_new[j], floor);
    }
    return out;
}

}  // namespace rosiwit_slam
