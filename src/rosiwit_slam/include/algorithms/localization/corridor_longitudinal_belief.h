// include/algorithms/localization/corridor_longitudinal_belief.h
//
// 长走廊纵向多假设贝叶斯滤波 (corridor.mode=multi_hypothesis).
//
// 原理背景:
//   长走廊沿廊方向的 3D 扫描匹配似然是多峰的: 相隔数米的重复结构都能得到相近 fitness,
//   局部 Hessian 良态不代表全局唯一。把 3D 匹配当成"位姿真值 + 门控/逃逸"在原理上无法
//   区分稳定错峰。这里把纵向位置显式建模成一维概率分布 (网格直方图滤波):
//     - 预测: 按运动先验 (odom/IMU 预测位移) 平移分布, 并做过程噪声扩散;
//     - 观测: 以 Student-t + 均匀底噪声 (outlier_prob) 的鲁棒似然更新,
//       单帧大残差不会把分布瞬间拽走, 只有持续一致证据才移动后验;
//     - 输出: 只有后验单峰且置信度足够时才允许注入 ESKF; 多峰/宽分布时保持运动先验。
//   多假设保留在同一个后验分布中, 不使用 confirm_frames/streak/Escape 这类硬状态机。
//
// 纯 std, 无 Eigen/PCL/ROS 依赖, 便于离线单测。
#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace rosiwit_slam {

enum class CorridorLongitudinalMode { Legacy, MultiHypothesis };

inline CorridorLongitudinalMode parseCorridorLongitudinalMode(const std::string& s) {
    if (s == "multi_hypothesis" || s == "mh") {
        return CorridorLongitudinalMode::MultiHypothesis;
    }
    return CorridorLongitudinalMode::Legacy;
}

inline const char* corridorLongitudinalModeName(CorridorLongitudinalMode m) {
    return m == CorridorLongitudinalMode::MultiHypothesis ? "multi_hypothesis" : "legacy";
}

/// 走廊纵向坐标 (平移不变的局部坐标): s = (p - origin)·axis.
///
/// 不能直接用世界坐标投影 p·axis: 走廊轴由弱 Hessian 方向估计, 相邻帧即使只抖动
/// 0.5°, 地图坐标偏置 (~55m) 也会让 s 跳 0.5m, 造成 prior jump/reset 和错误注入。
/// 用局部参考点 origin (激活时的位姿) 后, 相同轴抖动只影响相对位移 (米级),
/// 误差是 cm 级; 坐标表示与地图绝对原点无关, 轴更新也不会引起 s 的平移跳变。
inline double corridorLocalProjection(double px, double py,
                                      double origin_x, double origin_y,
                                      double ax, double ay) {
    return (px - origin_x) * ax + (py - origin_y) * ay;
}

/// belief 后验均值与当前预测位姿的纵向残差 (统一局部投影, M01).
inline double corridorBeliefInjectionOffset(double mean, double px, double py,
                                             double origin_x, double origin_y,
                                             double ax, double ay) {
    return mean - corridorLocalProjection(px, py, origin_x, origin_y, ax, ay);
}

struct CorridorLongitudinalBeliefConfig {
    double range_m = 6.0;              // 相对预测中心的纵向网格半幅 (m)
    double step_m = 0.1;               // 网格分辨率 (m)
    double init_sigma_m = 0.5;         // 激活/重置时先验 sigma (m)
    double motion_sigma_m = 0.06;      // 每帧过程噪声下限 (m)
    double motion_sigma_ratio = 0.05;  // 过程噪声 = sigma_m + ratio*|predicted ds|
    double min_meas_sigma_m = 0.15;    // 观测 sigma 下限 (m)
    double student_nu = 3.0;           // Student-t 自由度 (越小尾部越厚, 越抗离群)
    double outlier_prob = 0.03;        // 观测似然均匀底噪声 (0~1)
    double birth_prob = 0.03;          // 新假设出生概率 (观测可能来自先验未覆盖的新模式)
    double mode_radius_m = 0.4;        // 单峰置信窗口半宽 (m)
    double min_mode_mass = 0.70;       // 窗口内后验质量 >= 此值才算单峰可信
    // ---- 管线集成用参数 (算法类本身不直接消费, 由 LocalizationPipeline 读取) ----
    double max_step_m = 0.25;          // 单帧沿轴注入 ESKF 的步长上限 (m)
    double max_predict_step_m = 1.0;   // 单帧运动预测位移上限, 超过视为跳变/重锚 (m)
    double observable_trans_ratio = 0.15;  // 3D 认为纵向可观的 trans_ratio 线
    double discrim_trans_m = 0.8;      // 3D 纵向修正超过此值要求残差显著改善 (证据门)
    double discrim_residual_ratio = 0.8;   // 残差需 < 先验残差 * 此值
    double consistency_m = 0.8;        // 3D 纵向观测与后验一致性窗口 (m)
    int    release_frames = 10;        // 连续可观且一致的 3D 帧数 -> 退出 belief 保持
};

/// 大纵向修正的证据门: 两份残差都必须有效, 且候选残差显著优于先验.
inline bool corridorBeliefResidualEvidenceOk(double corr, double r_guess, double r_res,
                                              const CorridorLongitudinalBeliefConfig& cfg) {
    if (cfg.discrim_trans_m <= 0.0 || corr <= cfg.discrim_trans_m) return true;
    if (!std::isfinite(r_guess) || r_guess <= 1e-12) return false;
    if (!std::isfinite(r_res) || r_res < 0.0) return false;
    return r_res < r_guess * cfg.discrim_residual_ratio;
}

inline bool corridorBeliefAxisVarianceValid(double var_axis) {
    return std::isfinite(var_axis) && var_axis >= 0.0;
}

/// 纵向保护释放资格: 3D 帧必须被接受、收敛、与后验一致且后验单峰可信,
/// 监控器已回 Normal, 并连续满足 release_frames.
inline bool corridorBeliefReleaseReady(bool accepted, bool converged, bool consistent,
                                       bool confident, bool monitor_normal,
                                       int streak, int release_frames) {
    return accepted && converged && consistent && confident && monitor_normal &&
           streak >= std::max(1, release_frames);
}

class CorridorLongitudinalBelief {
public:
    void configure(const CorridorLongitudinalBeliefConfig& c) {
        m_cfg = c;
        m_cfg.step_m = std::max(0.01, m_cfg.step_m);
        m_cfg.range_m = std::max(m_cfg.step_m, m_cfg.range_m);
        m_cfg.init_sigma_m = std::max(0.02, m_cfg.init_sigma_m);
        m_cfg.min_meas_sigma_m = std::max(1e-4, m_cfg.min_meas_sigma_m);
        m_cfg.student_nu = std::max(0.5, m_cfg.student_nu);
        m_cfg.outlier_prob = std::max(0.0, std::min(0.95, m_cfg.outlier_prob));
        m_cfg.birth_prob = std::max(0.0, std::min(0.95, m_cfg.birth_prob));
        m_cfg.mode_radius_m = std::max(m_cfg.step_m, m_cfg.mode_radius_m);
        m_cfg.min_mode_mass = std::max(0.0, std::min(1.0, m_cfg.min_mode_mass));
        m_half = std::max(1, static_cast<int>(std::llround(m_cfg.range_m / m_cfg.step_m)));
        m_n = 2 * m_half + 1;
        if (m_active) {
            // 配置热更新后按当前中心重建网格 (保留轴与大致不确定性)
            const double s = m_center;
            const double ax = m_axis_x, ay = m_axis_y;
            activate(s, ax, ay);
        }
    }

    void reset() {
        m_active = false;
        m_w.clear();
        m_center = 0.0;
        m_axis_x = 1.0;
        m_axis_y = 0.0;
    }

    bool active() const { return m_active; }

    void activate(double s, double ax, double ay) {
        if (!std::isfinite(s) || !std::isfinite(ax) || !std::isfinite(ay)) return;
        const double n = std::hypot(ax, ay);
        if (!(n > 1e-6)) {
            ax = 1.0;
            ay = 0.0;
        } else {
            ax /= n;
            ay /= n;
        }
        ensureGrid();
        m_w.assign(static_cast<size_t>(m_n), 0.0);
        const double sigma = m_cfg.init_sigma_m;
        double sum = 0.0;
        for (int i = 0; i < m_n; ++i) {
            const double d = (i - m_half) * m_cfg.step_m;
            const double w = std::exp(-0.5 * (d / sigma) * (d / sigma));
            m_w[static_cast<size_t>(i)] = w;
            sum += w;
        }
        if (sum > 1e-12 && std::isfinite(sum)) normalize();
        m_center = s;
        m_axis_x = ax;
        m_axis_y = ay;
        m_active = true;
    }

    /// 更新/规范化走廊轴向; 与已有轴相反则翻符号 (方向本身无意义, 但坐标投影要有统一符号).
    /// 返回 false 表示轴向变化过大 (拐弯/换走廊), 上层应 reset 后重新激活.
    bool updateAxis(double ax, double ay, double min_cos = 0.98) {
        if (!std::isfinite(ax) || !std::isfinite(ay)) return false;
        const double n = std::hypot(ax, ay);
        if (!(n > 1e-6)) return false;
        ax /= n;
        ay /= n;
        if (!m_active) {
            m_axis_x = ax;
            m_axis_y = ay;
            return true;
        }
        double dot = ax * m_axis_x + ay * m_axis_y;
        if (dot < 0.0) {
            ax = -ax;
            ay = -ay;
            dot = -dot;
        }
        if (dot < min_cos) return false;
        m_axis_x = ax;
        m_axis_y = ay;
        return true;
    }

    double axisX() const { return m_axis_x; }
    double axisY() const { return m_axis_y; }

    /// 运动预测: 平移 predicted_ds, 并按过程噪声扩散分布.
    void predict(double predicted_ds, double extra_sigma = 0) {
        if (!m_active || !std::isfinite(predicted_ds)) return;
        ensureGrid();
        m_center += predicted_ds;
        const double sig = std::max(0.0, m_cfg.motion_sigma_m) + extra_sigma +
                           std::max(0.0, m_cfg.motion_sigma_ratio) * std::fabs(predicted_ds);
        if (!(sig > 1e-6)) return;
        const int hw = std::min(m_half, static_cast<int>(std::ceil(3.0 * sig / m_cfg.step_m)));
        std::vector<double> kernel(static_cast<size_t>(2 * hw + 1), 0.0);
        double ksum = 0.0;
        for (int k = -hw; k <= hw; ++k) {
            const double d = k * m_cfg.step_m;
            const double kv = std::exp(-0.5 * (d / sig) * (d / sig));
            kernel[static_cast<size_t>(k + hw)] = kv;
            ksum += kv;
        }
        if (!(ksum > 1e-12)) return;
        std::vector<double> next(static_cast<size_t>(m_n), 0.0);
        for (int i = 0; i < m_n; ++i) {
            const double wi = m_w[static_cast<size_t>(i)];
            if (wi <= 0.0) continue;
            for (int k = -hw; k <= hw; ++k) {
                int j = i + k;
                if (j < 0) j = 0;
                if (j >= m_n) j = m_n - 1;
                next[static_cast<size_t>(j)] +=
                    wi * kernel[static_cast<size_t>(k + hw)] / ksum;
            }
        }
        double sum = 0.0;
        for (double v : next) sum += v;
        if (sum > 1e-12 && std::isfinite(sum)) {
            for (double& v : next) v /= sum;
            m_w.swap(next);
        }
    }

    // A mixture of signed displacements. Translate in continuous grid
    // coordinates, splat into adjacent bins, then diffuse only once.
    void predictSlip(double ds, double ground_ds, bool ground_valid, double risk) {
        if (!m_active) return;
        const double max_step = m_cfg.max_predict_step_m > 0 ? m_cfg.max_predict_step_m : 1.;
        const bool jump = !std::isfinite(ds) || std::abs(ds) > max_step;
        if (jump) ds = 0;
        ground_valid = ground_valid && std::isfinite(ground_ds) && std::abs(ground_ds) <= max_step;
        const double g = ground_valid ? .60 : 0;
        const double shift = (1-g)*.65*ds + (ground_valid ? g*ground_ds : 0);
        std::vector<double> next(m_w.size(), 0.);
        auto branch = [&](double d, double mass) {
            for (int i=0; i<m_n; ++i) {
                const double j = i + (d-shift)/m_cfg.step_m;
                if (j < 0 || j > m_n-1) continue;
                const int k = static_cast<int>(j);
                next[k] += mass*m_w[i]*(1-(j-k));
                if (k+1<m_n) next[k+1] += mass*m_w[i]*(j-k);
            }
        };
        branch(ds, .50*(1-g));
        branch(.5*ds, .30*(1-g));
        branch(0, .20*(1-g));
        if (ground_valid) branch(ground_ds, g);
        m_w.swap(next);
        normalize();
        predict(shift, jump ? .5 : .02 + .08*std::min(1.,std::max(0.,risk)));
    }

    double modePosition() const {
        if (!m_active || m_w.empty()) return mean();
        const int k = static_cast<int>(std::max_element(m_w.begin(),m_w.end())-m_w.begin());
        return m_center + (k-m_half)*m_cfg.step_m;
    }

    /// 鲁棒观测更新: Student-t 似然 + 均匀底噪声.
    /// 单帧大残差在窄先验下几乎不会移动后验; 连续一致观测才会让分布迁移.
    void updateGaussian(double s_obs, double sigma) {
        if (!m_active || !std::isfinite(s_obs) || !std::isfinite(sigma)) return;
        ensureGrid();
        const double sig = std::max(sigma, m_cfg.min_meas_sigma_m);
        const double nu = m_cfg.student_nu;
        const double eps = m_cfg.outlier_prob;
        const double p_exp = -0.5 * (nu + 1.0);
        double sum = 0.0;
        std::vector<double> valid(static_cast<size_t>(m_n), 0.0);
        for (int i = 0; i < m_n; ++i) {
            const double s_i = m_center + (i - m_half) * m_cfg.step_m;
            const double z = (s_i - s_obs) / sig;
            double t = 0.0;
            if (std::fabs(z) < 1e8) {
                t = std::pow(1.0 + z * z / nu, p_exp);
            }
            const double lik = eps + (1.0 - eps) * t;
            const double wi = m_w[static_cast<size_t>(i)] * lik;
            valid[static_cast<size_t>(i)] = wi;
            sum += wi;
        }
        if (!(sum > 1e-12) || !std::isfinite(sum)) return;
        for (double& v : valid) v /= sum;

        // 新假设出生 (多假设的核心): 观测可能来自当前先验未覆盖的另一个走廊模式.
        // 单帧只注入 birth_prob 的小峰, 不会把主峰瞬间拉走; 连续同向观测会通过
        // 似然不断抬高新峰权重, 交替矛盾观测则保留多个峰 -> confident() 保持 false.
        const double bp = m_cfg.birth_prob;
        if (bp > 0.0) {
            const double birth_sigma = std::max(sig, 0.25);
            double bsum = 0.0;
            std::vector<double> birth(static_cast<size_t>(m_n), 0.0);
            for (int i = 0; i < m_n; ++i) {
                const double s_i = m_center + (i - m_half) * m_cfg.step_m;
                const double d = (s_i - s_obs) / birth_sigma;
                const double bv = std::exp(-0.5 * d * d);
                birth[static_cast<size_t>(i)] = bv;
                bsum += bv;
            }
            if (bsum > 1e-12 && std::isfinite(bsum)) {
                for (int i = 0; i < m_n; ++i) {
                    const double old_part = (1.0 - bp) * valid[static_cast<size_t>(i)];
                    const double new_part = bp * birth[static_cast<size_t>(i)] / bsum;
                    m_w[static_cast<size_t>(i)] = old_part + new_part;
                }
                normalize();
                return;
            }
        }
        m_w.swap(valid);
    }

    double mean() const {
        if (!m_active || m_w.size() != static_cast<size_t>(m_n)) return 0.0;
        double sum = 0.0;
        for (int i = 0; i < m_n; ++i) {
            const double s_i = m_center + (i - m_half) * m_cfg.step_m;
            sum += m_w[static_cast<size_t>(i)] * s_i;
        }
        return sum;
    }

    double sigma() const {
        if (!m_active || m_w.size() != static_cast<size_t>(m_n)) return 0.0;
        const double mu = mean();
        double var = 0.0;
        for (int i = 0; i < m_n; ++i) {
            const double s_i = m_center + (i - m_half) * m_cfg.step_m;
            const double d = s_i - mu;
            var += m_w[static_cast<size_t>(i)] * d * d;
        }
        return std::sqrt(std::max(0.0, var));
    }

    double peakMass() const {
        if (!m_active || m_w.size() != static_cast<size_t>(m_n)) return 0.0;
        int imax = 0;
        for (int i = 1; i < m_n; ++i) {
            if (m_w[static_cast<size_t>(i)] > m_w[static_cast<size_t>(imax)]) imax = i;
        }
        const double s_peak = m_center + (imax - m_half) * m_cfg.step_m;
        double mass = 0.0;
        for (int i = 0; i < m_n; ++i) {
            const double s_i = m_center + (i - m_half) * m_cfg.step_m;
            if (std::fabs(s_i - s_peak) <= m_cfg.mode_radius_m + 1e-9) {
                mass += m_w[static_cast<size_t>(i)];
            }
        }
        return mass;
    }

    bool confident() const { return m_active && peakMass() >= m_cfg.min_mode_mass; }

private:
    void ensureGrid() {
        if (m_half < 1) {
            m_half = std::max(1, static_cast<int>(std::llround(m_cfg.range_m / m_cfg.step_m)));
            m_n = 2 * m_half + 1;
        }
        if (static_cast<int>(m_w.size()) != m_n) {
            m_w.assign(static_cast<size_t>(m_n), 0.0);
        }
    }

    void normalize() {
        double sum = 0.0;
        for (double v : m_w) sum += v;
        if (!(sum > 1e-12) || !std::isfinite(sum)) return;
        for (double& v : m_w) v /= sum;
    }

    CorridorLongitudinalBeliefConfig m_cfg;
    bool   m_active = false;
    int    m_half = 1;
    int    m_n = 3;
    double m_center = 0.0;
    double m_axis_x = 1.0;
    double m_axis_y = 0.0;
    std::vector<double> m_w;
};

}  // namespace rosiwit_slam
