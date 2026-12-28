#include "rosiwit_navigation/nav_core/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

constexpr double kEps = 1e-9;
// dt 下限用的速度: 防止停车点 dt -> 无穷.
constexpr double kMinSpeedForDt = 0.02;
// 曲率近似为 0 的阈值 (1/m).
constexpr double kKappaEps = 1e-6;

double normAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

bool isFinite(double x)
{
  return std::isfinite(x);
}

double sanitizeNonNegative(double x)
{
  return (std::isfinite(x) && x > 0.0) ? x : 0.0;
}

/// 在给定速度上限序列上生成一条 jerk 受限的加速曲线 (单向).
/// 只负责"从起点尽量加速", 不负责制动; 制动由反向调用本函数完成.
///   a_pos / a_neg : 本方向上的加速/减速上限 (均取正数)
std::vector<double> planJerkLimited(
  const std::vector<double> & s, const std::vector<double> & vcap,
  double a_pos, double a_neg, double jerk, double v_start)
{
  const size_t n = s.size();
  std::vector<double> v(n, 0.0);
  v[0] = v_start;

  double a = 0.0;
  for (size_t i = 1; i < n; ++i) {
    const double ds = s[i] - s[i - 1];
    if (ds <= kEps) {
      v[i] = v[i - 1];
      continue;
    }

    // 用"按最大加速度走完 ds"的末速估计本段时间, 避免低速时 dt 被
    // ds / 0.02 放大成 1 s 而允许一步跳变.
    const double v0 = v[i - 1];
    const double v_acc = std::sqrt(std::max(0.0, v0 * v0 + 2.0 * a_pos * ds));
    const double dt = ds / std::max(0.5 * (v0 + v_acc), kMinSpeedForDt);

    const double head = vcap[i] - v0;
    double ai;
    if (head < 0.0) {
      // 已超过上限: 以 jerk 爬坡减速, 接近上限时把减速度收回来.
      ai = (jerk > 0.0) ? std::max(-a_neg, a - jerk * dt) : -a_neg;
      if (jerk > 0.0) {
        ai = std::max(ai, -std::sqrt(2.0 * jerk * (-head)));
      }
      ai = std::min(ai, 0.0);
    } else {
      // 正常加速: 加速度以 jerk 爬坡, 并预留 "ramp-down 到 0" 的余量.
      ai = (jerk > 0.0) ? std::min(a_pos, a + jerk * dt) : a_pos;
      if (ai > 0.0) {
        if (jerk > 0.0) {
          ai = std::min(ai, std::sqrt(2.0 * jerk * head));
        }
        ai = std::min(ai, head / dt);
      }
    }

    double vi = v0 + ai * dt;
    if (vi < 0.0) {
      vi = 0.0;
      ai = (v0 > 0.0) ? -v0 / dt : 0.0;
    }
    v[i] = vi;
    a = ai;
  }
  return v;
}

}  // namespace

SpeedProfileResult computeSpeedProfile(const Path & path, const SpeedProfileLimits & limits)
{
  SpeedProfileResult result;
  const size_t n = path.points.size();

  // ---- 0) 输入退化检查: 点数 / NaN ----
  if (n < 2) {
    result.error = "speed profile: path has fewer than 2 points";
    return result;
  }
  for (size_t i = 0; i < n; ++i) {
    const auto & pt = path.points[i];
    if (!isFinite(pt.pose.x) || !isFinite(pt.pose.y) || !isFinite(pt.pose.theta) ||
      !isFinite(pt.velocity_x) || !isFinite(pt.velocity_theta))
    {
      result.error = "speed profile: non-finite input in path";
      return result;
    }
  }

  // 参数兜底: 负值/非有限值按 0 处理, 不抛异常.
  const double max_v = sanitizeNonNegative(limits.max_v);
  const double max_accel = sanitizeNonNegative(limits.max_accel);
  const double max_decel = sanitizeNonNegative(limits.max_decel);
  const double max_jerk = sanitizeNonNegative(limits.max_jerk);
  const double max_lat_accel = sanitizeNonNegative(limits.max_lat_accel);
  const double max_w = sanitizeNonNegative(limits.max_w);
  const double window_m = sanitizeNonNegative(limits.curvature_window_m);

  // ---- 1) 累计弧长 ----
  std::vector<double> s(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    const double dx = path.points[i].pose.x - path.points[i - 1].pose.x;
    const double dy = path.points[i].pose.y - path.points[i - 1].pose.y;
    const double ds = std::hypot(dx, dy);
    if (!isFinite(ds)) {
      result.error = "speed profile: non-finite segment length";
      return result;
    }
    s[i] = s[i - 1] + ds;
  }
  if (s.back() < 1e-6) {
    result.error = "speed profile: degenerate zero-length path (duplicate points)";
    return result;
  }

  // ---- 2) 切线角 (几何差分, 不依赖 pose.theta) ----
  std::vector<double> theta(n, 0.0);
  for (size_t i = 0; i < n; ++i) {
    double dx = 0.0;
    double dy = 0.0;
    if (i == 0) {
      dx = path.points[1].pose.x - path.points[0].pose.x;
      dy = path.points[1].pose.y - path.points[0].pose.y;
    } else if (i + 1 == n) {
      dx = path.points[n - 1].pose.x - path.points[n - 2].pose.x;
      dy = path.points[n - 1].pose.y - path.points[n - 2].pose.y;
    } else {
      dx = path.points[i + 1].pose.x - path.points[i - 1].pose.x;
      dy = path.points[i + 1].pose.y - path.points[i - 1].pose.y;
    }
    if (std::hypot(dx, dy) < 1e-9) {
      // 重复点导致切线退化: 借用相邻点的方向.
      theta[i] = (i > 0) ? theta[i - 1] : path.points[i].pose.theta;
    } else {
      theta[i] = std::atan2(dy, dx);
    }
  }

  // ---- 3) 窗口曲率 + 对称低通 ----
  std::vector<double> kappa(n, 0.0);
  const double half_window = std::max(0.01, 0.5 * window_m);
  for (size_t i = 0; i < n; ++i) {
    size_t a = i;
    size_t c = i;
    double acc = 0.0;
    while (a > 0 && acc < half_window) {
      acc += s[a] - s[a - 1];
      --a;
    }
    acc = 0.0;
    while (c + 1 < n && acc < half_window) {
      acc += s[c + 1] - s[c];
      ++c;
    }
    // 至少 3 点, 模拟"3 点曲率"的下限.
    while ((c - a) < 2 && (a > 0 || c + 1 < n)) {
      if (c + 1 < n) {
        ++c;
      } else if (a > 0) {
        --a;
      } else {
        break;
      }
    }
    const double arc = s[c] - s[a];
    if (arc > 1e-6) {
      kappa[i] = normAngle(theta[c] - theta[a]) / arc;
    } else {
      kappa[i] = 0.0;
    }
  }
  {
    std::vector<double> filtered(n, 0.0);
    filtered[0] = kappa[0];
    filtered[n - 1] = kappa[n - 1];
    for (size_t i = 1; i + 1 < n; ++i) {
      filtered[i] = 0.25 * kappa[i - 1] + 0.5 * kappa[i] + 0.25 * kappa[i + 1];
    }
    kappa.swap(filtered);
    // 端点曲率复制相邻点.
    if (n >= 2) {
      kappa[0] = kappa[1];
      kappa[n - 1] = kappa[n - 2];
    }
  }

  // ---- 4) 方向符号 + 曲率限速 ----
  std::vector<double> sign(n, 1.0);
  for (size_t i = 0; i < n; ++i) {
    sign[i] = (path.points[i].velocity_x < -1e-6) ? -1.0 : 1.0;
  }

  std::vector<double> vmax(n, max_v);
  for (size_t i = 0; i < n; ++i) {
    const double ak = std::fabs(kappa[i]);
    double vi = max_v;
    if (ak > kKappaEps) {
      if (max_lat_accel > 0.0) {
        vi = std::min(vi, std::sqrt(max_lat_accel / ak));
      }
      if (max_w > 0.0) {
        vi = std::min(vi, max_w / ak);
      } else {
        vi = 0.0;  // 不允许转向 -> 弯道必须停车
      }
    }
    vmax[i] = std::max(0.0, vi);
  }

  // 前进/倒车切换处 (cusp) 速度归零. 直接写进速度上限,
  // 让两遍 S 曲线规划提前把速度降到 0, 而不是事后硬置零.
  auto applyCusps = [&](std::vector<double> & v) {
    for (size_t i = 1; i < n; ++i) {
      if (sign[i] != sign[i - 1]) {
        v[i] = 0.0;
      }
    }
  };
  applyCusps(vmax);

  // ---- 5) jerk 限制: 前向加速 S 曲线 + 反向制动 S 曲线, 取逐点较小值 ----
  // 前向: 从起点 0 出发, 尽量加速 (受 vmax/加速/jerk 约束).
  // 反向: 把路径反过来, 从终点(即原终点, v=0) "加速", 等价于原方向上的
  //       带 jerk 的制动曲线. 两条曲线都 <= vmax, 取 min 后即同时满足
  //       "加得起来" 和 "刹得住", 且交叉点处加速度接近 0, 不会引入 jerk 尖峰.
  // 规划用 jerk 留 50% 余量: 空间离散 (ds≈2cm) 下, 理论 jerk 与
  // 由 (v,t) 差分得到的 jerk 有 ~2x 的离散误差, 取一半可确保后者不越界.
  const double jerk_plan = 0.5 * max_jerk;
  const double start = path.points.front().velocity_x > 0.0
      ? std::min(vmax.front(), sanitizeNonNegative(limits.start_speed)) : 0.0;
  const std::vector<double> v_fwd =
    planJerkLimited(s, vmax, max_accel, max_decel, jerk_plan, start);

  std::vector<double> s_rev(n, 0.0);
  std::vector<double> vcap_rev(n, 0.0);
  for (size_t i = 0; i < n; ++i) {
    s_rev[i] = s[n - 1] - s[n - 1 - i];
    vcap_rev[i] = vmax[n - 1 - i];
  }
  const std::vector<double> v_back_rev =
    planJerkLimited(s_rev, vcap_rev, max_decel, max_accel, jerk_plan, 0.0);

  std::vector<double> v(n, 0.0);  // 幅值 (>=0), 最后再乘符号
  for (size_t i = 0; i < n; ++i) {
    v[i] = std::max(0.0, std::min(v_fwd[i], v_back_rev[n - 1 - i]));
    v[i] = std::min(v[i], vmax[i]);
  }
  applyCusps(v);
  // v[0] 已取起速、曲率和终端制动包络的最小值。迭代只调整内部点。
  v[n - 1] = 0.0;

  // ---- 5b) 时域 jerk 投影 ----
  // 空间离散 + 曲率估计跳变会让上面的两条 S 曲线在个别点出现 v 阶跃
  // (实测 5L seg0 的 0.4m U 形处 a 可到 10+ m/s^2)。这里按当前时间轴做
  // 前向/后向加速度夹紧，反复投影，保证由 (v,t) 差分出来的 jerk 不越界。
  if (max_jerk > 0.0 && n >= 3) {
    std::vector<double> dsarr(n, 0.0);
    std::vector<double> med;
    for (size_t i = 1; i < n; ++i) {
      dsarr[i] = s[i] - s[i - 1];
      if (dsarr[i] > 1e-6) med.push_back(dsarr[i]);
    }
    double med_ds = 0.05;
    if (!med.empty()) {
      std::sort(med.begin(), med.end());
      med_ds = med[med.size() / 2];
    }
    // 路径里的跳点 (5L 的换行/旋转标记) 不参与 jerk 投影, 否则大 dt 会把
    // 前后整段速度越拉越低.
    const double jump_thr = std::max(0.05, 3.0 * med_ds);
    for (int pass = 0; pass < 5; ++pass) {
      std::vector<double> tv(n, 0.0);
      for (size_t i = 1; i < n; ++i) {
        const double ds = s[i] - s[i - 1];
        const double vsum = v[i] + v[i - 1];
        const double dt = (ds > kEps && vsum > 1e-6) ? 2.0 * ds / vsum : 0.0;
        tv[i] = tv[i - 1] + dt;
      }
      double a_prev = 0.0;
      for (size_t i = 1; i + 1 < n; ++i) {
        if (dsarr[i] > jump_thr || dsarr[i] < 1e-5) { a_prev = 0.0; continue; }
        const double dt = std::max(1e-4, tv[i] - tv[i - 1]);
        double a = (v[i] - v[i - 1]) / dt;
        a = std::max(-max_decel, std::min(max_accel, a));
        a = std::max(a_prev - max_jerk * dt, std::min(a_prev + max_jerk * dt, a));
        v[i] = std::max(0.0, v[i - 1] + a * dt);
        v[i] = std::min(v[i], vmax[i]);
        a_prev = a;
      }
      double a_next = -max_decel;
      for (size_t i = n - 2; i > 0; --i) {
        if (dsarr[i + 1] > jump_thr || dsarr[i + 1] < 1e-5) { a_next = 0.0; continue; }
        const double dt = std::max(1e-4, tv[i + 1] - tv[i]);
        double a = (v[i + 1] - v[i]) / dt;
        a = std::max(-max_decel, std::min(max_accel, a));
        a = std::max(a_next - max_jerk * dt, std::min(a_next + max_jerk * dt, a));
        v[i] = std::max(0.0, v[i + 1] - a * dt);
        v[i] = std::min(v[i], vmax[i]);
        a_next = a;
      }
    }
    applyCusps(v);
    v[n - 1] = 0.0;
  }

  // ---- 6) 输出: 符号、时间、加速度、前馈角速度 ----
  result.points.resize(n);
  double t = 0.0;
  double prev_v = 0.0;
  for (size_t i = 0; i < n; ++i) {
    auto & out = result.points[i];
    const double ds = (i > 0) ? (s[i] - s[i - 1]) : 0.0;
    // 时间轴用梯形积分: dt = 2 ds / (v_{i-1}+v_i).
    // 两端都为 0 的段 (路径跳变/整段限速为 0) 不推进时间, 避免 1/0.
    const double v_sum = (i > 0) ? (v[i] + v[i - 1]) : 0.0;
    const double dt = (ds > kEps && v_sum > 1e-6)
      ? 2.0 * ds / v_sum
      : 0.0;
    if (i > 0) {
      t += dt;
    }

    const double signed_v = sign[i] * v[i];
    double acc = 0.0;
    if (i > 0 && dt > kEps) {
      acc = (signed_v - prev_v) / dt;
      if (!isFinite(acc)) acc = 0.0;
    }

    out.s = s[i];
    out.v = signed_v;
    out.a = acc;
    out.t = t;
    out.kappa = kappa[i];
    double w = signed_v * kappa[i];
    w = std::max(-max_w, std::min(max_w, w));
    if (!isFinite(w)) w = 0.0;
    out.w = w;

    prev_v = signed_v;
  }

  result.duration = result.points.back().t;
  result.valid = isFinite(result.duration) && result.duration > 0.0;
  if (!result.valid) {
    result.error = "speed profile: failed to produce a finite duration";
  }
  return result;
}

}  // namespace core
}  // namespace rosiwit_navigation
