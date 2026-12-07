#include "rosiwit_navigation/nav_core/motion_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

constexpr double kDtEpsilon = 1e-6;    // dt 小于它就跳过差分
constexpr double kStopV = 0.02;        // 停车判定阈值 (m/s)
constexpr int kStopHoldSamples = 3;    // 连续静止拍数
constexpr double kReverseV = 0.01;     // 反向判定死区 (m/s)
constexpr std::size_t kWindowRadius = 20;  // 路径滑动窗口 ±20 点

/// 百分位 (0~1); 输入可为空。
double percentile(std::vector<double> values, double p)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double scaled = p * static_cast<double>(values.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(scaled));
  const std::size_t hi = static_cast<std::size_t>(std::ceil(scaled));
  const double frac = scaled - static_cast<double>(lo);
  return values[lo] * (1.0 - frac) + values[hi] * frac;
}

}  // namespace

void MotionMetrics::setPath(const Path & path)
{
  path_ = path;
  window_initialized_ = false;
  window_center_ = 0;
  // 路径可能在已有样本之后才设置, 这里按新路径重算历史误差。
  recomputeTrackErrors();
}

void MotionMetrics::reset()
{
  samples_.clear();
  jerk_.clear();
  lat_accel_.clear();
  track_err_.clear();
  track_valid_.clear();
  window_initialized_ = false;
  window_center_ = 0;
}

double MotionMetrics::nearestPathDistance(const Pose2D & pose, bool & valid)
{
  valid = false;
  if (path_.points.size() < 2) {
    return 0.0;
  }

  const std::size_t n = path_.points.size();
  std::size_t begin = 0;
  std::size_t end = n - 1;
  if (window_initialized_) {
    begin = (window_center_ > kWindowRadius) ? window_center_ - kWindowRadius : 0;
    end = std::min(n - 1, window_center_ + kWindowRadius);
  }

  double best = std::numeric_limits<double>::max();
  std::size_t best_idx = window_initialized_ ? window_center_ : 0;
  for (std::size_t i = begin; i <= end; ++i) {
    const double d = pose.distanceTo(path_.points[i].pose);
    if (d < best) {
      best = d;
      best_idx = i;
    }
  }

  window_initialized_ = true;
  window_center_ = best_idx;
  valid = true;
  return best;
}

void MotionMetrics::computeDerived(size_t index)
{
  const MotionSample & s = samples_[index];

  // 横向加速度 a_lat = v * w (差速/阿克曼近似)。
  lat_accel_[index] = s.cmd.linear_x * s.cmd.angular_z;

  // jerk: a_i = (v_i - v_{i-1})/dt, jerk_i = (a_i - a_{i-1})/dt_mid。
  double jerk = 0.0;
  if (index >= 2) {
    const double dt_prev = samples_[index - 1].t - samples_[index - 2].t;
    const double dt_cur = s.t - samples_[index - 1].t;
    if (dt_prev > kDtEpsilon && dt_cur > kDtEpsilon) {
      const double a_prev =
        (samples_[index - 1].cmd.linear_x - samples_[index - 2].cmd.linear_x) / dt_prev;
      const double a_cur =
        (s.cmd.linear_x - samples_[index - 1].cmd.linear_x) / dt_cur;
      const double dt_mid = 0.5 * (dt_prev + dt_cur);
      jerk = (a_cur - a_prev) / dt_mid;
    }
  }
  jerk_[index] = jerk;

  bool valid = false;
  const double err = nearestPathDistance(s.pose, valid);
  track_valid_[index] = valid;
  track_err_[index] = valid ? err : 0.0;
}

void MotionMetrics::recomputeTrackErrors()
{
  window_initialized_ = false;
  window_center_ = 0;
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    bool valid = false;
    const double err = nearestPathDistance(samples_[i].pose, valid);
    track_valid_[i] = valid;
    track_err_[i] = valid ? err : 0.0;
  }
}

void MotionMetrics::add(const MotionSample & sample)
{
  samples_.push_back(sample);
  jerk_.push_back(0.0);
  lat_accel_.push_back(0.0);
  track_err_.push_back(0.0);
  track_valid_.push_back(false);
  computeDerived(samples_.size() - 1);
}

MotionMetricsSummary MotionMetrics::summary() const
{
  MotionMetricsSummary out;
  out.samples = static_cast<int>(samples_.size());
  if (samples_.empty()) {
    return out;
  }

  const MotionSample & first = samples_.front();
  const MotionSample & last = samples_.back();
  out.duration = last.t - first.t;

  // ---- 距离 / 速度 ----
  double sum_v = 0.0;
  double sum_abs_w = 0.0;
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    const MotionSample & s = samples_[i];
    if (i > 0) {
      out.distance += s.pose.distanceTo(samples_[i - 1].pose);
    }
    sum_v += s.cmd.linear_x;
    out.max_v = std::max(out.max_v, std::fabs(s.cmd.linear_x));
    sum_abs_w += std::fabs(s.cmd.angular_z);
    out.max_abs_w = std::max(out.max_abs_w, std::fabs(s.cmd.angular_z));
  }
  const double n = static_cast<double>(samples_.size());
  out.mean_v = sum_v / n;
  out.mean_abs_w = sum_abs_w / n;

  // ---- 横向加速度 / jerk ----
  double lat_sq = 0.0;
  double jerk_sq = 0.0;
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    const double lat = lat_accel_[i];
    lat_sq += lat * lat;
    out.lat_accel_max = std::max(out.lat_accel_max, std::fabs(lat));

    const double j = jerk_[i];
    jerk_sq += j * j;
    out.jerk_max = std::max(out.jerk_max, std::fabs(j));
  }
  out.lat_accel_rms = std::sqrt(lat_sq / n);
  out.jerk_rms = std::sqrt(jerk_sq / n);

  // ---- 路径跟踪误差 ----
  // 样本 < 2 时相关字段保持 0 (不足一次完整比对)。
  std::vector<double> errs;
  if (samples_.size() >= 2) {
    errs.reserve(samples_.size());
    for (std::size_t i = 0; i < samples_.size(); ++i) {
      if (!track_valid_[i]) {
        continue;
      }
      errs.push_back(track_err_[i]);
      out.track_err_max = std::max(out.track_err_max, track_err_[i]);
    }
  }
  if (!errs.empty()) {
    double sum = 0.0;
    for (double e : errs) {
      sum += e;
    }
    out.track_err_mean = sum / static_cast<double>(errs.size());
    out.track_err_p95 = percentile(errs, 0.95);
  }

  // ---- 参考速度误差 ----
  double err_sq = 0.0;
  int ref_count = 0;
  for (const auto & s : samples_) {
    if (!s.has_ref) {
      continue;
    }
    const double e = s.cmd.linear_x - s.ref_v;
    err_sq += e * e;
    ++ref_count;
  }
  if (ref_count > 0) {
    out.v_err_rms = std::sqrt(err_sq / static_cast<double>(ref_count));
  }

  // ---- 停车 / 反向 ----
  // 停车: 必须有运动历史, 静止连续满 3 拍计一次; 每段静止只计一次。
  int still_run = 0;
  bool has_moved = false;
  bool stop_counted = false;
  int last_sign = 0;  // +1 / -1 / 0 (0 = 未定)
  for (const auto & s : samples_) {
    const double v = s.cmd.linear_x;
    const double abs_v = std::fabs(v);

    if (abs_v < kStopV) {
      ++still_run;
      if (still_run >= kStopHoldSamples && has_moved && !stop_counted) {
        ++out.stops;
        stop_counted = true;
        has_moved = false;
      }
    } else {
      still_run = 0;
      has_moved = true;
      stop_counted = false;
    }

    if (abs_v >= kReverseV) {
      const int sign = (v > 0.0) ? 1 : -1;
      if (last_sign != 0 && sign != last_sign) {
        ++out.reversals;
      }
      last_sign = sign;
    }
  }

  return out;
}

std::string MotionMetrics::toJson() const
{
  const MotionMetricsSummary s = summary();
  std::ostringstream os;
  os << std::fixed << std::setprecision(9);
  os << '{';
  os << "\"duration\":" << s.duration << ',';
  os << "\"distance\":" << s.distance << ',';
  os << "\"mean_v\":" << s.mean_v << ',';
  os << "\"max_v\":" << s.max_v << ',';
  os << "\"mean_abs_w\":" << s.mean_abs_w << ',';
  os << "\"max_abs_w\":" << s.max_abs_w << ',';
  os << "\"lat_accel_rms\":" << s.lat_accel_rms << ',';
  os << "\"lat_accel_max\":" << s.lat_accel_max << ',';
  os << "\"jerk_rms\":" << s.jerk_rms << ',';
  os << "\"jerk_max\":" << s.jerk_max << ',';
  os << "\"track_err_mean\":" << s.track_err_mean << ',';
  os << "\"track_err_p95\":" << s.track_err_p95 << ',';
  os << "\"track_err_max\":" << s.track_err_max << ',';
  os << "\"v_err_rms\":" << s.v_err_rms << ',';
  os << "\"stops\":" << s.stops << ',';
  os << "\"reversals\":" << s.reversals << ',';
  os << "\"samples\":" << s.samples << ',';
  os << "\"sample_data\":[";
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    const MotionSample & m = samples_[i];
    if (i > 0) {
      os << ',';
    }
    os << '{';
    os << "\"t\":" << m.t << ',';
    os << "\"x\":" << m.pose.x << ',';
    os << "\"y\":" << m.pose.y << ',';
    os << "\"theta\":" << m.pose.theta << ',';
    os << "\"v\":" << m.cmd.linear_x << ',';
    os << "\"w\":" << m.cmd.angular_z << ',';
    os << "\"ref_v\":" << m.ref_v << ',';
    os << "\"ref_w\":" << m.ref_w << ',';
    os << "\"has_ref\":" << (m.has_ref ? "true" : "false") << ',';
    os << "\"jerk\":" << jerk_[i] << ',';
    os << "\"lat_accel\":" << lat_accel_[i] << ',';
    os << "\"track_err\":" << track_err_[i];
    os << '}';
  }
  os << ']';
  os << '}';
  return os.str();
}

std::string MotionMetrics::toJsonSummary() const
{
  const MotionMetricsSummary s = summary();
  std::ostringstream os;
  os << std::fixed << std::setprecision(9);
  os << '{';
  os << "\"duration\":" << s.duration << ',';
  os << "\"distance\":" << s.distance << ',';
  os << "\"mean_v\":" << s.mean_v << ',';
  os << "\"max_v\":" << s.max_v << ',';
  os << "\"mean_abs_w\":" << s.mean_abs_w << ',';
  os << "\"max_abs_w\":" << s.max_abs_w << ',';
  os << "\"lat_accel_rms\":" << s.lat_accel_rms << ',';
  os << "\"lat_accel_max\":" << s.lat_accel_max << ',';
  os << "\"jerk_rms\":" << s.jerk_rms << ',';
  os << "\"jerk_max\":" << s.jerk_max << ',';
  os << "\"track_err_mean\":" << s.track_err_mean << ',';
  os << "\"track_err_p95\":" << s.track_err_p95 << ',';
  os << "\"track_err_max\":" << s.track_err_max << ',';
  os << "\"v_err_rms\":" << s.v_err_rms << ',';
  os << "\"stops\":" << s.stops << ',';
  os << "\"reversals\":" << s.reversals << ',';
  os << "\"samples\":" << s.samples;
  os << '}';
  return os.str();
}

bool MotionMetrics::writeCsv(const std::string & path) const
{
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }
  out << "t,x,y,theta,v,w,ref_v,ref_w,jerk,lat_accel,track_err\n";
  out << std::fixed << std::setprecision(6);
  for (std::size_t i = 0; i < samples_.size(); ++i) {
    const MotionSample & m = samples_[i];
    out << m.t << ',' << m.pose.x << ',' << m.pose.y << ',' << m.pose.theta << ','
        << m.cmd.linear_x << ',' << m.cmd.angular_z << ','
        << m.ref_v << ',' << m.ref_w << ','
        << jerk_[i] << ',' << lat_accel_[i] << ',' << track_err_[i] << '\n';
  }
  out.flush();
  return out.good();
}

}  // namespace core
}  // namespace rosiwit_navigation
