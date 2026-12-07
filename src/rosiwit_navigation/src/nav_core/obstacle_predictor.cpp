#include "rosiwit_navigation/nav_core/obstacle_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

constexpr double kEps = 1e-9;

double normAngle(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}

struct PlanarState
{
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double yaw = 0.0;
};

/// 恒速 / 圆弧 两种模型在 t 时刻的状态。
PlanarState propagate(
  const ObstacleMotion & m, double t, bool arc, double vx, double vy, double yaw, double omega)
{
  PlanarState s;
  if (arc) {
    // 用沿朝向的带符号速度做圆弧积分:
    //   x = x0 + (v/ω)·(sin(yaw+ωt) - sin(yaw))
    //   y = y0 + (v/ω)·(cos(yaw)   - cos(yaw+ωt))
    const double v_signed = vx * std::cos(yaw) + vy * std::sin(yaw);
    const double r = v_signed / omega;
    const double th = yaw + omega * t;
    s.x = m.x + r * (std::sin(th) - std::sin(yaw));
    s.y = m.y + r * (std::cos(yaw) - std::cos(th));
    s.vx = v_signed * std::cos(th);
    s.vy = v_signed * std::sin(th);
    s.yaw = normAngle(th);
  } else {
    s.x = m.x + vx * t;
    s.y = m.y + vy * t;
    s.vx = vx;
    s.vy = vy;
    s.yaw = yaw;
  }
  return s;
}

}  // namespace

const PredictedPoint * PredictedTrack::at(double t) const
{
  if (points.empty()) { return nullptr; }
  const PredictedPoint * best = &points.front();
  double best_d = std::fabs(best->t - t);
  for (const auto & p : points) {
    const double d = std::fabs(p.t - t);
    if (d < best_d) {
      best_d = d;
      best = &p;
    }
  }
  return best;
}

const PredictedPoint * PredictedTrack::back() const
{
  return points.empty() ? nullptr : &points.back();
}

const PredictedTrack * PredictionFrame::find(int id) const
{
  for (const auto & t : tracks) {
    if (t.id == id) { return &t; }
  }
  return nullptr;
}

ObstacleArray PredictionFrame::obstaclesAt(double t) const
{
  ObstacleArray out;
  out.reserve(tracks.size());
  for (const auto & tr : tracks) {
    const PredictedPoint * p = tr.at(t);
    if (!p) { continue; }
    out.push_back(Obstacle{p->x, p->y, tr.radius});
  }
  return out;
}

ObstaclePredictor::ObstaclePredictor(const ObstaclePredictorConfig & config)
  : config_(config)
{
}

std::vector<double> ObstaclePredictor::sampleTimes() const
{
  std::vector<double> times = config_.sample_times;
  const double horizon = config_.horizon > 0.0 ? config_.horizon
                                               : std::numeric_limits<double>::infinity();
  if (times.empty()) {
    const double dt = config_.dt > 1e-3 ? config_.dt : 0.5;
    // horizon<=0 (表示不裁剪) 时给一个有限的生成上界, 避免死循环。
    const double gen_horizon = std::isfinite(horizon) ? horizon : 10.0;
    for (double t = 0.0; t <= gen_horizon + kEps && times.size() < 1000; t += dt) {
      times.push_back(t);
    }
    if (times.empty()) { times.push_back(0.0); }
  }
  std::sort(times.begin(), times.end());
  times.erase(std::unique(times.begin(), times.end(),
                          [](double a, double b) {return std::fabs(a - b) < 1e-6;}),
              times.end());
  // 负时刻没有意义, 超过 horizon 的时刻裁掉 (horizon<=0 表示不裁)。
  times.erase(std::remove_if(times.begin(), times.end(),
                             [horizon](double t) {
                               return t < 0.0 || t > horizon + kEps;
                             }),
              times.end());
  if (times.empty()) { times.push_back(0.0); }
  return times;
}

PredictionFrame ObstaclePredictor::predict(
  const std::vector<ObstacleMotion> & obstacles,
  const Pose2D & robot_pose,
  double stamp) const
{
  return predictImpl(obstacles, &robot_pose, stamp);
}

PredictionFrame ObstaclePredictor::predict(
  const std::vector<ObstacleMotion> & obstacles,
  double stamp) const
{
  return predictImpl(obstacles, nullptr, stamp);
}

PredictionFrame ObstaclePredictor::predictImpl(
  const std::vector<ObstacleMotion> & obstacles,
  const Pose2D * robot_pose,
  double stamp) const
{
  PredictionFrame frame;
  frame.stamp = stamp;
  if (robot_pose) {
    frame.has_robot_pose = true;
    frame.robot_pose = *robot_pose;
  }

  const std::vector<double> times = sampleTimes();
  frame.horizon = times.back();

  if (obstacles.empty() || times.empty()) { return frame; }

  auto distToRobot = [robot_pose](const ObstacleMotion & m) {
      if (!robot_pose) { return 0.0; }
      return std::hypot(m.x - robot_pose->x, m.y - robot_pose->y);
    };

  // 距离过滤: 未来 1.5s 内都够不到的障碍不进 TEB 优化。
  std::vector<const ObstacleMotion *> kept;
  kept.reserve(obstacles.size());
  for (const auto & m : obstacles) {
    if (robot_pose && config_.max_range > 0.0 && distToRobot(m) > config_.max_range) {
      continue;
    }
    kept.push_back(&m);
  }
  // 只保留 max_tracks 条, 优先离机器人最近的; 没有位姿时按输入顺序。
  if (robot_pose) {
    std::sort(kept.begin(), kept.end(),
              [&distToRobot](const ObstacleMotion * a, const ObstacleMotion * b) {
                return distToRobot(*a) < distToRobot(*b);
              });
  }
  if (config_.max_tracks > 0 && kept.size() > config_.max_tracks) {
    kept.resize(config_.max_tracks);
  }

  frame.tracks.reserve(kept.size());
  for (const ObstacleMotion * mp : kept) {
    const ObstacleMotion & m = *mp;

    PredictedTrack tr;
    tr.id = m.id;
    tr.radius = m.radius > 0.0 ? m.radius : 0.1;

    double speed = std::hypot(m.vx, m.vy);
    double vx = m.vx;
    double vy = m.vy;
    // 跟踪器离群速度保护: 按上限截断, 方向保持。
    if (config_.max_speed > 0.0 && speed > config_.max_speed) {
      const double k = config_.max_speed / speed;
      vx *= k;
      vy *= k;
      speed = config_.max_speed;
    }
    tr.speed = speed;
    tr.moving = speed >= config_.min_speed && speed > 0.0;

    const bool has_yaw = m.has_yaw;
    double yaw = m.yaw;
    if (!has_yaw) {
      yaw = tr.moving ? std::atan2(vy, vx) : 0.0;
    }

    const bool arc = tr.moving && config_.use_turning && m.has_omega &&
      std::fabs(m.omega) > 1e-4 && std::fabs(m.omega) <= config_.max_omega;

    tr.points.reserve(times.size());
    for (double t : times) {
      PredictedPoint p;
      p.t = t;
      if (!tr.moving) {
        // 无速度 (或速度在死区内): 退化为静止, 未来位置 = 当前位置。
        p.x = m.x;
        p.y = m.y;
        p.vx = 0.0;
        p.vy = 0.0;
        p.yaw = normAngle(yaw);
      } else {
        const PlanarState s = propagate(m, t, arc, vx, vy, yaw, m.omega);
        p.x = s.x;
        p.y = s.y;
        p.vx = s.vx;
        p.vy = s.vy;
        p.yaw = s.yaw;
      }
      tr.points.push_back(p);
    }

    if (robot_pose && !tr.points.empty()) {
      const double dx = m.x - robot_pose->x;
      const double dy = m.y - robot_pose->y;
      const double d = std::hypot(dx, dy);
      if (d > 1e-6) {
        tr.closing_speed = -(vx * dx + vy * dy) / d;
      }
      double min_d = std::numeric_limits<double>::max();
      for (const auto & p : tr.points) {
        min_d = std::min(min_d, std::hypot(p.x - robot_pose->x, p.y - robot_pose->y));
      }
      tr.min_dist = min_d;
    }
    frame.tracks.push_back(std::move(tr));
  }
  return frame;
}

std::vector<ObstacleMotion> ObstaclePredictor::fromTracked(
  const std::vector<TrackedObstacle> & tracks)
{
  std::vector<ObstacleMotion> out;
  out.reserve(tracks.size());
  for (const auto & t : tracks) {
    ObstacleMotion m;
    m.id = t.id;
    m.x = t.x;
    m.y = t.y;
    m.vx = t.vx;
    m.vy = t.vy;
    m.radius = t.radius;
    out.push_back(m);
  }
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation
