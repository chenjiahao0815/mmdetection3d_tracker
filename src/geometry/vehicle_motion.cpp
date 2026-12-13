#include "geometry_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <utility>

namespace mmdetection3d_tracker::geometry
{
namespace
{

// 每个 XY 格子只取一个实际观测点，避免近侧密集反射在形状匹配中占据过高权重。
// 保留格内坐标，慢速位移不会被量化到同一格心。
RigidSnap snapshot(const Cluster & c, const rclcpp::Time & stamp, double voxel)
{
  RigidSnap snap;
  snap.stamp = stamp;
  snap.pc = c.centroid;
  const double cell = std::max(0.05, voxel);
  std::unordered_set<uint64_t> seen;
  for (const auto & point : c.points) {
    const auto x = static_cast<int32_t>(std::floor(point.x() / cell));
    const auto y = static_cast<int32_t>(std::floor(point.y() / cell));
    const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) |
      static_cast<uint32_t>(y);
    if (seen.insert(key).second) {
      snap.vox.emplace_back(point.x(), point.y());
    }
  }
  return snap;
}

// 只比较真实观测。丢失帧的预测位置不能成为运动证据。
const RigidSnap * reference(const std::deque<RigidSnap> & history, const Params & p)
{
  const auto & now = history.back();
  const RigidSnap * best = nullptr;
  double error = p.rigid_span_tol;
  for (const auto & sample : history) {
    const double age = (now.stamp - sample.stamp).seconds();
    const double diff = std::abs(age - p.rigid_span);
    if (age > 0.0 && diff <= error) {
      best = &sample;
      error = diff;
    }
  }
  return best;
}

// 双向覆盖率取较小值。一侧完全包含另一侧时，不能仅凭小簇与大簇重叠就认定平移。
double coverage(
  const RigidSnap & old, const RigidSnap & now, const Eigen::Vector2d & shift, double tolerance)
{
  std::vector<bool> covered(old.vox.size());
  size_t hits = 0;
  for (const auto & point : now.vox) {
    const Eigen::Vector2d aligned = point - shift;
    bool matched = false;
    for (size_t i = 0; i < old.vox.size(); ++i) {
      if ((aligned - old.vox[i]).squaredNorm() <= tolerance * tolerance) {
        covered[i] = true;
        matched = true;
      }
    }
    hits += matched;
  }
  const auto old_hits = std::count(covered.begin(), covered.end(), true);
  return std::min(double(hits) / now.vox.size(), double(old_hits) / old.vox.size());
}

// 车辆沿车身方向慢行时，侧面仍然高度重合。检查前后两端是否一起前进，
// 这样可以区分整车移动与仅从一端露出更多车身。
bool bothEndsMoved(const RigidSnap & old, const RigidSnap & now, const Eigen::Vector2d & shift)
{
  const Eigen::Vector2d axis = shift.normalized();
  auto bounds = [&](const RigidSnap & snap) {
      const auto ends = std::minmax_element(snap.vox.begin(), snap.vox.end(),
        [&](const auto & a, const auto & b) {return a.dot(axis) < b.dot(axis);});
      return std::make_pair(ends.first->dot(axis), ends.second->dot(axis));
    };
  const auto before = bounds(old);
  const auto after = bounds(now);
  const double minimum = shift.norm() * 0.5;
  return after.first - before.first > minimum && after.second - before.second > minimum;
}

// 地图定位漂移时，多辆停放的车会一起动，但车与车之间的距离几乎没变。
// 若周围有足够的参考物，检查到它们的距离变化能否支持本车的位移。
bool movesRelativeToScene(
  const RigidSnap & start, const RigidSnap & now, const std::vector<Track> & tracks)
{
  int references = 0;
  int votes = 0;
  for (const auto & other : tracks) {
    if (other.rigid_hist.empty()) {
      continue;
    }
    const auto & latest = other.rigid_hist.back();
    if (&latest == &now || latest.stamp != now.stamp || (latest.pc - now.pc).norm() > 20.0) {
      continue;
    }
    for (const auto & past : other.rigid_hist) {
      if (past.stamp != start.stamp) {
        continue;
      }
      const double old_range = (start.pc - past.pc).norm();
      const double expected = (now.pc - past.pc).norm() - old_range;
      if (std::abs(expected) >= 0.5 * (now.pc - start.pc).norm()) {
        ++references;
        const double observed = (now.pc - latest.pc).norm() - old_range;
        if (observed / expected > 0.5) {
          ++votes;
        }
      }
      break;
    }
  }
  return references < 3 || votes * 3 >= references * 2;
}

bool sustainedTravel(
  const std::deque<RigidSnap> & history, const Params & p, const std::vector<Track> & tracks)
{
  const auto & now = history.back();
  // 慢车可以用更长的历史累积位移，快车优先用最近一段，减少转弯时的滞后。
  const auto * start = &history.front();
  for (auto it = history.rbegin(); it != history.rend(); ++it) {
    if ((now.pc - it->pc).norm() >= p.vehicle_min_travel &&
      (now.stamp - it->stamp).seconds() >= p.rigid_span)
    {
      start = &*it;
      break;
    }
  }
  const auto & old = *start;
  const Eigen::Vector2d displacement = now.pc - old.pc;
  const double net = displacement.norm();
  const double span = (now.stamp - old.stamp).seconds();
  if (net < p.vehicle_min_travel || net <= p.v_dyn * span) {
    return false;
  }
  // 按约 0.2 s 采样，降低帧间测量噪声对路径长度的影响。
  const RigidSnap * last = &old;
  double path = 0.0;
  for (const auto & s : history) {
    if ((s.stamp - last->stamp).seconds() >= 0.18 || &s == &now) {
      path += (s.pc - last->pc).norm();
      last = &s;
    }
  }
  return net >= path * 0.82 && movesRelativeToScene(old, now, tracks);
}

enum class Evidence { Unknown, Moving, Still };

Evidence measureMotion(const Track & t, const Params & p)
{
  const auto * old = reference(t.rigid_hist, p);
  if (!old) {
    return Evidence::Unknown;
  }
  const auto & now = t.rigid_hist.back();
  const double elapsed = (now.stamp - old->stamp).seconds();
  const Eigen::Vector2d shift = now.pc - old->pc;
  const double distance = shift.norm();
  const double speed = t.kf.speed();
  if (distance < p.d_win_min && speed < p.v_stat) {
    return Evidence::Still;
  }

  // 速度、位移和方向必须相符。位移门槛按整个窗口计算，不要求每帧走固定距离。
  if (speed <= p.v_dyn || distance < p.d_win_min || distance <= p.v_dyn * elapsed ||
    shift.dot(t.kf.velocity()) < distance * speed * std::cos(p.dir_angle_max_deg * M_PI / 180.0))
  {
    return Evidence::Unknown;
  }
  if (std::min(old->vox.size(), now.vox.size()) < size_t(std::max(1, p.rigid_min_vox))) {
    return Evidence::Unknown;
  }

  // 避免单次切换目标、并簇或突跳贡献整个窗口的位移。
  const double tolerance = std::max(0.05, p.rigid_voxel * 0.8);
  bool has_middle = false;
  for (const auto & sample : t.rigid_hist) {
    const double fraction = (sample.stamp - old->stamp).seconds() / elapsed;
    if (fraction >= 0.25 && fraction <= 0.75) {
      has_middle = true;
      if ((sample.pc - old->pc - fraction * shift).norm() > tolerance + 0.30 * distance) {
        return Evidence::Unknown;
      }
    }
  }
  if (!has_middle) {
    return Evidence::Unknown;
  }

  const double match_still = coverage(*old, now, Eigen::Vector2d::Zero(), tolerance);
  const double match_shift = coverage(*old, now, shift, tolerance);
  const bool shifted = match_shift >= p.rigid_match_min &&
    match_shift - match_still >= p.vehicle_match_gain &&
    (!p.rigid_gate_enable || match_still < p.rigid_still_max);
  const bool sliding = match_shift >= p.rigid_match_min && bothEndsMoved(*old, now, shift);
  const bool continuing = t.state == State::Dynamic &&
    match_shift > match_still && match_shift >= p.rigid_match_min;
  return shifted || sliding || continuing ? Evidence::Moving : Evidence::Unknown;
}

// 缺少证据时先回到未决，不能让一次误判无限期携带旧速度。
// “确认静止”仍然需要真实的静止观测积累到 t_settle。
void advanceState(
  Track & t, Evidence evidence, double dt, const Params & p, const std::vector<Track> & tracks)
{
  if (evidence == Evidence::Moving) {
    // 一次观测最多贡献所需时间的三分之一，避免降帧后一次就确认。
    const double credit = std::min(dt, p.t_dyn / 3.0);
    t.moving_hold_s = std::min(p.t_dyn, t.moving_hold_s + credit);
    t.settled_hold_s = 0.0;
    t.unsupported_s = 0.0;
    if (t.state != State::Dynamic && t.frames_alive >= p.n_min &&
      t.moving_hold_s >= p.t_dyn && sustainedTravel(t.rigid_hist, p, tracks))
    {
      t.state = State::Dynamic;
    }
    return;
  }
  t.moving_hold_s = std::max(0.0, t.moving_hold_s - 0.5 * dt);
  t.unsupported_s += dt;
  if (t.state == State::Dynamic && t.unsupported_s >= p.vehicle_motion_timeout) {
    t.state = State::Pending;
    t.moving_hold_s = 0.0;
  }
  if (evidence == Evidence::Still) {
    t.moving_hold_s = 0.0;
    t.settled_hold_s += dt;
    if (t.frames_alive >= p.n_min && t.settled_hold_s >= p.t_settle) {
      t.state = State::Static;
    }
  } else {
    t.settled_hold_s = std::max(0.0, t.settled_hold_s - dt);
  }
}

}  // namespace

void Tracker::observeVehicle(
  Track & t, const Cluster & c, const rclcpp::Time & stamp, bool freeze) const
{
  t.coasting = false;
  t.coast_count = 0;
  ++t.frames_alive;
  t.points = c.points;
  t.hull = c.hull;
  t.area = c.area;
  t.n_points = c.n_points;
  if (freeze) {
    t.rigid_hist.clear();
  }
  if (t.rigid_hist.empty()) {
    t.kf.init(c.centroid.x(), c.centroid.y());
  } else {
    t.kf.update(c.centroid.x(), c.centroid.y(), params_.kalman_r);
  }

  t.rigid_hist.push_back(snapshot(c, stamp, params_.rigid_voxel));
  // 形状比较只用短窗口，净位移需要更长的历史。更早的快照只保留质心。
  const double shape_window = params_.rigid_span + params_.rigid_span_tol;
  // 默认 1 m 行程，即使在 0.30 m/s 附近也保留足够的观测。
  const double horizon = std::max(3.50, shape_window);
  while (t.rigid_hist.size() > 1 && (stamp - t.rigid_hist.front().stamp).seconds() > horizon) {
    t.rigid_hist.pop_front();
  }
  for (auto & sample : t.rigid_hist) {
    if ((stamp - sample.stamp).seconds() <= shape_window) {
      break;
    }
    sample.vox.clear();
  }
}

void Tracker::classifyVehicle(Track & t, double dt, bool freeze) const
{
  double length, width;
  planarExtent(t, length, width);
  if (freeze) {
    t.state = State::Pending;
    t.moving_hold_s = t.settled_hold_s = 0.0;
    return;
  }
  const bool low = std::none_of(t.points.begin(), t.points.end(), [&](const auto & p) {
      return p.z() >= params_.vehicle_min_top_z;
    });
  const bool too_large = params_.vehicle_max_extent > 0.0 && length > params_.vehicle_max_extent;
  const bool usable = !low && !too_large && length >= params_.min_dynamic_extent;
  const auto motion = usable ? measureMotion(t, params_) : Evidence::Unknown;
  advanceState(t, motion, dt, params_, tracks_);
}

}  // namespace mmdetection3d_tracker::geometry
