#include "geometry_tracker.hpp"
#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>

namespace mmdetection3d_tracker::geometry
{
namespace
{

struct Match
{
  double cost;
  size_t track;
  size_t cluster;
};

// 先用预测位置缩小搜索范围。面积和点数只作软惩罚，避免车辆转弯、
// 露出侧面或只剩一面时因面积比例突变而换 ID。
double associationCost(const Track & t, const Cluster & c, double dt, const Params & p)
{
  const double distance = (t.kf.position() - c.centroid).norm();
  const double gate = p.d_max + dt * p.v_cap;
  if (c.n_points <= 0 || distance > gate) {
    return std::numeric_limits<double>::infinity();
  }

  const double area = std::max(c.area, 1e-6) / std::max(t.area, 1e-6);
  const double count = double(c.n_points) / std::max(1, t.n_points);
  const double change = std::abs(std::log(area)) + std::abs(std::log(count));

  // 把上次观测的轮廓移到预测时刻，再与当前点簇比。静止目标保留原轮廓。
  auto predicted = t.hull;
  if (t.state != State::Static && !t.rigid_hist.empty()) {
    const double elapsed = (t.last_update - t.rigid_hist.back().stamp).seconds() + dt;
    const Eigen::Vector2d step = t.kf.velocity() * elapsed;
    for (auto & point : predicted) {
      point += step;
    }
  }
  const double overlap = convexIou(predicted, c.hull);
  const double inside = pointInHullRatio(c.points, predicted, p.hull_expand);
  return p.w_d * distance / std::max(gate, 1e-3) + p.w_a * change * 0.25 +
         0.5 * (p.w_iou * (1.0 - overlap) + p.w_pt * (1.0 - inside));
}

struct Assignment
{
  std::vector<int> observation;
  std::vector<bool> used;
};

Assignment associate(
  const std::vector<Track> & tracks, const std::vector<Cluster> & clusters,
  double dt, const Params & p)
{
  std::vector<Match> matches;
  for (size_t i = 0; i < tracks.size(); ++i) {
    for (size_t j = 0; j < clusters.size(); ++j) {
      const double cost = associationCost(tracks[i], clusters[j], dt, p);
      if (std::isfinite(cost)) {
        matches.push_back({cost, i, j});
      }
    }
  }
  std::sort(matches.begin(), matches.end(), [](const Match & a, const Match & b) {
    return std::tie(a.cost, a.track, a.cluster) < std::tie(b.cost, b.track, b.cluster);
  });

  Assignment assignment{std::vector<int>(tracks.size(), -1), std::vector<bool>(clusters.size())};
  for (const auto & m : matches) {
    if (assignment.observation[m.track] < 0 && !assignment.used[m.cluster]) {
      assignment.observation[m.track] = static_cast<int>(m.cluster);
      assignment.used[m.cluster] = true;
    }
  }
  return assignment;
}

std::pair<double, double> zRange(const std::vector<Eigen::Vector3d> & points)
{
  const auto bounds = std::minmax_element(points.begin(), points.end(),
    [](const auto & a, const auto & b) {return a.z() < b.z();});
  return {bounds.first->z(), bounds.second->z()};
}

// 先一对一关联，再补回属于旧轮廓的未匹配碎片。碎片只补充发布的轮廓和
// 点云，不改变本帧的测速观测，不能抢走已有其他轨迹的观测。
void attachFragments(
  Track & t, const std::vector<Eigen::Vector2d> & previous_hull,
  const std::vector<Cluster> & clusters, std::vector<bool> & used, const Params & p)
{
  const double speed = t.kf.speed();
  if (!p.fold_enable || t.state != State::Dynamic ||
    speed < std::max(0.05, p.fold_min_speed) || previous_hull.empty() ||
    t.points.empty() || t.rigid_hist.size() < 2)
  {
    return;
  }
  const Eigen::Vector2d direction = t.kf.velocity() / speed;
  const auto height = zRange(t.points);
  const auto & now = t.rigid_hist.back();
  const auto & old = t.rigid_hist[t.rigid_hist.size() - 2];
  const Eigen::Vector2d shift = t.kf.velocity() * (now.stamp - old.stamp).seconds();
  std::vector<Eigen::Vector2d> outline = t.hull;
  for (size_t j = 0; j < clusters.size(); ++j) {
    const auto & c = clusters[j];
    if (used[j] || c.points.empty()) {
      continue;
    }
    const Eigen::Vector2d d = c.centroid - t.kf.position();
    const double along = d.dot(direction);
    if (std::abs(along) > p.fold_along_m || (d - direction * along).norm() > p.fold_lat_m ||
      !pointInExpandedHull(c.centroid - shift, previous_hull, p.hull_expand))
    {
      continue;
    }
    const auto z = zRange(c.points);
    if (std::max(z.first - height.second, height.first - z.second) > p.fold_z_gap_max) {
      continue;
    }
    if (p.fold_mode == 1 && std::none_of(c.hull.begin(), c.hull.end(), [&](const auto & point) {
        return pointInExpandedHull(point, t.hull, p.fold_gap_max);
      }))
    {
      continue;
    }
    used[j] = true;
    t.points.insert(t.points.end(), c.points.begin(), c.points.end());
    outline.insert(outline.end(), c.hull.begin(), c.hull.end());
  }
  if (outline.size() > t.hull.size()) {
    t.hull = convexHull(std::move(outline));
    t.n_points = static_cast<int>(t.points.size());
    t.area = std::abs(polygonArea(t.hull));
  }
}

}  // namespace

void Tracker::update(
  const std::vector<Cluster> & clusters, const rclcpp::Time & stamp, bool freeze)
{
  // 外层已统一处理重复帧、时间断层和倒带。
  const double dt = tracks_.empty() ? 0.0 : (stamp - tracks_.front().last_update).seconds();
  for (auto & t : tracks_) {
    t.kf.predict(dt, params_.kalman_q);
  }

  // 先完成整帧观测，再统一判动静，保证背景参考来自同一时刻。
  auto assignment = associate(tracks_, clusters, dt, params_);
  for (size_t i = 0; i < tracks_.size(); ++i) {
    Track & t = tracks_[i];
    t.last_update = stamp;
    const int j = assignment.observation[i];
    if (j < 0) {
      t.moving_hold_s = std::max(0.0, t.moving_hold_s - dt);
      t.unsupported_s += dt;
      if (freeze || (t.state == State::Dynamic &&
        t.unsupported_s >= params_.vehicle_motion_timeout))
      {
        t.state = State::Pending;
        t.moving_hold_s = 0.0;
        t.rigid_hist.clear();
      }
      t.coasting = true;
      ++t.coast_count;
      continue;
    }
    const auto previous_hull = std::move(t.hull);
    observeVehicle(t, clusters[j], stamp, freeze);
    attachFragments(t, previous_hull, clusters, assignment.used, params_);
  }
  for (auto & t : tracks_) {
    if (!t.coasting) {
      classifyVehicle(t, dt, freeze);
    }
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & t) {
      return t.coast_count > params_.coast_frames;
    }), tracks_.end());

  for (size_t j = 0; j < clusters.size(); ++j) {
    if (!assignment.used[j] && !clusters[j].points.empty()) {
      auto & t = tracks_.emplace_back();
      t.id = next_id_++;
      t.last_update = stamp;
      observeVehicle(t, clusters[j], stamp, freeze);
    }
  }
}

// 水平面上的长和宽：沿点云主方向的跨度，以及垂直方向的跨度
void planarExtent(const Track & track, double & longer, double & shorter)
{
  longer = 0.0;
  shorter = 0.0;
  std::vector<Eigen::Vector2d> pts = track.hull;
  if (pts.size() < 2) {
    pts.clear();
    pts.reserve(track.points.size());
    for (const Eigen::Vector3d & p : track.points) {
      pts.emplace_back(p.x(), p.y());
    }
  }
  if (pts.empty()) {
    return;
  }
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const Eigen::Vector2d & p : pts) {
    mean += p;
  }
  mean /= static_cast<double>(pts.size());
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const Eigen::Vector2d & p : pts) {
    const Eigen::Vector2d d = p - mean;
    cov += d * d.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
  const Eigen::Vector2d major = es.eigenvectors().col(1);
  const Eigen::Vector2d minor(-major.y(), major.x());
  double a0 = 1e9;
  double a1 = -1e9;
  double b0 = 1e9;
  double b1 = -1e9;
  for (const Eigen::Vector2d & p : pts) {
    const double a = (p - mean).dot(major);
    const double b = (p - mean).dot(minor);
    a0 = std::min(a0, a);
    a1 = std::max(a1, a);
    b0 = std::min(b0, b);
    b1 = std::max(b1, b);
  }
  const double along = std::max(0.0, a1 - a0);
  const double across = std::max(0.0, b1 - b0);
  longer = std::max(along, across);
  shorter = std::min(along, across);
}

}  // namespace mmdetection3d_tracker::geometry
