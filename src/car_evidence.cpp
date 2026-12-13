#include "car_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace mmdetection3d_tracker
{
namespace
{
struct Observation
{
  const geometry::Track * track;
  Eigen::Vector2d center;
  double length;
};

// 车头被扫到时，点簇质心可能偏离车框中心约半个车长。
// 用车身方向上的实际包围范围，拒绝旁边距离近但落在框外的点簇。
double coverage(const geometry::Track & t, const Box & box, double margin)
{
  const Eigen::Vector2d axis = (box.orientation * Eigen::Vector3d::UnitX()).head<2>();
  if (axis.squaredNorm() < 1e-8) {
    return 0.;
  }
  const Eigen::Vector2d along = axis.normalized();
  const Eigen::Vector2d across(-along.y(), along.x());
  const Eigen::Vector2d half = box.size.head<2>() * .5 + Eigen::Vector2d::Constant(margin);
  size_t inside = 0;
  for (const auto & point : t.points) {
    const Eigen::Vector2d delta = (point - box.center).head<2>();
    if (std::abs(delta.dot(along)) <= half.x() && std::abs(delta.dot(across)) <= half.y()) {
      ++inside;
    }
  }
  return double(inside) / t.points.size();
}

std::vector<const Box *> matchBoxes(
  const std::vector<Observation> & observations, const std::vector<Box> & boxes,
  const TrackingParams & p)
{
  std::vector<std::tuple<double, size_t, size_t>> pairs;
  for (size_t i = 0; i < observations.size(); ++i) {
    const auto & obs = observations[i];
    for (size_t j = 0; j < boxes.size(); ++j) {
      const auto & box = boxes[j];
      const double distance = (obs.center - box.center.head<2>()).norm();
      if (distance > p.box_match_distance) {
        continue;
      }
      const double ratio = coverage(*obs.track, box, p.box_margin);
      if (ratio >= p.min_box_coverage) {
        // 一个车框里可能同时有整片车身和更靠近框中心的小碎片。
        // 点簇覆盖车身越长，越优先；只看到一面时仍可独立匹配。
        const double span = std::min(1., obs.length / box.size.head<2>().maxCoeff());
        pairs.emplace_back(distance / p.box_match_distance + (1. - ratio) + (1. - span), i, j);
      }
    }
  }
  // 一辆停放的车不能同时为旁边的行人提供类别证据。
  std::sort(pairs.begin(), pairs.end());
  std::vector<const Box *> matches(observations.size(), nullptr);
  std::vector<bool> used(boxes.size());
  for (const auto & [cost, i, j] : pairs) {
    if (!matches[i] && !used[j]) {
      matches[i] = &boxes[j];
      used[j] = true;
    }
  }
  return matches;
}
}  // namespace

CarEvidence::CarEvidence(const TrackingParams & params) : params_(params)
{
  if (!(params.vehicle_radius > 0 && params.box_match_distance > 0 &&
    params.box_margin >= 0 && params.min_box_coverage > 0 && params.min_box_coverage <= 1 &&
    params.min_car_hits >= 1 && params.evidence_window >= 0 &&
    params.box_motion_window > 0 && params.min_box_travel >= 0 &&
    (params.min_car_hits == 1 || params.evidence_window > 0)))
  {
    throw std::invalid_argument("Invalid vehicle range, box association or evidence parameters");
  }
}

bool CarEvidence::confirmsMotion(
  const History & h, const Eigen::Vector2d & velocity, const rclcpp::Time & stamp) const
{
  if (params_.min_box_travel == 0.) {
    return true;
  }
  // 允许已确认车辆穿过短暂漏框，不允许只凭过期的框启动一条动态轨迹。
  if (!h.moving && (stamp - h.hits.back().stamp).seconds() > params_.max_track_gap) {
    return false;
  }
  const auto & hits = h.hits;
  size_t first = 0;
  while (first < hits.size() && (stamp - hits[first].stamp).seconds() > params_.box_motion_window) {
    ++first;
  }
  const size_t count = hits.size() - first;
  if (count < 4 || velocity.norm() < 1e-6) {
    return false;
  }
  // 只使用实测框。沿几何速度方向投影，忽略单个跳框。
  const Eigen::Vector2d axis = velocity.normalized();
  if (count < 6) {
    // 刚出现的快车可以提前确认，但两组独立位移必须同时通过。
    const size_t j = hits.size() - 2;
    return axis.dot(hits[j].center - hits[first].center) >= params_.min_box_travel &&
           axis.dot(hits[j + 1].center - hits[first + 1].center) >= params_.min_box_travel;
  }
  // 观测充足时，从窗口两端各取三次投影的中位数。
  auto median = [&](size_t i) {
    const double a = axis.dot(hits[i].center);
    const double b = axis.dot(hits[i + 1].center);
    const double c = axis.dot(hits[i + 2].center);
    return std::clamp(c, std::min(a, b), std::max(a, b));
  };
  return median(hits.size() - 3) - median(first) >= params_.min_box_travel;
}

std::vector<Track> CarEvidence::select(
  const std::vector<geometry::Track> & tracks, const std::vector<Box> & boxes,
  const Eigen::Vector2d & robot, const rclcpp::Time & stamp)
{
  std::vector<Observation> observations;
  for (const auto & track : tracks) {
    if (track.coasting || track.points.empty()) {
      continue;
    }
    double length, width;
    geometry::planarExtent(track, length, width);
    if (length < params_.min_dynamic_extent || length > params_.vehicle_max_extent) {
      continue;
    }
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    for (const auto & point : track.points) {
      center += point.head<2>();
    }
    observations.push_back({&track, center / track.points.size(), length});
  }

  const auto matches = matchBoxes(observations, boxes, params_);
  std::vector<Track> out;
  // 只继承有连续实测点云的 ID，点云也消失时不靠旧框继续报车。
  std::unordered_map<int, History> next;
  next.reserve(history_.size());
  const double window = std::max(params_.box_motion_window, params_.evidence_window);
  for (size_t i = 0; i < observations.size(); ++i) {
    const auto & obs = observations[i];
    const auto & t = *obs.track;
    auto it = history_.find(t.id);
    if (!matches[i] && it == history_.end()) {
      continue;
    }
    auto & h = next[t.id];
    if (it != history_.end()) {
      h = std::move(it->second);
    }
    while (!h.hits.empty() && (stamp - h.hits.front().stamp).seconds() > window) {
      h.hits.pop_front();
    }
    if (matches[i]) {
      h.last_box = *matches[i];
      h.last_observation = obs.center;
      h.hits.push_back({stamp, h.last_box.center.head<2>()});
    }
    if (h.hits.empty() || (stamp - h.hits.back().stamp).seconds() > params_.evidence_window) {
      next.erase(t.id);
      continue;
    }
    const size_t required = params_.min_car_hits;
    if (h.hits.size() < required ||
      (stamp - h.hits[h.hits.size() - required].stamp).seconds() > params_.evidence_window)
    {
      h.moving = false;
      continue;
    }

    // 漏框时用同一轨迹的实测位移搬移最后的框，不更新置信度或命中时间。
    Box box = h.last_box;
    box.center.head<2>() += obs.center - h.last_observation;
    // 与 CenterPoint 的 2 m 圆形去重半径一致，避免旧 ID 和当前检测重复报车。
    if (!matches[i] && std::any_of(boxes.begin(), boxes.end(), [&](const Box & current) {
        return (current.center - box.center).head<2>().squaredNorm() <= 4.;
      }))
    {
      next.erase(t.id);
      continue;
    }
    h.moving = t.state == State::Dynamic && confirmsMotion(h, t.kf.velocity(), stamp);
    if ((obs.center - robot).norm() > params_.vehicle_radius) {
      continue;
    }
    const State state = t.state == State::Dynamic && !h.moving ? State::Pending : t.state;
    const Eigen::Vector2d velocity = h.moving ? t.kf.velocity() : Eigen::Vector2d::Zero();
    out.push_back({t.id, box, state, obs.center, velocity, (stamp - h.hits.back().stamp).seconds()});
  }
  history_.swap(next);
  return out;
}
}  // namespace mmdetection3d_tracker
