#pragma once

#include "geometry/geometry_tracker.hpp"
#include <unordered_map>

namespace mmdetection3d_tracker
{
// 以几何轨迹 ID 保存类别证据，绝不把预测框当作第二次检测。
class CarEvidence
{
public:
  explicit CarEvidence(const TrackingParams & params);
  std::vector<Track> select(
    const std::vector<geometry::Track> & tracks, const std::vector<Box> & boxes,
    const Eigen::Vector2d & robot, const rclcpp::Time & stamp);
  void clear() { history_.clear(); }

private:
  struct Hit
  {
    rclcpp::Time stamp;
    Eigen::Vector2d center;
  };
  struct History
  {
    std::deque<Hit> hits;
    bool moving = false;
    Box last_box;
    Eigen::Vector2d last_observation;
  };

  bool confirmsMotion(
    const History & h, const Eigen::Vector2d & velocity, const rclcpp::Time & stamp) const;

  TrackingParams params_;
  std::unordered_map<int, History> history_;
};
}  // namespace mmdetection3d_tracker
