#pragma once

// 从 dynamic_obstacle_filter 的车辆分支提取，保留原始聚类、关联和刚体运动判断。
// 不包含原始障碍物和行人跟踪器，也不需要启动其他 ROS 节点。
#include "mmdetection3d_tracker/kalman.hpp"
#include "mmdetection3d_tracker/tracker.hpp"
#include <rclcpp/time.hpp>
#include <deque>
#include <vector>

namespace mmdetection3d_tracker::geometry
{
using Params = TrackingParams;

struct Cluster
{
  Eigen::Vector2d centroid{Eigen::Vector2d::Zero()};
  std::vector<Eigen::Vector2d> hull;
  std::vector<Eigen::Vector3d> points;
  int n_points{0};
  double area{0.0};
};

std::vector<Eigen::Vector3d> voxelDownsample(
  const std::vector<Eigen::Vector3d> & points, double leaf);

std::vector<Cluster> clusterResidualPoints(
  const std::vector<Eigen::Vector3d> & residual_points, const Params & params);

struct RigidSnap
{
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  Eigen::Vector2d pc{Eigen::Vector2d::Zero()};
  std::vector<Eigen::Vector2d> vox;
};

struct Track
{
  int id{0};
  State state{State::Pending};
  ConstantVelocityKalman kf;
  std::vector<Eigen::Vector2d> hull;
  std::vector<Eigen::Vector3d> points;
  int n_points{0};
  double area{0.0};
  rclcpp::Time last_update{0, 0, RCL_ROS_TIME};
  int coast_count{0};
  int frames_alive{0};
  double moving_hold_s{0.0};
  double settled_hold_s{0.0};
  bool coasting{false};
  // 刚体平移证据（-1 表示还没有够长的历史可比）
  std::deque<RigidSnap> rigid_hist;
  double unsupported_s{0.0};  // 动态目标缺少持续运动证据的时间
};

// 水平面上的长边和短边。发布出口和动静分类共用这一份算法。
void planarExtent(const Track & track, double & longer, double & shorter);

class Tracker
{
public:
  explicit Tracker(const Params & params) : params_(params) {}
  void update(const std::vector<Cluster> & clusters, const rclcpp::Time & stamp, bool freeze);
  const std::vector<Track> & tracks() const { return tracks_; }
  void clear() { tracks_.clear(); }

private:
  void classifyVehicle(Track & t, double dt, bool freeze) const;
  void observeVehicle(Track & t, const Cluster & c, const rclcpp::Time & stamp, bool freeze) const;

  Params params_;
  std::vector<Track> tracks_;
  int next_id_{1};
};
}  // namespace mmdetection3d_tracker::geometry
