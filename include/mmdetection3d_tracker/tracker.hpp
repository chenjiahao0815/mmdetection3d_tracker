#pragma once

#include <Eigen/Geometry>
#include <rclcpp/time.hpp>
#include <memory>
#include <vector>

namespace mmdetection3d_tracker
{
class DistanceGrid;

struct Box
{
  Eigen::Vector3d center, size;
  Eigen::Quaterniond orientation;
  double score;
};

struct TrackingParams
{
  double vehicle_radius = 10.;
  double box_match_distance = 2.5, box_margin = .25, min_box_coverage = .5;
  double evidence_window = 1.5, max_track_gap = .5;
  int min_car_hits = 2;
  double box_motion_window = 2.5, min_box_travel = .5;

  // 对齐 dynamic_obstacle_filter 车辆分支。只在降采样后的点簇上测运动。
  double voxel_leaf = .08, cluster_tolerance = .5;
  int min_cluster_points = 8, max_clusters = 50;
  double min_cluster_area = .03, min_cluster_length = .25, min_face_width = .15;
  double wall_skin_extra = .08, wall_aspect_ratio = 6.;
  double min_dynamic_extent = 1., vehicle_max_extent = 7., vehicle_min_top_z = .5;
  double kalman_q = 1., kalman_r = .05, d_max = 1.35, v_cap = 10., hull_expand = .18;
  double w_d = 1., w_iou = .8, w_pt = 1., w_a = .3;
  int coast_frames = 3;
  double v_dyn = .3, v_stat = .25, d_win_min = .12, dir_angle_max_deg = 60.;
  double t_dyn = .4, t_settle = 2.;
  int n_min = 2;
  double rigid_span = .65, rigid_span_tol = .35, rigid_voxel = .22;
  double rigid_match_min = .4, rigid_still_max = .7, vehicle_match_gain = .12;
  int rigid_min_vox = 10;
  bool rigid_gate_enable = true;
  double vehicle_min_travel = 1., vehicle_motion_timeout = 1.;
  bool fold_enable = true;
  double fold_along_m = 3.5, fold_lat_m = 1., fold_min_speed = .4;
  double fold_z_gap_max = .55;
  int fold_mode = 0;
  double fold_gap_max = .6;
};

enum class State {Pending, Dynamic, Static};

struct Track
{
  int id;
  Box box;
  State state;
  Eigen::Vector2d observation;  // 本帧实测点云质心，用于近场筛选
  Eigen::Vector2d velocity;     // map 系，未确认动态时为零
  double detection_age;        // 距上次实际车框的秒数，零表示本帧命中
};

class Tracker
{
public:
  explicit Tracker(const TrackingParams & params);
  ~Tracker();
  // boxes 和 points 都来自同一帧，均已转换到 map。
  std::vector<Track> update(
    const std::vector<Box> & boxes, const std::vector<Eigen::Vector3d> & points,
    const DistanceGrid & grid, double map_distance, const Eigen::Vector2d & robot,
    const rclcpp::Time & stamp, bool freeze);
  void clear();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace mmdetection3d_tracker
