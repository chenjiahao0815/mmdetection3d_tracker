#ifndef MMDETECTION3D_TRACKER__DISTANCE_GRID_HPP_
#define MMDETECTION3D_TRACKER__DISTANCE_GRID_HPP_

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <limits>
#include <vector>

namespace mmdetection3d_tracker
{

class DistanceGrid
{
public:
  void update(const nav_msgs::msg::OccupancyGrid & grid, int occupied_threshold);

  bool valid() const { return valid_; }

  // Distance in meters to nearest occupied cell. Inf if outside map.
  double distance(double x, double y) const;

  bool worldToMap(double x, double y, int & mx, int & my) const;

  const nav_msgs::msg::OccupancyGrid & source() const { return source_; }

private:
  bool valid_{false};
  nav_msgs::msg::OccupancyGrid source_;
  int width_{0};
  int height_{0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double cos_yaw_{1.0};
  double sin_yaw_{0.0};
  std::vector<float> dist_m_;
};

}  // namespace mmdetection3d_tracker

#endif  // MMDETECTION3D_TRACKER__DISTANCE_GRID_HPP_
