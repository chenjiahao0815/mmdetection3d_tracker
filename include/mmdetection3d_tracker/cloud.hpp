#pragma once
#include "mmdetection3d_tracker/centerpoint.hpp"
#include "mmdetection3d_tracker/distance_grid.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace mmdetection3d_tracker
{
struct FilterParams
{
  double z_min, z_max, radius, map_dist;
};
std::vector<LidarPoint> filterCloud(
  const sensor_msgs::msg::PointCloud2 & msg, const Eigen::Isometry3d & map_from_cloud,
  const Eigen::Isometry3d & lidar_from_cloud, const Eigen::Vector2d & robot,
  const DistanceGrid & grid, const FilterParams & params);
}
